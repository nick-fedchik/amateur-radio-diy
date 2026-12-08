// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

// Dual-channel coherent synchronous detector (Lock-In Core) for PYNQ_SDR Part 2 VNA:
// - Generates phase-coherent NCO excitation (8-bit offset-binary DAC output + 12-bit LO)
// - Integrates both Reference (adc_ref_ob) and Test/Reflected (adc_test_ob) 12-bit channels
//   over a parameterized window of 2^INT_LOG2 samples (runtime-selectable up to 2^MAX_LOG2)
// - 48-bit signed saturating accumulators (i_ref, q_ref, i_test, q_test) with sticky
//   overflow flag (accum_ovf) and configurable settling guard interval.
module vna_lockin_core #(
    parameter integer PHASE_W    = 32,
    parameter integer INT_LOG2   = 14,  // Default window: 2^14 = 16,384 samples (252.06 us @ 65 MHz)
    parameter integer MAX_LOG2   = 20,  // Supports runtime accumulation up to 2^20 = 1,048,576 samples
    parameter integer PIPE_LAT   = 3,   // Pipeline delay matching external DAC -> bridge -> ADC path
    parameter [7:0]   SETTLE_CYC = 8'd64
)(
    input  wire                  clk_65m,
    input  wire                  rst_n,
    input  wire                  meas_start,
    input  wire [PHASE_W-1:0]    phase_inc,
    input  wire [MAX_LOG2-1:0]   cfg_n_minus_1, // 0 => use default (2^INT_LOG2 - 1), else custom (N - 1)
    input  wire           [11:0] adc_ref_ob,    // 12-bit offset-binary Reference channel (0..4095)
    input  wire           [11:0] adc_test_ob,   // 12-bit offset-binary Test/Bridge channel (0..4095)
    output reg             [7:0] dac_tx_ob,     // 8-bit offset-binary output for AD9708 TX DAC
    output wire signed    [11:0] nco_cos_s12,   // Exposed internal 12-bit cos LO for self-test mux
    output wire signed    [11:0] nco_sin_s12,   // Exposed internal 12-bit sin LO for self-test mux
    output reg                   busy,
    output reg                   meas_done,
    output reg                   accum_ovf,
    output reg  signed    [47:0] i_ref,
    output reg  signed    [47:0] q_ref,
    output reg  signed    [47:0] i_test,
    output reg  signed    [47:0] q_test
);
    localparam [MAX_LOG2-1:0] DEF_LAST_SAMP = ({{(MAX_LOG2-INT_LOG2){1'b0}}, {INT_LOG2{1'b1}}});

    // Saturating 48-bit signed addition with overflow detection
    function automatic [48:0] sat_add48(
        input signed [47:0] acc,
        input signed [23:0] prod
    );
        reg signed [48:0] ext_acc;
        reg signed [48:0] ext_prod;
        reg signed [48:0] sum49;
        begin
            ext_acc  = {acc[47], acc};
            ext_prod = {{25{prod[23]}}, prod};
            sum49    = ext_acc + ext_prod;
            if (sum49[48:47] == 2'b01) begin
                sat_add48 = {1'b1, 48'sh7FFF_FFFF_FFFF};
            end else if (sum49[48:47] == 2'b10) begin
                sat_add48 = {1'b1, 48'sh8000_0000_0000};
            end else begin
                sat_add48 = {1'b0, sum49[47:0]};
            end
        end
    endfunction

    // 1. 32-bit phase accumulator + 19-bit maximal-length LFSR phase dither
    reg [PHASE_W-1:0] phase_acc;
    reg        [18:0] lfsr;
    wire              lfsr_fb = lfsr[18] ^ lfsr[17] ^ lfsr[16] ^ lfsr[13];

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            phase_acc <= {PHASE_W{1'b0}};
            lfsr      <= 19'h5A3C9;
        end else begin
            phase_acc <= phase_acc + phase_inc;
            lfsr      <= {lfsr[17:0], lfsr_fb};
        end
    end

    wire [PHASE_W-1:0] dithered_phase = phase_acc + {{10{1'b0}}, lfsr, 3'b000};
    wire         [9:0] lut_addr       = dithered_phase[PHASE_W-1 -: 10];

    wire signed [11:0] lo_cos;
    wire signed [11:0] lo_sin;
    vna_trig_rom_1024x12 u_trig_rom (
        .clk(clk_65m),
        .addr(lut_addr),
        .cos_out(lo_cos),
        .sin_out(lo_sin)
    );

    assign nco_cos_s12 = lo_cos;
    assign nco_sin_s12 = lo_sin;

    // 2. Offset-binary IOB registration for Reference & Test channels + 8-bit TX DAC
    reg  signed [11:0] ref_s12;
    reg  signed [11:0] test_s12;
    wire signed  [7:0] tx_s8 = lo_cos[11:4];

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            dac_tx_ob <= 8'd128;
            ref_s12   <= 12'sd0;
            test_s12  <= 12'sd0;
        end else begin
            dac_tx_ob <= {~tx_s8[7], tx_s8[6:0]};
            ref_s12   <= $signed({~adc_ref_ob[11],  adc_ref_ob[10:0]});
            test_s12  <= $signed({~adc_test_ob[11], adc_test_ob[10:0]});
        end
    end

    // 3. Pipeline delay line on LO cos/sin to align with external DAC + ADC latency
    reg signed [11:0] ref_cos_d [0:PIPE_LAT-1];
    reg signed [11:0] ref_sin_d [0:PIPE_LAT-1];
    integer d;
    always @(posedge clk_65m) begin
        if (!rst_n) begin
            for (d = 0; d < PIPE_LAT; d = d + 1) begin
                ref_cos_d[d] <= 12'sd0;
                ref_sin_d[d] <= 12'sd0;
            end
        end else begin
            ref_cos_d[0] <= lo_cos;
            ref_sin_d[0] <= lo_sin;
            for (d = 1; d < PIPE_LAT; d = d + 1) begin
                ref_cos_d[d] <= ref_cos_d[d - 1];
                ref_sin_d[d] <= ref_sin_d[d - 1];
            end
        end
    end

    // 4. Two-stage registered quadrature mixer products (enables DSP48E1 MREG + PREG packing)
    reg signed [11:0] mix_a_ref, mix_a_test;
    reg signed [11:0] mix_b_cos, mix_b_sin;
    reg signed [23:0] prod_i_ref_m,  prod_q_ref_m;
    reg signed [23:0] prod_i_test_m, prod_q_test_m;
    reg signed [23:0] prod_i_ref,    prod_q_ref;
    reg signed [23:0] prod_i_test,   prod_q_test;
    always @(posedge clk_65m) begin
        if (!rst_n) begin
            mix_a_ref     <= 12'sd0;
            mix_a_test    <= 12'sd0;
            mix_b_cos     <= 12'sd0;
            mix_b_sin     <= 12'sd0;
            prod_i_ref_m  <= 24'sd0;
            prod_q_ref_m  <= 24'sd0;
            prod_i_test_m <= 24'sd0;
            prod_q_test_m <= 24'sd0;
            prod_i_ref    <= 24'sd0;
            prod_q_ref    <= 24'sd0;
            prod_i_test   <= 24'sd0;
            prod_q_test   <= 24'sd0;
        end else begin
            mix_a_ref     <= ref_s12;
            mix_a_test    <= test_s12;
            mix_b_cos     <= ref_cos_d[PIPE_LAT-1];
            mix_b_sin     <= ref_sin_d[PIPE_LAT-1];
            prod_i_ref_m  <=  (mix_a_ref  * mix_b_cos);
            prod_q_ref_m  <= -(mix_a_ref  * mix_b_sin);
            prod_i_test_m <=  (mix_a_test * mix_b_cos);
            prod_q_test_m <= -(mix_a_test * mix_b_sin);
            prod_i_ref    <= prod_i_ref_m;
            prod_q_ref    <= prod_q_ref_m;
            prod_i_test   <= prod_i_test_m;
            prod_q_test   <= prod_q_test_m;
        end
    end

    // 5. Coherent window state machine + 48-bit saturating accumulators
    reg         [7:0]    settle_cnt;
    reg [MAX_LOG2-1:0]   samp_cnt;
    reg [MAX_LOG2-1:0]   target_last;

    wire [48:0] nxt_ir = sat_add48(i_ref,  prod_i_ref);
    wire [48:0] nxt_qr = sat_add48(q_ref,  prod_q_ref);
    wire [48:0] nxt_it = sat_add48(i_test, prod_i_test);
    wire [48:0] nxt_qt = sat_add48(q_test, prod_q_test);

    wire _unused_ok = &{1'b0, dithered_phase[PHASE_W-11:0], lo_cos[3:0]};

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            busy        <= 1'b0;
            settle_cnt  <= 8'd0;
            samp_cnt    <= {MAX_LOG2{1'b0}};
            target_last <= DEF_LAST_SAMP;
            meas_done   <= 1'b0;
            accum_ovf   <= 1'b0;
            i_ref       <= 48'sd0;
            q_ref       <= 48'sd0;
            i_test      <= 48'sd0;
            q_test      <= 48'sd0;
        end else begin
            meas_done <= 1'b0;
            if (meas_start && !busy) begin
                busy        <= 1'b1;
                settle_cnt  <= SETTLE_CYC;
                samp_cnt    <= {MAX_LOG2{1'b0}};
                target_last <= (cfg_n_minus_1 == {MAX_LOG2{1'b0}}) ? DEF_LAST_SAMP : cfg_n_minus_1;
                accum_ovf   <= 1'b0;
                i_ref       <= 48'sd0;
                q_ref       <= 48'sd0;
                i_test      <= 48'sd0;
                q_test      <= 48'sd0;
            end else if (busy) begin
                if (settle_cnt != 8'd0) begin
                    settle_cnt <= settle_cnt - 8'd1;
                end else begin
                    i_ref     <= $signed(nxt_ir[47:0]);
                    q_ref     <= $signed(nxt_qr[47:0]);
                    i_test    <= $signed(nxt_it[47:0]);
                    q_test    <= $signed(nxt_qt[47:0]);
                    accum_ovf <= accum_ovf | nxt_ir[48] | nxt_qr[48] | nxt_it[48] | nxt_qt[48];
                    if (samp_cnt == target_last) begin
                        busy      <= 1'b0;
                        meas_done <= 1'b1;
                    end else begin
                        samp_cnt <= samp_cnt + {{(MAX_LOG2-1){1'b0}}, 1'b1};
                    end
                end
            end
        end
    end
endmodule

`default_nettype wire
