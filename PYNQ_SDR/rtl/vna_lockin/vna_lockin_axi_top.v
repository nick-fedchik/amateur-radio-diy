// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

// AXI4-Lite + Internal Quadrature Bridge Emulator Top Wrapper for PYNQ-Z1 (#2):
// Allows standalone FPGA verification on PYNQ-Z1 before ADF4351 + external bridge arrive:
// - Internal digital DUT stimulus synthesizes adc_ref_ob and adc_test_ob directly from
//   the internal NCO quadrature pair using programmable Q1.14 complex reflection
//   (stim_re_q14, stim_im_q14) + deterministic 19-bit LFSR noise, or selects external ADC pins.
// - Exposes 48-bit registers I_ref, Q_ref, I_test, Q_test over 32-bit AXI4-Lite.
module vna_lockin_axi_top (
    input  wire        clk_65m,
    input  wire        rst_n,

    // Optional external 12-bit ADC inputs (selected when ctrl_use_ext_adc = 1)
    input  wire [11:0] ext_adc_ref_ob,
    input  wire [11:0] ext_adc_test_ob,
    output wire  [7:0] dac_tx_ob,

    // 32-bit AXI4-Lite Subordinate Interface
    input  wire  [5:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire  [3:0] s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output reg   [1:0] s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire  [5:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output reg   [1:0] s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,
    output wire        irq_done,
    output wire        meas_done_pulse,
    output wire        accum_ovf_mon,
    output wire [31:0] phase_inc_mon,
    output wire [31:0] stim_gamma_mon,
    output wire signed [47:0] i_ref_mon,
    output wire signed [47:0] q_ref_mon,
    output wire signed [47:0] i_test_mon,
    output wire signed [47:0] q_test_mon
);
    // Register Map (byte offsets):
    // 0x00 CTRL/STATUS : W bit[0]=meas_start (self-clearing), bit[1]=use_ext_adc,
    //                      bit[2]=stim_noise_en, bit[3]=sync_rst (soft reset of NCO/LFSR/core)
    //                    R bit[0]=busy, bit[1]=done_sticky, bit[2]=accum_ovf,
    //                      bit[3]=use_ext_adc, bit[4]=sync_rst
    // 0x04 PHASE_INC   : 32-bit NCO frequency tuning word
    // 0x08 WIN_N_M1    : [19:0] coherent window length (N - 1); 0 selects default 16383
    // 0x0C STIM_GAMMA  : [15:0]=stim_re_q14 (signed Q1.14), [31:16]=stim_im_q14 (signed Q1.14)
    // 0x10 I_REF_LO    : i_ref[31:0]
    // 0x14 I_REF_HI    : {{16{i_ref[47]}}, i_ref[47:32]}
    // 0x18 Q_REF_LO    : q_ref[31:0]
    // 0x1C Q_REF_HI    : {{16{q_ref[47]}}, q_ref[47:32]}
    // 0x20 I_TEST_LO   : i_test[31:0]
    // 0x24 I_TEST_HI   : {{16{i_test[47]}}, i_test[47:32]}
    // 0x28 Q_TEST_LO   : q_test[31:0]
    // 0x2C Q_TEST_HI   : {{16{q_test[47]}}, q_test[47:32]}
    // 0x30 CORE_ID     : 32'h564E_4132 ("VNA2")

    reg               meas_start_pulse;
    reg               ctrl_use_ext_adc;
    reg               ctrl_stim_noise;
    reg               ctrl_sync_rst;
    reg               done_sticky;
    assign irq_done = done_sticky;
    wire core_rst_n = rst_n && !ctrl_sync_rst;
    reg        [31:0] reg_phase_inc;
    reg        [19:0] reg_win_n_m1;
    reg signed [15:0] reg_stim_re_q14;
    reg signed [15:0] reg_stim_im_q14;

    wire signed [11:0] nco_cos;
    wire signed [11:0] nco_sin;
    wire               core_busy;
    wire               core_done;
    wire               core_ovf;
    wire signed [47:0] core_i_ref;
    wire signed [47:0] core_q_ref;
    wire signed [47:0] core_i_test;
    wire signed [47:0] core_q_test;

    assign meas_done_pulse = core_done;
    assign accum_ovf_mon   = core_ovf;
    assign phase_inc_mon   = reg_phase_inc;
    assign stim_gamma_mon  = {reg_stim_im_q14, reg_stim_re_q14};
    assign i_ref_mon       = core_i_ref;
    assign q_ref_mon       = core_q_ref;
    assign i_test_mon      = core_i_test;
    assign q_test_mon      = core_q_test;

    // Fully pipelined 4-stage internal quadrature stimulus (matched group delay on ref & test,
    // 2x DSP48E1 with AREG/BREG + MREG + PREG and multiplier-free x3 shift-add scaling):
    //   ref(n)  = 0.75 * cos(w*n)
    //   test(n) = 0.75 * (Re(Gamma)*cos(w*n) - Im(Gamma)*sin(w*n)) + noise
    reg [18:0] noise_lfsr;
    wire       noise_fb = noise_lfsr[18] ^ noise_lfsr[17] ^ noise_lfsr[16] ^ noise_lfsr[13];
    always @(posedge clk_65m) begin
        if (!core_rst_n) begin
            noise_lfsr <= 19'h1ACE5;
        end else begin
            noise_lfsr <= {noise_lfsr[17:0], noise_fb};
        end
    end

    reg signed [11:0] st0_cos, st0_sin;
    reg signed [15:0] st0_re_q14, st0_im_q14;

    reg signed [27:0] st1_mix_re, st1_mix_im;
    reg signed [14:0] st1_ref_3x;

    reg signed [27:0] st2_mix_re_p, st2_mix_im_p;
    reg signed [11:0] st2_ref_s12;

    reg signed [28:0] st3_test_diff;
    reg signed [11:0] st3_ref_s12;

    reg signed [30:0] st4_test_3x;
    reg signed [11:0] st4_ref_s12;
    reg signed [11:0] st4_noise_s4;

    always @(posedge clk_65m) begin
        if (!core_rst_n) begin
            st0_cos       <= 12'sd0;
            st0_sin       <= 12'sd0;
            st0_re_q14    <= 16'sd0;
            st0_im_q14    <= 16'sd0;
            st1_mix_re    <= 28'sd0;
            st1_mix_im    <= 28'sd0;
            st1_ref_3x    <= 15'sd0;
            st2_mix_re_p  <= 28'sd0;
            st2_mix_im_p  <= 28'sd0;
            st2_ref_s12   <= 12'sd0;
            st3_test_diff <= 29'sd0;
            st3_ref_s12   <= 12'sd0;
            st4_test_3x   <= 31'sd0;
            st4_ref_s12   <= 12'sd0;
            st4_noise_s4  <= 12'sd0;
        end else begin
            // Stage 0: register BRAM cos/sin + AXI Gamma coefficients (DSP48E1 AREG/BREG)
            st0_cos    <= nco_cos;
            st0_sin    <= nco_sin;
            st0_re_q14 <= reg_stim_re_q14;
            st0_im_q14 <= reg_stim_im_q14;

            // Stage 1: single-DSP48E1 products (MREG) + shift-add 3*cos
            st1_mix_re <= st0_cos * st0_re_q14;
            st1_mix_im <= st0_sin * st0_im_q14;
            st1_ref_3x <= ($signed({{3{st0_cos[11]}}, st0_cos}) <<< 1) + $signed({{3{st0_cos[11]}}, st0_cos});

            // Stage 2: DSP48E1 output register (PREG) + 0.75*cos alignment
            st2_mix_re_p <= st1_mix_re;
            st2_mix_im_p <= st1_mix_im;
            st2_ref_s12  <= st1_ref_3x[13:2];

            // Stage 3: quadrature difference Re*cos - Im*sin
            st3_test_diff <= $signed({st2_mix_re_p[27], st2_mix_re_p}) - $signed({st2_mix_im_p[27], st2_mix_im_p});
            st3_ref_s12   <= st2_ref_s12;

            // Stage 4: multiplier-free 3x shift-add ((x << 1) + x) + synchronized LFSR noise
            st4_test_3x  <= ($signed({{2{st3_test_diff[28]}}, st3_test_diff}) <<< 1)
                          +  $signed({{2{st3_test_diff[28]}}, st3_test_diff});
            st4_ref_s12  <= st3_ref_s12;
            st4_noise_s4 <= ctrl_stim_noise ? $signed({{8{noise_lfsr[3]}}, noise_lfsr[3:0]}) : 12'sd0;
        end
    end

    wire signed [14:0] test_scaled15 = st4_test_3x[30:16];
    wire signed [15:0] test_sum16    = $signed({test_scaled15[14], test_scaled15}) + $signed({{4{st4_noise_s4[11]}}, st4_noise_s4});

    // Clamp internal stimulus cleanly to signed 12-bit [-2047..+2047]
    wire signed [11:0] stim_ref_s12  = st4_ref_s12;
    wire signed [11:0] stim_test_s12 = (test_sum16 > 16'sd2047)  ?  12'sd2047 :
                                       (test_sum16 < -16'sd2047) ? -12'sd2047 : test_sum16[11:0];

    reg [11:0] mux_ref_ob;
    reg [11:0] mux_test_ob;
    always @(posedge clk_65m) begin
        if (!core_rst_n) begin
            mux_ref_ob  <= 12'd2048;
            mux_test_ob <= 12'd2048;
        end else if (ctrl_use_ext_adc) begin
            mux_ref_ob  <= ext_adc_ref_ob;
            mux_test_ob <= ext_adc_test_ob;
        end else begin
            mux_ref_ob  <= {~stim_ref_s12[11],  stim_ref_s12[10:0]};
            mux_test_ob <= {~stim_test_s12[11], stim_test_s12[10:0]};
        end
    end

    vna_lockin_core #(
        .PHASE_W(32),
        .INT_LOG2(14),
        .MAX_LOG2(20),
        .PIPE_LAT(7),
        .SETTLE_CYC(8'd64)
    ) u_core (
        .clk_65m(clk_65m),
        .rst_n(core_rst_n),
        .meas_start(meas_start_pulse),
        .phase_inc(reg_phase_inc),
        .cfg_n_minus_1(reg_win_n_m1),
        .adc_ref_ob(mux_ref_ob),
        .adc_test_ob(mux_test_ob),
        .dac_tx_ob(dac_tx_ob),
        .nco_cos_s12(nco_cos),
        .nco_sin_s12(nco_sin),
        .busy(core_busy),
        .meas_done(core_done),
        .accum_ovf(core_ovf),
        .i_ref(core_i_ref),
        .q_ref(core_q_ref),
        .i_test(core_i_test),
        .q_test(core_q_test)
    );

    // Simple single-beat AXI4-Lite state handling
    wire wr_fire = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid && !s_axi_awready;
    wire rd_fire = s_axi_arvalid && !s_axi_rvalid && !s_axi_arready;

    wire _unused_axi = &{1'b0, s_axi_awaddr[1:0], s_axi_araddr[1:0], s_axi_wstrb,
                         noise_lfsr[18:4], st1_ref_3x[14], st1_ref_3x[1:0], st4_test_3x[15:0]};

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            s_axi_awready    <= 1'b0;
            s_axi_wready     <= 1'b0;
            s_axi_bresp      <= 2'b00;
            s_axi_bvalid     <= 1'b0;
            s_axi_arready    <= 1'b0;
            s_axi_rdata      <= 32'd0;
            s_axi_rresp      <= 2'b00;
            s_axi_rvalid     <= 1'b0;
            meas_start_pulse <= 1'b0;
            ctrl_use_ext_adc <= 1'b0;
            ctrl_stim_noise  <= 1'b0;
            ctrl_sync_rst    <= 1'b0;
            done_sticky      <= 1'b0;
            reg_phase_inc    <= 32'h0800_0000; // Default 2.03125 MHz IF
            reg_win_n_m1     <= 20'd0;
            reg_stim_re_q14  <= 16'sd8192;     // Default Gamma = +0.5
            reg_stim_im_q14  <= 16'sd0;
        end else begin
            meas_start_pulse <= 1'b0;
            s_axi_awready    <= 1'b0;
            s_axi_wready     <= 1'b0;
            s_axi_arready    <= 1'b0;

            if (core_done) begin
                done_sticky <= 1'b1;
            end

            if (wr_fire) begin
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
                s_axi_bresp   <= 2'b00;
                s_axi_bvalid  <= 1'b1;
                case (s_axi_awaddr[5:2])
                    4'h0: begin
                        if (s_axi_wdata[0] && !s_axi_wdata[3]) begin
                            meas_start_pulse <= 1'b1;
                            done_sticky      <= 1'b0;
                        end else if (s_axi_wdata[3]) begin
                            done_sticky      <= 1'b0;
                        end
                        ctrl_use_ext_adc <= s_axi_wdata[1];
                        ctrl_stim_noise  <= s_axi_wdata[2];
                        ctrl_sync_rst    <= s_axi_wdata[3];
                    end
                    4'h1: reg_phase_inc <= s_axi_wdata;
                    4'h2: reg_win_n_m1  <= s_axi_wdata[19:0];
                    4'h3: begin
                        reg_stim_re_q14 <= $signed(s_axi_wdata[15:0]);
                        reg_stim_im_q14 <= $signed(s_axi_wdata[31:16]);
                    end
                    default: ;
                endcase
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            if (rd_fire) begin
                s_axi_arready <= 1'b1;
                s_axi_rresp   <= 2'b00;
                s_axi_rvalid  <= 1'b1;
                case (s_axi_araddr[5:2])
                    4'h0: s_axi_rdata <= {27'd0, ctrl_sync_rst, ctrl_use_ext_adc, core_ovf, done_sticky, core_busy};
                    4'h1: s_axi_rdata <= reg_phase_inc;
                    4'h2: s_axi_rdata <= {12'd0, reg_win_n_m1};
                    4'h3: s_axi_rdata <= {reg_stim_im_q14, reg_stim_re_q14};
                    4'h4: s_axi_rdata <= core_i_ref[31:0];
                    4'h5: s_axi_rdata <= {{16{core_i_ref[47]}}, core_i_ref[47:32]};
                    4'h6: s_axi_rdata <= core_q_ref[31:0];
                    4'h7: s_axi_rdata <= {{16{core_q_ref[47]}}, core_q_ref[47:32]};
                    4'h8: s_axi_rdata <= core_i_test[31:0];
                    4'h9: s_axi_rdata <= {{16{core_i_test[47]}}, core_i_test[47:32]};
                    4'hA: s_axi_rdata <= core_q_test[31:0];
                    4'hB: s_axi_rdata <= {{16{core_q_test[47]}}, core_q_test[47:32]};
                    4'hC: s_axi_rdata <= 32'h564E_4132;
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end
endmodule

`default_nettype wire
