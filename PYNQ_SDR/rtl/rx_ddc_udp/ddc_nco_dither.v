`timescale 1ns / 1ps
`default_nettype none

// 32-bit NCO + 19-bit LFSR phase dither + pipelined DSP48E1 quadrature mixer.
// Converts 12-bit offset-binary ADC stream (65 MSPS) to 18-bit signed baseband I/Q.
module ddc_nco_dither #(
    parameter [18:0] LFSR_SEED = 19'h5A3C9
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire        [31:0] phase_inc,
    input  wire        [11:0] adc_raw_ob,
    input  wire               adc_otr,
    output reg                otr_sticky,
    output reg  signed [17:0] mix_i_out,
    output reg  signed [17:0] mix_q_out
);
    // Stage S1: Offset-binary (0..4095) -> two's complement (-2048..+2047), NCO + LFSR step
    reg signed [11:0] adc_s1;
    reg        [31:0] phase_acc;
    reg        [18:0] lfsr;
    wire              lfsr_fb = lfsr[18] ^ lfsr[17] ^ lfsr[16] ^ lfsr[13];

    always @(posedge clk) begin
        if (!rst_n) begin
            adc_s1     <= 12'sd0;
            otr_sticky <= 1'b0;
            phase_acc  <= 32'd0;
            lfsr       <= LFSR_SEED;
        end else begin
            adc_s1    <= $signed({~adc_raw_ob[11], adc_raw_ob[10:0]});
            if (adc_otr)
                otr_sticky <= 1'b1;
            phase_acc <= phase_acc + phase_inc;
            lfsr      <= {lfsr[17:0], lfsr_fb};
        end
    end

    wire [31:0] dithered_phase = phase_acc + {10'd0, lfsr, 3'b000};
    wire  [9:0] lut_addr       = dithered_phase[31:22];

    // Stage S2: Synchronous BRAM lookup + matched ADC delay
    wire signed [11:0] lo_cos;
    wire signed [11:0] lo_sin;
    reg  signed [11:0] adc_s2;

    ddc_trig_rom_1024x12 u_rom (
        .clk   (clk),
        .addr  (lut_addr),
        .cos_q (lo_cos),
        .sin_q (lo_sin)
    );

    always @(posedge clk) begin
        if (!rst_n)
            adc_s2 <= 12'sd0;
        else
            adc_s2 <= adc_s1;
    end

    // Stage S3..S5: Explicit DSP48E1 AREG/BREG -> MREG -> PREG + round-half-up (>> 5)
    reg signed [11:0] a_adc_r;
    reg signed [11:0] b_cos_r;
    reg signed [11:0] b_nsin_r;
    reg signed [23:0] mix_i_mreg;
    reg signed [23:0] mix_q_mreg;

    wire _unused_ok = &{1'b0, dithered_phase[21:0],
                        mix_i_mreg[23], mix_i_mreg[3:0],
                        mix_q_mreg[23], mix_q_mreg[3:0]};

    always @(posedge clk) begin
        if (!rst_n) begin
            a_adc_r    <= 12'sd0;
            b_cos_r    <= 12'sd0;
            b_nsin_r   <= 12'sd0;
            mix_i_mreg <= 24'sd0;
            mix_q_mreg <= 24'sd0;
            mix_i_out  <= 18'sd0;
            mix_q_out  <= 18'sd0;
        end else begin
            a_adc_r    <= adc_s2;
            b_cos_r    <= lo_cos;
            b_nsin_r   <= -lo_sin;
            mix_i_mreg <= a_adc_r * b_cos_r;
            mix_q_mreg <= a_adc_r * b_nsin_r;
            mix_i_out  <= $signed(mix_i_mreg[22:5]) + $signed({17'd0, mix_i_mreg[4]});
            mix_q_out  <= $signed(mix_q_mreg[22:5]) + $signed({17'd0, mix_q_mreg[4]});
        end
    end
endmodule

`default_nettype wire
