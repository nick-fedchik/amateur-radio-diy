`timescale 1ns / 1ps
`default_nettype none

// Complete single-channel DDC: 65 MSPS -> 253.90625 kSPS (÷256 = CIC4 ÷64 × 47-tap FIR ÷4).
// Uses 4x DSP48E1 + 1x RAMB18E1 on XC7Z020-1CLG400C.
module ddc_channel_65m #(
    parameter [18:0] LFSR_SEED = 19'h5A3C9
)(
    input  wire        clk_65m,
    input  wire        rst_n,
    input  wire [31:0] phase_inc,
    input  wire [11:0] adc_raw_ob,
    input  wire        adc_otr,
    output wire        otr_sticky,
    output wire        iq_stb,
    output wire [31:0] iq_tdata
);
    wire signed [17:0] mix_i, mix_q;
    wire               cic_valid;
    wire signed [17:0] cic_i, cic_q;

    ddc_nco_dither #(
        .LFSR_SEED (LFSR_SEED)
    ) u_nco (
        .clk        (clk_65m),
        .rst_n      (rst_n),
        .phase_inc  (phase_inc),
        .adc_raw_ob (adc_raw_ob),
        .adc_otr    (adc_otr),
        .otr_sticky (otr_sticky),
        .mix_i_out  (mix_i),
        .mix_q_out  (mix_q)
    );

    ddc_cic_decim64 u_cic (
        .clk       (clk_65m),
        .rst_n     (rst_n),
        .in_i      (mix_i),
        .in_q      (mix_q),
        .out_valid (cic_valid),
        .out_i     (cic_i),
        .out_q     (cic_q)
    );

    ddc_fir_decim4 u_fir (
        .clk      (clk_65m),
        .rst_n    (rst_n),
        .in_valid (cic_valid),
        .in_i     (cic_i),
        .in_q     (cic_q),
        .iq_stb   (iq_stb),
        .iq_word  (iq_tdata)
    );
endmodule

`default_nettype wire
