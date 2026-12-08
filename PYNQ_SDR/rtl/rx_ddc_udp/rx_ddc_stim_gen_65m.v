`timescale 1ns / 1ps
`default_nettype none

// Deterministic 65 MSPS RF stimulus generator:
// Sum of two programmable NCO tones + 12-bit fixed-seed LFSR noise -> 12-bit offset-binary ADC word.
// Uses 1x dual-port RAMB18E1 and 0x DSP48E1.
module rx_ddc_stim_gen_65m #(
    parameter [11:0] LFSR12_SEED = 12'hACE
)(
    input  wire        clk_65m,
    input  wire        rst_n,
    input  wire [31:0] stim_inc1,
    input  wire [31:0] stim_inc2,
    input  wire        tone2_en,
    input  wire        noise_en,
    output reg  [11:0] stim_adc_ob
);
    reg [31:0] ph1, ph2;
    reg [11:0] lfsr12;
    // Maximal-length polynomial x^12 + x^11 + x^10 + x^4 + 1 (period 4095)
    wire       lfsr_fb = lfsr12[11] ^ lfsr12[10] ^ lfsr12[9] ^ lfsr12[3];

    (* rom_style = "block" *) reg signed [11:0] cos_rom [0:1023];
    integer k, tmp_c;
    initial begin
        for (k = 0; k < 1024; k = k + 1) begin
            tmp_c      = $rtoi($floor(2047.0 * $cos(2.0 * 3.141592653589793 * k / 1024.0) + 0.5));
            cos_rom[k] = tmp_c[11:0];
        end
    end

    reg signed [11:0] tone1_r, tone2_r;
    reg signed [11:0] noise_r;
    reg               t2_en_r, ns_en_r;

    wire signed [13:0] t1_sc = {{3{tone1_r[11]}}, tone1_r[11:1]}; // -6 dBFS (max +-1024)
    wire signed [13:0] t2_sc = t2_en_r ? {{4{tone2_r[11]}}, tone2_r[11:2]} : 14'sd0; // -12 dBFS (max +-512)
    wire signed [13:0] ns_sc = ns_en_r ? {{7{noise_r[11]}}, noise_r[11:5]} : 14'sd0; // +-64 LSB
    wire signed [13:0] sum_s = t1_sc + t2_sc + ns_sc;

    wire signed [11:0] sat_s = (sum_s > 14'sd2047)  ?  12'sd2047 :
                               (sum_s < -14'sd2048) ? -12'sd2048 : sum_s[11:0];

    wire _unused_ok = &{1'b0, ph1[21:0], ph2[21:0], noise_r[4:0],
                        tone1_r[0], tone2_r[1:0], tmp_c[31:12]};

    always @(posedge clk_65m) begin
        // Dual-port synchronous BRAM reads (no reset on data registers for clean RAMB18E1 inference)
        tone1_r <= cos_rom[ph1[31:22]];
        tone2_r <= cos_rom[ph2[31:22]];

        if (!rst_n) begin
            ph1         <= 32'd0;
            ph2         <= 32'd0;
            lfsr12      <= LFSR12_SEED;
            noise_r     <= 12'sd0;
            t2_en_r     <= 1'b0;
            ns_en_r     <= 1'b0;
            stim_adc_ob <= 12'd2048;
        end else begin
            ph1         <= ph1 + stim_inc1;
            ph2         <= ph2 + stim_inc2;
            lfsr12      <= {lfsr12[10:0], lfsr_fb};
            noise_r     <= $signed(lfsr12);
            t2_en_r     <= tone2_en;
            ns_en_r     <= noise_en;
            stim_adc_ob <= {~sat_s[11], sat_s[10:0]};
        end
    end
endmodule

`default_nettype wire
