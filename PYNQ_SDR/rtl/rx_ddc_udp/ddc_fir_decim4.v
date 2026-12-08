`timescale 1ns / 1ps
`default_nettype none

// 47-tap symmetric inverse-sinc^4 compensating FIR decimator (÷4: 1.015625 MSPS -> 253.90625 kSPS).
// Uses pipelined DSP48E1 serial MAC (AREG/BREG -> MREG -> PREG): 2x DSP48E1 per DDC channel.
module ddc_fir_decim4 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire signed [17:0] in_i,
    input  wire signed [17:0] in_q,
    output reg                iq_stb,
    output reg         [31:0] iq_word
);
    reg signed [17:0] sr_i [0:46];
    reg signed [17:0] sr_q [0:46];
    reg signed [15:0] coef_rom [0:23];

    initial begin
        coef_rom[ 0] =  16'sd2;     coef_rom[ 1] =  16'sd10;    coef_rom[ 2] =  16'sd25;
        coef_rom[ 3] =  16'sd43;    coef_rom[ 4] =  16'sd50;    coef_rom[ 5] =  16'sd24;
        coef_rom[ 6] = -16'sd44;    coef_rom[ 7] = -16'sd137;   coef_rom[ 8] = -16'sd204;
        coef_rom[ 9] = -16'sd172;   coef_rom[10] =  16'sd0;     coef_rom[11] =  16'sd277;
        coef_rom[12] =  16'sd525;   coef_rom[13] =  16'sd558;   coef_rom[14] =  16'sd235;
        coef_rom[15] = -16'sd415;   coef_rom[16] = -16'sd1133;  coef_rom[17] = -16'sd1485;
        coef_rom[18] = -16'sd1036;  coef_rom[19] =  16'sd414;   coef_rom[20] =  16'sd2674;
        coef_rom[21] =  16'sd5161;  coef_rom[22] =  16'sd7099;  coef_rom[23] =  16'sd7831;
    end

    reg        [1:0]  fir_dec_cnt;
    reg               mac_run;
    reg        [4:0]  mac_idx;

    // Pipeline registers for DSP48E1 timing closure (> 110 MHz on XC7Z020-1)
    reg               st0_valid, st0_first, st0_last;
    reg signed [18:0] sym_i_r, sym_q_r;
    reg signed [15:0] coef_r;

    reg               st1_valid, st1_first, st1_last;
    reg signed [34:0] prod_i_r, prod_q_r;

    reg               st2_done;
    reg signed [39:0] acc_i, acc_q;

    wire [5:0] tap_l = {1'b0, mac_idx};
    wire [5:0] tap_r = 6'd46 - {1'b0, mac_idx};

    wire signed [24:0] rnd_i = $signed(acc_i[39:16]) + $signed({24'd0, acc_i[15]});
    wire signed [24:0] rnd_q = $signed(acc_q[39:16]) + $signed({24'd0, acc_q[15]});

    wire signed [15:0] sat_i16 = (rnd_i > 25'sd32767)  ?  16'sd32767 :
                                 (rnd_i < -25'sd32768) ? -16'sd32768 : rnd_i[15:0];
    wire signed [15:0] sat_q16 = (rnd_q > 25'sd32767)  ?  16'sd32767 :
                                 (rnd_q < -25'sd32768) ? -16'sd32768 : rnd_q[15:0];

    wire _unused_ok = &{1'b0, acc_i[14:0], acc_q[14:0]};
    integer idx;

    always @(posedge clk) begin
        if (!rst_n) begin
            for (idx = 0; idx < 47; idx = idx + 1) begin
                sr_i[idx] <= 18'sd0;
                sr_q[idx] <= 18'sd0;
            end
            fir_dec_cnt <= 2'd0;
            mac_run     <= 1'b0;
            mac_idx     <= 5'd0;
            st0_valid   <= 1'b0;
            st0_first   <= 1'b0;
            st0_last    <= 1'b0;
            sym_i_r     <= 19'sd0;
            sym_q_r     <= 19'sd0;
            coef_r      <= 16'sd0;
            st1_valid   <= 1'b0;
            st1_first   <= 1'b0;
            st1_last    <= 1'b0;
            prod_i_r    <= 35'sd0;
            prod_q_r    <= 35'sd0;
            st2_done    <= 1'b0;
            acc_i       <= 40'sd0;
            acc_q       <= 40'sd0;
            iq_stb      <= 1'b0;
            iq_word     <= 32'd0;
        end else begin
            // Shift register advances at 1.015625 MSPS (every 64 clocks); MAC finishes in 27 clocks.
            if (in_valid) begin
                sr_i[0] <= in_i;
                sr_q[0] <= in_q;
                for (idx = 1; idx < 47; idx = idx + 1) begin
                    sr_i[idx] <= sr_i[idx - 1];
                    sr_q[idx] <= sr_q[idx - 1];
                end
                fir_dec_cnt <= fir_dec_cnt + 2'd1;
                if (fir_dec_cnt == 2'd3) begin
                    mac_run <= 1'b1;
                    mac_idx <= 5'd0;
                end
            end else if (mac_run) begin
                if (mac_idx == 5'd23)
                    mac_run <= 1'b0;
                else
                    mac_idx <= mac_idx + 5'd1;
            end

            // Stage 0: Symmetric pre-add + coefficient fetch (AREG/BREG)
            st0_valid <= mac_run;
            st0_first <= mac_run && (mac_idx == 5'd0);
            st0_last  <= mac_run && (mac_idx == 5'd23);
            if (mac_run) begin
                sym_i_r <= (mac_idx == 5'd23) ?
                    {sr_i[23][17], sr_i[23]} :
                    ({sr_i[tap_l][17], sr_i[tap_l]} + {sr_i[tap_r][17], sr_i[tap_r]});
                sym_q_r <= (mac_idx == 5'd23) ?
                    {sr_q[23][17], sr_q[23]} :
                    ({sr_q[tap_l][17], sr_q[tap_l]} + {sr_q[tap_r][17], sr_q[tap_r]});
                coef_r  <= coef_rom[mac_idx];
            end

            // Stage 1: DSP48E1 multiplier (MREG)
            st1_valid <= st0_valid;
            st1_first <= st0_first;
            st1_last  <= st0_last;
            if (st0_valid) begin
                prod_i_r <= sym_i_r * coef_r;
                prod_q_r <= sym_q_r * coef_r;
            end

            // Stage 2: DSP48E1 40-bit accumulator (PREG)
            if (st1_valid) begin
                acc_i <= (st1_first ? 40'sd0 : acc_i) + {{5{prod_i_r[34]}}, prod_i_r};
                acc_q <= (st1_first ? 40'sd0 : acc_q) + {{5{prod_q_r[34]}}, prod_q_r};
            end
            st2_done <= st1_valid && st1_last;

            // Stage 3: Symmetric round-to-nearest + saturation to Q1.15 {Q16, I16}
            iq_stb <= st2_done;
            if (st2_done) begin
                iq_word <= {sat_q16, sat_i16};
            end
        end
    end
endmodule

`default_nettype wire
