`timescale 1ns / 1ps
`default_nettype none

// 4-stage Hogenauer CIC decimator (K=4, R=64, M=1, B_max = 18 + 4*6 = 42 bits).
// Decimates 65 MSPS -> 1.015625 MSPS with unity DC gain (>> 24 with symmetric rounding).
module ddc_cic_decim64 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire signed [17:0] in_i,
    input  wire signed [17:0] in_q,
    output reg                out_valid,
    output reg  signed [17:0] out_i,
    output reg  signed [17:0] out_q
);
    reg signed [41:0] int_i0, int_i1, int_i2, int_i3;
    reg signed [41:0] int_q0, int_q1, int_q2, int_q3;
    reg         [5:0] cic_cnt;
    reg               cic_stb;

    always @(posedge clk) begin
        if (!rst_n) begin
            int_i0  <= 42'sd0; int_i1 <= 42'sd0; int_i2 <= 42'sd0; int_i3 <= 42'sd0;
            int_q0  <= 42'sd0; int_q1 <= 42'sd0; int_q2 <= 42'sd0; int_q3 <= 42'sd0;
            cic_cnt <= 6'd0;
            cic_stb <= 1'b0;
        end else begin
            int_i0  <= int_i0 + {{24{in_i[17]}}, in_i};
            int_i1  <= int_i1 + int_i0;
            int_i2  <= int_i2 + int_i1;
            int_i3  <= int_i3 + int_i2;

            int_q0  <= int_q0 + {{24{in_q[17]}}, in_q};
            int_q1  <= int_q1 + int_q0;
            int_q2  <= int_q2 + int_q1;
            int_q3  <= int_q3 + int_q2;

            cic_cnt <= cic_cnt + 6'd1;
            cic_stb <= (cic_cnt == 6'd63);
        end
    end

    reg signed [41:0] d_i0, d_i1, d_i2, d_i3;
    reg signed [41:0] c_i0, c_i1, c_i2, c_i3;
    reg signed [41:0] d_q0, d_q1, d_q2, d_q3;
    reg signed [41:0] c_q0, c_q1, c_q2, c_q3;
    reg         [3:0] comb_pipe_v;

    wire _unused_ok = &{1'b0, c_i3[22:0], c_q3[22:0]};

    always @(posedge clk) begin
        if (!rst_n) begin
            d_i0 <= 42'sd0; d_i1 <= 42'sd0; d_i2 <= 42'sd0; d_i3 <= 42'sd0;
            c_i0 <= 42'sd0; c_i1 <= 42'sd0; c_i2 <= 42'sd0; c_i3 <= 42'sd0;
            d_q0 <= 42'sd0; d_q1 <= 42'sd0; d_q2 <= 42'sd0; d_q3 <= 42'sd0;
            c_q0 <= 42'sd0; c_q1 <= 42'sd0; c_q2 <= 42'sd0; c_q3 <= 42'sd0;
            comb_pipe_v <= 4'b0000;
            out_valid   <= 1'b0;
            out_i       <= 18'sd0;
            out_q       <= 18'sd0;
        end else begin
            comb_pipe_v <= {comb_pipe_v[2:0], cic_stb};
            if (cic_stb) begin
                c_i0 <= int_i3 - d_i0; d_i0 <= int_i3;
                c_q0 <= int_q3 - d_q0; d_q0 <= int_q3;
            end
            if (comb_pipe_v[0]) begin
                c_i1 <= c_i0 - d_i1; d_i1 <= c_i0;
                c_q1 <= c_q0 - d_q1; d_q1 <= c_q0;
            end
            if (comb_pipe_v[1]) begin
                c_i2 <= c_i1 - d_i2; d_i2 <= c_i1;
                c_q2 <= c_q1 - d_q2; d_q2 <= c_q1;
            end
            if (comb_pipe_v[2]) begin
                c_i3 <= c_i2 - d_i3; d_i3 <= c_i2;
                c_q3 <= c_q2 - d_q3; d_q3 <= c_q2;
            end

            out_valid <= comb_pipe_v[3];
            if (comb_pipe_v[3]) begin
                out_i <= $signed(c_i3[41:24]) + $signed({17'd0, c_i3[23]});
                out_q <= $signed(c_q3[41:24]) + $signed({17'd0, c_q3[23]});
            end
        end
    end
endmodule

`default_nettype wire
