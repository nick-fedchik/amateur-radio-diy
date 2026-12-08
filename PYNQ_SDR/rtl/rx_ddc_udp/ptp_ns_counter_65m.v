`timescale 1ns / 1ps
`default_nettype none

// Exact 65.000 MHz IEEE 1588 nanosecond timebase:
// 1 / 65e6 s = 200 / 13 ns = 15 + 5/13 ns per cycle (0 cumulative drift).
module ptp_ns_counter_65m (
    input  wire        clk_65m,
    input  wire        rst_n,
    input  wire        pps_in,
    input  wire        pps_sync_en,
    input  wire        load_en,
    input  wire [63:0] load_ns,
    output reg  [63:0] ptp_time_ns
);
    reg  [2:0] pps_sync;
    reg  [3:0] rem_mod13;
    reg [63:0] next_pps_ns;

    wire pps_rise = (pps_sync[2:1] == 2'b01);

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            pps_sync    <= 3'b000;
            rem_mod13   <= 4'd0;
            ptp_time_ns <= 64'd0;
            next_pps_ns <= 64'd1_000_000_000;
        end else begin
            pps_sync <= {pps_sync[1:0], pps_in};
            if (load_en) begin
                ptp_time_ns <= load_ns;
                next_pps_ns <= load_ns + 64'd1_000_000_000;
                rem_mod13   <= 4'd0;
            end else if (pps_sync_en && pps_rise) begin
                ptp_time_ns <= next_pps_ns;
                next_pps_ns <= next_pps_ns + 64'd1_000_000_000;
                rem_mod13   <= 4'd0;
            end else if (rem_mod13 >= 4'd8) begin
                ptp_time_ns <= ptp_time_ns + 64'd16;
                rem_mod13   <= rem_mod13 - 4'd8;
            end else begin
                ptp_time_ns <= ptp_time_ns + 64'd15;
                rem_mod13   <= rem_mod13 + 4'd5;
            end
        end
    end
endmodule

`default_nettype wire
