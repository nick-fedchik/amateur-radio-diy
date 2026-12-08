`timescale 1ns / 1ps
`default_nettype none

// Pure synchronous 2048x32 simple dual-port Block RAM (2x RAMB36E1 on XC7Z020).
module axis_bram_dp_2048x32 (
    input  wire        clk,
    input  wire        we,
    input  wire [10:0] waddr,
    input  wire [31:0] wdata,
    input  wire        re,
    input  wire [10:0] raddr,
    output reg  [31:0] rdata
);
    (* ram_style = "block" *) reg [31:0] mem [0:2047];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        if (re)
            rdata <= mem[raddr];
    end
endmodule

`default_nettype wire
