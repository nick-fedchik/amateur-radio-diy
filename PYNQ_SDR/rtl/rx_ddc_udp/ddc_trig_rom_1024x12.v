`timescale 1ns / 1ps
`default_nettype none

// Dual-port synchronous 1024x12 quarter-shifted cosine/sine ROM (1x RAMB18E1).
module ddc_trig_rom_1024x12 (
    input  wire               clk,
    input  wire        [9:0]  addr,
    output reg  signed [11:0] cos_q,
    output reg  signed [11:0] sin_q
);
    (* rom_style = "block" *) reg signed [11:0] rom [0:1023];
    wire [9:0] sin_addr = addr - 10'd256;

    integer k, tmp_c;
    initial begin
        for (k = 0; k < 1024; k = k + 1) begin
            tmp_c  = $rtoi($floor(2047.0 * $cos(2.0 * 3.141592653589793 * k / 1024.0) + 0.5));
            rom[k] = tmp_c[11:0];
        end
    end

    wire _unused_ok = &{1'b0, tmp_c[31:12]};

    always @(posedge clk) begin
        cos_q <= rom[addr];
        sin_q <= rom[sin_addr];
    end
endmodule

`default_nettype wire
