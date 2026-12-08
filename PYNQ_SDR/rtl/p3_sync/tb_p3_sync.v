// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

module tb_p3_sync;
    reg         clk     = 1'b0;
    reg         rst_n   = 1'b0;
    reg         cfar_in = 1'b0;

    reg  [5:0]  awaddr  = 6'd0;
    reg         awvalid = 1'b0;
    wire        awready;
    reg  [31:0] wdata   = 32'd0;
    reg  [3:0]  wstrb   = 4'hF;
    reg         wvalid  = 1'b0;
    wire        wready;
    wire [1:0]  bresp;
    wire        bvalid;
    reg         bready  = 1'b1;

    reg  [5:0]  araddr  = 6'd0;
    reg         arvalid = 1'b0;
    wire        arready;
    wire [31:0] rdata;
    wire [1:0]  rresp;
    wire        rvalid;
    reg         rready  = 1'b1;

    wire        pps_out;
    wire        wake_irq_out;
    wire        burst_done;
    wire        ev_burst_done;

    always #7.692 clk = ~clk;

    p3_sync_pulse_gen #(
        .DEFAULT_PPS_PERIOD  (32'd100),
        .DEFAULT_PPS_WIDTH   (32'd20),
        .DEFAULT_WAKE_PERIOD (32'd25),
        .DEFAULT_WAKE_WIDTH  (32'd5),
        .DEFAULT_TARGET_WAKE (32'd4)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .cfar_hit_in   (cfar_in),
        .pps_out       (pps_out),
        .wake_irq_out  (wake_irq_out),
        .burst_done    (burst_done),
        .ev_burst_done (ev_burst_done),
        .s_axi_awaddr  (awaddr),
        .s_axi_awvalid (awvalid),
        .s_axi_awready (awready),
        .s_axi_wdata   (wdata),
        .s_axi_wstrb   (wstrb),
        .s_axi_wvalid  (wvalid),
        .s_axi_wready  (wready),
        .s_axi_bresp   (bresp),
        .s_axi_bvalid  (bvalid),
        .s_axi_bready  (bready),
        .s_axi_araddr  (araddr),
        .s_axi_arvalid (arvalid),
        .s_axi_arready (arready),
        .s_axi_rdata   (rdata),
        .s_axi_rresp   (rresp),
        .s_axi_rvalid  (rvalid),
        .s_axi_rready  (rready)
    );

    task axil_write(input [5:0] addr, input [31:0] val);
        reg aw_done;
        reg w_done;
        begin
            @(posedge clk);
            awaddr  <= addr;
            awvalid <= 1'b1;
            wdata   <= val;
            wstrb   <= 4'hF;
            wvalid  <= 1'b1;
            aw_done = 1'b0;
            w_done  = 1'b0;
            while (!(aw_done && w_done)) begin
                @(posedge clk);
                if (awvalid && awready) begin
                    awvalid <= 1'b0;
                    aw_done = 1'b1;
                end
                if (wvalid && wready) begin
                    wvalid <= 1'b0;
                    w_done = 1'b1;
                end
            end
            while (!bvalid) @(posedge clk);
            @(posedge clk);
        end
    endtask

    task axil_read(input [5:0] addr, output [31:0] val);
        begin
            @(posedge clk);
            araddr  <= addr;
            arvalid <= 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            arvalid <= 1'b0;
            while (!rvalid) @(posedge clk);
            val = rdata;
            @(posedge clk);
        end
    endtask

    initial begin
        #500000;
        $display("FAIL: simulation watchdog timeout");
        $finish(1);
    end

    reg [31:0] rd;
    integer i;

    initial begin
        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);

        // Cold-check guarantee: outputs must stay strictly 0 before arming
        if (pps_out !== 1'b0 || wake_irq_out !== 1'b0) begin
            $display("FAIL: outputs asserted before REG_CTRL enable");
            $finish(1);
        end

        axil_read(6'h00, rd);
        if (rd !== 32'h5033_5359) begin
            $display("FAIL: bad magic 0x%08x", rd);
            $finish(1);
        end

        // Enable burst mode (4 WAKE pulses) + PPS + WAKE
        axil_write(6'h04, 32'h0000_000F);

        // Inject synthetic CFAR_HIT return strobe 9 clocks after first WAKE rising edge
        wait (wake_irq_out === 1'b1);
        repeat (9) @(posedge clk);
        cfar_in <= 1'b1;
        repeat (3) @(posedge clk);
        cfar_in <= 1'b0;

        for (i = 0; i < 200; i = i + 1) @(posedge clk);

        if (burst_done !== 1'b1 || wake_irq_out !== 1'b0) begin
            $display("FAIL: burst_done=%b wake_irq_out=%b", burst_done, wake_irq_out);
            $finish(1);
        end

        axil_read(6'h20, rd);
        if (rd < 32'd2) begin
            $display("FAIL: pps_count=%0d", rd);
            $finish(1);
        end

        axil_read(6'h24, rd);
        if (rd !== 32'd4) begin
            $display("FAIL: expected wake_count=4, got %0d", rd);
            $finish(1);
        end

        axil_read(6'h28, rd);
        if (rd !== 32'd1) begin
            $display("FAIL: expected cfar_count=1, got %0d", rd);
            $finish(1);
        end

        axil_read(6'h2C, rd);
        if (rd < 32'd8 || rd > 32'd13) begin
            $display("FAIL: unexpected RTT cycles %0d", rd);
            $finish(1);
        end

        // Simultaneous-edge check: drive cfar_in so cfar_rise lands on WAKE#2 phase 0
        // (period = 25 clocks), then drive a second cfar_in 6 clocks later to prove
        // rtt_armed remained asserted for the newly started WAKE#2 period.
        axil_write(6'h04, 32'h0000_0010); // clear counters + burst_done
        axil_write(6'h1C, 32'd3);         // target 3 WAKE pulses
        axil_write(6'h04, 32'h0000_000F); // enable burst
        wait (wake_irq_out === 1'b1);
        repeat (21) @(posedge clk);
        cfar_in <= 1'b1;
        repeat (2) @(posedge clk);
        cfar_in <= 1'b0;
        repeat (5) @(posedge clk);
        cfar_in <= 1'b1;
        repeat (2) @(posedge clk);
        cfar_in <= 1'b0;
        for (i = 0; i < 150; i = i + 1) @(posedge clk);

        axil_read(6'h28, rd);
        if (rd !== 32'd2) begin
            $display("FAIL: simultaneous-edge cfar_count=%0d (expected 2)", rd);
            $finish(1);
        end
        axil_read(6'h2C, rd);
        if (rd < 32'd5 || rd > 32'd14) begin
            $display("FAIL: simultaneous-edge second RTT not armed (last_rtt=%0d)", rd);
            $finish(1);
        end

        $display("[TB-P3-SYNC] PASS: magic=0x50335359, cold-check=0V, wake_burst=4, simultaneous-edge RTT=%0d cyc", rd);
        $finish(0);
    end
endmodule

`default_nettype wire
