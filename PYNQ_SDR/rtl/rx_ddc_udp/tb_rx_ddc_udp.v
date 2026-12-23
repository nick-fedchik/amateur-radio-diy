`timescale 1ns / 1ps
`default_nettype none

module tb_rx_ddc_udp;
    reg clk_65m = 1'b0;
    always #7.692 clk_65m = ~clk_65m;

    reg         rst_n          = 1'b0;
    reg  [11:0] ext_adc_ob     = 12'd2048;
    reg         ext_adc_otr    = 1'b0;
    reg         pps_in         = 1'b0;
    wire        wake_pulse;
    wire        rf_env;
    wire        tlast_mon;
    wire        frame_irq;

    wire [31:0] m_axis_tdata;
    wire        m_axis_tvalid;
    reg         m_axis_tready  = 1'b1;
    wire        m_axis_tlast;

    reg   [5:0] s_axi_awaddr   = 6'd0;
    reg         s_axi_awvalid  = 1'b0;
    wire        s_axi_awready;
    reg  [31:0] s_axi_wdata    = 32'd0;
    reg   [3:0] s_axi_wstrb    = 4'hF;
    reg         s_axi_wvalid   = 1'b0;
    wire        s_axi_wready;
    wire  [1:0] s_axi_bresp;
    wire        s_axi_bvalid;
    reg         s_axi_bready   = 1'b0;
    reg   [5:0] s_axi_araddr   = 6'd0;
    reg         s_axi_arvalid  = 1'b0;
    wire        s_axi_arready;
    wire [31:0] s_axi_rdata;
    wire  [1:0] s_axi_rresp;
    wire        s_axi_rvalid;
    reg         s_axi_rready   = 1'b0;

    wire  [5:0] hp0_awid, hp0_wid;
    wire [31:0] hp0_awaddr;
    wire  [3:0] hp0_awlen, hp0_awcache, hp0_awqos;
    wire  [1:0] hp0_awsize, hp0_awburst, hp0_awlock;
    wire  [2:0] hp0_awprot;
    wire        hp0_awvalid;
    reg         hp0_awready = 1'b1;
    wire [63:0] hp0_wdata;
    wire  [7:0] hp0_wstrb;
    wire        hp0_wlast, hp0_wvalid;
    reg         hp0_wready  = 1'b1;
    reg   [5:0] hp0_bid     = 6'd0;
    reg   [1:0] hp0_bresp   = 2'b00;
    reg         hp0_bvalid  = 1'b0;
    wire        hp0_bready;

    wire [31:0] unused_dma_wr_cnt, unused_dma_wr_off;
    wire        unused_dma_inflight, unused_dma_err;
    wire  [1:0] unused_dma_bresp;

    rx_ddc_udp_axi_top dut (
        .clk_65m            (clk_65m),
        .rst_n              (rst_n),
        .ext_adc_ob         (ext_adc_ob),
        .ext_adc_otr        (ext_adc_otr),
        .pps_in             (pps_in),
        .wake_jetson_pulse  (wake_pulse),
        .rf_env_mon         (rf_env),
        .axis_tlast_mon     (tlast_mon),
        .frame_irq_pulse    (frame_irq),
        .ext_dma_ctrl_en    (1'b0),
        .ext_dma_en         (1'b0),
        .ext_soft_rst       (1'b0),
        .ext_ring_base      (32'd0),
        .ext_ring_slot_mask (12'd0),
        .ext_ptp_en         (1'b0),
        .ext_ptp_ns         (64'd0),
        .dma_wr_cnt_mon     (unused_dma_wr_cnt),
        .dma_wr_off_mon     (unused_dma_wr_off),
        .dma_inflight_mon   (unused_dma_inflight),
        .dma_last_bresp_mon (unused_dma_bresp),
        .dma_err_mon        (unused_dma_err),
        .m_axis_tdata       (m_axis_tdata),
        .m_axis_tvalid     (m_axis_tvalid),
        .m_axis_tready     (m_axis_tready),
        .m_axis_tlast      (m_axis_tlast),
        .s_axi_awaddr      (s_axi_awaddr),
        .s_axi_awvalid     (s_axi_awvalid),
        .s_axi_awready     (s_axi_awready),
        .s_axi_wdata       (s_axi_wdata),
        .s_axi_wstrb       (s_axi_wstrb),
        .s_axi_wvalid      (s_axi_wvalid),
        .s_axi_wready      (s_axi_wready),
        .s_axi_bresp       (s_axi_bresp),
        .s_axi_bvalid      (s_axi_bvalid),
        .s_axi_bready      (s_axi_bready),
        .s_axi_araddr      (s_axi_araddr),
        .s_axi_arvalid     (s_axi_arvalid),
        .s_axi_arready     (s_axi_arready),
        .s_axi_rdata       (s_axi_rdata),
        .s_axi_rresp       (s_axi_rresp),
        .s_axi_rvalid      (s_axi_rvalid),
        .s_axi_rready      (s_axi_rready),
        .m_hp0_awid        (hp0_awid),
        .m_hp0_awaddr      (hp0_awaddr),
        .m_hp0_awlen       (hp0_awlen),
        .m_hp0_awsize      (hp0_awsize),
        .m_hp0_awburst     (hp0_awburst),
        .m_hp0_awlock      (hp0_awlock),
        .m_hp0_awcache     (hp0_awcache),
        .m_hp0_awprot      (hp0_awprot),
        .m_hp0_awqos       (hp0_awqos),
        .m_hp0_awvalid     (hp0_awvalid),
        .m_hp0_awready     (hp0_awready),
        .m_hp0_wid         (hp0_wid),
        .m_hp0_wdata       (hp0_wdata),
        .m_hp0_wstrb       (hp0_wstrb),
        .m_hp0_wlast       (hp0_wlast),
        .m_hp0_wvalid      (hp0_wvalid),
        .m_hp0_wready      (hp0_wready),
        .m_hp0_bid         (hp0_bid),
        .m_hp0_bresp       (hp0_bresp),
        .m_hp0_bvalid      (hp0_bvalid),
        .m_hp0_bready      (hp0_bready)
    );

    task automatic axi_write(input [5:0] addr, input [31:0] data);
        begin
            @(posedge clk_65m);
            s_axi_awaddr  <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;
            while (!(s_axi_awready && s_axi_wready)) @(posedge clk_65m);
            @(posedge clk_65m);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;
            while (!s_axi_bvalid) @(posedge clk_65m);
            @(posedge clk_65m);
            s_axi_bready  <= 1'b0;
        end
    endtask

    task automatic axi_read(input [5:0] addr, output [31:0] data);
        begin
            @(posedge clk_65m);
            s_axi_araddr  <= addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready  <= 1'b1;
            while (!s_axi_arready) @(posedge clk_65m);
            @(posedge clk_65m);
            s_axi_arvalid <= 1'b0;
            while (!s_axi_rvalid) @(posedge clk_65m);
            data = s_axi_rdata;
            @(posedge clk_65m);
            s_axi_rready  <= 1'b0;
        end
    endtask

    // Simulated DDR3 window (32 KiB = 4 slots * 8192 B, addressed as 32-bit words)
    reg [31:0] ddr_mem [0:8191];
    reg [31:0] cur_awaddr;
    reg        aw_captured = 1'b0;
    integer    b_boundary_err = 0;

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            aw_captured <= 1'b0;
            hp0_bvalid  <= 1'b0;
            cur_awaddr  <= 32'd0;
        end else begin
            if (hp0_bvalid && hp0_bready)
                hp0_bvalid <= 1'b0;

            if (hp0_awvalid && hp0_awready) begin
                cur_awaddr  <= hp0_awaddr;
                aw_captured <= 1'b1;
                // Check 4 KiB AXI boundary rule for 2-beat * 8B = 16B burst
                if ((hp0_awaddr[11:0] + 12'd15) < hp0_awaddr[11:0])
                    b_boundary_err <= b_boundary_err + 1;
            end

            if (hp0_wvalid && hp0_wready) begin
                if (hp0_awvalid && hp0_awready && !aw_captured) begin
                    ddr_mem[(hp0_awaddr[14:2])]     <= hp0_wdata[31:0];
                    ddr_mem[(hp0_awaddr[14:2]) + 1] <= hp0_wdata[63:32];
                    cur_awaddr  <= hp0_awaddr + 32'd8;
                    aw_captured <= !hp0_wlast;
                end else begin
                    ddr_mem[(cur_awaddr[14:2])]     <= hp0_wdata[31:0];
                    ddr_mem[(cur_awaddr[14:2]) + 1] <= hp0_wdata[63:32];
                    cur_awaddr  <= cur_awaddr + 32'd8;
                    if (hp0_wlast)
                        aw_captured <= 1'b0;
                end
                if (hp0_wlast)
                    hp0_bvalid <= 1'b1;
            end
        end
    end

    // Pseudo-random backpressure LFSR for Test 1
    reg [15:0] bp_lfsr = 16'hBEEF;
    reg        bp_en   = 1'b0;
    always @(posedge clk_65m) begin
        bp_lfsr <= {bp_lfsr[14:0], bp_lfsr[15] ^ bp_lfsr[13] ^ bp_lfsr[12] ^ bp_lfsr[10]};
        if (bp_en)
            m_axis_tready <= (bp_lfsr[2:0] != 3'b000); // ~87.5% ready with random multi-cycle stalls
        else
            m_axis_tready <= 1'b1;
    end

    reg [31:0] cap_words [0:(4*1028)-1];
    integer    cap_idx    = 0;
    integer    pkt_seen   = 0;
    integer    wake_seen  = 0;
    integer    env_err    = 0;
    reg        env_seen   = 1'b0;
    integer    irq_seen   = 0;

    always @(posedge clk_65m) begin
        if (wake_pulse)
            wake_seen <= wake_seen + 1;
        if (wake_pulse && !rf_env)
            env_err <= env_err + 1;
        if (rf_env)
            env_seen <= 1'b1;
        if (frame_irq)
            irq_seen <= irq_seen + 1;

        if (m_axis_tvalid && m_axis_tready && (pkt_seen < 4)) begin
            cap_words[cap_idx] <= m_axis_tdata;
            cap_idx            <= cap_idx + 1;
            if (m_axis_tlast) begin
                if (((cap_idx + 1) % 1028) != 0) begin
                    $display("FAIL: Unexpected TLAST at word index %0d", cap_idx);
                    $finish(1);
                end
                pkt_seen <= pkt_seen + 1;
            end
        end
    end

    integer fd, p, w;
    reg [31:0] rd_val;
    reg [63:0] ptp0, ptp1;
    wire [16*8-1:0] dump_override;
    reg [1023:0] dump_path;

    initial begin
        if (!$value$plusargs("DUMP=%s", dump_path))
            dump_path = "/tmp/rtl_rx_frames.bin";

        repeat (10) @(posedge clk_65m);
        rst_n <= 1'b1;
        repeat (5) @(posedge clk_65m);

        // Configure 4 DDC channels + 2-tone + 12-bit LFSR stimulus
        // Hold sync_rst=1 while loading registers so cycle 0 after release is 100% deterministic
        axi_write(6'h00, 32'h0000_0008); // sync_rst=1
        axi_write(6'h04, 32'h2800_0000); // CH0 LO = 10.156250000 MHz
        axi_write(6'h08, 32'h3800_0000); // CH1 LO = 14.218750000 MHz
        axi_write(6'h0C, 32'h1C00_0000); // CH2 LO =  7.109375000 MHz
        axi_write(6'h10, 32'h5400_0000); // CH3 LO = 21.328125000 MHz
        // Tone 1 = CH1 + (16/256)*253.90625 kHz = 14.21875 MHz + 15.869140625 kHz -> exact FFT bin +16!
        // 15869.140625 / 65e6 * 2^32 = 1048576 = 0x0010_0000!
        axi_write(6'h14, 32'h3810_0000);
        // Tone 2 = CH0 - (8/256)*253.90625 kHz = 10.15625 MHz - 7.9345703125 kHz -> exact FFT bin -8!
        // -7934.5703125 / 65e6 * 2^32 = -524288 -> 0x2800_0000 - 0x0008_0000 = 0x27F8_0000!
        axi_write(6'h18, 32'h27F8_0000);
        axi_write(6'h1C, 32'h000F_04B0); // ch_enable=0x0F, pwr_thresh=1200

        // Test 1: Stream 4 packets over AXI4-Stream with random backpressure
        bp_en = 1'b1;
        // CTRL: stream_en=1[0], use_int_stim=1[1], noise_en=1[2], sync_rst=0[3], tone2_en=1[4], ext_sink=1[7] -> 0x97
        axi_write(6'h00, 32'h0000_0097);

        while (pkt_seen < 4) @(posedge clk_65m);
        repeat (20) @(posedge clk_65m);

        // Verify all 4 headers
        for (p = 0; p < 4; p = p + 1) begin
            if (cap_words[p*1028 + 0] !== 32'h5344_5233) begin
                $display("FAIL: Pkt %0d bad magic 0x%08x", p, cap_words[p*1028 + 0]);
                $finish(1);
            end
            if (cap_words[p*1028 + 1][15:0] !== p[15:0]) begin
                $display("FAIL: Pkt %0d seq_id=%0d expected %0d", p, cap_words[p*1028 + 1][15:0], p);
                $finish(1);
            end
            if (cap_words[p*1028 + 1][23:16] !== 8'h0F) begin
                $display("FAIL: Pkt %0d ch_enable=0x%02x", p, cap_words[p*1028 + 1][23:16]);
                $finish(1);
            end
        end

        ptp0 = {cap_words[3], cap_words[2]};
        ptp1 = {cap_words[1028 + 3], cap_words[1028 + 2]};
        $display("[RX-TB] AXIS 4 frames captured: ptp0=%0d ns, ptp1=%0d ns (dt=%0d ns), wake_pulses=%0d, wake_mask_pkt1=0x%02x",
                 ptp0, ptp1, ptp1 - ptp0, wake_seen, cap_words[1028 + 1][31:24]);

        if ((ptp1 - ptp0) < 64'd1008246 || (ptp1 - ptp0) > 64'd1008247) begin
            $display("FAIL: Unexpected inter-packet PTP delta %0d ns", ptp1 - ptp0);
            $finish(1);
        end
        if (!env_seen || env_err != 0) begin
            $display("FAIL: RF_ENV low during %0d wake pulses (seen=%0d)", env_err, env_seen);
            $finish(1);
        end
        if (wake_seen < 3 || cap_words[1028 + 1][31:24] == 8'h00) begin
            $display("FAIL: Expected L1 wake trigger on active tones (wake_seen=%0d, mask=0x%02x)",
                     wake_seen, cap_words[1028 + 1][31:24]);
            $finish(1);
        end

        // Dump raw little-endian binary of the 4 frames (16,448 bytes) for pytest golden check
        fd = $fopen(dump_path, "wb");
        if (fd == 0) begin
            $display("FAIL: Could not open %0s", dump_path);
            $finish(1);
        end
        for (w = 0; w < 4*1028; w = w + 1) begin
            $fwrite(fd, "%c%c%c%c",
                    cap_words[w][7:0],
                    cap_words[w][15:8],
                    cap_words[w][23:16],
                    cap_words[w][31:24]);
        end
        $fclose(fd);

        // Test 2: S_AXI_HP0 64-bit DMA ring-buffer engine (reset deterministically & capture 2 frames into DDR3)
        bp_en = 1'b0;
        axi_write(6'h00, 32'h0000_0008); // sync_rst=1
        axi_write(6'h20, 32'h1E00_0000); // DMA_RING_BASE
        axi_write(6'h24, 32'h0000_0003); // 4-slot ring mask
        irq_seen = 0;
        // CTRL: stream_en=1[0], use_int_stim=1[1], noise_en=1[2], sync_rst=0[3], tone2_en=1[4], dma_en=1[5] -> 0x37
        axi_write(6'h00, 32'h0000_0037);

        rd_val = 32'd0;
        while (rd_val < 32'd2) begin
            repeat (4096) @(posedge clk_65m);
            axi_read(6'h28, rd_val);
        end

        if (b_boundary_err != 0 || irq_seen < 2) begin
            $display("FAIL: HP0 DMA boundary_err=%0d irq_seen=%0d", b_boundary_err, irq_seen);
            $finish(1);
        end

        // Because sync_rst was pulsed identically, DDR3 Frame 0 & Frame 1 MUST match cap_words[0..2055] bit-for-bit!
        for (w = 0; w < 1028; w = w + 1) begin
            if (ddr_mem[w] !== cap_words[w]) begin
                $display("FAIL: DMA Frame 0 mismatch at word %0d: got 0x%08x exp 0x%08x",
                         w, ddr_mem[w], cap_words[w]);
                $finish(1);
            end
            if (ddr_mem[2048 + w] !== cap_words[1028 + w]) begin
                $display("FAIL: DMA Frame 1 mismatch at word %0d: got 0x%08x exp 0x%08x",
                         w, ddr_mem[2048 + w], cap_words[1028 + w]);
                $finish(1);
            end
        end

        $display("[RX-TB] HP0 S2MM 64-bit DMA verified: 2x 4112B frames in DDR3 match AXIS bit-for-bit (0 boundary errors).");
        $display("[RX-TB] ALL TESTS PASSED.");
        $finish(0);
    end
endmodule

`default_nettype wire
