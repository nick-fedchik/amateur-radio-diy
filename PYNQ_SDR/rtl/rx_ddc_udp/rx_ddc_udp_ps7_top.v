// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

// Synthesizable PYNQ-Z1 (XC7Z020-1CLG400C) top wrapper for #1:
// Zynq PS7 (FCLKCLK[1] @ 65.000 MHz ARMPLL/20, M_AXI_GP0 "SDR1" 0x53445231 control + Q5.27 PHC,
// S_AXI_HP0 64-bit S2MM DDR3 DMA into 0x1C000000 32 MiB no-map ring, IRQF2P[1] GIC SPI 30)
// + 4xDDC + L1 Wake + 0x53445233 4112-byte UDP Framer.
module rx_ddc_udp_ps7_top (
    input  wire [11:0] adc_raw_ob,
    input  wire        adc_otr,
    output wire        adc_clk_o,
    input  wire        pps_in,
    output wire        wake_jetson_out,
    output wire        axis_tlast_out,
    output wire        rf_env_out,
    output wire        udp_strb_out,
    input  wire        cfar_hit_in,
    output wire  [3:0] leds
);
    wire [3:0] fclk_clk;
    wire [3:0] fclk_resetn;
    wire       clk_65m;

    BUFG u_bufg_clk1 (
        .I (fclk_clk[1]),
        .O (clk_65m)
    );

    // M_AXI_GP0 & S_AXI_HP0 reset synchronizer
    wire gp0_aresetn;
    wire hp0_aresetn;
    reg [1:0] rstn_sync = 2'b00;
    wire raw_rstn = fclk_resetn[1] & gp0_aresetn & hp0_aresetn;
    always @(posedge clk_65m or negedge raw_rstn) begin
        if (!raw_rstn)
            rstn_sync <= 2'b00;
        else
            rstn_sync <= {rstn_sync[0], 1'b1};
    end
    wire rst_n = rstn_sync[1];

    // M_AXI_GP0 signals
    wire        gp0_arvalid, gp0_awvalid, gp0_bready, gp0_rready, gp0_wlast, gp0_wvalid;
    wire [11:0] gp0_arid, gp0_awid, gp0_wid;
    wire  [1:0] gp0_arburst, gp0_arlock, gp0_arsize, gp0_awburst, gp0_awlock, gp0_awsize;
    wire  [2:0] gp0_arprot, gp0_awprot;
    wire [31:0] gp0_araddr, gp0_awaddr, gp0_wdata;
    wire  [3:0] gp0_arcache, gp0_arlen, gp0_arqos, gp0_awcache, gp0_awlen, gp0_awqos, gp0_wstrb;
    wire        gp0_arready, gp0_awready, gp0_bvalid, gp0_rlast, gp0_rvalid, gp0_wready;
    wire [11:0] gp0_bid, gp0_rid;
    wire  [1:0] gp0_bresp, gp0_rresp;
    wire [31:0] gp0_rdata;

    // S_AXI_HP0 signals
    wire  [5:0] hp0_awid, hp0_wid, hp0_bid;
    wire [31:0] hp0_awaddr;
    wire  [3:0] hp0_awlen, hp0_awcache, hp0_awqos;
    wire  [1:0] hp0_awsize, hp0_awburst, hp0_awlock, hp0_bresp;
    wire  [2:0] hp0_awprot;
    wire        hp0_awvalid, hp0_awready;
    wire [63:0] hp0_wdata;
    wire  [7:0] hp0_wstrb;
    wire        hp0_wlast, hp0_wvalid, hp0_wready;
    wire        hp0_bvalid, hp0_bready;

    wire        dma_enable;
    wire        dma_oneshot;
    wire        soft_reset_pulse;
    wire  [3:0] led_ctrl;
    wire [31:0] safe_ring_base;
    wire [31:0] safe_ring_mask;
    wire [31:0] target_bursts;
    wire [31:0] unused_rate_div;
    wire [63:0] phc_ns;

    wire [31:0] dma_wr_cnt;
    wire [31:0] dma_wr_off;
    wire        dma_inflight;
    wire  [1:0] dma_last_bresp;
    wire        dma_err;
    wire        frame_irq_pulse;
    wire        wake_pulse;
    wire        tlast_pulse;
    wire        rf_env;
    reg   [1:0] cfar_sync = 2'b00;
    wire        irq_f2p1;

    // Coalesce frame_irq_pulse every `target_bursts` completed 4112-byte frames & support oneshot stop
    reg  [31:0] block_frame_cnt = 32'd0;
    reg         oneshot_done    = 1'b0;
    wire [31:0] eff_target_frms = (target_bursts == 32'd0) ? 32'd1 : target_bursts;
    wire        ev_block_done   = frame_irq_pulse && ((block_frame_cnt + 32'd1) >= eff_target_frms);
    wire        eff_dma_en      = dma_enable && !(dma_oneshot && oneshot_done);

    always @(posedge clk_65m) begin
        if (!rst_n || soft_reset_pulse || !dma_enable) begin
            block_frame_cnt <= 32'd0;
            if (!rst_n || soft_reset_pulse || !dma_enable)
                oneshot_done <= 1'b0;
        end else if (frame_irq_pulse) begin
            if ((block_frame_cnt + 32'd1) >= eff_target_frms) begin
                block_frame_cnt <= 32'd0;
                if (dma_oneshot)
                    oneshot_done <= 1'b1;
            end else begin
                block_frame_cnt <= block_frame_cnt + 32'd1;
            end
        end
    end

    wire  [5:0] axil_awaddr, axil_araddr;
    wire        axil_awvalid, axil_awready;
    wire [31:0] axil_wdata;
    wire  [3:0] axil_wstrb;
    wire        axil_wvalid, axil_wready;
    wire  [1:0] axil_bresp;
    wire        axil_bvalid, axil_bready;
    wire        axil_arvalid, axil_arready;
    wire [31:0] axil_rdata;
    wire  [1:0] axil_rresp;
    wire        axil_rvalid, axil_rready;

    pynq_sdr_ring_ctrl_bridge #(
        .ID_WIDTH     (12),
        .SUBCORE_ID16 (16'h4444) // "DD" = 4xDDC + 0x53445233 Framer
    ) u_sdr_ctrl (
        .aclk               (clk_65m),
        .aresetn            (rst_n),
        .s_axi_awid         (gp0_awid),
        .s_axi_awaddr       (gp0_awaddr),
        .s_axi_awlen        (gp0_awlen),
        .s_axi_awburst      (gp0_awburst),
        .s_axi_awvalid      (gp0_awvalid),
        .s_axi_awready      (gp0_awready),
        .s_axi_wdata        (gp0_wdata),
        .s_axi_wstrb        (gp0_wstrb),
        .s_axi_wlast        (gp0_wlast),
        .s_axi_wvalid       (gp0_wvalid),
        .s_axi_wready       (gp0_wready),
        .s_axi_bid          (gp0_bid),
        .s_axi_bresp        (gp0_bresp),
        .s_axi_bvalid       (gp0_bvalid),
        .s_axi_bready       (gp0_bready),
        .s_axi_arid         (gp0_arid),
        .s_axi_araddr       (gp0_araddr),
        .s_axi_arlen        (gp0_arlen),
        .s_axi_arburst      (gp0_arburst),
        .s_axi_arvalid      (gp0_arvalid),
        .s_axi_arready      (gp0_arready),
        .s_axi_rid          (gp0_rid),
        .s_axi_rdata        (gp0_rdata),
        .s_axi_rresp        (gp0_rresp),
        .s_axi_rlast        (gp0_rlast),
        .s_axi_rvalid       (gp0_rvalid),
        .s_axi_rready       (gp0_rready),
        .dma_enable_out     (dma_enable),
        .dma_oneshot_out    (dma_oneshot),
        .soft_reset_pulse   (soft_reset_pulse),
        .led_ctrl_out       (led_ctrl),
        .safe_ring_base_out (safe_ring_base),
        .safe_ring_mask_out (safe_ring_mask),
        .target_bursts_out  (target_bursts),
        .rate_div_out       (unused_rate_div),
        .phc_ns_out         (phc_ns),
        .dma_inflight_in    (dma_inflight),
        .dma_done_in        (oneshot_done),
        .last_bresp_in      (dma_last_bresp),
        .dma_err_in         (dma_err),
        .app_status_in      ({5'd0, cfar_sync[1], adc_otr, wake_pulse}),
        .wr_offset_in       (dma_wr_off),
        .burst_count_in     (dma_wr_cnt),
        .ev_block_done_in   (ev_block_done),
        .ev_dma_err_in      (dma_err & frame_irq_pulse),
        .irq_f2p1_out       (irq_f2p1),
        .m_axil_awaddr      (axil_awaddr),
        .m_axil_awvalid     (axil_awvalid),
        .m_axil_awready     (axil_awready),
        .m_axil_wdata       (axil_wdata),
        .m_axil_wstrb       (axil_wstrb),
        .m_axil_wvalid      (axil_wvalid),
        .m_axil_wready      (axil_wready),
        .m_axil_bresp       (axil_bresp),
        .m_axil_bvalid      (axil_bvalid),
        .m_axil_bready      (axil_bready),
        .m_axil_araddr      (axil_araddr),
        .m_axil_arvalid     (axil_arvalid),
        .m_axil_arready     (axil_arready),
        .m_axil_rdata       (axil_rdata),
        .m_axil_rresp       (axil_rresp),
        .m_axil_rvalid      (axil_rvalid),
        .m_axil_rready      (axil_rready)
    );

    wire [31:0] unused_axis_tdata;
    wire        unused_axis_tvalid;
    wire        unused_axis_tlast;

    rx_ddc_udp_axi_top u_rx_subsys (
        .clk_65m            (clk_65m),
        .rst_n              (rst_n),
        .ext_adc_ob         (adc_raw_ob),
        .ext_adc_otr        (adc_otr),
        .pps_in             (pps_in),
        .wake_jetson_pulse  (wake_pulse),
        .rf_env_mon         (rf_env),
        .axis_tlast_mon     (tlast_pulse),
        .frame_irq_pulse    (frame_irq_pulse),
        .ext_dma_ctrl_en    (1'b1),
        .ext_dma_en         (eff_dma_en),
        .ext_soft_rst       (soft_reset_pulse),
        .ext_ring_base      (safe_ring_base),
        .ext_ring_slot_mask (safe_ring_mask[24:13]),
        .ext_ptp_en         (1'b1),
        .ext_ptp_ns         (phc_ns),
        .dma_wr_cnt_mon     (dma_wr_cnt),
        .dma_wr_off_mon     (dma_wr_off),
        .dma_inflight_mon   (dma_inflight),
        .dma_last_bresp_mon (dma_last_bresp),
        .dma_err_mon        (dma_err),
        .m_axis_tdata       (unused_axis_tdata),
        .m_axis_tvalid      (unused_axis_tvalid),
        .m_axis_tready      (1'b0),
        .m_axis_tlast       (unused_axis_tlast),
        .s_axi_awaddr       (axil_awaddr),
        .s_axi_awvalid      (axil_awvalid),
        .s_axi_awready      (axil_awready),
        .s_axi_wdata        (axil_wdata),
        .s_axi_wstrb        (axil_wstrb),
        .s_axi_wvalid       (axil_wvalid),
        .s_axi_wready       (axil_wready),
        .s_axi_bresp        (axil_bresp),
        .s_axi_bvalid       (axil_bvalid),
        .s_axi_bready       (axil_bready),
        .s_axi_araddr       (axil_araddr),
        .s_axi_arvalid      (axil_arvalid),
        .s_axi_arready      (axil_arready),
        .s_axi_rdata        (axil_rdata),
        .s_axi_rresp        (axil_rresp),
        .s_axi_rvalid       (axil_rvalid),
        .s_axi_rready       (axil_rready),
        .m_hp0_awid         (hp0_awid),
        .m_hp0_awaddr       (hp0_awaddr),
        .m_hp0_awlen        (hp0_awlen),
        .m_hp0_awsize       (hp0_awsize),
        .m_hp0_awburst      (hp0_awburst),
        .m_hp0_awlock       (hp0_awlock),
        .m_hp0_awcache      (hp0_awcache),
        .m_hp0_awprot       (hp0_awprot),
        .m_hp0_awqos        (hp0_awqos),
        .m_hp0_awvalid      (hp0_awvalid),
        .m_hp0_awready      (hp0_awready),
        .m_hp0_wid          (hp0_wid),
        .m_hp0_wdata        (hp0_wdata),
        .m_hp0_wstrb        (hp0_wstrb),
        .m_hp0_wlast        (hp0_wlast),
        .m_hp0_wvalid       (hp0_wvalid),
        .m_hp0_wready       (hp0_wready),
        .m_hp0_bid          (hp0_bid),
        .m_hp0_bresp        (hp0_bresp),
        .m_hp0_bvalid       (hp0_bvalid),
        .m_hp0_bready       (hp0_bready)
    );

    assign adc_clk_o = clk_65m;

    reg [25:0] hb_cnt      = 26'd0;
    reg  [7:0] pkt_led_div = 8'd0;
    reg  [7:0] wake_stretch = 8'd0;
    // 8-clock (123 ns) strobes: long enough for TXS0108E and a 100 MHz RP2040 PIO sampler
    reg  [7:0] tlast_stretch = 8'd0;
    reg  [7:0] frame_stretch = 8'd0;
    always @(posedge clk_65m) begin
        if (!rst_n) begin
            hb_cnt       <= 26'd0;
            pkt_led_div  <= 8'd0;
            wake_stretch <= 8'd0;
            tlast_stretch <= 8'd0;
            frame_stretch <= 8'd0;
            cfar_sync     <= 2'b00;
        end else begin
            hb_cnt       <= hb_cnt + 26'd1;
            wake_stretch <= {wake_stretch[6:0], wake_pulse};
            tlast_stretch <= {tlast_stretch[6:0], tlast_pulse};
            frame_stretch <= {frame_stretch[6:0], frame_irq_pulse};
            cfar_sync     <= {cfar_sync[0], cfar_hit_in};
            if (frame_irq_pulse)
                pkt_led_div <= pkt_led_div + 8'd1;
        end
    end

    assign wake_jetson_out = |wake_stretch;
    assign axis_tlast_out  = |tlast_stretch;
    assign rf_env_out      = rf_env;
    // Frame committed to DDR3 (last AXI BRESP); the PL cannot see the actual GbE departure
    assign udp_strb_out    = |frame_stretch;
    assign leds            = led_ctrl ^ {hb_cnt[25], irq_f2p1, pkt_led_div[7], eff_dma_en};

    (* keep *) PS7 ps7_i (
        .FCLKCLK               (fclk_clk),
        .FCLKRESETN            (fclk_resetn),
        .IRQF2P                ({18'b0, irq_f2p1, |wake_stretch}),

        .MAXIGP0ACLK           (clk_65m),
        .MAXIGP0ARESETN        (gp0_aresetn),
        .MAXIGP0ARVALID        (gp0_arvalid),
        .MAXIGP0AWVALID        (gp0_awvalid),
        .MAXIGP0BREADY         (gp0_bready),
        .MAXIGP0RREADY         (gp0_rready),
        .MAXIGP0WLAST          (gp0_wlast),
        .MAXIGP0WVALID         (gp0_wvalid),
        .MAXIGP0ARID           (gp0_arid),
        .MAXIGP0AWID           (gp0_awid),
        .MAXIGP0WID            (gp0_wid),
        .MAXIGP0ARBURST        (gp0_arburst),
        .MAXIGP0ARLOCK         (gp0_arlock),
        .MAXIGP0ARSIZE         (gp0_arsize),
        .MAXIGP0AWBURST        (gp0_awburst),
        .MAXIGP0AWLOCK         (gp0_awlock),
        .MAXIGP0AWSIZE         (gp0_awsize),
        .MAXIGP0ARPROT         (gp0_arprot),
        .MAXIGP0AWPROT         (gp0_awprot),
        .MAXIGP0ARADDR         (gp0_araddr),
        .MAXIGP0AWADDR         (gp0_awaddr),
        .MAXIGP0WDATA          (gp0_wdata),
        .MAXIGP0ARCACHE        (gp0_arcache),
        .MAXIGP0ARLEN          (gp0_arlen),
        .MAXIGP0ARQOS          (gp0_arqos),
        .MAXIGP0AWCACHE        (gp0_awcache),
        .MAXIGP0AWLEN          (gp0_awlen),
        .MAXIGP0AWQOS          (gp0_awqos),
        .MAXIGP0WSTRB          (gp0_wstrb),
        .MAXIGP0ARREADY        (gp0_arready),
        .MAXIGP0AWREADY        (gp0_awready),
        .MAXIGP0BVALID         (gp0_bvalid),
        .MAXIGP0RLAST          (gp0_rlast),
        .MAXIGP0RVALID         (gp0_rvalid),
        .MAXIGP0WREADY         (gp0_wready),
        .MAXIGP0BID            (gp0_bid),
        .MAXIGP0RID            (gp0_rid),
        .MAXIGP0BRESP          (gp0_bresp),
        .MAXIGP0RRESP          (gp0_rresp),
        .MAXIGP0RDATA          (gp0_rdata),

        .SAXIHP0ACLK           (clk_65m),
        .SAXIHP0ARESETN        (hp0_aresetn),
        .SAXIHP0ARADDR         (32'd0),
        .SAXIHP0ARBURST        (2'b01),
        .SAXIHP0ARCACHE        (4'd0),
        .SAXIHP0ARID           (6'd0),
        .SAXIHP0ARLEN          (4'd0),
        .SAXIHP0ARLOCK         (2'd0),
        .SAXIHP0ARPROT         (3'd0),
        .SAXIHP0ARQOS          (4'd0),
        .SAXIHP0ARSIZE         (2'b11),
        .SAXIHP0ARVALID        (1'b0),
        .SAXIHP0RREADY         (1'b1),
        .SAXIHP0RDISSUECAP1EN  (1'b0),
        .SAXIHP0WRISSUECAP1EN  (1'b0),
        .SAXIHP0AWID           (hp0_awid),
        .SAXIHP0AWADDR         (hp0_awaddr),
        .SAXIHP0AWLEN          (hp0_awlen),
        .SAXIHP0AWSIZE         (hp0_awsize),
        .SAXIHP0AWBURST        (hp0_awburst),
        .SAXIHP0AWLOCK         (hp0_awlock),
        .SAXIHP0AWCACHE        (hp0_awcache),
        .SAXIHP0AWPROT         (hp0_awprot),
        .SAXIHP0AWQOS          (hp0_awqos),
        .SAXIHP0AWVALID        (hp0_awvalid),
        .SAXIHP0AWREADY        (hp0_awready),
        .SAXIHP0WID            (hp0_wid),
        .SAXIHP0WDATA          (hp0_wdata),
        .SAXIHP0WSTRB          (hp0_wstrb),
        .SAXIHP0WLAST          (hp0_wlast),
        .SAXIHP0WVALID         (hp0_wvalid),
        .SAXIHP0WREADY         (hp0_wready),
        .SAXIHP0BID            (hp0_bid),
        .SAXIHP0BRESP          (hp0_bresp),
        .SAXIHP0BVALID         (hp0_bvalid),
        .SAXIHP0BREADY         (hp0_bready),

        // Explicitly tie off all remaining PS7 inputs so OpenXC7 leaves zero floating pins
        .DDRARB                (4'b0),
        .DMA0ACLK              (1'b0),
        .DMA0DAREADY           (1'b0),
        .DMA0DRLAST            (1'b0),
        .DMA0DRTYPE            (2'b0),
        .DMA0DRVALID           (1'b0),
        .DMA1ACLK              (1'b0),
        .DMA1DAREADY           (1'b0),
        .DMA1DRLAST            (1'b0),
        .DMA1DRTYPE            (2'b0),
        .DMA1DRVALID           (1'b0),
        .DMA2ACLK              (1'b0),
        .DMA2DAREADY           (1'b0),
        .DMA2DRLAST            (1'b0),
        .DMA2DRTYPE            (2'b0),
        .DMA2DRVALID           (1'b0),
        .DMA3ACLK              (1'b0),
        .DMA3DAREADY           (1'b0),
        .DMA3DRLAST            (1'b0),
        .DMA3DRTYPE            (2'b0),
        .DMA3DRVALID           (1'b0),
        .EMIOCAN0PHYRX         (1'b0),
        .EMIOCAN1PHYRX         (1'b0),
        .EMIOENET0EXTINTIN     (1'b0),
        .EMIOENET0GMIICOL      (1'b0),
        .EMIOENET0GMIICRS      (1'b0),
        .EMIOENET0GMIIRXCLK    (1'b0),
        .EMIOENET0GMIIRXD      (8'b0),
        .EMIOENET0GMIIRXDV     (1'b0),
        .EMIOENET0GMIIRXER     (1'b0),
        .EMIOENET0GMIITXCLK    (1'b0),
        .EMIOENET0MDIOI        (1'b0),
        .EMIOENET1EXTINTIN     (1'b0),
        .EMIOENET1GMIICOL      (1'b0),
        .EMIOENET1GMIICRS      (1'b0),
        .EMIOENET1GMIIRXCLK    (1'b0),
        .EMIOENET1GMIIRXD      (8'b0),
        .EMIOENET1GMIIRXDV     (1'b0),
        .EMIOENET1GMIIRXER     (1'b0),
        .EMIOENET1GMIITXCLK    (1'b0),
        .EMIOENET1MDIOI        (1'b0),
        .EMIOGPIOI             (64'b0),
        .EMIOI2C0SCLI          (1'b1),
        .EMIOI2C0SDAI          (1'b1),
        .EMIOI2C1SCLI          (1'b1),
        .EMIOI2C1SDAI          (1'b1),
        .EMIOPJTAGTCK          (1'b0),
        .EMIOPJTAGTDI          (1'b0),
        .EMIOPJTAGTMS          (1'b0),
        .EMIOSDIO0CDN          (1'b0),
        .EMIOSDIO0CLKFB        (1'b0),
        .EMIOSDIO0CMDI         (1'b0),
        .EMIOSDIO0DATAI        (4'b0),
        .EMIOSDIO0WP           (1'b0),
        .EMIOSDIO1CDN          (1'b0),
        .EMIOSDIO1CLKFB        (1'b0),
        .EMIOSDIO1CMDI         (1'b0),
        .EMIOSDIO1DATAI        (4'b0),
        .EMIOSDIO1WP           (1'b0),
        .EMIOSPI0MI            (1'b0),
        .EMIOSPI0SCLKI         (1'b0),
        .EMIOSPI0SI            (1'b0),
        .EMIOSPI0SSIN          (1'b1),
        .EMIOSPI1MI            (1'b0),
        .EMIOSPI1SCLKI         (1'b0),
        .EMIOSPI1SI            (1'b0),
        .EMIOSPI1SSIN          (1'b1),
        .EMIOSRAMINTIN         (1'b0),
        .EMIOTRACECLK          (1'b0),
        .EMIOTTC0CLKI          (3'b0),
        .EMIOTTC1CLKI          (3'b0),
        .EMIOUART0CTSN         (1'b0),
        .EMIOUART0DCDN         (1'b0),
        .EMIOUART0DSRN         (1'b0),
        .EMIOUART0RIN          (1'b0),
        .EMIOUART0RX           (1'b1),
        .EMIOUART1CTSN         (1'b0),
        .EMIOUART1DCDN         (1'b0),
        .EMIOUART1DSRN         (1'b0),
        .EMIOUART1RIN          (1'b0),
        .EMIOUART1RX           (1'b1),
        .EMIOUSB0VBUSPWRFAULT  (1'b0),
        .EMIOUSB1VBUSPWRFAULT  (1'b0),
        .EMIOWDTCLKI           (1'b0),
        .EVENTEVENTI           (1'b0),
        .FCLKCLKTRIGN          (4'b0),
        .FPGAIDLEN             (1'b0),
        .FTMDTRACEINATID       (4'b0),
        .FTMDTRACEINCLOCK      (1'b0),
        .FTMDTRACEINDATA       (32'b0),
        .FTMDTRACEINVALID      (1'b0),
        .FTMTF2PDEBUG          (32'b0),
        .FTMTF2PTRIG           (4'b0),
        .FTMTP2FTRIGACK        (4'b0),
        .MAXIGP1ACLK           (1'b0),
        .MAXIGP1ARREADY        (1'b0),
        .MAXIGP1AWREADY        (1'b0),
        .MAXIGP1BID            (12'b0),
        .MAXIGP1BRESP          (2'b0),
        .MAXIGP1BVALID         (1'b0),
        .MAXIGP1RDATA          (32'b0),
        .MAXIGP1RID            (12'b0),
        .MAXIGP1RLAST          (1'b0),
        .MAXIGP1RRESP          (2'b0),
        .MAXIGP1RVALID         (1'b0),
        .MAXIGP1WREADY         (1'b0),
        .SAXIACPACLK           (1'b0),
        .SAXIACPARADDR         (32'b0),
        .SAXIACPARBURST        (2'b0),
        .SAXIACPARCACHE        (4'b0),
        .SAXIACPARID           (3'b0),
        .SAXIACPARLEN          (4'b0),
        .SAXIACPARLOCK         (2'b0),
        .SAXIACPARPROT         (3'b0),
        .SAXIACPARQOS          (4'b0),
        .SAXIACPARSIZE         (2'b0),
        .SAXIACPARUSER         (5'b0),
        .SAXIACPARVALID        (1'b0),
        .SAXIACPAWADDR         (32'b0),
        .SAXIACPAWBURST        (2'b0),
        .SAXIACPAWCACHE        (4'b0),
        .SAXIACPAWID           (3'b0),
        .SAXIACPAWLEN          (4'b0),
        .SAXIACPAWLOCK         (2'b0),
        .SAXIACPAWPROT         (3'b0),
        .SAXIACPAWQOS          (4'b0),
        .SAXIACPAWSIZE         (2'b0),
        .SAXIACPAWUSER         (5'b0),
        .SAXIACPAWVALID        (1'b0),
        .SAXIACPBREADY         (1'b0),
        .SAXIACPRREADY         (1'b0),
        .SAXIACPWDATA          (64'b0),
        .SAXIACPWID            (3'b0),
        .SAXIACPWLAST          (1'b0),
        .SAXIACPWSTRB          (8'b0),
        .SAXIACPWVALID         (1'b0),
        .SAXIGP0ACLK           (1'b0),
        .SAXIGP0ARADDR         (32'b0),
        .SAXIGP0ARBURST        (2'b0),
        .SAXIGP0ARCACHE        (4'b0),
        .SAXIGP0ARID           (6'b0),
        .SAXIGP0ARLEN          (4'b0),
        .SAXIGP0ARLOCK         (2'b0),
        .SAXIGP0ARPROT         (3'b0),
        .SAXIGP0ARQOS          (4'b0),
        .SAXIGP0ARSIZE         (2'b0),
        .SAXIGP0ARVALID        (1'b0),
        .SAXIGP0AWADDR         (32'b0),
        .SAXIGP0AWBURST        (2'b0),
        .SAXIGP0AWCACHE        (4'b0),
        .SAXIGP0AWID           (6'b0),
        .SAXIGP0AWLEN          (4'b0),
        .SAXIGP0AWLOCK         (2'b0),
        .SAXIGP0AWPROT         (3'b0),
        .SAXIGP0AWQOS          (4'b0),
        .SAXIGP0AWSIZE         (2'b0),
        .SAXIGP0AWVALID        (1'b0),
        .SAXIGP0BREADY         (1'b0),
        .SAXIGP0RREADY         (1'b0),
        .SAXIGP0WDATA          (32'b0),
        .SAXIGP0WID            (6'b0),
        .SAXIGP0WLAST          (1'b0),
        .SAXIGP0WSTRB          (4'b0),
        .SAXIGP0WVALID         (1'b0),
        .SAXIGP1ACLK           (1'b0),
        .SAXIGP1ARADDR         (32'b0),
        .SAXIGP1ARBURST        (2'b0),
        .SAXIGP1ARCACHE        (4'b0),
        .SAXIGP1ARID           (6'b0),
        .SAXIGP1ARLEN          (4'b0),
        .SAXIGP1ARLOCK         (2'b0),
        .SAXIGP1ARPROT         (3'b0),
        .SAXIGP1ARQOS          (4'b0),
        .SAXIGP1ARSIZE         (2'b0),
        .SAXIGP1ARVALID        (1'b0),
        .SAXIGP1AWADDR         (32'b0),
        .SAXIGP1AWBURST        (2'b0),
        .SAXIGP1AWCACHE        (4'b0),
        .SAXIGP1AWID           (6'b0),
        .SAXIGP1AWLEN          (4'b0),
        .SAXIGP1AWLOCK         (2'b0),
        .SAXIGP1AWPROT         (3'b0),
        .SAXIGP1AWQOS          (4'b0),
        .SAXIGP1AWSIZE         (2'b0),
        .SAXIGP1AWVALID        (1'b0),
        .SAXIGP1BREADY         (1'b0),
        .SAXIGP1RREADY         (1'b0),
        .SAXIGP1WDATA          (32'b0),
        .SAXIGP1WID            (6'b0),
        .SAXIGP1WLAST          (1'b0),
        .SAXIGP1WSTRB          (4'b0),
        .SAXIGP1WVALID         (1'b0),
        .SAXIHP1ACLK           (1'b0),
        .SAXIHP1ARADDR         (32'b0),
        .SAXIHP1ARBURST        (2'b0),
        .SAXIHP1ARCACHE        (4'b0),
        .SAXIHP1ARID           (6'b0),
        .SAXIHP1ARLEN          (4'b0),
        .SAXIHP1ARLOCK         (2'b0),
        .SAXIHP1ARPROT         (3'b0),
        .SAXIHP1ARQOS          (4'b0),
        .SAXIHP1ARSIZE         (2'b0),
        .SAXIHP1ARVALID        (1'b0),
        .SAXIHP1AWADDR         (32'b0),
        .SAXIHP1AWBURST        (2'b0),
        .SAXIHP1AWCACHE        (4'b0),
        .SAXIHP1AWID           (6'b0),
        .SAXIHP1AWLEN          (4'b0),
        .SAXIHP1AWLOCK         (2'b0),
        .SAXIHP1AWPROT         (3'b0),
        .SAXIHP1AWQOS          (4'b0),
        .SAXIHP1AWSIZE         (2'b0),
        .SAXIHP1AWVALID        (1'b0),
        .SAXIHP1BREADY         (1'b0),
        .SAXIHP1RDISSUECAP1EN  (1'b0),
        .SAXIHP1RREADY         (1'b0),
        .SAXIHP1WDATA          (64'b0),
        .SAXIHP1WID            (6'b0),
        .SAXIHP1WLAST          (1'b0),
        .SAXIHP1WRISSUECAP1EN  (1'b0),
        .SAXIHP1WSTRB          (8'b0),
        .SAXIHP1WVALID         (1'b0),
        .SAXIHP2ACLK           (1'b0),
        .SAXIHP2ARADDR         (32'b0),
        .SAXIHP2ARBURST        (2'b0),
        .SAXIHP2ARCACHE        (4'b0),
        .SAXIHP2ARID           (6'b0),
        .SAXIHP2ARLEN          (4'b0),
        .SAXIHP2ARLOCK         (2'b0),
        .SAXIHP2ARPROT         (3'b0),
        .SAXIHP2ARQOS          (4'b0),
        .SAXIHP2ARSIZE         (2'b0),
        .SAXIHP2ARVALID        (1'b0),
        .SAXIHP2AWADDR         (32'b0),
        .SAXIHP2AWBURST        (2'b0),
        .SAXIHP2AWCACHE        (4'b0),
        .SAXIHP2AWID           (6'b0),
        .SAXIHP2AWLEN          (4'b0),
        .SAXIHP2AWLOCK         (2'b0),
        .SAXIHP2AWPROT         (3'b0),
        .SAXIHP2AWQOS          (4'b0),
        .SAXIHP2AWSIZE         (2'b0),
        .SAXIHP2AWVALID        (1'b0),
        .SAXIHP2BREADY         (1'b0),
        .SAXIHP2RDISSUECAP1EN  (1'b0),
        .SAXIHP2RREADY         (1'b0),
        .SAXIHP2WDATA          (64'b0),
        .SAXIHP2WID            (6'b0),
        .SAXIHP2WLAST          (1'b0),
        .SAXIHP2WRISSUECAP1EN  (1'b0),
        .SAXIHP2WSTRB          (8'b0),
        .SAXIHP2WVALID         (1'b0),
        .SAXIHP3ACLK           (1'b0),
        .SAXIHP3ARADDR         (32'b0),
        .SAXIHP3ARBURST        (2'b0),
        .SAXIHP3ARCACHE        (4'b0),
        .SAXIHP3ARID           (6'b0),
        .SAXIHP3ARLEN          (4'b0),
        .SAXIHP3ARLOCK         (2'b0),
        .SAXIHP3ARPROT         (3'b0),
        .SAXIHP3ARQOS          (4'b0),
        .SAXIHP3ARSIZE         (2'b0),
        .SAXIHP3ARVALID        (1'b0),
        .SAXIHP3AWADDR         (32'b0),
        .SAXIHP3AWBURST        (2'b0),
        .SAXIHP3AWCACHE        (4'b0),
        .SAXIHP3AWID           (6'b0),
        .SAXIHP3AWLEN          (4'b0),
        .SAXIHP3AWLOCK         (2'b0),
        .SAXIHP3AWPROT         (3'b0),
        .SAXIHP3AWQOS          (4'b0),
        .SAXIHP3AWSIZE         (2'b0),
        .SAXIHP3AWVALID        (1'b0),
        .SAXIHP3BREADY         (1'b0),
        .SAXIHP3RDISSUECAP1EN  (1'b0),
        .SAXIHP3RREADY         (1'b0),
        .SAXIHP3WDATA          (64'b0),
        .SAXIHP3WID            (6'b0),
        .SAXIHP3WLAST          (1'b0),
        .SAXIHP3WRISSUECAP1EN  (1'b0),
        .SAXIHP3WSTRB          (8'b0),
        .SAXIHP3WVALID         (1'b0)
    );

    wire _unused_ok = &{1'b0, fclk_clk[3:2], fclk_clk[0], fclk_resetn[3:2], fclk_resetn[0],
                        gp0_arlock, gp0_awlock, gp0_arsize, gp0_awsize, gp0_wid,
                        gp0_arprot, gp0_awprot, gp0_arcache, gp0_arqos, gp0_awcache, gp0_awqos,
                        safe_ring_mask[31:25], safe_ring_mask[12:0], unused_rate_div,
                        unused_axis_tdata, unused_axis_tvalid, unused_axis_tlast};
endmodule

`default_nettype wire
