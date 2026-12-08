`timescale 1ns / 1ps
`default_nettype none

// Synthesizable PYNQ-Z1 (XC7Z020-1CLG400C) top wrapper for #1:
// Zynq PS7 (FCLKCLK0 @ 65 MHz, M_AXI_GP0 control, S_AXI_HP0 64-bit S2MM DDR3 DMA, IRQF2P)
// + 4xDDC + PTPv2 + L1 Wake + 0x53445233 4112B Framer.
module rx_ddc_udp_ps7_top (
    input  wire [11:0] adc_raw_ob,
    input  wire        adc_otr,
    output wire        adc_clk_o,
    input  wire        pps_in,
    output wire        wake_jetson_out,
    output wire        axis_tlast_out,
    output wire  [3:0] leds
);
    wire [3:0] fclk_clk;
    wire [3:0] fclk_resetn;
    wire       clk_65m;
    wire       rst_n = fclk_resetn[0];

    BUFG u_bufg_clk0 (
        .I (fclk_clk[0]),
        .O (clk_65m)
    );

    // M_AXI_GP0 signals
    wire        gp0_aresetn;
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

    wire        frame_irq_pulse;
    wire        wake_pulse;
    wire        tlast_pulse;
    reg   [7:0] frame_irq_stretch;
    reg   [7:0] wake_irq_stretch;
    wire        frame_irq_f2p = |frame_irq_stretch;
    wire        wake_irq_f2p  = |wake_irq_stretch;

    assign adc_clk_o = clk_65m;

    (* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
    PS7 u_ps7 (
        .FCLKCLK               (fclk_clk),
        .FCLKRESETN            (fclk_resetn),
        .IRQF2P                ({18'd0, wake_irq_f2p, frame_irq_f2p}),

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
        .SAXIHP0BREADY         (hp0_bready)
    );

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

    zynq_gp0_axilite_bridge #(
        .ID_WIDTH      (12),
        .AXIL_ADDR_W   (6),
        .WINDOW_4K_IDX (18'd0)
    ) u_gp0_bridge (
        .aclk          (clk_65m),
        .aresetn       (rst_n),
        .s_axi_awid    (gp0_awid),
        .s_axi_awaddr  (gp0_awaddr),
        .s_axi_awlen   (gp0_awlen),
        .s_axi_awburst (gp0_awburst),
        .s_axi_awvalid (gp0_awvalid),
        .s_axi_awready (gp0_awready),
        .s_axi_wdata   (gp0_wdata),
        .s_axi_wstrb   (gp0_wstrb),
        .s_axi_wlast   (gp0_wlast),
        .s_axi_wvalid  (gp0_wvalid),
        .s_axi_wready  (gp0_wready),
        .s_axi_bid     (gp0_bid),
        .s_axi_bresp   (gp0_bresp),
        .s_axi_bvalid  (gp0_bvalid),
        .s_axi_bready  (gp0_bready),
        .s_axi_arid    (gp0_arid),
        .s_axi_araddr  (gp0_araddr),
        .s_axi_arlen   (gp0_arlen),
        .s_axi_arburst (gp0_arburst),
        .s_axi_arvalid (gp0_arvalid),
        .s_axi_arready (gp0_arready),
        .s_axi_rid     (gp0_rid),
        .s_axi_rdata   (gp0_rdata),
        .s_axi_rresp   (gp0_rresp),
        .s_axi_rlast   (gp0_rlast),
        .s_axi_rvalid  (gp0_rvalid),
        .s_axi_rready  (gp0_rready),
        .m_axil_awaddr (axil_awaddr),
        .m_axil_awvalid(axil_awvalid),
        .m_axil_awready(axil_awready),
        .m_axil_wdata  (axil_wdata),
        .m_axil_wstrb  (axil_wstrb),
        .m_axil_wvalid (axil_wvalid),
        .m_axil_wready (axil_wready),
        .m_axil_bresp  (axil_bresp),
        .m_axil_bvalid (axil_bvalid),
        .m_axil_bready (axil_bready),
        .m_axil_araddr (axil_araddr),
        .m_axil_arvalid(axil_arvalid),
        .m_axil_arready(axil_arready),
        .m_axil_rdata  (axil_rdata),
        .m_axil_rresp  (axil_rresp),
        .m_axil_rvalid (axil_rvalid),
        .m_axil_rready (axil_rready)
    );

    wire [31:0] unused_axis_tdata;
    wire        unused_axis_tvalid;
    wire        unused_axis_tlast;

    rx_ddc_udp_axi_top u_rx_subsys (
        .clk_65m           (clk_65m),
        .rst_n             (rst_n),
        .ext_adc_ob        (adc_raw_ob),
        .ext_adc_otr       (adc_otr),
        .pps_in            (pps_in),
        .wake_jetson_pulse (wake_pulse),
        .axis_tlast_mon    (tlast_pulse),
        .frame_irq_pulse   (frame_irq_pulse),
        .m_axis_tdata      (unused_axis_tdata),
        .m_axis_tvalid     (unused_axis_tvalid),
        .m_axis_tready     (1'b0),
        .m_axis_tlast      (unused_axis_tlast),
        .s_axi_awaddr      (axil_awaddr),
        .s_axi_awvalid     (axil_awvalid),
        .s_axi_awready     (axil_awready),
        .s_axi_wdata       (axil_wdata),
        .s_axi_wstrb       (axil_wstrb),
        .s_axi_wvalid      (axil_wvalid),
        .s_axi_wready      (axil_wready),
        .s_axi_bresp       (axil_bresp),
        .s_axi_bvalid      (axil_bvalid),
        .s_axi_bready      (axil_bready),
        .s_axi_araddr      (axil_araddr),
        .s_axi_arvalid     (axil_arvalid),
        .s_axi_arready     (axil_arready),
        .s_axi_rdata       (axil_rdata),
        .s_axi_rresp       (axil_rresp),
        .s_axi_rvalid      (axil_rvalid),
        .s_axi_rready      (axil_rready),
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

    assign wake_jetson_out = wake_irq_f2p;
    assign axis_tlast_out  = tlast_pulse;

    reg [25:0] hb_cnt;
    reg  [7:0] pkt_led_div;
    always @(posedge clk_65m) begin
        if (!rst_n) begin
            hb_cnt            <= 26'd0;
            pkt_led_div       <= 8'd0;
            frame_irq_stretch <= 8'd0;
            wake_irq_stretch  <= 8'd0;
        end else begin
            hb_cnt            <= hb_cnt + 26'd1;
            frame_irq_stretch <= {frame_irq_stretch[6:0], frame_irq_pulse};
            wake_irq_stretch  <= {wake_irq_stretch[6:0], wake_pulse};
            if (frame_irq_pulse)
                pkt_led_div <= pkt_led_div + 8'd1;
        end
    end

    assign leds = {hb_cnt[25], wake_pulse, pkt_led_div[7], rst_n};

    wire _unused_ok = &{1'b0, fclk_clk[3:1], fclk_resetn[3:1], gp0_aresetn,
                        gp0_arlock, gp0_awlock, gp0_arsize, gp0_awsize, gp0_wid,
                        gp0_arprot, gp0_awprot,
                        gp0_arcache, gp0_arqos, gp0_awcache, gp0_awqos,
                        unused_axis_tdata, unused_axis_tvalid, unused_axis_tlast};
endmodule

`default_nettype wire
