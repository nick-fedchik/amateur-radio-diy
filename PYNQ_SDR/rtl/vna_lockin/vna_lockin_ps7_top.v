// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

/*
 * Top-Level Zynq-7020 (XC7Z020-1CLG400C) Wrapper for vna_lockin_axi_top (#2)
 *   - Routes PS7 FCLKCLK[1] (65.000 MHz ARMPLL/20) through BUFG
 *   - Connects PS7 M_AXI_GP0 (0x4000_0000) via `pynq_sdr_ring_ctrl_bridge` ("SDR1" 0x53445231,
 *     SUBCORE_ID16 = 0x564E "VN") so Yocto Linux 7.3.7 PREEMPT_RT `pynq-sdr-ring.ko` binds natively
 *   - Streams 64-byte coherent VNA lock-in measurement records (8-beat 64-bit AXI3 bursts into
 *     128-byte slots of 0x1C000000 `sdr_dma_ring`) on S_AXI_HP0 and asserts IRQF2P[1] (GIC SPI 30)
 */
module vna_lockin_ps7_top (
    input  wire [11:0] adc_ref_d,
    input  wire        adc_ref_otr,
    output wire        adc_ref_clk_o,
    input  wire [11:0] adc_test_d,
    input  wire        adc_test_otr,
    output wire        adc_test_clk_o,
    output wire  [7:0] dac_tx_ob,
    output wire        dac_clk_o,
    output wire  [3:0] leds
);
    wire [3:0] fclk_unbuf;
    wire [3:0] fclk_resetn;
    wire       clk_65m;

    BUFG u_fclk1_bufg (
        .I(fclk_unbuf[1]),
        .O(clk_65m)
    );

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

    wire [11:0] gp0_awid;
    wire [31:0] gp0_awaddr;
    wire [3:0]  gp0_awlen;
    wire [1:0]  gp0_awburst;
    wire        gp0_awvalid;
    wire        gp0_awready;

    wire [31:0] gp0_wdata;
    wire [3:0]  gp0_wstrb;
    wire        gp0_wlast;
    wire        gp0_wvalid;
    wire        gp0_wready;

    wire [11:0] gp0_bid;
    wire [1:0]  gp0_bresp;
    wire        gp0_bvalid;
    wire        gp0_bready;

    wire [11:0] gp0_arid;
    wire [31:0] gp0_araddr;
    wire [3:0]  gp0_arlen;
    wire [1:0]  gp0_arburst;
    wire        gp0_arvalid;
    wire        gp0_arready;

    wire [11:0] gp0_rid;
    wire [31:0] gp0_rdata;
    wire [1:0]  gp0_rresp;
    wire        gp0_rlast;
    wire        gp0_rvalid;
    wire        gp0_rready;

    // S_AXI_HP0 64-bit DMA signals for 64-byte (8-beat) VNA measurement records
    reg  [31:0] hp0_awaddr  = 32'h1C00_0000;
    reg         hp0_awvalid = 1'b0;
    wire        hp0_awready;
    reg  [63:0] hp0_wdata   = 64'd0;
    reg         hp0_wlast   = 1'b0;
    reg         hp0_wvalid  = 1'b0;
    wire        hp0_wready;
    wire  [5:0] hp0_bid;
    wire  [1:0] hp0_bresp;
    wire        hp0_bvalid;

    wire        dma_enable;
    wire        dma_oneshot;
    wire        soft_reset_pulse;
    wire  [3:0] led_ctrl;
    wire [31:0] safe_ring_base;
    wire [31:0] safe_ring_mask;
    wire [31:0] target_bursts;
    wire [31:0] unused_rate_div;
    wire [63:0] phc_ns;
    wire        irq_f2p1;

    wire               irq_done;
    wire               meas_done_pulse;
    wire               accum_ovf_mon;
    wire        [31:0] phase_inc_mon;
    wire        [31:0] stim_gamma_mon;
    wire signed [47:0] i_ref_mon;
    wire signed [47:0] q_ref_mon;
    wire signed [47:0] i_test_mon;
    wire signed [47:0] q_test_mon;

    // 8-beat (64-byte) VNA Record S_AXI_HP0 S2MM FSM (128-byte slot stride)
    localparam [1:0] VDMA_IDLE  = 2'd0,
                     VDMA_WDATA = 2'd1,
                     VDMA_WAITB = 2'd2;
    reg  [1:0] vdma_state    = VDMA_IDLE;
    reg  [2:0] vdma_beat     = 3'd0;
    reg [31:0] wr_offset_reg = 32'd0;
    reg [31:0] burst_cnt_reg = 32'd0;
    reg [31:0] block_cnt_reg = 32'd0;
    reg        oneshot_done  = 1'b0;
    reg  [1:0] last_bresp_q  = 2'b00;
    reg        dma_err_q     = 1'b0;
    reg        ev_block_done = 1'b0;
    reg        ev_dma_err    = 1'b0;
    reg [63:0] rec_words [0:7];

    wire [31:0] eff_target_recs = (target_bursts == 32'd0) ? 32'd1 : target_bursts;
    wire        eff_dma_en      = dma_enable && !(dma_oneshot && oneshot_done);
    wire        vdma_inflight   = (vdma_state != VDMA_IDLE);

    always @(posedge clk_65m) begin
        ev_block_done <= 1'b0;
        ev_dma_err    <= 1'b0;

        if (!rst_n || soft_reset_pulse) begin
            vdma_state    <= VDMA_IDLE;
            vdma_beat     <= 3'd0;
            wr_offset_reg <= 32'd0;
            burst_cnt_reg <= 32'd0;
            block_cnt_reg <= 32'd0;
            oneshot_done  <= 1'b0;
            last_bresp_q  <= 2'b00;
            dma_err_q     <= 1'b0;
            hp0_awaddr    <= 32'h1C00_0000;
            hp0_awvalid   <= 1'b0;
            hp0_wdata     <= 64'd0;
            hp0_wlast     <= 1'b0;
            hp0_wvalid    <= 1'b0;
        end else begin
            if (!dma_enable) begin
                block_cnt_reg <= 32'd0;
                oneshot_done  <= 1'b0;
            end

            case (vdma_state)
                VDMA_IDLE: begin
                    if (eff_dma_en && meas_done_pulse) begin
                        rec_words[0] <= {burst_cnt_reg, 32'h564E_4132};
                        rec_words[1] <= {{29'd0, adc_test_otr, adc_ref_otr, accum_ovf_mon}, phase_inc_mon};
                        rec_words[2] <= phc_ns;
                        rec_words[3] <= {{16{i_ref_mon[47]}},  i_ref_mon};
                        rec_words[4] <= {{16{q_ref_mon[47]}},  q_ref_mon};
                        rec_words[5] <= {{16{i_test_mon[47]}}, i_test_mon};
                        rec_words[6] <= {{16{q_test_mon[47]}}, q_test_mon};
                        rec_words[7] <= {32'h5344_5231, stim_gamma_mon};

                        hp0_awaddr  <= safe_ring_base + (wr_offset_reg & safe_ring_mask);
                        hp0_awvalid <= 1'b1;
                        hp0_wdata   <= {burst_cnt_reg, 32'h564E_4132};
                        hp0_wlast   <= 1'b0;
                        hp0_wvalid  <= 1'b1;
                        vdma_beat   <= 3'd0;
                        vdma_state  <= VDMA_WDATA;
                    end
                end

                VDMA_WDATA: begin
                    if (hp0_awvalid && hp0_awready)
                        hp0_awvalid <= 1'b0;
                    if (hp0_wvalid && hp0_wready) begin
                        if (vdma_beat == 3'd7) begin
                            hp0_wvalid <= 1'b0;
                            hp0_wlast  <= 1'b0;
                            vdma_state <= VDMA_WAITB;
                        end else begin
                            hp0_wdata <= rec_words[vdma_beat + 3'd1];
                            hp0_wlast <= (vdma_beat == 3'd6);
                            vdma_beat <= vdma_beat + 3'd1;
                        end
                    end
                end

                VDMA_WAITB: begin
                    if (hp0_awvalid && hp0_awready)
                        hp0_awvalid <= 1'b0;
                    if (!hp0_awvalid && hp0_bvalid) begin
                        last_bresp_q  <= hp0_bresp;
                        wr_offset_reg <= (wr_offset_reg + 32'd128) & safe_ring_mask;
                        burst_cnt_reg <= burst_cnt_reg + 32'd1;
                        if (hp0_bresp != 2'b00) begin
                            dma_err_q  <= 1'b1;
                            ev_dma_err <= 1'b1;
                        end
                        if ((block_cnt_reg + 32'd1) >= eff_target_recs) begin
                            block_cnt_reg <= 32'd0;
                            ev_block_done <= 1'b1;
                            if (dma_oneshot)
                                oneshot_done <= 1'b1;
                        end else begin
                            block_cnt_reg <= block_cnt_reg + 32'd1;
                        end
                        vdma_state <= VDMA_IDLE;
                    end
                end

                default: vdma_state <= VDMA_IDLE;
            endcase
        end
    end

    wire [5:0]  axil_awaddr;
    wire        axil_awvalid;
    wire        axil_awready;
    wire [31:0] axil_wdata;
    wire [3:0]  axil_wstrb;
    wire        axil_wvalid;
    wire        axil_wready;
    wire [1:0]  axil_bresp;
    wire        axil_bvalid;
    wire        axil_bready;
    wire [5:0]  axil_araddr;
    wire        axil_arvalid;
    wire        axil_arready;
    wire [31:0] axil_rdata;
    wire [1:0]  axil_rresp;
    wire        axil_rvalid;
    wire        axil_rready;

    pynq_sdr_ring_ctrl_bridge #(
        .ID_WIDTH     (12),
        .SUBCORE_ID16 (16'h564E) // "VN" = Dual-Channel Synchronous Lock-In VNA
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
        .dma_inflight_in    (vdma_inflight),
        .dma_done_in        (oneshot_done),
        .last_bresp_in      (last_bresp_q),
        .dma_err_in         (dma_err_q),
        .app_status_in      ({4'd0, adc_test_otr, adc_ref_otr, accum_ovf_mon, irq_done}),
        .wr_offset_in       (wr_offset_reg),
        .burst_count_in     (burst_cnt_reg),
        .ev_block_done_in   (ev_block_done),
        .ev_dma_err_in      (ev_dma_err),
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

    reg [25:0] hb_cnt = 26'd0;
    always @(posedge clk_65m) begin
        if (!rst_n)
            hb_cnt <= 26'd0;
        else
            hb_cnt <= hb_cnt + 26'd1;
    end

    vna_lockin_axi_top u_vna_top (
        .clk_65m         (clk_65m),
        .rst_n           (rst_n),
        .ext_adc_ref_ob  (adc_ref_d),
        .ext_adc_test_ob (adc_test_d),
        .dac_tx_ob       (dac_tx_ob),
        .s_axi_awaddr    (axil_awaddr),
        .s_axi_awvalid   (axil_awvalid),
        .s_axi_awready   (axil_awready),
        .s_axi_wdata     (axil_wdata),
        .s_axi_wstrb     (axil_wstrb),
        .s_axi_wvalid    (axil_wvalid),
        .s_axi_wready    (axil_wready),
        .s_axi_bresp     (axil_bresp),
        .s_axi_bvalid    (axil_bvalid),
        .s_axi_bready    (axil_bready),
        .s_axi_araddr    (axil_araddr),
        .s_axi_arvalid   (axil_arvalid),
        .s_axi_arready   (axil_arready),
        .s_axi_rdata     (axil_rdata),
        .s_axi_rresp     (axil_rresp),
        .s_axi_rvalid    (axil_rvalid),
        .s_axi_rready    (axil_rready),
        .irq_done        (irq_done),
        .meas_done_pulse (meas_done_pulse),
        .accum_ovf_mon   (accum_ovf_mon),
        .phase_inc_mon   (phase_inc_mon),
        .stim_gamma_mon  (stim_gamma_mon),
        .i_ref_mon       (i_ref_mon),
        .q_ref_mon       (q_ref_mon),
        .i_test_mon      (i_test_mon),
        .q_test_mon      (q_test_mon)
    );

    assign adc_ref_clk_o  = clk_65m;
    assign adc_test_clk_o = clk_65m;
    assign dac_clk_o      = clk_65m;
    assign leds           = led_ctrl ^ {hb_cnt[25], irq_f2p1, irq_done, eff_dma_en};

    (* keep *) PS7 ps7_i (
        .FCLKCLK               (fclk_unbuf),
        .FCLKRESETN            (fclk_resetn),
        .IRQF2P                ({18'b0, irq_f2p1, irq_done}),

        .MAXIGP0ARESETN        (gp0_aresetn),
        .MAXIGP0AWID           (gp0_awid),
        .MAXIGP0AWADDR         (gp0_awaddr),
        .MAXIGP0AWLEN          (gp0_awlen),
        .MAXIGP0AWBURST        (gp0_awburst),
        .MAXIGP0AWVALID        (gp0_awvalid),
        .MAXIGP0WDATA          (gp0_wdata),
        .MAXIGP0WSTRB          (gp0_wstrb),
        .MAXIGP0WLAST          (gp0_wlast),
        .MAXIGP0WVALID         (gp0_wvalid),
        .MAXIGP0BREADY         (gp0_bready),
        .MAXIGP0ARID           (gp0_arid),
        .MAXIGP0ARADDR         (gp0_araddr),
        .MAXIGP0ARLEN          (gp0_arlen),
        .MAXIGP0ARBURST        (gp0_arburst),
        .MAXIGP0ARVALID        (gp0_arvalid),
        .MAXIGP0RREADY         (gp0_rready),
        .MAXIGP0ACLK           (clk_65m),
        .MAXIGP0AWREADY        (gp0_awready),
        .MAXIGP0WREADY         (gp0_wready),
        .MAXIGP0BID            (gp0_bid),
        .MAXIGP0BRESP          (gp0_bresp),
        .MAXIGP0BVALID         (gp0_bvalid),
        .MAXIGP0ARREADY        (gp0_arready),
        .MAXIGP0RID            (gp0_rid),
        .MAXIGP0RDATA          (gp0_rdata),
        .MAXIGP0RRESP          (gp0_rresp),
        .MAXIGP0RLAST          (gp0_rlast),
        .MAXIGP0RVALID         (gp0_rvalid),

        .SAXIHP0ACLK           (clk_65m),
        .SAXIHP0ARESETN        (hp0_aresetn),
        .SAXIHP0ARADDR         (32'b0),
        .SAXIHP0ARBURST        (2'b01),
        .SAXIHP0ARCACHE        (4'b0),
        .SAXIHP0ARID           (6'b0),
        .SAXIHP0ARLEN          (4'b0),
        .SAXIHP0ARLOCK         (2'b0),
        .SAXIHP0ARPROT         (3'b0),
        .SAXIHP0ARQOS          (4'b0),
        .SAXIHP0ARSIZE         (2'b11),
        .SAXIHP0ARVALID        (1'b0),
        .SAXIHP0RREADY         (1'b1),
        .SAXIHP0RDISSUECAP1EN  (1'b0),
        .SAXIHP0WRISSUECAP1EN  (1'b0),
        .SAXIHP0AWADDR         (hp0_awaddr),
        .SAXIHP0AWBURST        (2'b01),
        .SAXIHP0AWCACHE        (4'b0011),
        .SAXIHP0AWID           (6'd0),
        .SAXIHP0AWLEN          (4'd7),
        .SAXIHP0AWLOCK         (2'b00),
        .SAXIHP0AWPROT         (3'b000),
        .SAXIHP0AWQOS          (4'b0000),
        .SAXIHP0AWSIZE         (2'b11),
        .SAXIHP0AWVALID        (hp0_awvalid),
        .SAXIHP0AWREADY        (hp0_awready),
        .SAXIHP0WID            (6'd0),
        .SAXIHP0WDATA          (hp0_wdata),
        .SAXIHP0WSTRB          (8'hFF),
        .SAXIHP0WLAST          (hp0_wlast),
        .SAXIHP0WVALID         (hp0_wvalid),
        .SAXIHP0WREADY         (hp0_wready),
        .SAXIHP0BID            (hp0_bid),
        .SAXIHP0BRESP          (hp0_bresp),
        .SAXIHP0BVALID         (hp0_bvalid),
        .SAXIHP0BREADY         (1'b1),

        .DDRARB(4'b0),
        .DMA0ACLK(1'b0),
        .DMA0DAREADY(1'b0),
        .DMA0DRLAST(1'b0),
        .DMA0DRTYPE(2'b0),
        .DMA0DRVALID(1'b0),
        .DMA1ACLK(1'b0),
        .DMA1DAREADY(1'b0),
        .DMA1DRLAST(1'b0),
        .DMA1DRTYPE(2'b0),
        .DMA1DRVALID(1'b0),
        .DMA2ACLK(1'b0),
        .DMA2DAREADY(1'b0),
        .DMA2DRLAST(1'b0),
        .DMA2DRTYPE(2'b0),
        .DMA2DRVALID(1'b0),
        .DMA3ACLK(1'b0),
        .DMA3DAREADY(1'b0),
        .DMA3DRLAST(1'b0),
        .DMA3DRTYPE(2'b0),
        .DMA3DRVALID(1'b0),
        .EMIOCAN0PHYRX(1'b0),
        .EMIOCAN1PHYRX(1'b0),
        .EMIOENET0EXTINTIN(1'b0),
        .EMIOENET0GMIICOL(1'b0),
        .EMIOENET0GMIICRS(1'b0),
        .EMIOENET0GMIIRXCLK(1'b0),
        .EMIOENET0GMIIRXD(8'b0),
        .EMIOENET0GMIIRXDV(1'b0),
        .EMIOENET0GMIIRXER(1'b0),
        .EMIOENET0GMIITXCLK(1'b0),
        .EMIOENET0MDIOI(1'b0),
        .EMIOENET1EXTINTIN(1'b0),
        .EMIOENET1GMIICOL(1'b0),
        .EMIOENET1GMIICRS(1'b0),
        .EMIOENET1GMIIRXCLK(1'b0),
        .EMIOENET1GMIIRXD(8'b0),
        .EMIOENET1GMIIRXDV(1'b0),
        .EMIOENET1GMIIRXER(1'b0),
        .EMIOENET1GMIITXCLK(1'b0),
        .EMIOENET1MDIOI(1'b0),
        .EMIOGPIOI(64'b0),
        .EMIOI2C0SCLI(1'b1),
        .EMIOI2C0SDAI(1'b1),
        .EMIOI2C1SCLI(1'b1),
        .EMIOI2C1SDAI(1'b1),
        .EMIOPJTAGTCK(1'b0),
        .EMIOPJTAGTDI(1'b0),
        .EMIOPJTAGTMS(1'b0),
        .EMIOSDIO0CDN(1'b0),
        .EMIOSDIO0CLKFB(1'b0),
        .EMIOSDIO0CMDI(1'b0),
        .EMIOSDIO0DATAI(4'b0),
        .EMIOSDIO0WP(1'b0),
        .EMIOSDIO1CDN(1'b0),
        .EMIOSDIO1CLKFB(1'b0),
        .EMIOSDIO1CMDI(1'b0),
        .EMIOSDIO1DATAI(4'b0),
        .EMIOSDIO1WP(1'b0),
        .EMIOSPI0MI(1'b0),
        .EMIOSPI0SCLKI(1'b0),
        .EMIOSPI0SI(1'b0),
        .EMIOSPI0SSIN(1'b1),
        .EMIOSPI1MI(1'b0),
        .EMIOSPI1SCLKI(1'b0),
        .EMIOSPI1SI(1'b0),
        .EMIOSPI1SSIN(1'b1),
        .EMIOSRAMINTIN(1'b0),
        .EMIOTRACECLK(1'b0),
        .EMIOTTC0CLKI(3'b0),
        .EMIOTTC1CLKI(3'b0),
        .EMIOUART0CTSN(1'b0),
        .EMIOUART0DCDN(1'b0),
        .EMIOUART0DSRN(1'b0),
        .EMIOUART0RIN(1'b0),
        .EMIOUART0RX(1'b1),
        .EMIOUART1CTSN(1'b0),
        .EMIOUART1DCDN(1'b0),
        .EMIOUART1DSRN(1'b0),
        .EMIOUART1RIN(1'b0),
        .EMIOUART1RX(1'b1),
        .EMIOUSB0VBUSPWRFAULT(1'b0),
        .EMIOUSB1VBUSPWRFAULT(1'b0),
        .EMIOWDTCLKI(1'b0),
        .EVENTEVENTI(1'b0),
        .FCLKCLKTRIGN(4'b0),
        .FPGAIDLEN(1'b0),
        .FTMDTRACEINATID(4'b0),
        .FTMDTRACEINCLOCK(1'b0),
        .FTMDTRACEINDATA(32'b0),
        .FTMDTRACEINVALID(1'b0),
        .FTMTF2PDEBUG(32'b0),
        .FTMTF2PTRIG(4'b0),
        .FTMTP2FTRIGACK(4'b0),
        .MAXIGP1ACLK(1'b0),
        .MAXIGP1ARREADY(1'b0),
        .MAXIGP1AWREADY(1'b0),
        .MAXIGP1BID(12'b0),
        .MAXIGP1BRESP(2'b0),
        .MAXIGP1BVALID(1'b0),
        .MAXIGP1RDATA(32'b0),
        .MAXIGP1RID(12'b0),
        .MAXIGP1RLAST(1'b0),
        .MAXIGP1RRESP(2'b0),
        .MAXIGP1RVALID(1'b0),
        .MAXIGP1WREADY(1'b0),
        .SAXIACPACLK(1'b0),
        .SAXIACPARADDR(32'b0),
        .SAXIACPARBURST(2'b0),
        .SAXIACPARCACHE(4'b0),
        .SAXIACPARID(3'b0),
        .SAXIACPARLEN(4'b0),
        .SAXIACPARLOCK(2'b0),
        .SAXIACPARPROT(3'b0),
        .SAXIACPARQOS(4'b0),
        .SAXIACPARSIZE(2'b0),
        .SAXIACPARUSER(5'b0),
        .SAXIACPARVALID(1'b0),
        .SAXIACPAWADDR(32'b0),
        .SAXIACPAWBURST(2'b0),
        .SAXIACPAWCACHE(4'b0),
        .SAXIACPAWID(3'b0),
        .SAXIACPAWLEN(4'b0),
        .SAXIACPAWLOCK(2'b0),
        .SAXIACPAWPROT(3'b0),
        .SAXIACPAWQOS(4'b0),
        .SAXIACPAWSIZE(2'b0),
        .SAXIACPAWUSER(5'b0),
        .SAXIACPAWVALID(1'b0),
        .SAXIACPBREADY(1'b0),
        .SAXIACPRREADY(1'b0),
        .SAXIACPWDATA(64'b0),
        .SAXIACPWID(3'b0),
        .SAXIACPWLAST(1'b0),
        .SAXIACPWSTRB(8'b0),
        .SAXIACPWVALID(1'b0),
        .SAXIGP0ACLK(1'b0),
        .SAXIGP0ARADDR(32'b0),
        .SAXIGP0ARBURST(2'b0),
        .SAXIGP0ARCACHE(4'b0),
        .SAXIGP0ARID(6'b0),
        .SAXIGP0ARLEN(4'b0),
        .SAXIGP0ARLOCK(2'b0),
        .SAXIGP0ARPROT(3'b0),
        .SAXIGP0ARQOS(4'b0),
        .SAXIGP0ARSIZE(2'b0),
        .SAXIGP0ARVALID(1'b0),
        .SAXIGP0AWADDR(32'b0),
        .SAXIGP0AWBURST(2'b0),
        .SAXIGP0AWCACHE(4'b0),
        .SAXIGP0AWID(6'b0),
        .SAXIGP0AWLEN(4'b0),
        .SAXIGP0AWLOCK(2'b0),
        .SAXIGP0AWPROT(3'b0),
        .SAXIGP0AWQOS(4'b0),
        .SAXIGP0AWSIZE(2'b0),
        .SAXIGP0AWVALID(1'b0),
        .SAXIGP0BREADY(1'b0),
        .SAXIGP0RREADY(1'b0),
        .SAXIGP0WDATA(32'b0),
        .SAXIGP0WID(6'b0),
        .SAXIGP0WLAST(1'b0),
        .SAXIGP0WSTRB(4'b0),
        .SAXIGP0WVALID(1'b0),
        .SAXIGP1ACLK(1'b0),
        .SAXIGP1ARADDR(32'b0),
        .SAXIGP1ARBURST(2'b0),
        .SAXIGP1ARCACHE(4'b0),
        .SAXIGP1ARID(6'b0),
        .SAXIGP1ARLEN(4'b0),
        .SAXIGP1ARLOCK(2'b0),
        .SAXIGP1ARPROT(3'b0),
        .SAXIGP1ARQOS(4'b0),
        .SAXIGP1ARSIZE(2'b0),
        .SAXIGP1ARVALID(1'b0),
        .SAXIGP1AWADDR(32'b0),
        .SAXIGP1AWBURST(2'b0),
        .SAXIGP1AWCACHE(4'b0),
        .SAXIGP1AWID(6'b0),
        .SAXIGP1AWLEN(4'b0),
        .SAXIGP1AWLOCK(2'b0),
        .SAXIGP1AWPROT(3'b0),
        .SAXIGP1AWQOS(4'b0),
        .SAXIGP1AWSIZE(2'b0),
        .SAXIGP1AWVALID(1'b0),
        .SAXIGP1BREADY(1'b0),
        .SAXIGP1RREADY(1'b0),
        .SAXIGP1WDATA(32'b0),
        .SAXIGP1WID(6'b0),
        .SAXIGP1WLAST(1'b0),
        .SAXIGP1WSTRB(4'b0),
        .SAXIGP1WVALID(1'b0),
        .SAXIHP1ACLK(1'b0),
        .SAXIHP1ARADDR(32'b0),
        .SAXIHP1ARBURST(2'b0),
        .SAXIHP1ARCACHE(4'b0),
        .SAXIHP1ARID(6'b0),
        .SAXIHP1ARLEN(4'b0),
        .SAXIHP1ARLOCK(2'b0),
        .SAXIHP1ARPROT(3'b0),
        .SAXIHP1ARQOS(4'b0),
        .SAXIHP1ARSIZE(2'b0),
        .SAXIHP1ARVALID(1'b0),
        .SAXIHP1AWADDR(32'b0),
        .SAXIHP1AWBURST(2'b0),
        .SAXIHP1AWCACHE(4'b0),
        .SAXIHP1AWID(6'b0),
        .SAXIHP1AWLEN(4'b0),
        .SAXIHP1AWLOCK(2'b0),
        .SAXIHP1AWPROT(3'b0),
        .SAXIHP1AWQOS(4'b0),
        .SAXIHP1AWSIZE(2'b0),
        .SAXIHP1AWVALID(1'b0),
        .SAXIHP1BREADY(1'b0),
        .SAXIHP1RDISSUECAP1EN(1'b0),
        .SAXIHP1RREADY(1'b0),
        .SAXIHP1WDATA(64'b0),
        .SAXIHP1WID(6'b0),
        .SAXIHP1WLAST(1'b0),
        .SAXIHP1WRISSUECAP1EN(1'b0),
        .SAXIHP1WSTRB(8'b0),
        .SAXIHP1WVALID(1'b0),
        .SAXIHP2ACLK(1'b0),
        .SAXIHP2ARADDR(32'b0),
        .SAXIHP2ARBURST(2'b0),
        .SAXIHP2ARCACHE(4'b0),
        .SAXIHP2ARID(6'b0),
        .SAXIHP2ARLEN(4'b0),
        .SAXIHP2ARLOCK(2'b0),
        .SAXIHP2ARPROT(3'b0),
        .SAXIHP2ARQOS(4'b0),
        .SAXIHP2ARSIZE(2'b0),
        .SAXIHP2ARVALID(1'b0),
        .SAXIHP2AWADDR(32'b0),
        .SAXIHP2AWBURST(2'b0),
        .SAXIHP2AWCACHE(4'b0),
        .SAXIHP2AWID(6'b0),
        .SAXIHP2AWLEN(4'b0),
        .SAXIHP2AWLOCK(2'b0),
        .SAXIHP2AWPROT(3'b0),
        .SAXIHP2AWQOS(4'b0),
        .SAXIHP2AWSIZE(2'b0),
        .SAXIHP2AWVALID(1'b0),
        .SAXIHP2BREADY(1'b0),
        .SAXIHP2RDISSUECAP1EN(1'b0),
        .SAXIHP2RREADY(1'b0),
        .SAXIHP2WDATA(64'b0),
        .SAXIHP2WID(6'b0),
        .SAXIHP2WLAST(1'b0),
        .SAXIHP2WRISSUECAP1EN(1'b0),
        .SAXIHP2WSTRB(8'b0),
        .SAXIHP2WVALID(1'b0),
        .SAXIHP3ACLK(1'b0),
        .SAXIHP3ARADDR(32'b0),
        .SAXIHP3ARBURST(2'b0),
        .SAXIHP3ARCACHE(4'b0),
        .SAXIHP3ARID(6'b0),
        .SAXIHP3ARLEN(4'b0),
        .SAXIHP3ARLOCK(2'b0),
        .SAXIHP3ARPROT(3'b0),
        .SAXIHP3ARQOS(4'b0),
        .SAXIHP3ARSIZE(2'b0),
        .SAXIHP3ARVALID(1'b0),
        .SAXIHP3AWADDR(32'b0),
        .SAXIHP3AWBURST(2'b0),
        .SAXIHP3AWCACHE(4'b0),
        .SAXIHP3AWID(6'b0),
        .SAXIHP3AWLEN(4'b0),
        .SAXIHP3AWLOCK(2'b0),
        .SAXIHP3AWPROT(3'b0),
        .SAXIHP3AWQOS(4'b0),
        .SAXIHP3AWSIZE(2'b0),
        .SAXIHP3AWVALID(1'b0),
        .SAXIHP3BREADY(1'b0),
        .SAXIHP3RDISSUECAP1EN(1'b0),
        .SAXIHP3RREADY(1'b0),
        .SAXIHP3WDATA(64'b0),
        .SAXIHP3WID(6'b0),
        .SAXIHP3WLAST(1'b0),
        .SAXIHP3WRISSUECAP1EN(1'b0),
        .SAXIHP3WSTRB(8'b0),
        .SAXIHP3WVALID(1'b0)
    );

    wire _unused_ps7 = &{1'b0, fclk_unbuf[3:2], fclk_unbuf[0], fclk_resetn[3:2], fclk_resetn[0],
                         hp0_bid, unused_rate_div};

endmodule

`default_nettype wire
