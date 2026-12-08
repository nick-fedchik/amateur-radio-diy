// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

/*
 * Zynq-7000 M_AXI_GP0 "SDR1" Control, Q5.27 IEEE-1588 PHC & Indirect AXI4-Lite Gateway
 *
 * Implements the exact register ABI of Linux 7.3.7 PREEMPT_RT driver `pynq-sdr-ring.ko`
 * (`compatible = "openxc7,pynq-z1-sdr-ring-1.0"`, `SDR_REG_ID = 0x53445231`):
 *   0x00 SDR_REG_ID            : 32'h5344_5231 ("SDR1")
 *   0x04 SDR_REG_CTRL          : [0]=dma_enable, [1]=dma_oneshot, [2]=soft_reset (when !dma_enable), [7:4]=led_ctrl
 *   0x08 SDR_REG_STATUS        : {SUBCORE_ID16, app_status8, 3'b000, dma_err_in, last_bresp_in, dma_done_in, dma_busy}
 *   0x0C SDR_REG_CLK_COUNT     : Free-running 65.000 MHz cycle counter
 *   0x10 SDR_REG_RING_BASE     : Hardware-clamped 32 MiB carveout base (0x1C00_0000 .. 0x1DFF_E000)
 *   0x14 SDR_REG_RING_MASK     : Hardware-clamped 32 MiB byte mask
 *   0x18 SDR_REG_IRQ_EN        : 7-bit IRQ enable mask
 *   0x1C SDR_REG_IRQ_STAT      : 7-bit W1C IRQ status -> drives PS7 IRQF2P[1] (GIC SPI 30)
 *   0x20 SDR_REG_IRQ_TRIG      : W bit[31]=0 -> SW_TRIG (wdata[6:0]);
 *                                W bit[31:30]=2'b10 -> AXI4-Lite READ  from child wdata[5:0] into app_rdata_q;
 *                                W bit[31:30]=2'b11 -> AXI4-Lite WRITE app_wdata_q to child wdata[5:0];
 *                                R -> app_rdata_q (32-bit child AXI4-Lite readback)
 *   0x24 SDR_REG_TARGET_BURSTS : Frame/burst IRQ stride
 *   0x28 SDR_REG_WR_OFFSET     : Current DMA byte offset in sdr_dma_ring
 *   0x2C SDR_REG_BURST_COUNT   : Monotonic completed DMA burst/frame counter
 *   0x30 SDR_REG_RATE_DIV      : Pacing divider & staging register `app_wdata_q` for indirect child writes
 *   0x34 SDR_REG_PTP_NS_LO     : Q5.27 PHC nanoseconds [31:0] (read latches [63:32] into shadow)
 *   0x38 SDR_REG_PTP_NS_HI     : Q5.27 PHC nanoseconds [63:32] (32-bit write atomically loads {HI, LO})
 *   0x3C SDR_REG_PTP_ADDEND    : Q5.27 phase increment (default 0x7B13_B13B = 15 + 5/13 ns @ 65 MHz)
 */
module pynq_sdr_ring_ctrl_bridge #(
    parameter integer ID_WIDTH     = 12,
    parameter [15:0]  SUBCORE_ID16 = 16'h4444
) (
    input  wire                aclk,
    input  wire                aresetn,

    // Zynq PS7 M_AXI_GP0 AXI3 Slave Interface (0x4000_0000 .. 0x4000_0FFF)
    input  wire [ID_WIDTH-1:0] s_axi_awid,
    input  wire [31:0]         s_axi_awaddr,
    input  wire [3:0]          s_axi_awlen,
    input  wire [1:0]          s_axi_awburst,
    input  wire                s_axi_awvalid,
    output reg                 s_axi_awready,

    input  wire [31:0]         s_axi_wdata,
    input  wire [3:0]          s_axi_wstrb,
    input  wire                s_axi_wlast,
    input  wire                s_axi_wvalid,
    output reg                 s_axi_wready,

    output reg  [ID_WIDTH-1:0] s_axi_bid,
    output reg  [1:0]          s_axi_bresp,
    output reg                 s_axi_bvalid,
    input  wire                s_axi_bready,

    input  wire [ID_WIDTH-1:0] s_axi_arid,
    input  wire [31:0]         s_axi_araddr,
    input  wire [3:0]          s_axi_arlen,
    input  wire [1:0]          s_axi_arburst,
    input  wire                s_axi_arvalid,
    output reg                 s_axi_arready,

    output reg  [ID_WIDTH-1:0] s_axi_rid,
    output reg  [31:0]         s_axi_rdata,
    output reg  [1:0]          s_axi_rresp,
    output reg                 s_axi_rlast,
    output reg                 s_axi_rvalid,
    input  wire                s_axi_rready,

    // Exported Ring DMA & PHC Control/Telemetry Signals
    output reg                 dma_enable_out,
    output reg                 dma_oneshot_out,
    output reg                 soft_reset_pulse,
    output reg  [3:0]          led_ctrl_out,
    output wire [31:0]         safe_ring_base_out,
    output wire [31:0]         safe_ring_mask_out,
    output reg  [31:0]         target_bursts_out,
    output reg  [31:0]         rate_div_out,
    output wire [63:0]         phc_ns_out,

    input  wire                dma_inflight_in,
    input  wire                dma_done_in,
    input  wire [1:0]          last_bresp_in,
    input  wire                dma_err_in,
    input  wire [7:0]          app_status_in,
    input  wire [31:0]         wr_offset_in,
    input  wire [31:0]         burst_count_in,
    input  wire                ev_block_done_in,
    input  wire                ev_dma_err_in,
    output reg                 irq_f2p1_out,

    // Downstream Child AXI4-Lite Master Interface (64-byte register window)
    output reg  [5:0]          m_axil_awaddr,
    output reg                 m_axil_awvalid,
    input  wire                m_axil_awready,
    output reg  [31:0]         m_axil_wdata,
    output reg  [3:0]          m_axil_wstrb,
    output reg                 m_axil_wvalid,
    input  wire                m_axil_wready,
    input  wire [1:0]          m_axil_bresp,
    input  wire                m_axil_bvalid,
    output reg                 m_axil_bready,

    output reg  [5:0]          m_axil_araddr,
    output reg                 m_axil_arvalid,
    input  wire                m_axil_arready,
    input  wire [31:0]         m_axil_rdata,
    input  wire [1:0]          m_axil_rresp,
    input  wire                m_axil_rvalid,
    output reg                 m_axil_rready
);
    localparam [1:0]  AXI_OKAY           = 2'b00;
    localparam [1:0]  AXI_DECERR         = 2'b11;
    localparam [31:0] DEFAULT_PTP_ADDEND = 32'h7B13_B13B;

    reg [31:0] clk_counter   = 32'd0;
    reg [31:0] ring_base_reg = 32'h1C00_0000;
    reg [31:0] ring_mask_reg = 32'h01FF_FF80;
    reg [6:0]  irq_en_reg    = 7'd0;
    reg [6:0]  irq_stat_reg  = 7'd0;
    reg [31:0] app_wdata_q   = 32'd0;
    reg [31:0] app_rdata_q   = 32'd0;

    // 64-bit IEEE-1588 Q5.27 PHC accumulator
    reg [63:0] ptp_ns        = 64'd0;
    reg [26:0] ptp_subns     = 27'd0;
    reg [31:0] ptp_addend    = DEFAULT_PTP_ADDEND;
    reg [31:0] ptp_hi_shadow = 32'd0;
    reg [31:0] ptp_set_lo    = 32'd0;
    reg        ptp_load_req  = 1'b0;
    reg [31:0] ptp_load_hi   = 32'd0;

    wire [32:0] ptp_sum = {6'd0, ptp_subns} + {1'b0, ptp_addend};
    assign phc_ns_out = ptp_ns;

    // Hardware-enforced 32 MiB carveout clamp (0x1C00_0000 .. 0x1DFF_E000, 8 KiB slot aligned)
    assign safe_ring_base_out = 32'h1C00_0000 | (ring_base_reg & 32'h01FF_E000);
    assign safe_ring_mask_out = ring_mask_reg & 32'h01FF_FF80;

    wire dma_busy = dma_inflight_in || (dma_enable_out && !(dma_oneshot_out && dma_done_in));

    function [31:0] apply_wstrb(
        input [31:0] cur_val,
        input [31:0] new_val,
        input [3:0]  strb
    );
        begin
            apply_wstrb[ 7: 0] = strb[0] ? new_val[ 7: 0] : cur_val[ 7: 0];
            apply_wstrb[15: 8] = strb[1] ? new_val[15: 8] : cur_val[15: 8];
            apply_wstrb[23:16] = strb[2] ? new_val[23:16] : cur_val[23:16];
            apply_wstrb[31:24] = strb[3] ? new_val[31:24] : cur_val[31:24];
        end
    endfunction

    function [31:0] read_reg_mux(input [3:0] word_idx);
        begin
            case (word_idx)
                4'h0: read_reg_mux = 32'h5344_5231; // "SDR1"
                4'h1: read_reg_mux = {24'd0, led_ctrl_out, 2'b00, dma_oneshot_out, dma_enable_out};
                4'h2: read_reg_mux = {SUBCORE_ID16, app_status_in,
                                      3'b000, dma_err_in, last_bresp_in, dma_done_in, dma_busy};
                4'h3: read_reg_mux = clk_counter;
                4'h4: read_reg_mux = safe_ring_base_out;
                4'h5: read_reg_mux = safe_ring_mask_out;
                4'h6: read_reg_mux = {25'd0, irq_en_reg};
                4'h7: read_reg_mux = {25'd0, irq_stat_reg};
                4'h8: read_reg_mux = app_rdata_q;
                4'h9: read_reg_mux = target_bursts_out;
                4'hA: read_reg_mux = wr_offset_in;
                4'hB: read_reg_mux = burst_count_in;
                4'hC: read_reg_mux = rate_div_out;
                4'hD: read_reg_mux = ptp_ns[31:0];
                4'hE: read_reg_mux = ptp_hi_shadow;
                4'hF: read_reg_mux = ptp_addend;
            endcase
        end
    endfunction

    // Indirect Child AXI4-Lite Transaction State Machine (holds GP0 BVALID until child completes)
    localparam [1:0] GW_IDLE = 2'd0,
                     GW_WR   = 2'd1,
                     GW_RD   = 2'd2;
    reg [1:0] gw_state     = GW_IDLE;
    reg [7:0] gw_guard_cnt = 8'd0;
    reg       b_pending_gw = 1'b0;

    // M_AXI_GP0 AXI3 Write/Read FSM
    reg [ID_WIDTH-1:0] aw_id_q     = {ID_WIDTH{1'b0}};
    reg [31:0]         aw_addr_q   = 32'd0;
    reg [1:0]          aw_burst_q  = 2'b01;
    reg [1:0]          b_resp_q    = AXI_OKAY;

    reg                r_active    = 1'b0;
    reg [3:0]          r_beats_rem = 4'd0;
    reg [31:0]         r_addr_q    = 32'd0;
    reg [1:0]          r_burst_q   = 2'b01;
    reg [3:0]          r_len_q     = 4'd0;

    wire [31:0] r_wrap_mask = {26'd0, r_len_q, 2'b00};
    wire [31:0] w_eff_addr  = (s_axi_awvalid && s_axi_awready) ? s_axi_awaddr  : aw_addr_q;
    wire [1:0]  w_eff_brst  = (s_axi_awvalid && s_axi_awready) ? s_axi_awburst : aw_burst_q;
    wire        w_in_range  = (w_eff_addr[31:12] == 20'h40000);
    wire        r_in_range  = (s_axi_araddr[31:12] == 20'h40000);
    wire        r_nxt_ok    = (r_addr_q[31:12] == 20'h40000);

    wire [31:0] r_next_addr =
        (r_burst_q == 2'b00) ? r_addr_q :
        (r_burst_q == 2'b10) ? ((r_addr_q & ~r_wrap_mask) | ((r_addr_q + 32'd4) & r_wrap_mask)) :
                               (r_addr_q + 32'd4);

    wire _unused_ok = &{1'b0, s_axi_awlen, w_eff_addr[11:6], w_eff_addr[1:0],
                        s_axi_araddr[11:6], s_axi_araddr[1:0], r_addr_q[11:6], r_addr_q[1:0],
                        m_axil_bresp, m_axil_rresp};

    wire       w_fire         = s_axi_wvalid && s_axi_wready && w_in_range;
    wire       w_is_reg7      = w_fire && (w_eff_addr[5:2] == 4'h7) && s_axi_wstrb[0];
    wire       w_is_reg8      = w_fire && (w_eff_addr[5:2] == 4'h8);
    wire       w_is_gw_cmd    = w_is_reg8 && (&s_axi_wstrb) && s_axi_wdata[31];
    wire       launch_gw_wr   = w_is_gw_cmd &&  s_axi_wdata[30];
    wire       launch_gw_rd   = w_is_gw_cmd && !s_axi_wdata[30];
    wire [5:0] launch_gw_addr = {s_axi_wdata[5:2], 2'b00};
    wire       w_is_irq_set   = w_is_reg8 && !((&s_axi_wstrb) && s_axi_wdata[31]) && s_axi_wstrb[0];
    wire [6:0] irq_after_clr  = w_is_reg7    ? (irq_stat_reg & ~s_axi_wdata[6:0]) : irq_stat_reg;
    wire [6:0] irq_after_set  = w_is_irq_set ? (irq_after_clr | s_axi_wdata[6:0]) : irq_after_clr;
    wire [6:0] next_irq_stat  = irq_after_set | {5'd0, ev_dma_err_in, ev_block_done_in};

    always @(posedge aclk) begin
        soft_reset_pulse <= 1'b0;
        ptp_load_req     <= 1'b0;

        if (!aresetn) begin
            clk_counter       <= 32'd0;
            dma_enable_out    <= 1'b0;
            dma_oneshot_out   <= 1'b0;
            led_ctrl_out      <= 4'h0;
            ring_base_reg     <= 32'h1C00_0000;
            ring_mask_reg     <= 32'h01FF_FF80;
            irq_en_reg        <= 7'd0;
            irq_stat_reg      <= 7'd0;
            target_bursts_out <= 32'd8;
            rate_div_out      <= 32'd0;
            app_wdata_q       <= 32'd0;
            app_rdata_q       <= 32'd0;

            ptp_ns            <= 64'd0;
            ptp_subns         <= 27'd0;
            ptp_addend        <= DEFAULT_PTP_ADDEND;
            ptp_hi_shadow     <= 32'd0;
            ptp_set_lo        <= 32'd0;
            irq_f2p1_out      <= 1'b0;

            s_axi_awready     <= 1'b1;
            s_axi_wready      <= 1'b0;
            s_axi_bvalid      <= 1'b0;
            s_axi_bresp       <= AXI_OKAY;
            s_axi_bid         <= {ID_WIDTH{1'b0}};
            b_pending_gw      <= 1'b0;
            b_resp_q          <= AXI_OKAY;

            r_active          <= 1'b0;
            s_axi_arready     <= 1'b1;
            s_axi_rvalid      <= 1'b0;
            s_axi_rlast       <= 1'b0;
            s_axi_rresp       <= AXI_OKAY;
            s_axi_rdata       <= 32'd0;
            s_axi_rid         <= {ID_WIDTH{1'b0}};

            gw_state          <= GW_IDLE;
            gw_guard_cnt      <= 8'd0;
            m_axil_awaddr     <= 6'd0;
            m_axil_awvalid    <= 1'b0;
            m_axil_wdata      <= 32'd0;
            m_axil_wstrb      <= 4'hF;
            m_axil_wvalid     <= 1'b0;
            m_axil_bready     <= 1'b0;
            m_axil_araddr     <= 6'd0;
            m_axil_arvalid    <= 1'b0;
            m_axil_rready     <= 1'b0;
        end else begin
            clk_counter <= clk_counter + 32'd1;

            if (ptp_load_req) begin
                ptp_ns    <= {ptp_load_hi, ptp_set_lo};
                ptp_subns <= 27'd0;
            end else begin
                ptp_subns <= ptp_sum[26:0];
                ptp_ns    <= ptp_ns + {58'd0, ptp_sum[32:27]};
            end

            if (s_axi_awvalid && s_axi_awready) begin
                aw_id_q       <= s_axi_awid;
                aw_addr_q     <= s_axi_awaddr;
                aw_burst_q    <= s_axi_awburst;
                s_axi_awready <= 1'b0;
                s_axi_wready  <= 1'b1;
            end

            if (s_axi_wvalid && s_axi_wready) begin
                if (w_in_range) begin
                    case (w_eff_addr[5:2])
                        4'h1: begin
                            if (s_axi_wstrb[0]) begin
                                dma_enable_out  <= s_axi_wdata[0];
                                dma_oneshot_out <= s_axi_wdata[1];
                                if (s_axi_wdata[2] && !s_axi_wdata[0])
                                    soft_reset_pulse <= 1'b1;
                                led_ctrl_out    <= s_axi_wdata[7:4];
                            end
                        end
                        4'h4: ring_base_reg     <= apply_wstrb(ring_base_reg, s_axi_wdata, s_axi_wstrb);
                        4'h5: ring_mask_reg     <= apply_wstrb(ring_mask_reg, s_axi_wdata, s_axi_wstrb);
                        4'h6: if (s_axi_wstrb[0]) irq_en_reg <= s_axi_wdata[6:0];
                        4'h9: target_bursts_out <= apply_wstrb(target_bursts_out, s_axi_wdata, s_axi_wstrb);
                        4'hC: begin
                            rate_div_out <= apply_wstrb(rate_div_out, s_axi_wdata, s_axi_wstrb);
                            app_wdata_q  <= apply_wstrb(app_wdata_q,  s_axi_wdata, s_axi_wstrb);
                        end
                        4'hD: ptp_set_lo        <= apply_wstrb(ptp_set_lo, s_axi_wdata, s_axi_wstrb);
                        4'hE: begin
                            if (&s_axi_wstrb) begin
                                ptp_load_hi  <= s_axi_wdata;
                                ptp_load_req <= 1'b1;
                            end
                        end
                        4'hF: ptp_addend        <= apply_wstrb(ptp_addend, s_axi_wdata, s_axi_wstrb);
                        default: ;
                    endcase
                end

                if (w_eff_brst != 2'b00)
                    aw_addr_q <= w_eff_addr + 32'd4;

                if (s_axi_wlast) begin
                    s_axi_wready <= 1'b0;
                    s_axi_bid    <= (s_axi_awvalid && s_axi_awready) ? s_axi_awid : aw_id_q;
                    if (launch_gw_wr || launch_gw_rd) begin
                        b_pending_gw <= 1'b1;
                        b_resp_q     <= AXI_OKAY;
                    end else begin
                        s_axi_bresp  <= w_in_range ? AXI_OKAY : AXI_DECERR;
                        s_axi_bvalid <= 1'b1;
                    end
                end
            end

            // Downstream AXI4-Lite Gateway Master FSM
            case (gw_state)
                GW_IDLE: begin
                    if (launch_gw_wr) begin
                        m_axil_awaddr  <= launch_gw_addr;
                        m_axil_awvalid <= 1'b1;
                        m_axil_wdata   <= app_wdata_q;
                        m_axil_wstrb   <= 4'hF;
                        m_axil_wvalid  <= 1'b1;
                        m_axil_bready  <= 1'b1;
                        gw_guard_cnt   <= 8'd255;
                        gw_state       <= GW_WR;
                    end else if (launch_gw_rd) begin
                        m_axil_araddr  <= launch_gw_addr;
                        m_axil_arvalid <= 1'b1;
                        m_axil_rready  <= 1'b1;
                        gw_guard_cnt   <= 8'd255;
                        gw_state       <= GW_RD;
                    end
                end

                GW_WR: begin
                    if (m_axil_awvalid && m_axil_awready)
                        m_axil_awvalid <= 1'b0;
                    if (m_axil_wvalid && m_axil_wready)
                        m_axil_wvalid <= 1'b0;
                    if ((m_axil_bvalid && m_axil_bready) || (gw_guard_cnt == 8'd0)) begin
                        m_axil_awvalid <= 1'b0;
                        m_axil_wvalid  <= 1'b0;
                        m_axil_bready  <= 1'b0;
                        gw_state       <= GW_IDLE;
                        if (b_pending_gw) begin
                            b_pending_gw <= 1'b0;
                            s_axi_bresp  <= b_resp_q;
                            s_axi_bvalid <= 1'b1;
                        end
                    end else begin
                        gw_guard_cnt <= gw_guard_cnt - 8'd1;
                    end
                end

                GW_RD: begin
                    if (m_axil_arvalid && m_axil_arready)
                        m_axil_arvalid <= 1'b0;
                    if ((m_axil_rvalid && m_axil_rready) || (gw_guard_cnt == 8'd0)) begin
                        if (m_axil_rvalid && m_axil_rready)
                            app_rdata_q <= m_axil_rdata;
                        m_axil_arvalid <= 1'b0;
                        m_axil_rready  <= 1'b0;
                        gw_state       <= GW_IDLE;
                        if (b_pending_gw) begin
                            b_pending_gw <= 1'b0;
                            s_axi_bresp  <= b_resp_q;
                            s_axi_bvalid <= 1'b1;
                        end
                    end else begin
                        gw_guard_cnt <= gw_guard_cnt - 8'd1;
                    end
                end

                default: gw_state <= GW_IDLE;
            endcase

            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid  <= 1'b0;
                s_axi_awready <= 1'b1;
            end

            irq_stat_reg <= next_irq_stat;
            irq_f2p1_out <= |(next_irq_stat & irq_en_reg);

            // AXI3 Read Channel (atomic latch of ptp_hi_shadow when reading 0x34)
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rid     <= s_axi_arid;
                s_axi_rdata   <= r_in_range ? read_reg_mux(s_axi_araddr[5:2]) : 32'd0;
                if (r_in_range && s_axi_araddr[5:2] == 4'hD)
                    ptp_hi_shadow <= ptp_ns[63:32];
                s_axi_rresp   <= r_in_range ? AXI_OKAY : AXI_DECERR;
                s_axi_rlast   <= (s_axi_arlen == 4'd0);
                s_axi_rvalid  <= 1'b1;
                r_len_q       <= s_axi_arlen;
                r_burst_q     <= s_axi_arburst;
                r_beats_rem   <= s_axi_arlen;
                r_addr_q      <= (s_axi_arburst == 2'b00) ? s_axi_araddr : (s_axi_araddr + 32'd4);
                r_active      <= (s_axi_arlen != 4'd0);
            end else if (s_axi_rvalid && s_axi_rready) begin
                if (r_active) begin
                    s_axi_rdata <= r_nxt_ok ? read_reg_mux(r_addr_q[5:2]) : 32'd0;
                    if (r_nxt_ok && r_addr_q[5:2] == 4'hD)
                        ptp_hi_shadow <= ptp_ns[63:32];
                    s_axi_rresp <= r_nxt_ok ? AXI_OKAY : AXI_DECERR;
                    s_axi_rlast <= (r_beats_rem == 4'd1);
                    r_addr_q    <= r_next_addr;
                    r_beats_rem <= r_beats_rem - 4'd1;
                    if (r_beats_rem == 4'd1)
                        r_active <= 1'b0;
                end else begin
                    s_axi_rvalid  <= 1'b0;
                    s_axi_rlast   <= 1'b0;
                    s_axi_arready <= 1'b1;
                end
            end
        end
    end
endmodule

`default_nettype wire
