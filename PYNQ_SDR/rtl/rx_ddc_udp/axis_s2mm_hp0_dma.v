`timescale 1ns / 1ps
`default_nettype none

// Lightweight AXI4-Stream (32-bit, 4112-byte frames) -> Zynq PS7 S_AXI_HP0 (64-bit AXI3) S2MM DMA.
// Writes each 4112-byte frame as 257 two-beat 64-bit bursts (257 * 16 B = 4112 B) into a ring of
// 8192-byte slots in DDR3 RAM, guaranteeing zero 4 KiB AXI boundary crossings.
module axis_s2mm_hp0_dma (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        dma_en,
    input  wire [31:0] ring_base_addr, // Must be 8192-byte aligned (bits [12:0] == 0)
    input  wire [11:0] ring_slot_mask, // Up to 12'hFFF for 4096 slots * 8192 B = 32 MiB ring
    output reg  [31:0] wr_frame_cnt,   // Monotonic count of completed frames in DDR3
    output wire [31:0] wr_byte_offset, // Current byte offset inside sdr_dma_ring
    output wire        dma_inflight,   // High while AXI burst or partial frame is active
    output reg   [1:0] last_bresp,     // Most recent S_AXI_HP0 BRESP
    output reg         frame_irq_pulse,
    output reg         axi_bresp_err,  // Sticky AXI write response error indicator

    // AXI4-Stream slave input (32-bit)
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,

    // Zynq PS7 S_AXI_HP0 Master Write Channel (64-bit AXI3)
    output wire  [5:0] m_axi_awid,
    output reg  [31:0] m_axi_awaddr,
    output wire  [3:0] m_axi_awlen,
    output wire  [1:0] m_axi_awsize,
    output wire  [1:0] m_axi_awburst,
    output wire  [1:0] m_axi_awlock,
    output wire  [3:0] m_axi_awcache,
    output wire  [2:0] m_axi_awprot,
    output wire  [3:0] m_axi_awqos,
    output reg         m_axi_awvalid,
    input  wire        m_axi_awready,

    output wire  [5:0] m_axi_wid,
    output reg  [63:0] m_axi_wdata,
    output wire  [7:0] m_axi_wstrb,
    output reg         m_axi_wlast,
    output reg         m_axi_wvalid,
    input  wire        m_axi_wready,

    input  wire  [5:0] m_axi_bid,
    input  wire  [1:0] m_axi_bresp,
    input  wire        m_axi_bvalid,
    output wire        m_axi_bready
);
    assign m_axi_awid    = 6'd0;
    assign m_axi_awlen   = 4'd1;   // 2 beats * 8 bytes = 16 bytes per burst
    assign m_axi_awsize  = 2'b11;  // 8 bytes (64-bit)
    assign m_axi_awburst = 2'b01;  // INCR
    assign m_axi_awlock  = 2'b00;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awprot  = 3'b000;
    assign m_axi_awqos   = 4'b0000;
    assign m_axi_wid     = 6'd0;
    assign m_axi_wstrb   = 8'hFF;
    assign m_axi_bready  = 1'b1;

    localparam [1:0] ST_COLLECT = 2'd0,
                     ST_BURST0  = 2'd1,
                     ST_BURST1  = 2'd2,
                     ST_WAIT_B  = 2'd3;

    reg  [1:0] state;
    reg  [1:0] sub_cnt;
    reg [31:0] w0, w1, w2;
    reg [63:0] beat1;
    reg        pkt_end_pending;
    reg [12:0] byte_in_slot;
    reg        need_tlast_sync;
    reg [11:0] quiesce_idle_cnt;

    wire [11:0] slot_idx  = wr_frame_cnt[11:0] & ring_slot_mask;
    wire [31:0] slot_base = {ring_base_addr[31:13], 13'd0} + {7'd0, slot_idx, 13'd0};

    assign wr_byte_offset = {7'd0, slot_idx, 13'd0} + {19'd0, byte_in_slot};
    assign dma_inflight   = (state != ST_COLLECT) || (byte_in_slot != 13'd0) || (sub_cnt != 2'd0);

    // Accept stream words in ST_COLLECT when dma_en=1 OR while finishing an already-started frame
    wire active_collect = (state == ST_COLLECT) && (dma_en || (byte_in_slot != 13'd0) || (sub_cnt != 2'd0));
    assign s_axis_tready = active_collect;

    wire _unused_ok = &{1'b0, ring_base_addr[12:0], m_axi_bid};

    always @(posedge clk) begin
        if (!rst_n) begin
            state            <= ST_COLLECT;
            sub_cnt          <= 2'd0;
            w0               <= 32'd0;
            w1               <= 32'd0;
            w2               <= 32'd0;
            beat1            <= 64'd0;
            pkt_end_pending  <= 1'b0;
            byte_in_slot     <= 13'd0;
            need_tlast_sync  <= 1'b0;
            quiesce_idle_cnt <= 12'd0;
            wr_frame_cnt     <= 32'd0;
            last_bresp       <= 2'b00;
            frame_irq_pulse  <= 1'b0;
            axi_bresp_err    <= 1'b0;
            m_axi_awaddr     <= 32'd0;
            m_axi_awvalid    <= 1'b0;
            m_axi_wdata      <= 64'd0;
            m_axi_wlast      <= 1'b0;
            m_axi_wvalid     <= 1'b0;
        end else begin
            frame_irq_pulse <= 1'b0;

            case (state)
                ST_COLLECT: begin
                    if (!dma_en && (byte_in_slot == 13'd0) && (sub_cnt == 2'd0)) begin
                        quiesce_idle_cnt <= 12'd0;
                        // Idle between frames while DMA disabled; if stream is active, resync on next TLAST
                        if (s_axis_tvalid)
                            need_tlast_sync <= 1'b1;
                    end else if (!dma_en && !s_axis_tvalid) begin
                        // Stream stopped mid-frame while quiescing DMA: abort partial slot cleanly after ~31.5 us
                        if (quiesce_idle_cnt == 12'h7FF) begin
                            byte_in_slot     <= 13'd0;
                            sub_cnt          <= 2'd0;
                            need_tlast_sync  <= 1'b1;
                            quiesce_idle_cnt <= 12'd0;
                        end else begin
                            quiesce_idle_cnt <= quiesce_idle_cnt + 12'd1;
                        end
                    end else if (active_collect && s_axis_tvalid) begin
                        quiesce_idle_cnt <= 12'd0;
                        if (need_tlast_sync) begin
                            if (s_axis_tlast) begin
                                need_tlast_sync <= 1'b0;
                                sub_cnt         <= 2'd0;
                                byte_in_slot    <= 13'd0;
                            end
                        end else if (s_axis_tlast && (sub_cnt != 2'd3)) begin
                            // Unexpected early TLAST: resynchronize cleanly to frame boundary
                            sub_cnt      <= 2'd0;
                            byte_in_slot <= 13'd0;
                        end else begin
                            case (sub_cnt)
                                2'd0: begin
                                    w0      <= s_axis_tdata;
                                    sub_cnt <= 2'd1;
                                end
                                2'd1: begin
                                    w1      <= s_axis_tdata;
                                    sub_cnt <= 2'd2;
                                end
                                2'd2: begin
                                    w2      <= s_axis_tdata;
                                    sub_cnt <= 2'd3;
                                end
                                2'd3: begin
                                    beat1           <= {s_axis_tdata, w2};
                                    pkt_end_pending <= s_axis_tlast || (byte_in_slot >= 13'd4096);
                                    sub_cnt         <= 2'd0;
                                    m_axi_awaddr    <= slot_base + {19'd0, byte_in_slot};
                                    m_axi_awvalid   <= 1'b1;
                                    m_axi_wdata     <= {w1, w0};
                                    m_axi_wlast     <= 1'b0;
                                    m_axi_wvalid    <= 1'b1;
                                    state           <= ST_BURST0;
                                end
                            endcase
                        end
                    end
                end

                ST_BURST0: begin
                    if (m_axi_awvalid && m_axi_awready)
                        m_axi_awvalid <= 1'b0;

                    if (m_axi_wvalid && m_axi_wready) begin
                        m_axi_wdata  <= beat1;
                        m_axi_wlast  <= 1'b1;
                        m_axi_wvalid <= 1'b1;
                        state        <= ST_BURST1;
                    end
                end

                ST_BURST1: begin
                    if (m_axi_awvalid && m_axi_awready)
                        m_axi_awvalid <= 1'b0;

                    if (m_axi_wvalid && m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        m_axi_wlast  <= 1'b0;
                        state        <= ST_WAIT_B;
                    end
                end

                ST_WAIT_B: begin
                    if (m_axi_awvalid && m_axi_awready)
                        m_axi_awvalid <= 1'b0;

                    if (!m_axi_awvalid && m_axi_bvalid) begin
                        last_bresp <= m_axi_bresp;
                        if (m_axi_bresp != 2'b00)
                            axi_bresp_err <= 1'b1;
                        if (pkt_end_pending) begin
                            byte_in_slot    <= 13'd0;
                            wr_frame_cnt    <= wr_frame_cnt + 32'd1;
                            frame_irq_pulse <= 1'b1;
                        end else begin
                            byte_in_slot <= byte_in_slot + 13'd16;
                        end
                        state <= ST_COLLECT;
                    end
                end

                default: state <= ST_COLLECT;
            endcase
        end
    end
endmodule

`default_nettype wire
