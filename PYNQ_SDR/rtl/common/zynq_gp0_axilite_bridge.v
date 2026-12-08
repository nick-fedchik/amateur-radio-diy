// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

/*
 * Zynq-7000 M_AXI_GP0 (AXI3 32-bit, 12-bit ID, 4-bit LEN) to AXI4-Lite Bridge
 * Maps 4 KiB offset window (addr[29:12] == WINDOW_4K_IDX) onto downstream AXI4-Lite slave.
 * Cleanly terminates out-of-window accesses and multi-beat AXI3 bursts without bus lockup.
 */
module zynq_gp0_axilite_bridge #(
    parameter integer ID_WIDTH      = 12,
    parameter integer AXIL_ADDR_W   = 6,
    parameter [17:0]  WINDOW_4K_IDX = 18'd0
) (
    input  wire                   aclk,
    input  wire                   aresetn,

    // Zynq PS7 M_AXI_GP0 AXI3 Slave Interface
    input  wire [ID_WIDTH-1:0]    s_axi_awid,
    input  wire [31:0]            s_axi_awaddr,
    input  wire [3:0]             s_axi_awlen,
    input  wire [1:0]             s_axi_awburst,
    input  wire                   s_axi_awvalid,
    output wire                   s_axi_awready,

    input  wire [31:0]            s_axi_wdata,
    input  wire [3:0]             s_axi_wstrb,
    input  wire                   s_axi_wlast,
    input  wire                   s_axi_wvalid,
    output wire                   s_axi_wready,

    output reg  [ID_WIDTH-1:0]    s_axi_bid,
    output reg  [1:0]             s_axi_bresp,
    output reg                    s_axi_bvalid,
    input  wire                   s_axi_bready,

    input  wire [ID_WIDTH-1:0]    s_axi_arid,
    input  wire [31:0]            s_axi_araddr,
    input  wire [3:0]             s_axi_arlen,
    input  wire [1:0]             s_axi_arburst,
    input  wire                   s_axi_arvalid,
    output wire                   s_axi_arready,

    output reg  [ID_WIDTH-1:0]    s_axi_rid,
    output reg  [31:0]            s_axi_rdata,
    output reg  [1:0]             s_axi_rresp,
    output wire                   s_axi_rlast,
    output reg                    s_axi_rvalid,
    input  wire                   s_axi_rready,

    // Downstream AXI4-Lite Master Interface
    output reg  [AXIL_ADDR_W-1:0] m_axil_awaddr,
    output reg                    m_axil_awvalid,
    input  wire                   m_axil_awready,
    output reg  [31:0]            m_axil_wdata,
    output reg  [3:0]             m_axil_wstrb,
    output reg                    m_axil_wvalid,
    input  wire                   m_axil_wready,
    input  wire [1:0]             m_axil_bresp,
    input  wire                   m_axil_bvalid,
    output reg                    m_axil_bready,

    output reg  [AXIL_ADDR_W-1:0] m_axil_araddr,
    output reg                    m_axil_arvalid,
    input  wire                   m_axil_arready,
    input  wire [31:0]            m_axil_rdata,
    input  wire [1:0]             m_axil_rresp,
    input  wire                   m_axil_rvalid,
    output reg                    m_axil_rready
);

    localparam [1:0] AXI_OKAY   = 2'b00;
    localparam [1:0] AXI_DECERR = 2'b11;

    function automatic in_window(input [17:0] win_idx);
        begin
            in_window = (win_idx == WINDOW_4K_IDX);
        end
    endfunction

    function automatic [31:0] next_burst_addr(
        input [31:0] addr,
        input [1:0]  burst,
        input [3:0]  len
    );
        reg [31:0] wrap_mask;
        begin
            wrap_mask = {26'd0, len, 2'b11};
            case (burst)
                2'b00:   next_burst_addr = addr;
                2'b10:   next_burst_addr = (addr & ~wrap_mask) | ((addr + 32'd4) & wrap_mask);
                default: next_burst_addr = addr + 32'd4;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // AXI3 -> AXI4-Lite Write Channel FSM
    // -------------------------------------------------------------------------
    localparam [1:0] WR_COLLECT = 2'd0;
    localparam [1:0] WR_FORWARD = 2'd1;
    localparam [1:0] WR_NEXT_W  = 2'd2;
    localparam [1:0] WR_RESP    = 2'd3;

    reg [1:0]          wr_state;
    reg                aw_have;
    reg                w_have;
    reg [ID_WIDTH-1:0] aw_id_q;
    reg [31:0]         aw_addr_q;
    reg [3:0]          aw_len_q;
    reg [1:0]          aw_burst_q;
    reg [31:0]         w_data_q;
    reg [3:0]          w_strb_q;
    reg                w_last_q;
    reg                wr_err_q;

    wire [31:0]         eff_addr  = aw_have ? aw_addr_q  : s_axi_awaddr;
    wire [31:0]         eff_data  = w_have  ? w_data_q   : s_axi_wdata;
    wire [3:0]          eff_strb  = w_have  ? w_strb_q   : s_axi_wstrb;
    wire                eff_last  = w_have  ? w_last_q   : s_axi_wlast;
    wire [ID_WIDTH-1:0] eff_id    = aw_have ? aw_id_q    : s_axi_awid;
    wire [1:0]          eff_burst = aw_have ? aw_burst_q : s_axi_awburst;
    wire [3:0]          eff_len   = aw_have ? aw_len_q   : s_axi_awlen;

    assign s_axi_awready = aresetn && (wr_state == WR_COLLECT) && !aw_have;
    assign s_axi_wready  = aresetn && (((wr_state == WR_COLLECT) && !w_have) || (wr_state == WR_NEXT_W));

    always @(posedge aclk) begin
        if (!aresetn) begin
            wr_state       <= WR_COLLECT;
            aw_have        <= 1'b0;
            w_have         <= 1'b0;
            aw_id_q        <= {ID_WIDTH{1'b0}};
            aw_addr_q      <= 32'd0;
            aw_len_q       <= 4'd0;
            aw_burst_q     <= 2'b01;
            w_data_q       <= 32'd0;
            w_strb_q       <= 4'd0;
            w_last_q       <= 1'b0;
            wr_err_q       <= 1'b0;
            s_axi_bid      <= {ID_WIDTH{1'b0}};
            s_axi_bresp    <= AXI_OKAY;
            s_axi_bvalid   <= 1'b0;
            m_axil_awaddr  <= {AXIL_ADDR_W{1'b0}};
            m_axil_awvalid <= 1'b0;
            m_axil_wdata   <= 32'd0;
            m_axil_wstrb   <= 4'd0;
            m_axil_wvalid  <= 1'b0;
            m_axil_bready  <= 1'b0;
        end else begin
            case (wr_state)
                WR_COLLECT: begin
                    if (s_axi_awvalid && s_axi_awready) begin
                        aw_have    <= 1'b1;
                        aw_id_q    <= s_axi_awid;
                        aw_addr_q  <= s_axi_awaddr;
                        aw_len_q   <= s_axi_awlen;
                        aw_burst_q <= s_axi_awburst;
                        wr_err_q   <= 1'b0;
                    end
                    if (s_axi_wvalid && s_axi_wready) begin
                        w_have   <= 1'b1;
                        w_data_q <= s_axi_wdata;
                        w_strb_q <= s_axi_wstrb;
                        w_last_q <= s_axi_wlast;
                    end

                    if ((aw_have || (s_axi_awvalid && s_axi_awready)) &&
                        (w_have  || (s_axi_wvalid  && s_axi_wready))) begin
                        aw_have <= 1'b0;
                        w_have  <= 1'b0;
                        if (in_window(eff_addr[29:12])) begin
                            m_axil_awaddr  <= eff_addr[AXIL_ADDR_W-1:0];
                            m_axil_awvalid <= 1'b1;
                            m_axil_wdata   <= eff_data;
                            m_axil_wstrb   <= eff_strb;
                            m_axil_wvalid  <= 1'b1;
                            m_axil_bready  <= 1'b1;
                            w_last_q       <= eff_last;
                            wr_state       <= WR_FORWARD;
                        end else begin
                            wr_err_q <= 1'b1;
                            if (eff_last) begin
                                s_axi_bid    <= eff_id;
                                s_axi_bresp  <= AXI_DECERR;
                                s_axi_bvalid <= 1'b1;
                                wr_state     <= WR_RESP;
                            end else begin
                                aw_addr_q <= next_burst_addr(eff_addr, eff_burst, eff_len);
                                wr_state  <= WR_NEXT_W;
                            end
                        end
                    end
                end

                WR_FORWARD: begin
                    if (m_axil_awvalid && m_axil_awready) begin
                        m_axil_awvalid <= 1'b0;
                    end
                    if (m_axil_wvalid && m_axil_wready) begin
                        m_axil_wvalid <= 1'b0;
                    end
                    if (m_axil_bvalid && m_axil_bready) begin
                        m_axil_bready <= 1'b0;
                        if (m_axil_bresp != AXI_OKAY) begin
                            wr_err_q <= 1'b1;
                        end
                        if (w_last_q) begin
                            s_axi_bid    <= aw_id_q;
                            s_axi_bresp  <= (wr_err_q || (m_axil_bresp != AXI_OKAY)) ? AXI_DECERR : AXI_OKAY;
                            s_axi_bvalid <= 1'b1;
                            wr_state     <= WR_RESP;
                        end else begin
                            aw_addr_q <= next_burst_addr(aw_addr_q, aw_burst_q, aw_len_q);
                            wr_state  <= WR_NEXT_W;
                        end
                    end
                end

                WR_NEXT_W: begin
                    if (s_axi_wvalid && s_axi_wready) begin
                        w_last_q <= s_axi_wlast;
                        if (in_window(aw_addr_q[29:12])) begin
                            m_axil_awaddr  <= aw_addr_q[AXIL_ADDR_W-1:0];
                            m_axil_awvalid <= 1'b1;
                            m_axil_wdata   <= s_axi_wdata;
                            m_axil_wstrb   <= s_axi_wstrb;
                            m_axil_wvalid  <= 1'b1;
                            m_axil_bready  <= 1'b1;
                            wr_state       <= WR_FORWARD;
                        end else begin
                            wr_err_q <= 1'b1;
                            if (s_axi_wlast) begin
                                s_axi_bid    <= aw_id_q;
                                s_axi_bresp  <= AXI_DECERR;
                                s_axi_bvalid <= 1'b1;
                                wr_state     <= WR_RESP;
                            end else begin
                                aw_addr_q <= next_burst_addr(aw_addr_q, aw_burst_q, aw_len_q);
                            end
                        end
                    end
                end

                WR_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        s_axi_bvalid <= 1'b0;
                        wr_state     <= WR_COLLECT;
                    end
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // AXI3 -> AXI4-Lite Read Channel FSM
    // -------------------------------------------------------------------------
    localparam [1:0] RD_IDLE  = 2'd0;
    localparam [1:0] RD_ISSUE = 2'd1;
    localparam [1:0] RD_WAIT  = 2'd2;
    localparam [1:0] RD_SEND  = 2'd3;

    reg [1:0]          rd_state;
    reg [ID_WIDTH-1:0] ar_id_q;
    reg [31:0]         ar_addr_q;
    reg [3:0]          ar_len_q;
    reg [1:0]          ar_burst_q;
    reg [3:0]          rd_beats_left;

    assign s_axi_arready = aresetn && (rd_state == RD_IDLE);
    assign s_axi_rlast   = (rd_beats_left == 4'd0);

    always @(posedge aclk) begin
        if (!aresetn) begin
            rd_state       <= RD_IDLE;
            ar_id_q        <= {ID_WIDTH{1'b0}};
            ar_addr_q      <= 32'd0;
            ar_len_q       <= 4'd0;
            ar_burst_q     <= 2'b01;
            rd_beats_left  <= 4'd0;
            s_axi_rid      <= {ID_WIDTH{1'b0}};
            s_axi_rdata    <= 32'd0;
            s_axi_rresp    <= AXI_OKAY;
            s_axi_rvalid   <= 1'b0;
            m_axil_araddr  <= {AXIL_ADDR_W{1'b0}};
            m_axil_arvalid <= 1'b0;
            m_axil_rready  <= 1'b0;
        end else begin
            case (rd_state)
                RD_IDLE: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        ar_id_q       <= s_axi_arid;
                        ar_addr_q     <= s_axi_araddr;
                        ar_len_q      <= s_axi_arlen;
                        ar_burst_q    <= s_axi_arburst;
                        rd_beats_left <= s_axi_arlen;
                        rd_state      <= RD_ISSUE;
                    end
                end

                RD_ISSUE: begin
                    if (in_window(ar_addr_q[29:12])) begin
                        m_axil_araddr  <= ar_addr_q[AXIL_ADDR_W-1:0];
                        m_axil_arvalid <= 1'b1;
                        m_axil_rready  <= 1'b1;
                        rd_state       <= RD_WAIT;
                    end else begin
                        s_axi_rid    <= ar_id_q;
                        s_axi_rdata  <= 32'd0;
                        s_axi_rresp  <= AXI_DECERR;
                        s_axi_rvalid <= 1'b1;
                        rd_state     <= RD_SEND;
                    end
                end

                RD_WAIT: begin
                    if (m_axil_arvalid && m_axil_arready) begin
                        m_axil_arvalid <= 1'b0;
                    end
                    if (m_axil_rvalid && m_axil_rready) begin
                        m_axil_rready <= 1'b0;
                        s_axi_rid     <= ar_id_q;
                        s_axi_rdata   <= m_axil_rdata;
                        s_axi_rresp   <= m_axil_rresp;
                        s_axi_rvalid  <= 1'b1;
                        rd_state      <= RD_SEND;
                    end
                end

                RD_SEND: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        s_axi_rvalid <= 1'b0;
                        if (rd_beats_left == 4'd0) begin
                            rd_state <= RD_IDLE;
                        end else begin
                            rd_beats_left <= rd_beats_left - 4'd1;
                            ar_addr_q     <= next_burst_addr(ar_addr_q, ar_burst_q, ar_len_q);
                            rd_state      <= RD_ISSUE;
                        end
                    end
                end
            endcase
        end
    end

    wire _unused_bridge = &{1'b0, eff_addr[31:30], eff_addr[11:AXIL_ADDR_W],
                            s_axi_araddr[31:30], aw_addr_q[31:30], ar_addr_q[31:30]};

endmodule

`default_nettype wire
