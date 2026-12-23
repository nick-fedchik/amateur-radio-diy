`timescale 1ns / 1ps
`default_nettype none

// 4-channel TDM DDC packetizer -> 4112-byte AXI4-Stream frames (16B 0x53445233 HDR + 4096B I/Q)
// with multiplierless L1 = |I| + |Q| early hardware wake pulse for Jetson AGX Orin.
module iq_udp_axis_framer #(
    parameter integer PAYLOAD_WORDS = 1024
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire [63:0] ptp_time_ns,
    input  wire [15:0] pwr_thresh,
    input  wire  [7:0] ch_enable,
    input  wire        iq_stb,
    input  wire [31:0] ch0_iq,
    input  wire [31:0] ch1_iq,
    input  wire [31:0] ch2_iq,
    input  wire [31:0] ch3_iq,
    output reg  [31:0] m_axis_tdata,
    output reg         m_axis_tvalid,
    input  wire        m_axis_tready,
    output reg         m_axis_tlast,
    output reg         wake_jetson_pulse,
    output reg         rf_env,
    output wire [11:0] fifo_level,
    output reg  [13:0] drop_grp_cnt
);
    function automatic [16:0] l1_mag(input [31:0] iq_word);
        reg signed [15:0] iv, qv;
        reg        [15:0] ai, aq;
        begin
            iv = iq_word[15:0];
            qv = iq_word[31:16];
            ai = iv[15] ? (~iv + 16'd1) : iv;
            aq = qv[15] ? (~qv + 16'd1) : qv;
            l1_mag = {1'b0, ai} + {1'b0, aq};
        end
    endfunction

    wire [3:0] ch_hit = {
        ch_enable[3] && (l1_mag(ch3_iq) > {1'b0, pwr_thresh}),
        ch_enable[2] && (l1_mag(ch2_iq) > {1'b0, pwr_thresh}),
        ch_enable[1] && (l1_mag(ch1_iq) > {1'b0, pwr_thresh}),
        ch_enable[0] && (l1_mag(ch0_iq) > {1'b0, pwr_thresh})
    };

    reg [10:0] wr_ptr, rd_ptr;
    reg [11:0] fifo_cnt;
    assign fifo_level = fifo_cnt;

    // 4-entry packet metadata FIFO (covers full 2048-word BRAM capacity + in-flight packet)
    reg [63:0] meta_ptp  [0:3];
    reg  [7:0] meta_wake [0:3];
    reg  [1:0] meta_wr, meta_rd;
    reg  [2:0] meta_cnt;

    reg  [7:0] smpl_in_pkt;
    reg [63:0] cur_pkt_ptp;
    reg  [7:0] wake_accum;
    reg        wake_sent_in_pkt;

    reg  [1:0] mux_idx;
    reg        grp_accept;
    reg [31:0] hold_ch1, hold_ch2, hold_ch3;

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_HDR  = 2'd1,
                     ST_BODY = 2'd2;
    reg  [1:0] state;
    reg  [1:0] hdr_idx;
    reg [15:0] seq_id;
    reg [63:0] latched_ptp;
    reg  [7:0] latched_wake;
    reg  [7:0] latched_chen;
    reg [15:0] body_cnt;

    wire axis_adv       = !m_axis_tvalid || m_axis_tready;
    wire accept_new_grp = iq_stb && (fifo_cnt <= 12'd2040) && (meta_cnt < 3'd4);
    wire push_en        = accept_new_grp || grp_accept;

    wire prefetch_first = (state == ST_HDR)  && (hdr_idx == 2'd3) && axis_adv;
    wire prefetch_next  = (state == ST_BODY) && (body_cnt < (PAYLOAD_WORDS[15:0] - 16'd1)) && axis_adv;
    wire pop_en         = prefetch_first || prefetch_next;

    wire [31:0] push_word = (mux_idx == 2'd0) ? ch0_iq   :
                            (mux_idx == 2'd1) ? hold_ch1 :
                            (mux_idx == 2'd2) ? hold_ch2 : hold_ch3;

    wire [31:0] bram_rdata;
    axis_bram_dp_2048x32 u_bram (
        .clk   (clk),
        .we    (push_en),
        .waddr (wr_ptr),
        .wdata (push_word),
        .re    (pop_en),
        .raddr (rd_ptr),
        .rdata (bram_rdata)
    );

    localparam integer SMPL_PER_PKT_INT = (PAYLOAD_WORDS / 4) - 1;
    localparam [7:0]   SMPL_PER_PKT     = SMPL_PER_PKT_INT[7:0];

    wire meta_push = accept_new_grp && (smpl_in_pkt == SMPL_PER_PKT);
    wire meta_pop  = (state == ST_IDLE) && (fifo_cnt >= PAYLOAD_WORDS[11:0]) && (meta_cnt != 3'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr            <= 11'd0;
            rd_ptr            <= 11'd0;
            fifo_cnt          <= 12'd0;
            drop_grp_cnt      <= 14'd0;
            meta_ptp[0]       <= 64'd0; meta_ptp[1]  <= 64'd0;
            meta_ptp[2]       <= 64'd0; meta_ptp[3]  <= 64'd0;
            meta_wake[0]      <= 8'd0;  meta_wake[1] <= 8'd0;
            meta_wake[2]      <= 8'd0;  meta_wake[3] <= 8'd0;
            meta_wr           <= 2'd0;
            meta_rd           <= 2'd0;
            meta_cnt          <= 3'd0;
            smpl_in_pkt       <= 8'd0;
            cur_pkt_ptp       <= 64'd0;
            wake_accum        <= 8'd0;
            wake_sent_in_pkt  <= 1'b0;
            mux_idx           <= 2'd0;
            grp_accept        <= 1'b0;
            hold_ch1          <= 32'd0;
            hold_ch2          <= 32'd0;
            hold_ch3          <= 32'd0;
            state             <= ST_IDLE;
            hdr_idx           <= 2'd0;
            seq_id            <= 16'd0;
            latched_ptp       <= 64'd0;
            latched_wake      <= 8'd0;
            latched_chen      <= 8'd0;
            body_cnt          <= 16'd0;
            m_axis_tdata      <= 32'd0;
            m_axis_tvalid     <= 1'b0;
            m_axis_tlast      <= 1'b0;
            wake_jetson_pulse <= 1'b0;
            rf_env            <= 1'b0;
        end else begin
            wake_jetson_pulse <= 1'b0;

            // L1 threshold comparator level, refreshed on every decimated I/Q sample
            if (iq_stb)
                rf_env <= |ch_hit;

            if (iq_stb && !accept_new_grp && (drop_grp_cnt != 14'h3FFF))
                drop_grp_cnt <= drop_grp_cnt + 14'd1;

            if (accept_new_grp) begin
                hold_ch1   <= ch1_iq;
                hold_ch2   <= ch2_iq;
                hold_ch3   <= ch3_iq;
                mux_idx    <= 2'd1;
                grp_accept <= 1'b1;

                if (smpl_in_pkt == 8'd0) begin
                    cur_pkt_ptp <= ptp_time_ns;
                end

                if ((ch_hit != 4'b0000) && !wake_sent_in_pkt) begin
                    wake_jetson_pulse <= 1'b1;
                    wake_sent_in_pkt  <= 1'b1;
                end

                if (smpl_in_pkt == SMPL_PER_PKT) begin
                    meta_ptp[meta_wr]  <= (smpl_in_pkt == 8'd0) ? ptp_time_ns : cur_pkt_ptp;
                    meta_wake[meta_wr] <= wake_accum | {4'b0000, ch_hit};
                    meta_wr            <= meta_wr + 2'd1;
                    smpl_in_pkt        <= 8'd0;
                    wake_accum         <= 8'd0;
                    wake_sent_in_pkt   <= 1'b0;
                end else begin
                    smpl_in_pkt <= smpl_in_pkt + 8'd1;
                    wake_accum  <= wake_accum | {4'b0000, ch_hit};
                end
            end else if (grp_accept) begin
                if (mux_idx == 2'd3) begin
                    mux_idx    <= 2'd0;
                    grp_accept <= 1'b0;
                end else begin
                    mux_idx <= mux_idx + 2'd1;
                end
            end

            if (push_en)
                wr_ptr <= wr_ptr + 11'd1;
            if (pop_en)
                rd_ptr <= rd_ptr + 11'd1;

            case ({push_en, pop_en})
                2'b10:   fifo_cnt <= fifo_cnt + 12'd1;
                2'b01:   fifo_cnt <= fifo_cnt - 12'd1;
                default: fifo_cnt <= fifo_cnt;
            endcase

            case ({meta_push, meta_pop})
                2'b10:   meta_cnt <= meta_cnt + 3'd1;
                2'b01:   meta_cnt <= meta_cnt - 3'd1;
                default: meta_cnt <= meta_cnt;
            endcase

            if (m_axis_tvalid && m_axis_tready) begin
                m_axis_tvalid <= 1'b0;
                m_axis_tlast  <= 1'b0;
            end

            case (state)
                ST_IDLE: begin
                    if ((fifo_cnt >= PAYLOAD_WORDS[11:0]) && (meta_cnt != 3'd0)) begin
                        latched_ptp  <= meta_ptp[meta_rd];
                        latched_wake <= meta_wake[meta_rd];
                        latched_chen <= ch_enable;
                        meta_rd      <= meta_rd + 2'd1;
                        hdr_idx      <= 2'd0;
                        state        <= ST_HDR;
                    end
                end

                ST_HDR: begin
                    if (axis_adv) begin
                        m_axis_tvalid <= 1'b1;
                        m_axis_tlast  <= 1'b0;
                        case (hdr_idx)
                            2'd0: m_axis_tdata <= 32'h5344_5233;
                            2'd1: m_axis_tdata <= {latched_wake, latched_chen, seq_id};
                            2'd2: m_axis_tdata <= latched_ptp[31:0];
                            2'd3: m_axis_tdata <= latched_ptp[63:32];
                        endcase
                        if (hdr_idx == 2'd3) begin
                            seq_id   <= seq_id + 16'd1;
                            body_cnt <= 16'd0;
                            state    <= ST_BODY;
                        end else begin
                            hdr_idx <= hdr_idx + 2'd1;
                        end
                    end
                end

                ST_BODY: begin
                    if (axis_adv) begin
                        m_axis_tdata  <= bram_rdata;
                        m_axis_tvalid <= 1'b1;
                        if (body_cnt == (PAYLOAD_WORDS[15:0] - 16'd1)) begin
                            m_axis_tlast <= 1'b1;
                            state        <= ST_IDLE;
                        end else begin
                            m_axis_tlast <= 1'b0;
                            body_cnt     <= body_cnt + 16'd1;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
