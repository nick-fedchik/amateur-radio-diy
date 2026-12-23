`timescale 1ns / 1ps
`default_nettype none

// Top-level 4xDDC + PTPv2 + L1 Wake + 0x53445233 Framer + S_AXI_HP0 S2MM DMA subsystem.
// Register Map (AXI4-Lite, 64-byte window):
//   0x00 CTRL_STATUS : [0]=stream_en, [1]=use_int_stim, [2]=stim_noise_en, [3]=sync_rst,
//                      [4]=stim_tone2_en, [5]=dma_en, [6]=pps_sync_en, [7]=ext_stream_sink,
//                      [11:8]=otr_sticky[3:0] (RO), [15:12]=wake_count_low4 (RO)
//   0x04 CH0_PHASE_INC .. 0x10 CH3_PHASE_INC (32-bit NCO tuning words)
//   0x14 STIM_INC1     : Tone 1 phase increment (65 MSPS)
//   0x18 STIM_INC2     : Tone 2 phase increment (65 MSPS)
//   0x1C THRESH_CFG    : [15:0]=pwr_thresh (default 1200), [23:16]=ch_enable (default 0x0F)
//   0x20 DMA_RING_BASE : Physical DDR3 base address (8192B aligned, e.g. 0x1E00_0000)
//   0x24 DMA_RING_MASK : [7:0]=ring_slot_mask (default 0xFF = 256 slots = 2 MiB)
//   0x28 DMA_WR_CNT    : Completed 4112-byte frames written by DMA (RO)
//   0x2C AXIS_PKT_CNT  : Completed 4112-byte TLAST packets emitted by framer (RO)
//   0x30 SPY_STATUS    : [11:0]=fifo_level, [16]=axis_tvalid, [17]=axis_tlast (RO)
//   0x34 SPY_POP_DATA  : Reading this register when dma_en=0 && ext_stream_sink=0 pops 1 word (RO)
//   0x38 PTP_TIME_LO   : Latched/writeable PTP ns [31:0]
//   0x3C PTP_TIME_HI   : Latched/writeable PTP ns [63:32] (write triggers load_en)
module rx_ddc_udp_axi_top (
    input  wire        clk_65m,
    input  wire        rst_n,

    // External AD9226 parallel bus + 1PPS + LogicTracer / Jetson wake strobes
    input  wire [11:0] ext_adc_ob,
    input  wire        ext_adc_otr,
    input  wire        pps_in,
    output wire        wake_jetson_pulse,
    output wire        rf_env_mon,
    output wire        axis_tlast_mon,
    output wire        frame_irq_pulse,

    // Optional external pynq-sdr-ring.ko DMA + /dev/ptp0 Q5.27 PHC override
    input  wire        ext_dma_ctrl_en,
    input  wire        ext_dma_en,
    input  wire        ext_soft_rst,
    input  wire [31:0] ext_ring_base,
    input  wire [11:0] ext_ring_slot_mask,
    input  wire        ext_ptp_en,
    input  wire [63:0] ext_ptp_ns,
    output wire [31:0] dma_wr_cnt_mon,
    output wire [31:0] dma_wr_off_mon,
    output wire        dma_inflight_mon,
    output wire  [1:0] dma_last_bresp_mon,
    output wire        dma_err_mon,

    // Optional direct AXI4-Stream master Tap (used when ext_stream_sink=1 in TB or Vivado DMA)
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast,

    // AXI4-Lite Control/Status Slave
    input  wire  [5:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire  [3:0] s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output reg   [1:0] s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire  [5:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output reg   [1:0] s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    // Zynq PS7 S_AXI_HP0 Master Write Interface (64-bit AXI3)
    output wire  [5:0] m_hp0_awid,
    output wire [31:0] m_hp0_awaddr,
    output wire  [3:0] m_hp0_awlen,
    output wire  [1:0] m_hp0_awsize,
    output wire  [1:0] m_hp0_awburst,
    output wire  [1:0] m_hp0_awlock,
    output wire  [3:0] m_hp0_awcache,
    output wire  [2:0] m_hp0_awprot,
    output wire  [3:0] m_hp0_awqos,
    output wire        m_hp0_awvalid,
    input  wire        m_hp0_awready,
    output wire  [5:0] m_hp0_wid,
    output wire [63:0] m_hp0_wdata,
    output wire  [7:0] m_hp0_wstrb,
    output wire        m_hp0_wlast,
    output wire        m_hp0_wvalid,
    input  wire        m_hp0_wready,
    input  wire  [5:0] m_hp0_bid,
    input  wire  [1:0] m_hp0_bresp,
    input  wire        m_hp0_bvalid,
    output wire        m_hp0_bready
);
    reg        cfg_stream_en;
    reg        cfg_use_int_stim;
    reg        cfg_noise_en;
    reg        cfg_sync_rst;
    reg        cfg_tone2_en;
    reg        cfg_dma_en;
    reg        cfg_pps_sync_en;
    reg        cfg_ext_sink;

    reg [31:0] cfg_phase_inc [0:3];
    reg [31:0] cfg_stim_inc1;
    reg [31:0] cfg_stim_inc2;
    reg [15:0] cfg_pwr_thresh;
    reg  [7:0] cfg_ch_enable;
    reg [31:0] cfg_ring_base;
    reg [11:0] cfg_ring_mask;
    reg [31:0] cfg_ptp_lo_wr;
    reg [31:0] cfg_ptp_hi_wr;
    reg        ptp_load_pulse;

    wire core_rst_n = rst_n && !cfg_sync_rst && !ext_soft_rst;

    // 1. Internal deterministic 2-tone + 12-bit LFSR stimulus + ADC input mux
    wire [11:0] stim_adc_ob;
    rx_ddc_stim_gen_65m #(
        .LFSR12_SEED (12'hACE)
    ) u_stim (
        .clk_65m     (clk_65m),
        .rst_n       (core_rst_n),
        .stim_inc1   (cfg_stim_inc1),
        .stim_inc2   (cfg_stim_inc2),
        .tone2_en    (cfg_tone2_en),
        .noise_en    (cfg_noise_en),
        .stim_adc_ob (stim_adc_ob)
    );

    reg [11:0] mux_adc_ob;
    reg        mux_adc_otr;
    always @(posedge clk_65m) begin
        if (!core_rst_n) begin
            mux_adc_ob  <= 12'd2048;
            mux_adc_otr <= 1'b0;
        end else begin
            mux_adc_ob  <= cfg_use_int_stim ? stim_adc_ob : ext_adc_ob;
            mux_adc_otr <= cfg_use_int_stim ? 1'b0        : ext_adc_otr;
        end
    end

    // 2. Four synchronous DDC channels (65 MSPS -> 253.90625 kSPS each)
    wire [3:0]  ch_otr_sticky;
    wire [3:0]  ch_iq_stb;
    wire [31:0] ch_iq_data [0:3];

    localparam [75:0] CH_SEEDS = {19'h71B4D, 19'h1F2E3, 19'h3C95A, 19'h5A3C9};

    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : gen_ddc
            ddc_channel_65m #(
                .LFSR_SEED (CH_SEEDS[gi*19 +: 19])
            ) u_ddc (
                .clk_65m    (clk_65m),
                .rst_n      (core_rst_n),
                .phase_inc  (cfg_phase_inc[gi]),
                .adc_raw_ob (mux_adc_ob),
                .adc_otr    (mux_adc_otr),
                .otr_sticky (ch_otr_sticky[gi]),
                .iq_stb     (ch_iq_stb[gi]),
                .iq_tdata   (ch_iq_data[gi])
            );
        end
    endgenerate

    // 3. Exact 65 MHz IEEE 1588 nanosecond hardware timebase (or external Q5.27 PHC from pynq-sdr-ring)
    wire [63:0] int_ptp_time_ns;
    wire [63:0] ptp_time_ns = ext_ptp_en ? ext_ptp_ns : int_ptp_time_ns;
    ptp_ns_counter_65m u_ptp (
        .clk_65m     (clk_65m),
        .rst_n       (core_rst_n),
        .pps_in      (pps_in),
        .pps_sync_en (cfg_pps_sync_en),
        .load_en     (ptp_load_pulse),
        .load_ns     ({cfg_ptp_hi_wr, cfg_ptp_lo_wr}),
        .ptp_time_ns (int_ptp_time_ns)
    );

    // 4. 4-channel TDM framer (0x53445233, 4112-byte frames) + L1 early wake detector
    wire [31:0] framer_tdata;
    wire        framer_tvalid;
    wire        framer_tready;
    wire        framer_tlast;
    wire [11:0] framer_fifo_lvl;
    wire [13:0] framer_drop_cnt;
    wire        dma_bresp_err;

    iq_udp_axis_framer #(
        .PAYLOAD_WORDS (1024)
    ) u_framer (
        .clk               (clk_65m),
        .rst_n             (core_rst_n),
        .ptp_time_ns       (ptp_time_ns),
        .pwr_thresh        (cfg_pwr_thresh),
        .ch_enable         (cfg_ch_enable),
        .iq_stb            (cfg_stream_en && ch_iq_stb[0]),
        .ch0_iq            (ch_iq_data[0]),
        .ch1_iq            (ch_iq_data[1]),
        .ch2_iq            (ch_iq_data[2]),
        .ch3_iq            (ch_iq_data[3]),
        .m_axis_tdata      (framer_tdata),
        .m_axis_tvalid     (framer_tvalid),
        .m_axis_tready     (framer_tready),
        .m_axis_tlast      (framer_tlast),
        .wake_jetson_pulse (wake_jetson_pulse),
        .rf_env            (rf_env_mon),
        .fifo_level        (framer_fifo_lvl),
        .drop_grp_cnt      (framer_drop_cnt)
    );

    // 5. Stream routing: S_AXI_HP0 DMA | External AXI4-Stream | AXI-Lite Spy Readout
    wire        eff_dma_en        = ext_dma_ctrl_en ? ext_dma_en         : cfg_dma_en;
    wire [31:0] eff_ring_base     = ext_dma_ctrl_en ? ext_ring_base      : cfg_ring_base;
    wire [11:0] eff_ring_slot_msk = ext_dma_ctrl_en ? ext_ring_slot_mask : cfg_ring_mask;
    wire        dma_s_tready;
    wire [31:0] dma_wr_cnt;
    reg         spy_pop_pulse;

    assign m_axis_tdata  = framer_tdata;
    assign m_axis_tvalid = cfg_ext_sink ? framer_tvalid : 1'b0;
    assign m_axis_tlast  = cfg_ext_sink ? framer_tlast  : 1'b0;

    assign framer_tready = eff_dma_en   ? dma_s_tready  :
                           cfg_ext_sink ? m_axis_tready : spy_pop_pulse;

    assign axis_tlast_mon = framer_tvalid && framer_tready && framer_tlast;
    assign dma_wr_cnt_mon = dma_wr_cnt;
    assign dma_err_mon    = dma_bresp_err;

    axis_s2mm_hp0_dma u_dma (
        .clk             (clk_65m),
        .rst_n           (core_rst_n),
        .dma_en          (eff_dma_en),
        .ring_base_addr  (eff_ring_base),
        .ring_slot_mask  (eff_ring_slot_msk),
        .wr_frame_cnt    (dma_wr_cnt),
        .wr_byte_offset  (dma_wr_off_mon),
        .dma_inflight    (dma_inflight_mon),
        .last_bresp      (dma_last_bresp_mon),
        .frame_irq_pulse (frame_irq_pulse),
        .axi_bresp_err   (dma_bresp_err),
        .s_axis_tdata    (framer_tdata),
        .s_axis_tvalid   (eff_dma_en ? framer_tvalid : 1'b0),
        .s_axis_tready   (dma_s_tready),
        .s_axis_tlast    (framer_tlast),
        .m_axi_awid      (m_hp0_awid),
        .m_axi_awaddr    (m_hp0_awaddr),
        .m_axi_awlen     (m_hp0_awlen),
        .m_axi_awsize    (m_hp0_awsize),
        .m_axi_awburst   (m_hp0_awburst),
        .m_axi_awlock    (m_hp0_awlock),
        .m_axi_awcache   (m_hp0_awcache),
        .m_axi_awprot    (m_hp0_awprot),
        .m_axi_awqos     (m_hp0_awqos),
        .m_axi_awvalid   (m_hp0_awvalid),
        .m_axi_awready   (m_hp0_awready),
        .m_axi_wid       (m_hp0_wid),
        .m_axi_wdata     (m_hp0_wdata),
        .m_axi_wstrb     (m_hp0_wstrb),
        .m_axi_wlast     (m_hp0_wlast),
        .m_axi_wvalid    (m_hp0_wvalid),
        .m_axi_wready    (m_hp0_wready),
        .m_axi_bid       (m_hp0_bid),
        .m_axi_bresp     (m_hp0_bresp),
        .m_axi_bvalid    (m_hp0_bvalid),
        .m_axi_bready    (m_hp0_bready)
    );

    // Packet & wake counters
    reg [31:0] axis_pkt_cnt;
    reg  [3:0] wake_cnt_low4;
    reg [31:0] ptp_hi_latched;

    always @(posedge clk_65m) begin
        if (!core_rst_n) begin
            axis_pkt_cnt  <= 32'd0;
            wake_cnt_low4 <= 4'd0;
        end else begin
            if (axis_tlast_mon)
                axis_pkt_cnt <= axis_pkt_cnt + 32'd1;
            if (wake_jetson_pulse)
                wake_cnt_low4 <= wake_cnt_low4 + 4'd1;
        end
    end

    // 6. AXI4-Lite Slave State Machine
    reg aw_en;
    wire _unused_ok = &{1'b0, s_axi_awaddr[1:0], s_axi_araddr[1:0], s_axi_wstrb, ch_iq_stb[3:1]};

    always @(posedge clk_65m) begin
        if (!rst_n) begin
            s_axi_awready    <= 1'b0;
            s_axi_wready     <= 1'b0;
            s_axi_bvalid     <= 1'b0;
            s_axi_bresp      <= 2'b00;
            s_axi_arready    <= 1'b0;
            s_axi_rvalid     <= 1'b0;
            s_axi_rresp      <= 2'b00;
            s_axi_rdata      <= 32'd0;
            aw_en            <= 1'b1;

            cfg_stream_en    <= 1'b0;
            cfg_use_int_stim <= 1'b1;
            cfg_noise_en     <= 1'b0;
            cfg_sync_rst     <= 1'b0;
            cfg_tone2_en     <= 1'b0;
            cfg_dma_en       <= 1'b0;
            cfg_pps_sync_en  <= 1'b0;
            cfg_ext_sink     <= 1'b0;

            cfg_phase_inc[0] <= 32'h2800_0000; // 10.15625 MHz
            cfg_phase_inc[1] <= 32'h3800_0000; // 14.21875 MHz
            cfg_phase_inc[2] <= 32'h1C00_0000; // 7.109375 MHz
            cfg_phase_inc[3] <= 32'h5400_0000; // 21.328125 MHz
            cfg_stim_inc1    <= 32'h3806_4000; // ~14.21875 MHz + 6.09 kHz
            cfg_stim_inc2    <= 32'h280C_8000; // ~10.15625 MHz + 12.19 kHz
            cfg_pwr_thresh   <= 16'd1200;
            cfg_ch_enable    <= 8'h0F;
            cfg_ring_base    <= 32'h1C00_0000;
            cfg_ring_mask    <= 12'h0FF;
            cfg_ptp_lo_wr    <= 32'd0;
            cfg_ptp_hi_wr    <= 32'd0;
            ptp_load_pulse   <= 1'b0;
            spy_pop_pulse    <= 1'b0;
            ptp_hi_latched   <= 32'd0;
        end else begin
            ptp_load_pulse <= 1'b0;
            spy_pop_pulse  <= 1'b0;

            if (!s_axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
                aw_en         <= 1'b0;
                case (s_axi_awaddr[5:2])
                    4'h0: begin
                        cfg_stream_en    <= s_axi_wdata[0];
                        cfg_use_int_stim <= s_axi_wdata[1];
                        cfg_noise_en     <= s_axi_wdata[2];
                        cfg_sync_rst     <= s_axi_wdata[3];
                        cfg_tone2_en     <= s_axi_wdata[4];
                        cfg_dma_en       <= s_axi_wdata[5];
                        cfg_pps_sync_en  <= s_axi_wdata[6];
                        cfg_ext_sink     <= s_axi_wdata[7];
                    end
                    4'h1: cfg_phase_inc[0] <= s_axi_wdata;
                    4'h2: cfg_phase_inc[1] <= s_axi_wdata;
                    4'h3: cfg_phase_inc[2] <= s_axi_wdata;
                    4'h4: cfg_phase_inc[3] <= s_axi_wdata;
                    4'h5: cfg_stim_inc1    <= s_axi_wdata;
                    4'h6: cfg_stim_inc2    <= s_axi_wdata;
                    4'h7: begin
                        cfg_pwr_thresh <= s_axi_wdata[15:0];
                        cfg_ch_enable  <= s_axi_wdata[23:16];
                    end
                    4'h8: cfg_ring_base    <= s_axi_wdata;
                    4'h9: cfg_ring_mask    <= s_axi_wdata[11:0];
                    4'hE: cfg_ptp_lo_wr    <= s_axi_wdata;
                    4'hF: begin
                        cfg_ptp_hi_wr  <= s_axi_wdata;
                        ptp_load_pulse <= 1'b1;
                    end
                    default: ;
                endcase
            end else begin
                s_axi_awready <= 1'b0;
                s_axi_wready  <= 1'b0;
            end

            if (s_axi_awready && s_axi_wready && !s_axi_bvalid) begin
                s_axi_bvalid <= 1'b1;
                s_axi_bresp  <= 2'b00;
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
                aw_en        <= 1'b1;
            end

            if (!s_axi_arready && s_axi_arvalid && !s_axi_rvalid) begin
                s_axi_arready <= 1'b1;
                s_axi_rvalid  <= 1'b1;
                s_axi_rresp   <= 2'b00;
                case (s_axi_araddr[5:2])
                    4'h0: s_axi_rdata <= {16'd0, wake_cnt_low4, ch_otr_sticky,
                                          cfg_ext_sink, cfg_pps_sync_en, cfg_dma_en, cfg_tone2_en,
                                          cfg_sync_rst, cfg_noise_en, cfg_use_int_stim, cfg_stream_en};
                    4'h1: s_axi_rdata <= cfg_phase_inc[0];
                    4'h2: s_axi_rdata <= cfg_phase_inc[1];
                    4'h3: s_axi_rdata <= cfg_phase_inc[2];
                    4'h4: s_axi_rdata <= cfg_phase_inc[3];
                    4'h5: s_axi_rdata <= cfg_stim_inc1;
                    4'h6: s_axi_rdata <= cfg_stim_inc2;
                    4'h7: s_axi_rdata <= {8'd0, cfg_ch_enable, cfg_pwr_thresh};
                    4'h8: s_axi_rdata <= eff_ring_base;
                    4'h9: s_axi_rdata <= {20'd0, eff_ring_slot_msk};
                    4'hA: s_axi_rdata <= dma_wr_cnt;
                    4'hB: s_axi_rdata <= axis_pkt_cnt;
                    4'hC: s_axi_rdata <= {framer_drop_cnt, framer_tlast, framer_tvalid,
                                          3'd0, dma_bresp_err, framer_fifo_lvl};
                    4'hD: begin
                        s_axi_rdata <= framer_tdata;
                        if (!eff_dma_en && !cfg_ext_sink && framer_tvalid)
                            spy_pop_pulse <= 1'b1;
                    end
                    4'hE: begin
                        s_axi_rdata    <= ptp_time_ns[31:0];
                        ptp_hi_latched <= ptp_time_ns[63:32];
                    end
                    4'hF: s_axi_rdata <= ptp_hi_latched;
                endcase
            end else begin
                s_axi_arready <= 1'b0;
                if (s_axi_rvalid && s_axi_rready)
                    s_axi_rvalid <= 1'b0;
            end
        end
    end
endmodule

`default_nettype wire
