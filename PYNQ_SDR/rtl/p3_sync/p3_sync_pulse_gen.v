// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

/*
 * Deterministic 1PPS (1 Hz) & WAKE_IRQ (1 kHz) Test Strobe Generator + RTT Counter (#3)
 *
 * Clocked at 65.000 MHz (`FCLKCLK[1]`, 15.384615 ns tick).
 * Outputs remain strictly deasserted (0.0 V) after reset until explicitly armed via
 * AXI4-Lite `REG_CTRL[0]`, ensuring cold-check electrical safety on TXS0108E + Orin 1.8 V.
 *
 * AXI4-Lite Register Map (64-byte child window via `pynq_sdr_ring_ctrl_bridge`):
 *   0x00 REG_MAGIC       (RO) : 32'h5033_5359 ("P3SY")
 *   0x04 REG_CTRL        (RW) : [0]=enable, [1]=burst_mode, [2]=pps_en, [3]=wake_en, [4]=clr_counters (self-clearing)
 *   0x08 REG_STATUS      (RO) : {26'd0, pps_out, wake_irq_out, cfar_sync, burst_done, wake_en_eff, pps_en_eff}
 *   0x0C REG_PPS_PERIOD  (RW) : Clocks per 1PPS cycle (default 65,000,000 = 1.000000 s)
 *   0x10 REG_PPS_WIDTH   (RW) : Clocks high per 1PPS pulse (default 6,500,000 = 100.000 ms)
 *   0x14 REG_WAKE_PERIOD (RW) : Clocks per WAKE_IRQ cycle (default 65,000 = 1.000000 ms = 1 kHz)
 *   0x18 REG_WAKE_WIDTH  (RW) : Clocks high per WAKE_IRQ strobe (default 650 = 10.000 us)
 *   0x1C REG_TARGET_WAKE (RW) : Pulses per burst when burst_mode=1 (default 10,000)
 *   0x20 REG_PPS_COUNT   (RO) : Rising-edge counter of emitted 1PPS pulses
 *   0x24 REG_WAKE_COUNT  (RO) : Rising-edge counter of emitted WAKE_IRQ strobes
 *   0x28 REG_CFAR_COUNT  (RO) : Rising-edge counter of return loopback `cfar_hit_in`
 *   0x2C REG_LAST_RTT    (RO) : 65 MHz cycles from latest WAKE_IRQ rising edge to `cfar_hit_in` rising edge
 */
module p3_sync_pulse_gen #(
    parameter [31:0] DEFAULT_PPS_PERIOD  = 32'd65_000_000,
    parameter [31:0] DEFAULT_PPS_WIDTH   = 32'd6_500_000,
    parameter [31:0] DEFAULT_WAKE_PERIOD = 32'd65_000,
    parameter [31:0] DEFAULT_WAKE_WIDTH  = 32'd650,
    parameter [31:0] DEFAULT_TARGET_WAKE = 32'd10_000
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        cfar_hit_in,
    output reg         pps_out,
    output reg         wake_irq_out,
    output reg         burst_done,
    output reg         ev_burst_done,

    // AXI4-Lite Slave (64-byte register window)
    input  wire [5:0]  s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output reg  [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,

    input  wire [5:0]  s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready
);
    localparam [1:0] AXI_OKAY = 2'b00;

    reg        ctrl_enable     = 1'b0;
    reg        ctrl_burst_mode = 1'b0;
    reg        ctrl_pps_en     = 1'b1;
    reg        ctrl_wake_en    = 1'b1;
    reg        clr_pulse       = 1'b0;

    reg [31:0] cfg_pps_period  = DEFAULT_PPS_PERIOD;
    reg [31:0] cfg_pps_width   = DEFAULT_PPS_WIDTH;
    reg [31:0] cfg_wake_period = DEFAULT_WAKE_PERIOD;
    reg [31:0] cfg_wake_width  = DEFAULT_WAKE_WIDTH;
    reg [31:0] cfg_target_wake = DEFAULT_TARGET_WAKE;

    reg [31:0] pps_phase       = 32'd0;
    reg [31:0] wake_phase      = 32'd0;
    reg [31:0] pps_count       = 32'd0;
    reg [31:0] wake_count      = 32'd0;
    reg [31:0] burst_emitted   = 32'd0;
    reg [31:0] cfar_count      = 32'd0;
    reg [31:0] rtt_timer       = 32'd0;
    reg        rtt_armed       = 1'b0;
    reg [31:0] last_rtt_cycles = 32'd0;

    // 2-FF CDC synchronizer + edge detector for return CFAR_HIT strobe
    reg [2:0] cfar_sync_sr = 3'b000;
    always @(posedge clk) begin
        if (!rst_n)
            cfar_sync_sr <= 3'b000;
        else
            cfar_sync_sr <= {cfar_sync_sr[1:0], cfar_hit_in};
    end
    wire cfar_sync = cfar_sync_sr[1];
    wire cfar_rise = cfar_sync_sr[1] && !cfar_sync_sr[2];

    wire pps_en_eff  = ctrl_enable && ctrl_pps_en;
    wire wake_en_eff = ctrl_enable && ctrl_wake_en && !(ctrl_burst_mode && burst_done);

    wire [31:0] safe_pps_period  = (cfg_pps_period  < 32'd2) ? 32'd2 : cfg_pps_period;
    wire [31:0] safe_wake_period = (cfg_wake_period < 32'd2) ? 32'd2 : cfg_wake_period;
    wire [31:0] safe_target_wake = (cfg_target_wake == 32'd0) ? 32'd1 : cfg_target_wake;

    // Pulse generator & RTT stopwatch
    always @(posedge clk) begin
        ev_burst_done <= 1'b0;

        if (!rst_n || clr_pulse) begin
            pps_phase       <= 32'd0;
            wake_phase      <= 32'd0;
            pps_out         <= 1'b0;
            wake_irq_out    <= 1'b0;
            burst_done      <= 1'b0;
            pps_count       <= 32'd0;
            wake_count      <= 32'd0;
            burst_emitted   <= 32'd0;
            cfar_count      <= 32'd0;
            rtt_timer       <= 32'd0;
            rtt_armed       <= 1'b0;
            last_rtt_cycles <= 32'd0;
        end else begin
            if (!ctrl_enable) begin
                pps_phase     <= 32'd0;
                wake_phase    <= 32'd0;
                pps_out       <= 1'b0;
                wake_irq_out  <= 1'b0;
                burst_done    <= 1'b0;
                burst_emitted <= 32'd0;
                rtt_armed     <= 1'b0;
            end else begin
                // 1PPS channel
                if (pps_en_eff) begin
                    if (pps_phase == 32'd0) begin
                        pps_out   <= 1'b1;
                        pps_count <= pps_count + 32'd1;
                    end else if (pps_phase >= cfg_pps_width) begin
                        pps_out <= 1'b0;
                    end
                    if ((pps_phase + 32'd1) >= safe_pps_period)
                        pps_phase <= 32'd0;
                    else
                        pps_phase <= pps_phase + 32'd1;
                end else begin
                    pps_phase <= 32'd0;
                    pps_out   <= 1'b0;
                end

                // WAKE_IRQ channel
                if (wake_en_eff) begin
                    if (wake_phase == 32'd0) begin
                        wake_irq_out  <= 1'b1;
                        wake_count    <= wake_count + 32'd1;
                        burst_emitted <= burst_emitted + 32'd1;
                        rtt_timer     <= 32'd0;
                        rtt_armed     <= 1'b1;
                    end else if (wake_phase >= cfg_wake_width) begin
                        wake_irq_out <= 1'b0;
                    end

                    if ((wake_phase + 32'd1) >= safe_wake_period) begin
                        wake_phase <= 32'd0;
                        if (ctrl_burst_mode && (burst_emitted >= safe_target_wake)) begin
                            wake_irq_out  <= 1'b0;
                            burst_done    <= 1'b1;
                            ev_burst_done <= 1'b1;
                        end
                    end else begin
                        wake_phase <= wake_phase + 32'd1;
                    end
                end else begin
                    wake_phase   <= 32'd0;
                    wake_irq_out <= 1'b0;
                end

                // Return CFAR_HIT edge stopwatch (preserve rtt_armed if a new WAKE period starts simultaneously)
                if (cfar_rise) begin
                    cfar_count <= cfar_count + 32'd1;
                    if (rtt_armed) begin
                        last_rtt_cycles <= rtt_timer;
                        if (!(wake_en_eff && (wake_phase == 32'd0))) begin
                            rtt_armed <= 1'b0;
                        end
                    end
                end else if (rtt_armed && !(wake_en_eff && (wake_phase == 32'd0)) &&
                             (rtt_timer != 32'hFFFF_FFFF)) begin
                    rtt_timer <= rtt_timer + 32'd1;
                end
            end
        end
    end

    // AXI4-Lite Slave Write FSM
    reg        aw_seen = 1'b0;
    reg [5:0]  aw_lat  = 6'd0;
    reg        w_seen  = 1'b0;
    reg [31:0] w_lat   = 32'd0;
    reg [3:0]  wst_lat = 4'd0;

    wire aw_take = s_axi_awvalid && s_axi_awready;
    wire w_take  = s_axi_wvalid  && s_axi_wready;
    wire wr_fire = (aw_seen || aw_take) && (w_seen || w_take) && (!s_axi_bvalid || s_axi_bready);
    wire [5:0]  eff_aw = aw_seen ? aw_lat  : s_axi_awaddr;
    wire [31:0] eff_w  = w_seen  ? w_lat   : s_axi_wdata;
    wire [3:0]  eff_ws = w_seen  ? wst_lat : s_axi_wstrb;

    wire [31:0] wmask = {{8{eff_ws[3]}}, {8{eff_ws[2]}}, {8{eff_ws[1]}}, {8{eff_ws[0]}}};

    always @(posedge clk) begin
        clr_pulse <= 1'b0;

        if (!rst_n) begin
            s_axi_awready   <= 1'b0;
            s_axi_wready    <= 1'b0;
            s_axi_bvalid    <= 1'b0;
            s_axi_bresp     <= AXI_OKAY;
            aw_seen         <= 1'b0;
            w_seen          <= 1'b0;
            ctrl_enable     <= 1'b0;
            ctrl_burst_mode <= 1'b0;
            ctrl_pps_en     <= 1'b1;
            ctrl_wake_en    <= 1'b1;
            cfg_pps_period  <= DEFAULT_PPS_PERIOD;
            cfg_pps_width   <= DEFAULT_PPS_WIDTH;
            cfg_wake_period <= DEFAULT_WAKE_PERIOD;
            cfg_wake_width  <= DEFAULT_WAKE_WIDTH;
            cfg_target_wake <= DEFAULT_TARGET_WAKE;
        end else begin
            s_axi_awready <= !aw_seen && !s_axi_bvalid;
            s_axi_wready  <= !w_seen  && !s_axi_bvalid;

            if (aw_take) begin
                aw_seen       <= 1'b1;
                aw_lat        <= s_axi_awaddr;
                s_axi_awready <= 1'b0;
            end
            if (w_take) begin
                w_seen       <= 1'b1;
                w_lat        <= s_axi_wdata;
                wst_lat      <= s_axi_wstrb;
                s_axi_wready <= 1'b0;
            end
            if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 1'b0;

            if (wr_fire) begin
                aw_seen      <= 1'b0;
                w_seen       <= 1'b0;
                s_axi_bresp  <= AXI_OKAY;
                s_axi_bvalid <= 1'b1;

                case (eff_aw[5:2])
                    4'h1: begin
                        if (eff_ws[0]) begin
                            ctrl_enable     <= eff_w[0];
                            ctrl_burst_mode <= eff_w[1];
                            ctrl_pps_en     <= eff_w[2];
                            ctrl_wake_en    <= eff_w[3];
                            clr_pulse       <= eff_w[4];
                        end
                    end
                    4'h3: cfg_pps_period  <= (cfg_pps_period  & ~wmask) | (eff_w & wmask);
                    4'h4: cfg_pps_width   <= (cfg_pps_width   & ~wmask) | (eff_w & wmask);
                    4'h5: cfg_wake_period <= (cfg_wake_period & ~wmask) | (eff_w & wmask);
                    4'h6: cfg_wake_width  <= (cfg_wake_width  & ~wmask) | (eff_w & wmask);
                    4'h7: cfg_target_wake <= (cfg_target_wake & ~wmask) | (eff_w & wmask);
                    default: ;
                endcase
            end
        end
    end

    // AXI4-Lite Slave Read FSM
    always @(posedge clk) begin
        if (!rst_n) begin
            s_axi_arready <= 1'b0;
            s_axi_rvalid  <= 1'b0;
            s_axi_rresp   <= AXI_OKAY;
            s_axi_rdata   <= 32'd0;
        end else begin
            s_axi_arready <= !s_axi_rvalid;
            if (s_axi_rvalid && s_axi_rready)
                s_axi_rvalid <= 1'b0;

            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rvalid  <= 1'b1;
                s_axi_rresp   <= AXI_OKAY;
                case (s_axi_araddr[5:2])
                    4'h0: s_axi_rdata <= 32'h5033_5359; // "P3SY"
                    4'h1: s_axi_rdata <= {28'd0, ctrl_wake_en, ctrl_pps_en, ctrl_burst_mode, ctrl_enable};
                    4'h2: s_axi_rdata <= {26'd0, pps_out, wake_irq_out, cfar_sync, burst_done, wake_en_eff, pps_en_eff};
                    4'h3: s_axi_rdata <= cfg_pps_period;
                    4'h4: s_axi_rdata <= cfg_pps_width;
                    4'h5: s_axi_rdata <= cfg_wake_period;
                    4'h6: s_axi_rdata <= cfg_wake_width;
                    4'h7: s_axi_rdata <= cfg_target_wake;
                    4'h8: s_axi_rdata <= pps_count;
                    4'h9: s_axi_rdata <= wake_count;
                    4'hA: s_axi_rdata <= cfar_count;
                    4'hB: s_axi_rdata <= last_rtt_cycles;
                    default: s_axi_rdata <= 32'd0;
                endcase
            end
        end
    end

    wire _unused_axil = &{1'b0, eff_aw[1:0], s_axi_araddr[1:0]};

endmodule

`default_nettype wire
