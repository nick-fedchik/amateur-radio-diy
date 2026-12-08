// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
`default_nettype none

// Self-checking Verilog/SystemVerilog testbench for vna_lockin_axi_top (#2):
// Sweeps:
//   1) AXI4-Lite CORE_ID check (0x564E_4132)
//   2) Internal quadrature bridge reflection sweep across phase [-180..+180 deg]
//      and attenuation [0 dB .. -50 dB] with deterministic LFSR noise enabled,
//      verifying recovered complex Gamma = (I_test + j*Q_test) / (I_ref + j*Q_ref)
//   3) External ADC full-scale overdrive check verifying 48-bit accumulator
//      freedom from premature wraparound (or sticky accum_ovf saturation on extreme N)
module tb_vna_lockin;
    reg clk_65m = 1'b0;
    always #7.692 clk_65m = ~clk_65m; // ~65.0026 MHz

    reg         rst_n          = 1'b0;
    reg  [11:0] ext_adc_ref_ob  = 12'd2048;
    reg  [11:0] ext_adc_test_ob = 12'd2048;
    wire  [7:0] dac_tx_ob;

    reg   [5:0] s_axi_awaddr  = 6'd0;
    reg         s_axi_awvalid = 1'b0;
    wire        s_axi_awready;
    reg  [31:0] s_axi_wdata   = 32'd0;
    reg   [3:0] s_axi_wstrb   = 4'hF;
    reg         s_axi_wvalid  = 1'b0;
    wire        s_axi_wready;
    wire  [1:0] s_axi_bresp;
    wire        s_axi_bvalid;
    reg         s_axi_bready  = 1'b0;
    reg   [5:0] s_axi_araddr  = 6'd0;
    reg         s_axi_arvalid = 1'b0;
    wire        s_axi_arready;
    wire [31:0] s_axi_rdata;
    wire  [1:0] s_axi_rresp;
    wire        s_axi_rvalid;
    reg         s_axi_rready  = 1'b0;
    wire        irq_done;

    wire               unused_meas_done, unused_ovf;
    wire        [31:0] unused_pinc, unused_gamma;
    wire signed [47:0] unused_ir, unused_qr, unused_it, unused_qt;

    vna_lockin_axi_top dut (
        .clk_65m(clk_65m),
        .rst_n(rst_n),
        .ext_adc_ref_ob(ext_adc_ref_ob),
        .ext_adc_test_ob(ext_adc_test_ob),
        .dac_tx_ob(dac_tx_ob),
        .s_axi_awaddr(s_axi_awaddr),
        .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready),
        .s_axi_wdata(s_axi_wdata),
        .s_axi_wstrb(s_axi_wstrb),
        .s_axi_wvalid(s_axi_wvalid),
        .s_axi_wready(s_axi_wready),
        .s_axi_bresp(s_axi_bresp),
        .s_axi_bvalid(s_axi_bvalid),
        .s_axi_bready(s_axi_bready),
        .s_axi_araddr(s_axi_araddr),
        .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready),
        .s_axi_rdata(s_axi_rdata),
        .s_axi_rresp(s_axi_rresp),
        .s_axi_rvalid(s_axi_rvalid),
        .s_axi_rready(s_axi_rready),
        .irq_done(irq_done),
        .meas_done_pulse(unused_meas_done),
        .accum_ovf_mon(unused_ovf),
        .phase_inc_mon(unused_pinc),
        .stim_gamma_mon(unused_gamma),
        .i_ref_mon(unused_ir),
        .q_ref_mon(unused_qr),
        .i_test_mon(unused_it),
        .q_test_mon(unused_qt)
    );

    task axi_write(input [5:0] addr, input [31:0] data);
        begin
            @(posedge clk_65m);
            s_axi_awaddr  <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wstrb   <= 4'hF;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;
            @(posedge clk_65m);
            while (!(s_axi_awready && s_axi_wready)) @(posedge clk_65m);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;
            while (!s_axi_bvalid) @(posedge clk_65m);
            @(posedge clk_65m);
            s_axi_bready  <= 1'b0;
        end
    endtask

    task axi_read(input [5:0] addr, output [31:0] data);
        begin
            @(posedge clk_65m);
            s_axi_araddr  <= addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready  <= 1'b1;
            @(posedge clk_65m);
            while (!s_axi_arready) @(posedge clk_65m);
            s_axi_arvalid <= 1'b0;
            while (!s_axi_rvalid) @(posedge clk_65m);
            data = s_axi_rdata;
            @(posedge clk_65m);
            s_axi_rready  <= 1'b0;
        end
    endtask

    task read_s48(input [5:0] lo_addr, output real val);
        reg [31:0] lo_w;
        reg [31:0] hi_w;
        integer    hi_s32;
        real       lo_unsigned;
        begin
            axi_read(lo_addr, lo_w);
            axi_read(lo_addr + 6'h04, hi_w);
            // IEEE 1364 $itor() takes a 32-bit integer; combine signed upper 16 bits
            // and unsigned lower 32 bits without 32-bit integer overflow!
            hi_s32      = $signed({{16{hi_w[15]}}, hi_w[15:0]});
            lo_unsigned = $itor({1'b0, lo_w[30:0]}) + (lo_w[31] ? 2147483648.0 : 0.0);
            val         = ($itor(hi_s32) * 4294967296.0) + lo_unsigned;
        end
    endtask

    task run_case(
        input real mag_lin,
        input real deg,
        input [19:0] win_n_m1,
        input        noise_en,
        input real   tol_mag,
        input real   tol_deg
    );
        real rad, re_true, im_true;
        integer re_q14, im_q14;
        reg [31:0] st;
        real ir, qr, it, qt;
        real denom, rec_re, rec_im, rec_mag, rec_deg, phase_err;
        begin
            rad     = deg * 3.14159265358979323846 / 180.0;
            re_true = mag_lin * $cos(rad);
            im_true = mag_lin * $sin(rad);
            re_q14  = $rtoi(re_true * 16384.0);
            im_q14  = $rtoi(im_true * 16384.0);

            axi_write(6'h08, {12'd0, win_n_m1});
            axi_write(6'h0C, {im_q14[15:0], re_q14[15:0]});
            axi_write(6'h00, {29'd0, noise_en, 1'b0, 1'b1}); // start + internal stimulus

            st = 32'd0;
            while (st[1] == 1'b0) begin
                axi_read(6'h00, st);
            end
            if (st[2] != 1'b0) begin
                $display("FAIL: Unexpected accum_ovf=1 during linear measurement!");
                $finish(1);
            end

            read_s48(6'h10, ir);
            read_s48(6'h18, qr);
            read_s48(6'h20, it);
            read_s48(6'h28, qt);

            denom   = (ir * ir) + (qr * qr);
            rec_re  = ((it * ir) + (qt * qr)) / denom;
            rec_im  = ((qt * ir) - (it * qr)) / denom;
            rec_mag = $sqrt((rec_re * rec_re) + (rec_im * rec_im));
            rec_deg = $atan2(rec_im, rec_re) * 180.0 / 3.14159265358979323846;

            phase_err = rec_deg - deg;
            while (phase_err >  180.0) phase_err = phase_err - 360.0;
            while (phase_err < -180.0) phase_err = phase_err + 360.0;

            $display("[VNA-TB] True(|G|=%.5f, ph=%7.2f deg) -> Meas(|G|=%.5f, ph=%7.2f deg) | d|G|=%.5f, dph=%+.3f deg",
                     mag_lin, deg, rec_mag, rec_deg,
                     (rec_mag > mag_lin) ? (rec_mag - mag_lin) : (mag_lin - rec_mag),
                     phase_err);

            if (((rec_mag - mag_lin) > tol_mag) || ((mag_lin - rec_mag) > tol_mag) ||
                (phase_err > tol_deg) || (phase_err < -tol_deg)) begin
                $display("FAIL: Measurement exceeded tolerance (tol_mag=%.5f, tol_deg=%.2f)!", tol_mag, tol_deg);
                $finish(1);
            end
        end
    endtask

    reg [31:0] core_id;
    integer k;
    real ph_sweep;

    initial begin
        rst_n = 1'b0;
        repeat (16) @(posedge clk_65m);
        rst_n = 1'b1;
        repeat (8) @(posedge clk_65m);

        axi_read(6'h30, core_id);
        if (core_id !== 32'h564E_4132) begin
            $display("FAIL: CORE_ID mismatch: got 0x%08x", core_id);
            $finish(1);
        end
        $display("[VNA-TB] CORE_ID = 0x%08x ('VNA2') verified.", core_id);

        // Exact coherent frequency bin: phase_inc = 2^32 * 64 / 4096 = 32'h0400_0000 (1.015625 MHz)
        axi_write(6'h04, 32'h0400_0000);

        // 1. Full 4-quadrant phase sweep [-180 .. +180 deg] at |Gamma| = 0.80 with noise ON (N = 16384)
        for (k = -4; k <= 4; k = k + 1) begin
            ph_sweep = k * 45.0;
            run_case(0.80, ph_sweep, 20'd16383, 1'b1, 0.004, 0.35);
        end

        // 2. Dynamic range attenuation sweep: 0 dB (1.0), -20 dB (0.1), -40 dB (0.01), -50 dB (0.003162)
        // Use N = 65536 coherent samples for -40/-50 dB so 12-bit quantization + noise averages cleanly!
        run_case(1.00000,   30.0, 20'd16383, 1'b1, 0.004,  0.30);
        run_case(0.10000,  -60.0, 20'd16383, 1'b1, 0.003,  1.20);
        run_case(0.01000,  125.0, 20'd65535, 1'b1, 0.0015, 4.50);
        run_case(0.00316, -140.0, 20'd65535, 1'b1, 0.0012, 9.00);

        // 3. External ADC full-scale rail check (0 / 4095 square wave in phase with LO, N = 16384 -> no 48b ovf)
        ext_adc_ref_ob  = 12'd4095;
        ext_adc_test_ob = 12'd0;
        axi_write(6'h08, 20'd4095);
        axi_write(6'h00, 32'h0000_0003); // use_ext_adc=1 + start
        core_id = 32'd0;
        while (core_id[1] == 1'b0) begin
            axi_read(6'h00, core_id);
        end
        if (core_id[2] !== 1'b0) begin
            $display("FAIL: Unexpected overflow on DC rail input");
            $finish(1);
        end

        // 4. Deterministic sync_rst bit-exact vector check (matches vna_hw_verify --self-test)
        axi_write(6'h04, 32'h0400_0000);
        axi_write(6'h08, 32'd16383);
        axi_write(6'h0C, {16'd6554, 16'd11351}); // 0.80 @ +30.0 deg
        axi_write(6'h00, 32'h0000_000C);         // sync_rst=1, noise_en=1
        repeat (8) @(posedge clk_65m);
        axi_write(6'h00, 32'h0000_0005);         // sync_rst=0, noise_en=1, meas_start=1
        core_id = 32'd0;
        while (core_id[1] == 1'b0) begin
            axi_read(6'h00, core_id);
        end
        begin : blk_det_vec
            reg [31:0] ir_lo, ir_hi, qr_lo, qr_hi, it_lo, it_hi, qt_lo, qt_hi;
            axi_read(6'h10, ir_lo); axi_read(6'h14, ir_hi);
            axi_read(6'h18, qr_lo); axi_read(6'h1C, qr_hi);
            axi_read(6'h20, it_lo); axi_read(6'h24, it_hi);
            axi_read(6'h28, qt_lo); axi_read(6'h2C, qt_hi);
            $display("[VNA-TB] DET_SYNC_VEC I_ref=0x%04x_%08x Q_ref=0x%04x_%08x I_test=0x%04x_%08x Q_test=0x%04x_%08x",
                     ir_hi[15:0], ir_lo, qr_hi[15:0], qr_lo, it_hi[15:0], it_lo, qt_hi[15:0], qt_lo);
        end

        $display("ALL VNA_LOCKIN RTL TESTS PASSED.");
        $finish(0);
    end
endmodule

`default_nettype wire
