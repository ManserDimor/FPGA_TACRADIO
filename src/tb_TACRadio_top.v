`timescale 1ns / 1ps

module tb_TACRadio_top;

    reg        ref_clk;
    reg        ext_rst_n;
    reg        mmcm_pwr_good;
    reg        force_recalib;

    reg        pps_in;
    reg        pps_valid_in;

    reg  [3:0] tamper_sensors_in;
    reg        zeroize_cmd_in;
    reg        clear_tamper_cmd_in;

    reg        spi_sclk;
    reg        spi_cs_n;
    reg        spi_mosi;
    wire       spi_miso;

    reg        tx_data_valid;
    reg        tx_data_bit;
    reg        tx_data_is_ad;
    reg        tx_data_last;
    wire       tx_data_ready;

    wire       rx_dec_valid;
    wire       rx_dec_bit;

    wire       lvds_tx_clk_p;
    wire       lvds_tx_clk_n;
    wire       lvds_tx_i_p;
    wire       lvds_tx_i_n;
    wire       lvds_tx_q_p;
    wire       lvds_tx_q_n;
    wire       lvds_tx_frm;

    wire       mmcm_locked;
    wire       timing_locked;
    wire       anti_spoof_alert;
    wire       tdma_locked;
    wire       tdma_error;
    wire       tdma_schedule_start;
    wire [7:0] tdma_slot_index;
    wire       tdma_slot_active;
    wire       zeroize_active;
    wire       zeroize_done;
    wire       crypto_enable_n;
    wire       correlator_peak_strobe;

    TACRadio_top dut (
        .ref_clk               (ref_clk),
        .ext_rst_n             (ext_rst_n),
        .mmcm_pwr_good         (mmcm_pwr_good),
        .force_recalib         (force_recalib),
        .pps_in                (pps_in),
        .pps_valid_in          (pps_valid_in),
        .tamper_sensors_in     (tamper_sensors_in),
        .zeroize_cmd_in        (zeroize_cmd_in),
        .clear_tamper_cmd_in   (clear_tamper_cmd_in),
        .spi_sclk              (spi_sclk),
        .spi_cs_n              (spi_cs_n),
        .spi_mosi              (spi_mosi),
        .spi_miso              (spi_miso),
        .tx_data_valid         (tx_data_valid),
        .tx_data_bit           (tx_data_bit),
        .tx_data_is_ad         (tx_data_is_ad),
        .tx_data_last          (tx_data_last),
        .tx_data_ready         (tx_data_ready),
        .rx_dec_valid          (rx_dec_valid),
        .rx_dec_bit            (rx_dec_bit),
        .lvds_tx_clk_p         (lvds_tx_clk_p),
        .lvds_tx_clk_n         (lvds_tx_clk_n),
        .lvds_tx_i_p           (lvds_tx_i_p),
        .lvds_tx_i_n           (lvds_tx_i_n),
        .lvds_tx_q_p           (lvds_tx_q_p),
        .lvds_tx_q_n           (lvds_tx_q_n),
        .lvds_tx_frm           (lvds_tx_frm),
        .lvds_rx_clk_p         (lvds_tx_clk_p),
        .lvds_rx_clk_n         (lvds_tx_clk_n),
        .lvds_rx_i_p           (lvds_tx_i_p),
        .lvds_rx_i_n           (lvds_tx_i_n),
        .lvds_rx_q_p           (lvds_tx_q_p),
        .lvds_rx_q_n           (lvds_tx_q_n),
        .lvds_rx_frm           (lvds_tx_frm),
        .mmcm_locked           (mmcm_locked),
        .timing_locked         (timing_locked),
        .anti_spoof_alert      (anti_spoof_alert),
        .tdma_locked           (tdma_locked),
        .tdma_error            (tdma_error),
        .tdma_schedule_start   (tdma_schedule_start),
        .tdma_slot_index       (tdma_slot_index),
        .tdma_slot_active      (tdma_slot_active),
        .zeroize_active        (zeroize_active),
        .zeroize_done          (zeroize_done),
        .crypto_enable_n       (crypto_enable_n),
        .correlator_peak_strobe(correlator_peak_strobe)
    );

    initial ref_clk = 1'b0;
    always #5 ref_clk = ~ref_clk;

    integer errors;
    integer cyc;
    integer dec_cnt;

    always @(posedge ref_clk) begin
        if (!ext_rst_n) begin
            dec_cnt <= 0;
        end else if (rx_dec_valid) begin
            dec_cnt <= dec_cnt + 1;
        end
    end

    initial begin
        ext_rst_n           = 1'b0;
        mmcm_pwr_good       = 1'b1;
        force_recalib       = 1'b0;
        pps_in              = 1'b0;
        pps_valid_in        = 1'b1;
        tamper_sensors_in   = 4'b0000;
        zeroize_cmd_in      = 1'b0;
        clear_tamper_cmd_in = 1'b0;
        spi_sclk            = 1'b0;
        spi_cs_n            = 1'b1;
        spi_mosi            = 1'b0;
        tx_data_valid       = 1'b0;
        tx_data_bit         = 1'b0;
        tx_data_is_ad       = 1'b0;
        tx_data_last        = 1'b0;
        errors              = 0;

        $display("\n=== Option B+ Tactical SDR Top-Level Integration Check ===");

        repeat (10) @(posedge ref_clk);
        @(negedge ref_clk);
        ext_rst_n = 1'b1;

        cyc = 0;
        while (!mmcm_locked && (cyc < 200)) begin
            @(posedge ref_clk);
            cyc = cyc + 1;
        end
        #1;

        if (mmcm_locked && (crypto_enable_n === 1'b1)) begin
            $display("[PASS] T1: Clock MMCM locked in %0d cycles and crypto enabled", cyc);
        end else begin
            $display("[FAIL] T1: Startup lock failed (mmcm=%b crypto_en_n=%b)",
                     mmcm_locked, crypto_enable_n);
            errors = errors + 1;
        end

// T2: Pulse 1PPS and allow enough cycles for DPLL/TDMA observation
        repeat (50) @(posedge ref_clk);
        @(negedge ref_clk);
        pps_in = 1'b1;
        repeat (10) @(posedge ref_clk);
        @(negedge ref_clk);
        pps_in = 1'b0;

        repeat (2000) @(posedge ref_clk);
        #1;
        $display("[INFO] T2: Post-PPS activity check (timing_locked=%b tdma_locked=%b slot=%0d)",
                 timing_locked, tdma_locked, tdma_slot_index);

        // T3: Hold tamper sensor active long enough for glitch filter & zeroize FSM
        @(negedge ref_clk);
        tamper_sensors_in = 4'b0001;
        repeat (64) @(posedge ref_clk);
        #1;

        if ((crypto_enable_n === 1'b0) && (zeroize_active || zeroize_done)) begin
            $display("[PASS] T3: Tamper triggered zeroization and inhibited crypto_enable_n");
        end else begin
            $display("[FAIL] T3: Zeroization interlock failed (crypto_en_n=%b active=%b done=%b)",
                     crypto_enable_n, zeroize_active, zeroize_done);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("\n=== Result: ALL PASSED (dec_cnt=%0d) ===\n", dec_cnt);
        end else begin
            $display("\n=== Result: FAILURES (%0d) ===\n", errors);
        end
        $finish;
    end

    initial begin
        #5_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule