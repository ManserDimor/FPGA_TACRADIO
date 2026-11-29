// Language: Verilog-2001
// Top-Level Integration Module for Option B+ Tactical SDR Waveform
// Target: XC7A35T-1CSG324I

`resetall
`timescale 1ns / 1ps
`default_nettype none

module TACRadio_top #(
    parameter integer DATA_WIDTH     = 13,
    parameter integer SW             = 3,
    parameter integer VITERBI_MAXLEN = 1024,
    parameter integer ILEAV_ROWS     = 8,
    parameter integer ILEAV_COLS     = 16,
    parameter integer NUM_SLOTS      = 6,
    parameter integer INDEX_WIDTH    = 8,
    parameter integer TAMPER_WIDTH   = 4,
    parameter [15:0]  PN_CODE_DEF    = 16'hB4E1
) (
    // External reference clock & power/reset controls
    input  wire                   ref_clk,
    input  wire                   ext_rst_n,
    input  wire                   mmcm_pwr_good,
    input  wire                   force_recalib,

    // 1PPS / timing reference input
    input  wire                   pps_in,
    input  wire                   pps_valid_in,

    // Tamper & zeroization inputs
    input  wire [TAMPER_WIDTH-1:0] tamper_sensors_in,
    input  wire                   zeroize_cmd_in,
    input  wire                   clear_tamper_cmd_in,

    // SPI slave control interface
    input  wire                   spi_sclk,
    input  wire                   spi_cs_n,
    input  wire                   spi_mosi,
    output wire                   spi_miso,

    // Baseband payload stream interface (TX data in / RX decoded data out)
    input  wire                   tx_data_valid,
    input  wire                   tx_data_bit,
    input  wire                   tx_data_is_ad,
    input  wire                   tx_data_last,
    output wire                   tx_data_ready,

    output wire                   rx_dec_valid,
    output wire                   rx_dec_bit,

    // 13-bit LVDS I/Q physical interface to AT86RF215IQ
    output wire                   lvds_tx_clk_p,
    output wire                   lvds_tx_clk_n,
    output wire                   lvds_tx_i_p,
    output wire                   lvds_tx_i_n,
    output wire                   lvds_tx_q_p,
    output wire                   lvds_tx_q_n,
    output wire                   lvds_tx_frm,

    input  wire                   lvds_rx_clk_p,
    input  wire                   lvds_rx_clk_n,
    input  wire                   lvds_rx_i_p,
    input  wire                   lvds_rx_i_n,
    input  wire                   lvds_rx_q_p,
    input  wire                   lvds_rx_q_n,
    input  wire                   lvds_rx_frm,

    // System status & TDMA monitoring outputs
    output wire                   mmcm_locked,
    output wire                   timing_locked,
    output wire                   anti_spoof_alert,
    output wire                   tdma_locked,
    output wire                   tdma_error,
    output wire                   tdma_schedule_start,
    output wire [INDEX_WIDTH-1:0] tdma_slot_index,
    output wire                   tdma_slot_active,
    output wire                   zeroize_active,
    output wire                   zeroize_done,
    output wire                   crypto_enable_n,
    output wire                   correlator_peak_strobe
);

    // -------------------------------------------------------------------------
    // 1. Clock Management, Soft-Reset Stretcher & Reset Sequencer
    // -------------------------------------------------------------------------
    wire clk_sys_100m;
    wire clk_dsp_25m;
    wire clk_chip_1m28;
    wire sys_rst;
    wire key_clear_strobe;
    wire cmd_soft_reset;

    // SPI & register-map reset stays independent of cmd_soft_reset to prevent
    // combinational/reset feedback loops and keep host SPI access responsive.
    wire spi_reg_rst_n = ~(sys_rst || key_clear_strobe);

    reg [2:0] soft_rst_cnt;
    wire      soft_rst_active = (soft_rst_cnt != 3'd0);
    wire      mod_rst_n       = ~(sys_rst || key_clear_strobe || soft_rst_active);

    always @(posedge clk_sys_100m) begin
        if (sys_rst || key_clear_strobe) begin
            soft_rst_cnt <= 3'd0;
        end else if (cmd_soft_reset) begin
            soft_rst_cnt <= 3'd4;
        end else if (soft_rst_cnt != 3'd0) begin
            soft_rst_cnt <= soft_rst_cnt - 3'd1;
        end
    end

    clk_mmcm_ctrl #(
        .LOCK_SETTLE_CYCLES(16),
        .CHIP_DIV_HALF_CYC (39),
        .DSP_DIV_HALF_CYC  (2)
    ) u_clk_mmcm_ctrl (
        .ref_clk      (ref_clk),
        .ext_rst_n    (ext_rst_n),
        .mmcm_pwr_good(mmcm_pwr_good),
        .force_recalib(force_recalib),
        .clk_sys_100m (clk_sys_100m),
        .clk_dsp_25m  (clk_dsp_25m),
        .clk_chip_1m28(clk_chip_1m28),
        .mmcm_locked  (mmcm_locked),
        .sys_rst      (sys_rst)
    );

    // -------------------------------------------------------------------------
    // 2. 1PPS DPLL Flywheel (200 ns Anti-Spoof Gate) & TDMA Slot Scheduler
    // -------------------------------------------------------------------------
    wire [1:0]  flywheel_state;
    wire        pps_valid_gnss;
    wire        spoof_jump_alert;
    wire        spoof_latched;
    wire        dpll_en_w;
    wire        xpps_out_w;
    wire        ipps_out_w;
    wire        ce_nco_w;
    wire        nco_out_w;
    wire        pps_gate_w;
    wire        xpps_missing_w;
    wire [31:0] kphi_w;
    wire [31:0] ncodrv_w;
    wire [31:0] nco_w;
    wire        pps_flywheel_out;
    wire        Lock;

    assign timing_locked    = Lock;
    assign anti_spoof_alert = spoof_jump_alert || spoof_latched;

    pps_dpll_flywheel #(
        .pAntiSpoofWinCycles(20)
    ) u_pps_dpll_flywheel (
        .Clk             (clk_sys_100m),
        .Rst             (sys_rst),
        .gnss_pps_in     (pps_in),
        .ota_beacon_valid(pps_valid_in),
        .ota_beacon_pulse(1'b0),
        .clear_spoof_flag(clear_tamper_cmd_in),
        .flywheel_state  (flywheel_state),
        .pps_valid_gnss  (pps_valid_gnss),
        .spoof_jump_alert(spoof_jump_alert),
        .spoof_latched   (spoof_latched),
        .DPLL_En         (dpll_en_w),
        .xPPS_Out        (xpps_out_w),
        .iPPS_Out        (ipps_out_w),
        .CE_NCO          (ce_nco_w),
        .NCO_Out         (nco_out_w),
        .PPSGate         (pps_gate_w),
        .Lock            (Lock),
        .xPPS_Missing    (xpps_missing_w),
        .Kphi            (kphi_w),
        .NCODrv          (ncodrv_w),
        .NCO             (nco_w),
        .pps_flywheel_out(pps_flywheel_out)
    );

    reg [47:0] ts_sec_r;
    reg [29:0] ts_nsec_r;
    reg        pps_flywheel_d;
    reg        ts_step_r;

    always @(posedge clk_sys_100m) begin
        if (sys_rst) begin
            ts_sec_r       <= 48'd0;
            ts_nsec_r      <= 30'd0;
            pps_flywheel_d <= 1'b0;
            ts_step_r      <= 1'b0;
        end else begin
            pps_flywheel_d <= pps_flywheel_out;
            ts_step_r      <= spoof_jump_alert;

            if (pps_flywheel_out && ~pps_flywheel_d) begin
                ts_sec_r  <= ts_sec_r + 48'd1;
                ts_nsec_r <= 30'd0;
            end else if (ts_nsec_r >= 30'd999_999_990) begin
                ts_sec_r  <= ts_sec_r + 48'd1;
                ts_nsec_r <= 30'd0;
            end else begin
                ts_nsec_r <= ts_nsec_r + 30'd10;
            end
        end
    end

    wire [95:0] ts_96 = {ts_sec_r, 2'b00, ts_nsec_r, 16'd0};
    wire        tdma_slot_start;
    wire        tdma_slot_end;
    wire [31:0] cfg_tdma_ctrl;
    wire        tdma_en_w = cfg_tdma_ctrl[0] || ~(|cfg_tdma_ctrl);

    tdma_scheduler #(
        .INDEX_WIDTH       (INDEX_WIDTH),
        .NUM_SLOTS         (NUM_SLOTS),
        .SCHEDULE_START_S  (48'd0),
        .SCHEDULE_START_NS (30'd0),
        .SCHEDULE_PERIOD_S (48'd0),
        .SCHEDULE_PERIOD_NS(30'd120_000_000),
        .TIMESLOT_PERIOD_S (48'd0),
        .TIMESLOT_PERIOD_NS(30'd20_000_000),
        .ACTIVE_PERIOD_S   (48'd0),
        .ACTIVE_PERIOD_NS  (30'd18_800_000)
    ) u_tdma_scheduler (
        .clk                          (clk_sys_100m),
        .rst                          (sys_rst),
        .input_ts_96                  (ts_96),
        .input_ts_step                (ts_step_r),
        .enable                       (tdma_en_w && (crypto_enable_n === 1'b1)),
        .input_schedule_start         (80'd0),
        .input_schedule_start_valid   (1'b0),
        .input_schedule_period        (80'd0),
        .input_schedule_period_valid  (1'b0),
        .input_timeslot_period        (80'd0),
        .input_timeslot_period_valid  (1'b0),
        .input_active_period          (80'd0),
        .input_active_period_valid    (1'b0),
        .locked                       (tdma_locked),
        .error                        (tdma_error),
        .schedule_start               (tdma_schedule_start),
        .timeslot_index               (tdma_slot_index),
        .timeslot_start               (tdma_slot_start),
        .timeslot_end                 (tdma_slot_end),
        .timeslot_active              (tdma_slot_active)
    );

    // -------------------------------------------------------------------------
    // 3. Tamper Zeroization Controller (<10 ms) & SPI Register Map
    // -------------------------------------------------------------------------
    wire        tamper_detected;
    wire        tamper_latched;
    wire [31:0] zeroize_elapsed_cycles;
    wire        cmd_zeroize_spi;
    wire        cmd_tdma_start;
    wire        cmd_dma_flush;
    wire        irq_mcu_w;

    wire [31:0] cfg_tdma_sf_len;
    wire [31:0] cfg_tdma_slot_len;
    wire [31:0] cfg_tdma_guard_len;
    wire [31:0] cfg_dpll_ctrl;
    wire [31:0] cfg_dpll_nco_trim;
    wire [31:0] cfg_dpll_kp;
    wire [31:0] cfg_dpll_ki;
    wire [31:0] cfg_dpll_jump_thresh;
    wire [31:0] cfg_comsec_ctrl;
    wire [31:0] cfg_transec_ctrl;
    wire [31:0] cfg_rake_ctrl;
    wire [31:0] cfg_demod_ctrl;
    wire [31:0] cfg_spread_sf;
    wire [31:0] cfg_burst_ctrl;
    wire [31:0] cfg_lvds_ctrl;
    wire [31:0] cfg_clk_ctrl;
    wire [31:0] cfg_tamper_ctrl;

    tamper_zeroize_ctrl #(
        .TAMPER_WIDTH      (TAMPER_WIDTH),
        .GLITCH_FILT_CYCLES(4),
        .ERASE_CYCLES      (32'd250_000),
        .VERIFY_CYCLES     (32'd50_000)
    ) u_tamper_zeroize_ctrl (
        .clk                   (clk_sys_100m),
        .rst                   (sys_rst),
        .tamper_sensors_in     (tamper_sensors_in),
        .zeroize_cmd           (zeroize_cmd_in || cmd_zeroize_spi),
        .clear_tamper_cmd      (clear_tamper_cmd_in),
        .tamper_detected       (tamper_detected),
        .tamper_latched        (tamper_latched),
        .zeroize_active        (zeroize_active),
        .key_clear_strobe      (key_clear_strobe),
        .crypto_enable_n       (crypto_enable_n),
        .zeroize_done          (zeroize_done),
        .zeroize_elapsed_cycles(zeroize_elapsed_cycles)
    );

    wire                  acorn_init_done;
    wire                  acorn_ready;
    wire                  acorn_out_valid;
    wire                  acorn_out_bit;
    wire                  acorn_tag_valid;
    wire [127:0]          acorn_tag_out;
    wire                  acorn_zeroized_flag;
    wire                  rx_iq_valid;
    wire [DATA_WIDTH-1:0] rx_i_13;
    wire [DATA_WIDTH-1:0] rx_q_13;
    wire                  rx_frame_err;

    spi_reg_map_top #(
        .ADDR_W  (16),
        .NUM_REGS(256)
    ) u_spi_reg_map_top (
        .clk_sys             (clk_sys_100m),
        .rst_n               (spi_reg_rst_n),
        .spi_sck             (spi_sclk),
        .spi_cs_n            (spi_cs_n),
        .spi_mosi            (spi_mosi),
        .spi_miso            (spi_miso),
        .status_tdma         ({29'd0, tdma_slot_active, tdma_locked, tdma_error}),
        .status_dpll         ({29'd0, anti_spoof_alert, Lock, xpps_missing_w}),
        .status_comsec       ({29'd0, acorn_tag_valid, acorn_init_done, acorn_zeroized_flag}),
        .status_transec      ({29'd0, rx_dec_valid, correlator_peak_strobe, 1'b0}),
        .status_rake         (32'd0),
        .status_modem        (32'd0),
        .status_burst        (32'd0),
        .status_lvds         ({29'd0, rx_frame_err, rx_iq_valid, lvds_tx_frm}),
        .status_clk          ({30'd0, mmcm_locked, ~sys_rst}),
        .status_tamper       ({28'd0, zeroize_done, zeroize_active, tamper_latched, tamper_detected}),
        .cfg_tdma_sf_len     (cfg_tdma_sf_len),
        .cfg_tdma_slot_len   (cfg_tdma_slot_len),
        .cfg_tdma_guard_len  (cfg_tdma_guard_len),
        .cfg_tdma_ctrl       (cfg_tdma_ctrl),
        .cfg_dpll_ctrl       (cfg_dpll_ctrl),
        .cfg_dpll_nco_trim   (cfg_dpll_nco_trim),
        .cfg_dpll_kp         (cfg_dpll_kp),
        .cfg_dpll_ki         (cfg_dpll_ki),
        .cfg_dpll_jump_thresh(cfg_dpll_jump_thresh),
        .cfg_comsec_ctrl     (cfg_comsec_ctrl),
        .cfg_transec_ctrl    (cfg_transec_ctrl),
        .cfg_rake_ctrl       (cfg_rake_ctrl),
        .cfg_demod_ctrl      (cfg_demod_ctrl),
        .cfg_spread_sf       (cfg_spread_sf),
        .cfg_burst_ctrl      (cfg_burst_ctrl),
        .cfg_lvds_ctrl       (cfg_lvds_ctrl),
        .cfg_clk_ctrl        (cfg_clk_ctrl),
        .cfg_tamper_ctrl     (cfg_tamper_ctrl),
        .cmd_soft_reset      (cmd_soft_reset),
        .cmd_zeroize         (cmd_zeroize_spi),
        .cmd_tdma_start      (cmd_tdma_start),
        .cmd_dma_flush       (cmd_dma_flush),
        .irq_mcu             (irq_mcu_w)
    );

    // -------------------------------------------------------------------------
    // 4. ACORN-128v2 COMSEC AEAD Core
    // -------------------------------------------------------------------------
    wire tx_gate_open = tdma_slot_active && (crypto_enable_n === 1'b1) && acorn_init_done;

    assign tx_data_ready = tx_gate_open && acorn_ready;

    acorn_128v2_core #(
        .INIT_STEPS(1792),
        .TAG_STEPS (512)
    ) u_acorn_128v2_core (
        .clk                (clk_sys_100m),
        .rst                (sys_rst),
        .key_clear_strobe   (key_clear_strobe),
        .crypto_enable_n    (crypto_enable_n),
        .load_key_iv        (cfg_comsec_ctrl[0]),
        .key_in             ({4{cfg_comsec_ctrl}}),
        .iv_in              ({4{cfg_transec_ctrl}}),
        .decrypt_mode       (cfg_comsec_ctrl[1]),
        .data_valid         (tx_data_valid && tx_gate_open),
        .data_bit           (tx_data_bit),
        .data_is_ad         (tx_data_is_ad),
        .data_last          (tx_data_last),
        .ready_for_data     (acorn_ready),
        .start_tag          (cfg_comsec_ctrl[2]),
        .init_done          (acorn_init_done),
        .data_out_valid     (acorn_out_valid),
        .data_out_bit       (acorn_out_bit),
        .tag_valid          (acorn_tag_valid),
        .tag_out            (acorn_tag_out),
        .zeroized_state_flag(acorn_zeroized_flag)
    );

    // -------------------------------------------------------------------------
    // 5. Convolutional Encoder (K=7, Rate 1/2) & TX Block Interleaver
    // -------------------------------------------------------------------------
    wire enc_in_ready;
    wire enc_out_valid;
    wire enc_out_g0;
    wire enc_out_g1;
    wire enc_out_last;

    conv_encoder_k7_r12 u_conv_encoder_k7_r12 (
        .clk       (clk_sys_100m),
        .rst       (sys_rst || key_clear_strobe || soft_rst_active),
        .in_valid  (acorn_out_valid && tx_gate_open),
        .in_bit    (acorn_out_bit),
        .in_last   (acorn_tag_valid),
        .in_ready  (enc_in_ready),
        .out_valid (enc_out_valid),
        .out_g0    (enc_out_g0),
        .out_g1    (enc_out_g1),
        .out_last  (enc_out_last)
    );

    wire tx_ileav_in_ready;
    wire tx_ileav_out_valid;
    wire tx_ileav_out_bit;
    wire tx_ileav_out_last;

    block_interleaver #(
        .ROWS(ILEAV_ROWS),
        .COLS(ILEAV_COLS)
    ) u_tx_block_interleaver (
        .clk              (clk_sys_100m),
        .rst              (sys_rst || key_clear_strobe || soft_rst_active),
        .deinterleave_mode(1'b0),
        .in_valid         (enc_out_valid && tx_gate_open),
        .in_bit           (enc_out_g0 ^ enc_out_g1),
        .in_last          (enc_out_last),
        .in_ready         (tx_ileav_in_ready),
        .out_valid        (tx_ileav_out_valid),
        .out_bit          (tx_ileav_out_bit),
        .out_last         (tx_ileav_out_last)
    );

    // -------------------------------------------------------------------------
    // 6. OQPSK Modulator & 13-Bit LVDS I/Q Interface to AT86RF215IQ
    // -------------------------------------------------------------------------
    reg [15:0] pn_active_reg;
    reg [3:0]  pn_chip_idx;

    always @(posedge clk_sys_100m) begin
        if (sys_rst || key_clear_strobe) begin
            pn_active_reg <= PN_CODE_DEF;
            pn_chip_idx   <= 4'd0;
        end else if (cfg_transec_ctrl[0]) begin
            pn_active_reg <= cfg_transec_ctrl[16:1];
            pn_chip_idx   <= 4'd0;
        end else if (clk_chip_1m28 && tx_ileav_out_valid) begin
            pn_chip_idx   <= pn_chip_idx + 4'd1;
        end
    end

    wire               spread_bit = tx_ileav_out_bit ^ pn_active_reg[pn_chip_idx];
    wire signed [15:0] tx_sym_i   = spread_bit ? 16'sd16384 : -16'sd16384;
    wire signed [15:0] tx_sym_q   = (~spread_bit) ? 16'sd16384 : -16'sd16384;

    localparam signed [15:0] RRC_C0 = 16'sd2048;
    localparam signed [15:0] RRC_C1 = 16'sd6144;
    localparam signed [15:0] RRC_C2 = 16'sd14336;
    localparam signed [15:0] RRC_C3 = 16'sd6144;
    localparam signed [15:0] RRC_C4 = 16'sd2048;

    wire               mod_sample_valid;
    wire signed [15:0] mod_tx_i_out;
    wire signed [15:0] mod_tx_q_out;
    wire signed [12:0] mod_lvds_i_out;
    wire signed [12:0] mod_lvds_q_out;
    wire [1:0]         mod_sps_phase_out;
    wire               lvds_tx_ready;

    oqpsk_modulator #(
        .IN_W    (16),
        .OUT_W   (16),
        .SPS     (4),
        .Q_OFFSET(2),
        .CNT_W   (2)
    ) u_oqpsk_modulator (
        .clk_sys      (clk_sys_100m),
        .rst_n        (mod_rst_n),
        .sym_en       (tx_ileav_out_valid && clk_chip_1m28),
        .burst_active (tx_gate_open),
        .burst_start  (tdma_slot_start),
        .tx_i_in      (tx_sym_i),
        .tx_q_in      (tx_sym_q),
        .rrc_c0       (RRC_C0),
        .rrc_c1       (RRC_C1),
        .rrc_c2       (RRC_C2),
        .rrc_c3       (RRC_C3),
        .rrc_c4       (RRC_C4),
        .sample_valid (mod_sample_valid),
        .tx_i_out     (mod_tx_i_out),
        .tx_q_out     (mod_tx_q_out),
        .lvds_i_out   (mod_lvds_i_out),
        .lvds_q_out   (mod_lvds_q_out),
        .sps_phase_out(mod_sps_phase_out)
    );

    lvds_iq_at86rf215 #(
        .DATA_WIDTH(DATA_WIDTH)
    ) u_lvds_iq_at86rf215 (
        .clk          (clk_sys_100m),
        .rst          (sys_rst),
        .tx_iq_valid  (mod_sample_valid && tx_gate_open && lvds_tx_ready),
        .tx_i_13      (mod_lvds_i_out),
        .tx_q_13      (mod_lvds_q_out),
        .tx_iq_ready  (lvds_tx_ready),
        .lvds_tx_clk_p(lvds_tx_clk_p),
        .lvds_tx_clk_n(lvds_tx_clk_n),
        .lvds_tx_i_p  (lvds_tx_i_p),
        .lvds_tx_i_n  (lvds_tx_i_n),
        .lvds_tx_q_p  (lvds_tx_q_p),
        .lvds_tx_q_n  (lvds_tx_q_n),
        .lvds_tx_frm  (lvds_tx_frm),
        .lvds_rx_clk_p(lvds_rx_clk_p),
        .lvds_rx_clk_n(lvds_rx_clk_n),
        .lvds_rx_i_p  (lvds_rx_i_p),
        .lvds_rx_i_n  (lvds_rx_i_n),
        .lvds_rx_q_p  (lvds_rx_q_p),
        .lvds_rx_q_n  (lvds_rx_q_n),
        .lvds_rx_frm  (lvds_rx_frm),
        .rx_iq_valid  (rx_iq_valid),
        .rx_i_13      (rx_i_13),
        .rx_q_13      (rx_q_13),
        .rx_frame_err (rx_frame_err)
    );

    // -------------------------------------------------------------------------
    // 7. RX 16-Tap Parallel Matched Filter, Deinterleaver & Viterbi Decoder
    // -------------------------------------------------------------------------
    wire signed [2:0] rx_soft_q3 = {~rx_i_13[DATA_WIDTH-1], rx_i_13[1:0]};
    wire              corr_valid;
    wire signed [7:0] corr_out;

    matched_filter_16tap #(
        .PN_CODE_DEFAULT(PN_CODE_DEF)
    ) u_matched_filter_16tap (
        .clk        (clk_sys_100m),
        .rst        (sys_rst),
        .din_valid  (rx_iq_valid),
        .din_q3     (rx_soft_q3),
        .pn_load    (cfg_transec_ctrl[0]),
        .pn_code_in (cfg_transec_ctrl[16:1]),
        .corr_valid (corr_valid),
        .corr_out   (corr_out)
    );

    assign correlator_peak_strobe = corr_valid && (corr_out >= 8'sd24);

    wire rx_deilv_in_ready;
    wire rx_deilv_out_valid;
    wire rx_deilv_out_bit;
    wire rx_deilv_out_last;

    block_interleaver #(
        .ROWS(ILEAV_ROWS),
        .COLS(ILEAV_COLS)
    ) u_rx_block_interleaver (
        .clk              (clk_sys_100m),
        .rst              (sys_rst),
        .deinterleave_mode(1'b1),
        .in_valid         (corr_valid),
        .in_bit           (~corr_out[7]),
        .in_last          (tdma_slot_end),
        .in_ready         (rx_deilv_in_ready),
        .out_valid        (rx_deilv_out_valid),
        .out_bit          (rx_deilv_out_bit),
        .out_last         (rx_deilv_out_last)
    );

    wire [SW-1:0] vit_sym0 = rx_deilv_out_bit ? {SW{1'b1}} : {SW{1'b0}};
    wire [SW-1:0] vit_sym1 = rx_deilv_out_bit ? {SW{1'b1}} : {SW{1'b0}};

    viterbi #(
        .SW    (SW),
        .MAXLEN(VITERBI_MAXLEN)
    ) u_viterbi (
        .clk       (clk_sys_100m),
        .rst       (sys_rst || key_clear_strobe || soft_rst_active),
        .in_valid  (rx_deilv_out_valid),
        .in_sym0   (vit_sym0),
        .in_sym1   (vit_sym1),
        .in_last   (rx_deilv_out_last),
        .out_valid (rx_dec_valid),
        .out_bit   (rx_dec_bit)
    );

    // Reference auxiliary control/status buses to keep synthesis/lint clean
    wire unused_bus = clk_dsp_25m ^ tamper_detected ^ acorn_zeroized_flag ^
                      enc_in_ready ^ tx_ileav_out_last ^ (^mod_tx_i_out) ^
                      (^mod_tx_q_out) ^ (^mod_sps_phase_out) ^ rx_q_13[0] ^
                      rx_frame_err ^ rx_deilv_in_ready ^ (^acorn_tag_out) ^
                      (^zeroize_elapsed_cycles) ^ (^flywheel_state) ^
                      pps_valid_gnss ^ dpll_en_w ^ xpps_out_w ^ ipps_out_w ^
                      ce_nco_w ^ nco_out_w ^ pps_gate_w ^ xpps_missing_w ^
                      (^kphi_w) ^ (^ncodrv_w) ^ (^nco_w) ^ irq_mcu_w ^
                      cmd_tdma_start ^ cmd_dma_flush ^ (^cfg_tdma_sf_len) ^
                      (^cfg_tdma_slot_len) ^ (^cfg_tdma_guard_len) ^
                      (^cfg_dpll_ctrl) ^ (^cfg_dpll_nco_trim) ^ (^cfg_dpll_kp) ^
                      (^cfg_dpll_ki) ^ (^cfg_dpll_jump_thresh) ^
                      (^cfg_rake_ctrl) ^ (^cfg_demod_ctrl) ^ (^cfg_spread_sf) ^
                      (^cfg_burst_ctrl) ^ (^cfg_lvds_ctrl) ^ (^cfg_clk_ctrl) ^
                      (^cfg_tamper_ctrl);

endmodule

`resetall