`timescale 1ns / 1ps

module spi_reg_map_top #(
    parameter ADDR_W   = 16,
    parameter NUM_REGS = 256
)(
    input  wire         clk_sys,
    input  wire         rst_n,

    input  wire         spi_sck,
    input  wire         spi_cs_n,
    input  wire         spi_mosi,
    output wire         spi_miso,

    input  wire [31:0]  status_tdma,
    input  wire [31:0]  status_dpll,
    input  wire [31:0]  status_comsec,
    input  wire [31:0]  status_transec,
    input  wire [31:0]  status_rake,
    input  wire [31:0]  status_modem,
    input  wire [31:0]  status_burst,
    input  wire [31:0]  status_lvds,
    input  wire [31:0]  status_clk,
    input  wire [31:0]  status_tamper,

    output wire [31:0]  cfg_tdma_sf_len,
    output wire [31:0]  cfg_tdma_slot_len,
    output wire [31:0]  cfg_tdma_guard_len,
    output wire [31:0]  cfg_tdma_ctrl,
    output wire [31:0]  cfg_dpll_ctrl,
    output wire [31:0]  cfg_dpll_nco_trim,
    output wire [31:0]  cfg_dpll_kp,
    output wire [31:0]  cfg_dpll_ki,
    output wire [31:0]  cfg_dpll_jump_thresh,
    output wire [31:0]  cfg_comsec_ctrl,
    output wire [31:0]  cfg_transec_ctrl,
    output wire [31:0]  cfg_rake_ctrl,
    output wire [31:0]  cfg_demod_ctrl,
    output wire [31:0]  cfg_spread_sf,
    output wire [31:0]  cfg_burst_ctrl,
    output wire [31:0]  cfg_lvds_ctrl,
    output wire [31:0]  cfg_clk_ctrl,
    output wire [31:0]  cfg_tamper_ctrl,

    output wire         cmd_soft_reset,
    output wire         cmd_zeroize,
    output wire         cmd_tdma_start,
    output wire         cmd_dma_flush,

    output wire         irq_mcu
);

    wire [ADDR_W-1:0] spi_addr;
    wire [31:0]       spi_wdata;
    wire [3:0]        spi_wstrb;
    wire              spi_wr;
    wire              spi_rd;
    wire [31:0]       spi_rdata;
    wire              spi_busy;
    wire              spi_proto_error;

    spi_slave #(.ADDR_W(ADDR_W)) u_spi_slave (
        .clk_sys        (clk_sys),
        .rst_n          (rst_n),
        .spi_sck        (spi_sck),
        .spi_cs_n       (spi_cs_n),
        .spi_mosi       (spi_mosi),
        .spi_miso       (spi_miso),
        .reg_addr       (spi_addr),
        .reg_wdata      (spi_wdata),
        .reg_wstrb      (spi_wstrb),
        .reg_wr         (spi_wr),
        .reg_rd         (spi_rd),
        .reg_rdata      (spi_rdata),
        .busy           (spi_busy),
        .proto_error    (spi_proto_error)
    );

    reg_file #(.NUM_REGS(NUM_REGS), .ADDR_W(ADDR_W)) u_reg_file (
        .clk_sys             (clk_sys),
        .rst_n               (rst_n),
        .addr                (spi_addr),
        .wdata               (spi_wdata),
        .wstrb               (spi_wstrb),
        .wr                  (spi_wr),
        .rd                  (spi_rd),
        .rdata               (spi_rdata),
        .status_tdma         (status_tdma),
        .status_dpll         (status_dpll),
        .status_comsec       (status_comsec),
        .status_transec      (status_transec),
        .status_rake         (status_rake),
        .status_modem        (status_modem),
        .status_burst        (status_burst),
        .status_lvds         (status_lvds),
        .status_clk          (status_clk),
        .status_tamper       (status_tamper),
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
        .cmd_zeroize         (cmd_zeroize),
        .cmd_tdma_start      (cmd_tdma_start),
        .cmd_dma_flush       (cmd_dma_flush),
        .irq_mcu             (irq_mcu)
    );

endmodule