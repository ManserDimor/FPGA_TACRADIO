`timescale 1ns / 1ps

module reg_file #(
    parameter NUM_REGS = 256,
    parameter ADDR_W   = 16
)(
    input  wire              clk_sys,
    input  wire              rst_n,

    // Register bus
    input  wire [ADDR_W-1:0] addr,
    input  wire [31:0]       wdata,
    input  wire [3:0]        wstrb,
    input  wire              wr,
    input  wire              rd,
    output reg  [31:0]       rdata,        // COMBINATIONAL

    // ---- Status inputs from other modules ----
    input  wire [31:0] status_tdma,
    input  wire [31:0] status_dpll,
    input  wire [31:0] status_comsec,
    input  wire [31:0] status_transec,
    input  wire [31:0] status_rake,
    input  wire [31:0] status_modem,
    input  wire [31:0] status_burst,
    input  wire [31:0] status_lvds,
    input  wire [31:0] status_clk,
    input  wire [31:0] status_tamper,

    // ---- Config outputs to modules ----
    output wire [31:0] cfg_tdma_sf_len,
    output wire [31:0] cfg_tdma_slot_len,
    output wire [31:0] cfg_tdma_guard_len,
    output wire [31:0] cfg_tdma_ctrl,
    output wire [31:0] cfg_dpll_ctrl,
    output wire [31:0] cfg_dpll_nco_trim,
    output wire [31:0] cfg_dpll_kp,
    output wire [31:0] cfg_dpll_ki,
    output wire [31:0] cfg_dpll_jump_thresh,
    output wire [31:0] cfg_comsec_ctrl,
    output wire [31:0] cfg_transec_ctrl,
    output wire [31:0] cfg_rake_ctrl,
    output wire [31:0] cfg_demod_ctrl,
    output wire [31:0] cfg_spread_sf,
    output wire [31:0] cfg_burst_ctrl,
    output wire [31:0] cfg_lvds_ctrl,
    output wire [31:0] cfg_clk_ctrl,
    output wire [31:0] cfg_tamper_ctrl,

    // ---- Command strobes ----
    output wire        cmd_soft_reset,
    output wire        cmd_zeroize,
    output wire        cmd_tdma_start,
    output wire        cmd_dma_flush,

    // ---- Interrupt to MCU ----
    output wire        irq_mcu
);

    // ======================================================
    // R/W register array (addresses 0x000–0x3FF)
    // ======================================================
    reg [31:0] regs [0:NUM_REGS-1];
    integer i;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < NUM_REGS; i = i + 1) regs[i] <= 32'h0;
        end else if (wr && (addr[15:10] == 6'b000000)) begin
            if (wstrb[0]) regs[addr[9:2]][7:0]   <= wdata[7:0];
            if (wstrb[1]) regs[addr[9:2]][15:8]  <= wdata[15:8];
            if (wstrb[2]) regs[addr[9:2]][23:16] <= wdata[23:16];
            if (wstrb[3]) regs[addr[9:2]][31:24] <= wdata[31:24];
        end
    end

    // ======================================================
    // Config outputs (address >> 2)
    // ======================================================
    assign cfg_tdma_sf_len      = regs[8'h10];
    assign cfg_tdma_slot_len    = regs[8'h11];
    assign cfg_tdma_guard_len   = regs[8'h12];
    assign cfg_tdma_ctrl        = regs[8'h13];
    assign cfg_dpll_ctrl        = regs[8'h20];
    assign cfg_dpll_nco_trim    = regs[8'h21];
    assign cfg_dpll_kp          = regs[8'h23];
    assign cfg_dpll_ki          = regs[8'h24];
    assign cfg_dpll_jump_thresh = regs[8'h25];
    assign cfg_comsec_ctrl      = regs[8'h30];
    assign cfg_transec_ctrl     = regs[8'h40];
    assign cfg_rake_ctrl        = regs[8'h58];
    assign cfg_demod_ctrl       = regs[8'h76];
    assign cfg_spread_sf        = regs[8'h61];
    assign cfg_burst_ctrl       = regs[8'h80];
    assign cfg_lvds_ctrl        = regs[8'h90];
    assign cfg_clk_ctrl         = regs[8'hA0];
    assign cfg_tamper_ctrl      = regs[8'hB0];

    // ======================================================
    // Command strobes (combinational decode of writes)
    // ======================================================
    assign cmd_soft_reset = wr && (addr == 16'h000C) && wdata[0];
    assign cmd_zeroize    = wr && (addr == 16'h02C8) && (wdata == 32'hDEAD_BEEF);
    assign cmd_tdma_start = wr && (addr == 16'h0050) && wdata[0];
    assign cmd_dma_flush  = wr && (addr == 16'h0310) && wdata[0];

    // ======================================================
    // Interrupt controller
    // ======================================================
    reg  [31:0] irq_status;
    reg  [31:0] irq_mask;
    reg  [31:0] irq_polarity;

    wire [31:0] irq_src;
    assign irq_src[0]    = status_dpll[1];
    assign irq_src[1]    = status_tdma[0];
    assign irq_src[2]    = status_tamper[0];
    assign irq_src[3]    = status_comsec[0];
    assign irq_src[4]    = status_modem[31];
    assign irq_src[31:5] = 27'h0;

    integer k;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            irq_status   <= 32'h0;
            irq_mask     <= 32'h0;
            irq_polarity <= 32'h0;
        end else begin
            if (wr && (addr == 16'h0024)) irq_mask     <= wdata;
            if (wr && (addr == 16'h002C)) irq_polarity <= wdata;
            if (wr && (addr == 16'h0028)) begin
                for (k = 0; k < 32; k = k + 1)
                    if (wdata[k] && irq_polarity[k]) irq_status[k] <= 1'b0;
            end
            for (k = 0; k < 32; k = k + 1) begin
                if (irq_polarity[k]) begin
                    if (irq_src[k] && !irq_status[k]) irq_status[k] <= 1'b1;
                end else begin
                    irq_status[k] <= irq_src[k];
                end
            end
        end
    end

    assign irq_mcu = |(irq_status & ~irq_mask);

    // ======================================================
    // Read mux — COMBINATIONAL (no register, no valid strobe)
    // ======================================================
    always @(*) begin
        case (addr[15:2])
            14'h0000: rdata = 32'hAB15_0001;            // ID
            14'h0001: rdata = 32'h0100_0000;            // VERSION
            14'h0003: rdata = regs[8'h03];           // CTRL
            14'h0008: rdata = irq_status;                // IRQ_STATUS
            14'h0009: rdata = irq_mask;                  // IRQ_MASK
            14'h000B: rdata = irq_polarity;              // IRQ_POLARITY
            14'h0016: rdata = status_tdma;               // 0x058
            14'h0026: rdata = status_dpll;               // 0x098
            14'h003E: rdata = status_comsec;             // 0x0F8
            14'h003F: rdata = 32'h0;                     // 0x0FC
            14'h005C: rdata = status_rake;               // 0x170
            14'h007B: rdata = status_modem;              // 0x1EC
            14'h0085: rdata = status_burst;              // 0x214
            14'h0092: rdata = status_lvds;               // 0x248
            14'h00A9: rdata = status_clk;                // 0x2A4
            14'h00B1: rdata = status_tamper;             // 0x2C4
            default: begin
                if (addr[15:10] == 6'b000000)
                    rdata = regs[addr[9:2]];
                else
                    rdata = 32'h0;
            end
        endcase
    end

endmodule