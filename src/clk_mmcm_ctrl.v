// Language: Verilog-2001
// Clock Management & Reset Sequencer (MMCM/PLL wrapper model)
// Pure Verilog-2001, zero-warning Verilator / Yosys / Gowin build.

`resetall
`timescale 1ns / 1ps
`default_nettype none

module clk_mmcm_ctrl #(
    parameter integer LOCK_SETTLE_CYCLES = 16,
    parameter integer CHIP_DIV_HALF_CYC  = 39,   // ~1.28 MHz toggle from 100 MHz (100e6 / (2*39) = 1.282 MHz)
    parameter integer DSP_DIV_HALF_CYC   = 2     // 25 MHz toggle from 100 MHz (100e6 / (2*2) = 25 MHz)
) (
    input  wire       ref_clk,
    input  wire       ext_rst_n,         // Active-low external reset
    input  wire       mmcm_pwr_good,     // Analog/MMCM power-good status
    input  wire       force_recalib,     // Optional recalibration / relock pulse

    // Generated clock & reset outputs
    output wire       clk_sys_100m,
    output reg        clk_dsp_25m,
    output reg        clk_chip_1m28,
    output reg        mmcm_locked,
    output wire       sys_rst            // Active-high synchronous reset for RTL blocks
);

    localparam [1:0]
        ST_UNLOCKED = 2'd0,
        ST_LOCKING  = 2'd1,
        ST_LOCKED   = 2'd2;

    reg [1:0]  lock_state;
    integer    lock_cnt;
    integer    dsp_half_cnt;
    integer    chip_half_cnt;
    reg        clk_sys_100m_raw;

    wire ext_rst = ~ext_rst_n;

    // Hold system reset asserted whenever external reset is active or MMCM is not locked
    assign sys_rst = ext_rst || (~mmcm_locked);

`ifdef GOWIN
    CLKBUF u_clkbuf_sys_100m (
        .I(clk_sys_100m_raw),
        .O(clk_sys_100m)
    );
`else
    assign clk_sys_100m = clk_sys_100m_raw;
`endif

    always @(posedge ref_clk) begin
        if (ext_rst || (~mmcm_pwr_good) || force_recalib) begin
            lock_state       <= ST_UNLOCKED;
            lock_cnt         <= 0;
            mmcm_locked      <= 1'b0;
            clk_sys_100m_raw <= 1'b0;
            clk_dsp_25m      <= 1'b0;
            clk_chip_1m28    <= 1'b0;
            dsp_half_cnt     <= 0;
            chip_half_cnt    <= 0;
        end else begin
            clk_sys_100m_raw <= ~clk_sys_100m_raw;

            if (dsp_half_cnt >= (DSP_DIV_HALF_CYC - 1)) begin
                dsp_half_cnt <= 0;
                clk_dsp_25m  <= ~clk_dsp_25m;
            end else begin
                dsp_half_cnt <= dsp_half_cnt + 1;
            end

            if (chip_half_cnt >= (CHIP_DIV_HALF_CYC - 1)) begin
                chip_half_cnt <= 0;
                clk_chip_1m28 <= ~clk_chip_1m28;
            end else begin
                chip_half_cnt <= chip_half_cnt + 1;
            end

            case (lock_state)
                ST_UNLOCKED: begin
                    mmcm_locked <= 1'b0;
                    lock_cnt    <= 1;
                    lock_state  <= ST_LOCKING;
                end

                ST_LOCKING: begin
                    mmcm_locked <= 1'b0;
                    if (lock_cnt >= LOCK_SETTLE_CYCLES) begin
                        mmcm_locked <= 1'b1;
                        lock_state  <= ST_LOCKED;
                    end else begin
                        lock_cnt <= lock_cnt + 1;
                    end
                end

                ST_LOCKED: begin
                    mmcm_locked <= 1'b1;
                end

                default: begin
                    lock_state  <= ST_UNLOCKED;
                    mmcm_locked <= 1'b0;
                end
            endcase
        end
    end

endmodule

`resetall