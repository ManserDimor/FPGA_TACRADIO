// Language: Verilog-2001
// Drop-in SPI Register Map Top for TACRadio_top

`resetall
`timescale 1ns / 1ps
`default_nettype none

module spi_reg_map_top #(
    parameter integer ADDR_W   = 16,
    parameter integer NUM_REGS = 256
) (
    input  wire        clk_sys,
    input  wire        rst_n,

    // SPI slave interface
    input  wire        spi_sck,
    input  wire        spi_cs_n,
    input  wire        spi_mosi,
    output reg         spi_miso,

    // Status inputs (read-only)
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

    // Configuration register outputs (read/write)
    output reg  [31:0] cfg_tdma_sf_len,
    output reg  [31:0] cfg_tdma_slot_len,
    output reg  [31:0] cfg_tdma_guard_len,
    output reg  [31:0] cfg_tdma_ctrl,
    output reg  [31:0] cfg_dpll_ctrl,
    output reg  [31:0] cfg_dpll_nco_trim,
    output reg  [31:0] cfg_dpll_kp,
    output reg  [31:0] cfg_dpll_ki,
    output reg  [31:0] cfg_dpll_jump_thresh,
    output reg  [31:0] cfg_comsec_ctrl,
    output reg  [31:0] cfg_transec_ctrl,
    output reg  [31:0] cfg_rake_ctrl,
    output reg  [31:0] cfg_demod_ctrl,
    output reg  [31:0] cfg_spread_sf,
    output reg  [31:0] cfg_burst_ctrl,
    output reg  [31:0] cfg_lvds_ctrl,
    output reg  [31:0] cfg_clk_ctrl,
    output reg  [31:0] cfg_tamper_ctrl,

    // Pulse command outputs (self-clearing 1-cycle strobes)
    output reg         cmd_soft_reset,
    output reg         cmd_zeroize,
    output reg         cmd_tdma_start,
    output reg         cmd_dma_flush,

    // Interrupt output to host MCU
    output reg         irq_mcu
);

    // -------------------------------------------------------------------------
    // 1. Synchronize SPI Pins into clk_sys Domain
    // -------------------------------------------------------------------------
    reg sck_s1, sck_s2, sck_prev;
    reg cs_s1,  cs_s2;
    reg mosi_s1, mosi_s2;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sck_s1   <= 1'b0;
            sck_s2   <= 1'b0;
            sck_prev <= 1'b0;
            cs_s1    <= 1'b1;
            cs_s2    <= 1'b1;
            mosi_s1  <= 1'b0;
            mosi_s2  <= 1'b0;
        end else begin
            sck_s1   <= spi_sck;
            sck_s2   <= sck_s1;
            sck_prev <= sck_s2;
            cs_s1    <= spi_cs_n;
            cs_s2    <= cs_s1;
            mosi_s1  <= spi_mosi;
            mosi_s2  <= mosi_s1;
        end
    end

    wire sck_posedge = (~sck_prev) && sck_s2;
    wire sck_negedge = sck_prev && (~sck_s2);
    wire cs_active   = ~cs_s2;

    // -------------------------------------------------------------------------
    // 2. SPI Transaction Shift Engine (1-bit R/W + 15-bit addr + 32-bit data)
    //    Protocol frame: [47] 1=WR / 0=RD, [46:32] 15-bit word address,
    //                    [31:0] 32-bit write data / readback shift out
    // -------------------------------------------------------------------------
    reg [5:0]  bit_cnt;
    reg [47:0] rx_shift;
    reg [31:0] tx_shift;

    reg        wr_req_q;
    reg        rd_req_q;
    reg [14:0] addr_q;
    reg [31:0] wdata_q;

    wire [31:0] read_mux_stage2;
    wire        read_valid_stage2;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            bit_cnt     <= 6'd0;
            rx_shift    <= 48'd0;
            tx_shift    <= 32'd0;
            wr_req_q    <= 1'b0;
            rd_req_q    <= 1'b0;
            addr_q      <= 15'd0;
            wdata_q     <= 32'd0;
            spi_miso    <= 1'b0;
        end else begin
            wr_req_q <= 1'b0;
            rd_req_q <= 1'b0;

            if (read_valid_stage2 && !cs_active) begin
                tx_shift <= read_mux_stage2;
            end

            if (!cs_active) begin
                bit_cnt  <= 6'd0;
                rx_shift <= 48'd0;
                spi_miso <= 1'b0;
            end else begin
                if (sck_posedge) begin
                    rx_shift <= {rx_shift[46:0], mosi_s2};

                    // At bit 15 (after R/W + 15-bit address are clocked in),
                    // issue an early read prefetch so tx_shift is ready for data bits
                    if (bit_cnt == 6'd15 && !rx_shift[15]) begin
                        rd_req_q <= 1'b1;
                        addr_q   <= {rx_shift[13:0], mosi_s2};
                    end

                    // At bit 47 (full 48-bit frame shifted in)
                    if (bit_cnt == 6'd47) begin
                        addr_q <= rx_shift[46:32];
                        if (rx_shift[47]) begin
                            wr_req_q <= 1'b1;
                            wdata_q  <= {rx_shift[30:0], mosi_s2};
                        end
                        bit_cnt <= 6'd0;
                    end else begin
                        bit_cnt <= bit_cnt + 6'd1;
                    end
                end

                if (read_valid_stage2 && (bit_cnt >= 6'd16)) begin
                    tx_shift <= read_mux_stage2;
                end

                if (sck_negedge) begin
                    if (bit_cnt >= 6'd16 && bit_cnt <= 6'd47) begin
                        spi_miso <= tx_shift[31];
                        tx_shift <= {tx_shift[30:0], 1'b0};
                    end else begin
                        spi_miso <= 1'b0;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. Pipelined Register Writes & Command Strobes
    // -------------------------------------------------------------------------
    reg        wr_en_r;
    reg [14:0] wr_addr_r;
    reg [31:0] wr_data_r;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            wr_en_r   <= 1'b0;
            wr_addr_r <= 15'd0;
            wr_data_r <= 32'd0;
        end else begin
            wr_en_r   <= wr_req_q;
            wr_addr_r <= addr_q;
            wr_data_r <= wdata_q;
        end
    end

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            cfg_tdma_sf_len      <= 32'd0;
            cfg_tdma_slot_len    <= 32'd0;
            cfg_tdma_guard_len   <= 32'd0;
            cfg_tdma_ctrl        <= 32'd1;
            cfg_dpll_ctrl        <= 32'd0;
            cfg_dpll_nco_trim    <= 32'd0;
            cfg_dpll_kp          <= 32'd0;
            cfg_dpll_ki          <= 32'd0;
            cfg_dpll_jump_thresh <= 32'd0;
            cfg_comsec_ctrl      <= 32'd0;
            cfg_transec_ctrl     <= 32'd0;
            cfg_rake_ctrl        <= 32'd0;
            cfg_demod_ctrl       <= 32'd0;
            cfg_spread_sf        <= 32'd0;
            cfg_burst_ctrl       <= 32'd0;
            cfg_lvds_ctrl        <= 32'd0;
            cfg_clk_ctrl         <= 32'd0;
            cfg_tamper_ctrl      <= 32'd0;
            cmd_soft_reset       <= 1'b0;
            cmd_zeroize          <= 1'b0;
            cmd_tdma_start       <= 1'b0;
            cmd_dma_flush        <= 1'b0;
        end else begin
            cmd_soft_reset <= 1'b0;
            cmd_zeroize    <= 1'b0;
            cmd_tdma_start <= 1'b0;
            cmd_dma_flush  <= 1'b0;

            if (wr_en_r) begin
                case (wr_addr_r[7:0])
                    8'h10: cfg_tdma_sf_len      <= wr_data_r;
                    8'h11: cfg_tdma_slot_len    <= wr_data_r;
                    8'h12: cfg_tdma_guard_len   <= wr_data_r;
                    8'h13: cfg_tdma_ctrl        <= wr_data_r;
                    8'h20: cfg_dpll_ctrl        <= wr_data_r;
                    8'h21: cfg_dpll_nco_trim    <= wr_data_r;
                    8'h22: cfg_dpll_kp          <= wr_data_r;
                    8'h23: cfg_dpll_ki          <= wr_data_r;
                    8'h24: cfg_dpll_jump_thresh <= wr_data_r;
                    8'h30: cfg_comsec_ctrl      <= wr_data_r;
                    8'h31: cfg_transec_ctrl     <= wr_data_r;
                    8'h32: cfg_rake_ctrl        <= wr_data_r;
                    8'h33: cfg_demod_ctrl       <= wr_data_r;
                    8'h34: cfg_spread_sf        <= wr_data_r;
                    8'h35: cfg_burst_ctrl       <= wr_data_r;
                    8'h36: cfg_lvds_ctrl        <= wr_data_r;
                    8'h37: cfg_clk_ctrl         <= wr_data_r;
                    8'h38: cfg_tamper_ctrl      <= wr_data_r;
                    8'h40: begin
                        if (wr_data_r[0]) cmd_soft_reset <= 1'b1;
                        if (wr_data_r[1]) cmd_zeroize    <= 1'b1;
                        if (wr_data_r[2]) cmd_tdma_start <= 1'b1;
                        if (wr_data_r[3]) cmd_dma_flush  <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Two-Stage Pipelined Read Mux (Limits Fanout & Combinational Depth)
    // -------------------------------------------------------------------------
    reg [7:0]  rd_addr_s1;
    reg        rd_vld_s1;
    reg [31:0] rd_mux_s1;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            rd_addr_s1 <= 8'd0;
            rd_vld_s1  <= 1'b0;
            rd_mux_s1  <= 32'd0;
        end else begin
            rd_addr_s1 <= addr_q[7:0];
            rd_vld_s1  <= rd_req_q;

            case (addr_q[7:0])
                8'h00: rd_mux_s1 <= status_tdma;
                8'h01: rd_mux_s1 <= status_dpll;
                8'h02: rd_mux_s1 <= status_comsec;
                8'h03: rd_mux_s1 <= status_transec;
                8'h04: rd_mux_s1 <= status_rake;
                8'h05: rd_mux_s1 <= status_modem;
                8'h06: rd_mux_s1 <= status_burst;
                8'h07: rd_mux_s1 <= status_lvds;
                8'h08: rd_mux_s1 <= status_clk;
                8'h09: rd_mux_s1 <= status_tamper;
                8'h10: rd_mux_s1 <= cfg_tdma_sf_len;
                8'h11: rd_mux_s1 <= cfg_tdma_slot_len;
                8'h12: rd_mux_s1 <= cfg_tdma_guard_len;
                8'h13: rd_mux_s1 <= cfg_tdma_ctrl;
                8'h20: rd_mux_s1 <= cfg_dpll_ctrl;
                8'h21: rd_mux_s1 <= cfg_dpll_nco_trim;
                8'h22: rd_mux_s1 <= cfg_dpll_kp;
                8'h23: rd_mux_s1 <= cfg_dpll_ki;
                8'h24: rd_mux_s1 <= cfg_dpll_jump_thresh;
                8'h30: rd_mux_s1 <= cfg_comsec_ctrl;
                8'h31: rd_mux_s1 <= cfg_transec_ctrl;
                8'h32: rd_mux_s1 <= cfg_rake_ctrl;
                8'h33: rd_mux_s1 <= cfg_demod_ctrl;
                8'h34: rd_mux_s1 <= cfg_spread_sf;
                8'h35: rd_mux_s1 <= cfg_burst_ctrl;
                8'h36: rd_mux_s1 <= cfg_lvds_ctrl;
                8'h37: rd_mux_s1 <= cfg_clk_ctrl;
                8'h38: rd_mux_s1 <= cfg_tamper_ctrl;
                default: rd_mux_s1 <= 32'd0;
            endcase
        end
    end

    reg [31:0] rd_mux_s2;
    reg        rd_vld_s2;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            rd_mux_s2 <= 32'd0;
            rd_vld_s2 <= 1'b0;
        end else begin
            rd_mux_s2 <= rd_mux_s1;
            rd_vld_s2 <= rd_vld_s1;
        end
    end

    assign read_mux_stage2   = rd_mux_s2;
    assign read_valid_stage2 = rd_vld_s2;

    // -------------------------------------------------------------------------
    // 5. MCU Interrupt Output
    // -------------------------------------------------------------------------
    wire irq_events_any = status_tamper[0] || status_tamper[1] ||
                          status_dpll[2]   || status_tdma[0];

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            irq_mcu <= 1'b0;
        end else begin
            irq_mcu <= irq_events_any;
        end
    end

    // Keep parameter NUM_REGS referenced cleanly
    wire unused_param = (NUM_REGS > 0) && (ADDR_W > 0) && (^rd_addr_s1);

endmodule

`resetall