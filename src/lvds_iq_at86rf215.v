// Language: Verilog-2001
// 13-bit LVDS I/Q Interface for AT86RF215IQ Transceiver
// Pure Verilog-2001, zero-warning Verilator / Yosys / Gowin build.

`resetall
`timescale 1ns / 1ps
`default_nettype none

module lvds_iq_at86rf215 #(
    parameter integer DATA_WIDTH = 13
) (
    input  wire                  clk,
    input  wire                  rst,

    // TX parallel 13-bit I/Q baseband interface (from modulator / DUC)
    input  wire                  tx_iq_valid,
    input  wire [DATA_WIDTH-1:0] tx_i_13,
    input  wire [DATA_WIDTH-1:0] tx_q_13,
    output wire                  tx_iq_ready,

    // TX LVDS / differential physical signals toward AT86RF215IQ
    output wire                  lvds_tx_clk_p,
    output wire                  lvds_tx_clk_n,
    output wire                  lvds_tx_i_p,
    output wire                  lvds_tx_i_n,
    output wire                  lvds_tx_q_p,
    output wire                  lvds_tx_q_n,
    output wire                  lvds_tx_frm,

    // RX LVDS / differential physical signals from AT86RF215IQ
    input  wire                  lvds_rx_clk_p,
    input  wire                  lvds_rx_clk_n,
    input  wire                  lvds_rx_i_p,
    input  wire                  lvds_rx_i_n,
    input  wire                  lvds_rx_q_p,
    input  wire                  lvds_rx_q_n,
    input  wire                  lvds_rx_frm,

    // RX parallel 13-bit I/Q baseband interface (to correlator / demodulator)
    output reg                   rx_iq_valid,
    output reg  [DATA_WIDTH-1:0] rx_i_13,
    output reg  [DATA_WIDTH-1:0] rx_q_13,
    output reg                   rx_frame_err
);

    localparam integer LAST_BIT_IDX = DATA_WIDTH - 1;

    // -------------------------------------------------------------------------
    // TX Serializer (MSB-first 13-bit I and Q with frame strobe on bit 0)
    // -------------------------------------------------------------------------
    reg                  tx_busy;
    reg [3:0]            tx_bit_cnt;
    reg [DATA_WIDTH-1:0] tx_i_shift;
    reg [DATA_WIDTH-1:0] tx_q_shift;
    reg                  tx_i_bit;
    reg                  tx_q_bit;
    reg                  tx_frm_reg;

    assign tx_iq_ready = ~tx_busy;
    assign lvds_tx_frm = tx_frm_reg;

`ifdef GOWIN
    TLVDS_OBUF u_lvds_tx_clk (
        .I(clk),
        .O(lvds_tx_clk_p),
        .OB(lvds_tx_clk_n)
    );
    TLVDS_OBUF u_lvds_tx_i (
        .I(tx_i_bit),
        .O(lvds_tx_i_p),
        .OB(lvds_tx_i_n)
    );
    TLVDS_OBUF u_lvds_tx_q (
        .I(tx_q_bit),
        .O(lvds_tx_q_p),
        .OB(lvds_tx_q_n)
    );
`else
    assign lvds_tx_clk_p = clk;
    assign lvds_tx_clk_n = ~clk;
    assign lvds_tx_i_p   = tx_i_bit;
    assign lvds_tx_i_n   = ~tx_i_bit;
    assign lvds_tx_q_p   = tx_q_bit;
    assign lvds_tx_q_n   = ~tx_q_bit;
`endif

    always @(posedge clk) begin
        if (rst) begin
            tx_busy    <= 1'b0;
            tx_bit_cnt <= 4'd0;
            tx_i_shift <= {DATA_WIDTH{1'b0}};
            tx_q_shift <= {DATA_WIDTH{1'b0}};
            tx_i_bit   <= 1'b0;
            tx_q_bit   <= 1'b0;
            tx_frm_reg <= 1'b0;
        end else begin
            tx_frm_reg <= 1'b0;

            if (!tx_busy) begin
                tx_i_bit <= 1'b0;
                tx_q_bit <= 1'b0;
                if (tx_iq_valid) begin
                    tx_busy    <= 1'b1;
                    tx_bit_cnt <= 4'd0;
                    tx_i_shift <= {1'b0, tx_i_13[DATA_WIDTH-2:0]};
                    tx_q_shift <= {1'b0, tx_q_13[DATA_WIDTH-2:0]};
                    tx_i_bit   <= tx_i_13[DATA_WIDTH-1];
                    tx_q_bit   <= tx_q_13[DATA_WIDTH-1];
                    tx_frm_reg <= 1'b1;
                end
            end else begin
                tx_i_bit   <= tx_i_shift[DATA_WIDTH-2];
                tx_q_bit   <= tx_q_shift[DATA_WIDTH-2];
                tx_i_shift <= {1'b0, tx_i_shift[DATA_WIDTH-3:0], 1'b0};
                tx_q_shift <= {1'b0, tx_q_shift[DATA_WIDTH-3:0], 1'b0};

                if (tx_bit_cnt == LAST_BIT_IDX[3:0]) begin
                    tx_busy    <= 1'b0;
                    tx_bit_cnt <= 4'd0;
                end else begin
                    tx_bit_cnt <= tx_bit_cnt + 4'd1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // RX Deserializer (captures 13-bit I and Q aligned to lvds_rx_frm)
    // -------------------------------------------------------------------------
    wire rx_i_sample;
    wire rx_q_sample;
    wire rx_clk_sense;

`ifdef GOWIN
    TLVDS_IBUF u_lvds_rx_clk (
        .I(lvds_rx_clk_p),
        .IB(lvds_rx_clk_n),
        .O(rx_clk_sense)
    );
    TLVDS_IBUF u_lvds_rx_i (
        .I(lvds_rx_i_p),
        .IB(lvds_rx_i_n),
        .O(rx_i_sample)
    );
    TLVDS_IBUF u_lvds_rx_q (
        .I(lvds_rx_q_p),
        .IB(lvds_rx_q_n),
        .O(rx_q_sample)
    );
`else
    assign rx_i_sample  = lvds_rx_i_p & (~lvds_rx_i_n);
    assign rx_q_sample  = lvds_rx_q_p & (~lvds_rx_q_n);
    assign rx_clk_sense = lvds_rx_clk_p ^ lvds_rx_clk_n;
`endif

    reg                  rx_active;
    reg [3:0]            rx_bit_cnt;
    reg [DATA_WIDTH-1:0] rx_i_acc;
    reg [DATA_WIDTH-1:0] rx_q_acc;

    wire unused_rx_sense = rx_clk_sense;

    always @(posedge clk) begin
        if (rst) begin
            rx_active    <= 1'b0;
            rx_bit_cnt   <= 4'd0;
            rx_i_acc     <= {DATA_WIDTH{1'b0}};
            rx_q_acc     <= {DATA_WIDTH{1'b0}};
            rx_iq_valid  <= 1'b0;
            rx_i_13      <= {DATA_WIDTH{1'b0}};
            rx_q_13      <= {DATA_WIDTH{1'b0}};
            rx_frame_err <= 1'b0;
        end else begin
            rx_iq_valid  <= 1'b0;
            rx_frame_err <= 1'b0;

            if (!rx_active) begin
                if (lvds_rx_frm) begin
                    rx_active  <= 1'b1;
                    rx_bit_cnt <= 4'd1;
                    rx_i_acc   <= {{(DATA_WIDTH-1){1'b0}}, rx_i_sample};
                    rx_q_acc   <= {{(DATA_WIDTH-1){1'b0}}, rx_q_sample};
                end
            end else begin
                if (lvds_rx_frm) begin
                    rx_frame_err <= 1'b1;
                    rx_active    <= 1'b1;
                    rx_bit_cnt   <= 4'd1;
                    rx_i_acc     <= {{(DATA_WIDTH-1){1'b0}}, rx_i_sample};
                    rx_q_acc     <= {{(DATA_WIDTH-1){1'b0}}, rx_q_sample};
                end else if (rx_bit_cnt == LAST_BIT_IDX[3:0]) begin
                    rx_i_13     <= {rx_i_acc[DATA_WIDTH-2:0], rx_i_sample};
                    rx_q_13     <= {rx_q_acc[DATA_WIDTH-2:0], rx_q_sample};
                    rx_iq_valid <= 1'b1;
                    rx_active   <= 1'b0;
                    rx_bit_cnt  <= 4'd0;
                end else begin
                    rx_i_acc   <= {rx_i_acc[DATA_WIDTH-2:0], rx_i_sample};
                    rx_q_acc   <= {rx_q_acc[DATA_WIDTH-2:0], rx_q_sample};
                    rx_bit_cnt <= rx_bit_cnt + 4'd1;
                end
            end
        end
    end

endmodule

`resetall