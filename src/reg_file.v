`timescale 1ns / 1ps

module reg_file #(
    parameter integer ADDR_W = 8,
    parameter integer DATA_W = 32,
    parameter integer NUM_REGS = 16
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 wr_en,
    input  wire [ADDR_W-1:0]    wr_addr,
    input  wire [DATA_W-1:0]    wr_data,
    input  wire                 rd_en,
    input  wire [ADDR_W-1:0]    rd_addr,
    output reg  [DATA_W-1:0]    rd_data,
    output reg                  rd_valid
);

    localparam integer IDX_W = (NUM_REGS <= 2) ? 1 : $clog2(NUM_REGS);

    reg [DATA_W-1:0] regs [0:NUM_REGS-1];
    reg [IDX_W-1:0]  wr_idx_r;
    reg [IDX_W-1:0]  rd_idx_r;
    reg              wr_en_r;
    reg [DATA_W-1:0] wr_data_r;
    reg              rd_en_r;

    integer i;

    // Stage 1: Register control/address signals to limit fanout & routing span
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_en_r   <= 1'b0;
            wr_idx_r  <= {IDX_W{1'b0}};
            wr_data_r <= {DATA_W{1'b0}};
            rd_en_r   <= 1'b0;
            rd_idx_r  <= {IDX_W{1'b0}};
        end else begin
            wr_en_r   <= wr_en;
            wr_idx_r  <= wr_addr[IDX_W-1:0];
            wr_data_r <= wr_data;
            rd_en_r   <= rd_en;
            rd_idx_r  <= rd_addr[IDX_W-1:0];
        end
    end

    // Write port
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < NUM_REGS; i = i + 1) begin
                regs[i] <= {DATA_W{1'b0}};
            end
        end else if (wr_en_r) begin
            regs[wr_idx_r] <= wr_data_r;
        end
    end

    // Stage 2: Registered read output (1-cycle read latency after rd_addr capture)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_data  <= {DATA_W{1'b0}};
            rd_valid <= 1'b0;
        end else begin
            rd_valid <= rd_en_r;
            if (rd_en_r) begin
                rd_data <= regs[rd_idx_r];
            end
        end
    end

endmodule