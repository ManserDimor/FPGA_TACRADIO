// Language: Verilog-2001
// Rectangular Block Interleaver / Deinterleaver (ROWS x COLS matrix)
// Timing-optimized for >=150 MHz on Gowin GW2AR-18 and Xilinx 7-Series.

`resetall
`timescale 1ns / 1ps
`default_nettype none

module block_interleaver #(
    parameter integer ROWS = 8,
    parameter integer COLS = 16
) (
    input  wire       clk,
    input  wire       rst,

    // Mode: 0 = Interleave (row-write, col-read), 1 = Deinterleave (col-write, row-read)
    input  wire       deinterleave_mode,

    // Input bit stream
    input  wire       in_valid,
    input  wire       in_bit,
    input  wire       in_last,
    output wire       in_ready,

    // Output bit stream
    output reg        out_valid,
    output reg        out_bit,
    output reg        out_last
);

    localparam integer MEM_DEPTH = ROWS * COLS;

    function integer clog2;
        input integer value;
        integer v;
        begin
            v = value - 1;
            for (clog2 = 0; v > 0; clog2 = clog2 + 1) begin
                v = v >> 1;
            end
        end
    endfunction

    localparam integer RW = (ROWS > 1) ? clog2(ROWS) : 1;
    localparam integer CW = (COLS > 1) ? clog2(COLS) : 1;
    localparam integer AW = (MEM_DEPTH > 1) ? clog2(MEM_DEPTH) : 1;

    localparam [RW-1:0] MAX_ROW   = ROWS - 1;
    localparam [CW-1:0] MAX_COL   = COLS - 1;
    localparam [AW-1:0] MAX_INDEX = MEM_DEPTH - 1;
    localparam [AW-1:0] COL_STEP  = COLS[AW-1:0];

    localparam
        ST_FILL  = 1'b0,
        ST_DRAIN = 1'b1;

    reg          state;
    reg          mode_latched;
    reg          mem [0:MEM_DEPTH-1];

    // Minimal-width row/col indices and row base offsets (eliminates multipliers)
    reg [RW-1:0] wr_row;
    reg [CW-1:0] wr_col;
    reg [AW-1:0] wr_row_base;

    reg [RW-1:0] rd_row;
    reg [CW-1:0] rd_col;
    reg [AW-1:0] rd_row_base;

    // 0-based count of valid bits stored (last_idx = filled_cnt - 1)
    reg [AW-1:0] wr_idx;
    reg [AW-1:0] last_idx;
    reg [AW-1:0] rd_idx;

    wire [AW-1:0] wr_addr = wr_row_base + {{(AW-CW){1'b0}}, wr_col};
    wire [AW-1:0] rd_addr = rd_row_base + {{(AW-CW){1'b0}}, rd_col};

    wire wr_row_wrap = (wr_row == MAX_ROW);
    wire wr_col_wrap = (wr_col == MAX_COL);
    wire rd_row_wrap = (rd_row == MAX_ROW);
    wire rd_col_wrap = (rd_col == MAX_COL);

    wire fill_done  = (wr_idx == MAX_INDEX) || in_last;
    wire drain_done = (rd_idx == last_idx);

    assign in_ready = (state == ST_FILL);

    always @(posedge clk) begin
        if (rst) begin
            state        <= ST_FILL;
            mode_latched <= 1'b0;
            wr_row       <= {RW{1'b0}};
            wr_col       <= {CW{1'b0}};
            wr_row_base  <= {AW{1'b0}};
            rd_row       <= {RW{1'b0}};
            rd_col       <= {CW{1'b0}};
            rd_row_base  <= {AW{1'b0}};
            wr_idx       <= {AW{1'b0}};
            last_idx     <= {AW{1'b0}};
            rd_idx       <= {AW{1'b0}};
            out_valid    <= 1'b0;
            out_bit      <= 1'b0;
            out_last     <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            out_last  <= 1'b0;

            case (state)
                ST_FILL: begin
                    if (in_valid) begin
                        if (wr_idx == {AW{1'b0}}) begin
                            mode_latched <= deinterleave_mode;
                        end

                        mem[wr_addr] <= in_bit;

                        if (fill_done) begin
                            state       <= ST_DRAIN;
                            last_idx    <= wr_idx;
                            rd_idx      <= {AW{1'b0}};
                            rd_row      <= {RW{1'b0}};
                            rd_col      <= {CW{1'b0}};
                            rd_row_base <= {AW{1'b0}};
                        end else begin
                            wr_idx <= wr_idx + {{(AW-1){1'b0}}, 1'b1};

                            if (deinterleave_mode) begin
                                // Column-major write: increment row first, then col
                                if (wr_row_wrap) begin
                                    wr_row      <= {RW{1'b0}};
                                    wr_row_base <= {AW{1'b0}};
                                    if (!wr_col_wrap) begin
                                        wr_col <= wr_col + {{(CW-1){1'b0}}, 1'b1};
                                    end
                                end else begin
                                    wr_row      <= wr_row + {{(RW-1){1'b0}}, 1'b1};
                                    wr_row_base <= wr_row_base + COL_STEP;
                                end
                            end else begin
                                // Row-major write: increment col first, then row
                                if (wr_col_wrap) begin
                                    wr_col <= {CW{1'b0}};
                                    if (!wr_row_wrap) begin
                                        wr_row      <= wr_row + {{(RW-1){1'b0}}, 1'b1};
                                        wr_row_base <= wr_row_base + COL_STEP;
                                    end
                                end else begin
                                    wr_col <= wr_col + {{(CW-1){1'b0}}, 1'b1};
                                end
                            end
                        end
                    end
                end

                ST_DRAIN: begin
                    out_valid <= 1'b1;
                    out_bit   <= mem[rd_addr];

                    if (drain_done) begin
                        out_last    <= 1'b1;
                        state       <= ST_FILL;
                        wr_row      <= {RW{1'b0}};
                        wr_col      <= {CW{1'b0}};
                        wr_row_base <= {AW{1'b0}};
                        wr_idx      <= {AW{1'b0}};
                        rd_idx      <= {AW{1'b0}};
                    end else begin
                        rd_idx <= rd_idx + {{(AW-1){1'b0}}, 1'b1};

                        if (mode_latched) begin
                            // Row-major read: increment col first, then row
                            if (rd_col_wrap) begin
                                rd_col <= {CW{1'b0}};
                                if (!rd_row_wrap) begin
                                    rd_row      <= rd_row + {{(RW-1){1'b0}}, 1'b1};
                                    rd_row_base <= rd_row_base + COL_STEP;
                                end
                            end else begin
                                rd_col <= rd_col + {{(CW-1){1'b0}}, 1'b1};
                            end
                        end else begin
                            // Column-major read: increment row first, then col
                            if (rd_row_wrap) begin
                                rd_row      <= {RW{1'b0}};
                                rd_row_base <= {AW{1'b0}};
                                if (!rd_col_wrap) begin
                                    rd_col <= rd_col + {{(CW-1){1'b0}}, 1'b1};
                                end
                            end else begin
                                rd_row      <= rd_row + {{(RW-1){1'b0}}, 1'b1};
                                rd_row_base <= rd_row_base + COL_STEP;
                            end
                        end
                    end
                end
            endcase
        end
    end

endmodule

`resetall