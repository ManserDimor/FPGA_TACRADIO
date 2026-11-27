// Language: Verilog-2001
// Rectangular Block Interleaver / Deinterleaver (ROWS x COLS matrix)
// Pure Verilog-2001, zero-warning Verilator / Yosys build.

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

    function integer calc_addr_width;
        input integer depth;
        integer v;
        begin
            v = depth - 1;
            for (calc_addr_width = 1; v > 1; calc_addr_width = calc_addr_width + 1) begin
                v = v >> 1;
            end
        end
    endfunction

    localparam integer AW = calc_addr_width(MEM_DEPTH);

    localparam [1:0]
        ST_FILL  = 2'd0,
        ST_DRAIN = 2'd1;

    reg [1:0] state;
    reg       mode_latched;
    reg       mem [0:MEM_DEPTH-1];

    integer wr_row;
    integer wr_col;
    integer rd_row;
    integer rd_col;
    integer filled_cnt;
    integer drain_cnt;

    wire [AW-1:0] wr_addr = wr_row[AW-1:0] * COLS[AW-1:0] + wr_col[AW-1:0];
    wire [AW-1:0] rd_addr = rd_row[AW-1:0] * COLS[AW-1:0] + rd_col[AW-1:0];

    assign in_ready = (state == ST_FILL);

    integer k;

    always @(posedge clk) begin
        if (rst) begin
            state        <= ST_FILL;
            mode_latched <= 1'b0;
            wr_row       <= 0;
            wr_col       <= 0;
            rd_row       <= 0;
            rd_col       <= 0;
            filled_cnt   <= 0;
            drain_cnt    <= 0;
            out_valid    <= 1'b0;
            out_bit      <= 1'b0;
            out_last     <= 1'b0;
            for (k = 0; k < MEM_DEPTH; k = k + 1) begin
                mem[k] <= 1'b0;
            end
        end else begin
            out_valid <= 1'b0;
            out_last  <= 1'b0;

            case (state)
                ST_FILL: begin
                    if (in_valid) begin
                        if (filled_cnt == 0) begin
                            mode_latched <= deinterleave_mode;
                        end

                        mem[wr_addr] <= in_bit;
                        filled_cnt   <= filled_cnt + 1;

                        if (((filled_cnt + 1) >= MEM_DEPTH) || in_last) begin
                            state     <= ST_DRAIN;
                            drain_cnt <= 0;
                            if (deinterleave_mode) begin
                                // Deinterleave reads row-major: row 0, col 0 first
                                rd_row <= 0;
                                rd_col <= 0;
                            end else begin
                                // Interleave reads column-major: row 0, col 0 first
                                rd_row <= 0;
                                rd_col <= 0;
                            end
                        end else if (deinterleave_mode) begin
                            // Deinterleave writes column-major: increment row first, then col
                            if ((wr_row + 1) >= ROWS) begin
                                wr_row <= 0;
                                if ((wr_col + 1) < COLS) begin
                                    wr_col <= wr_col + 1;
                                end
                            end else begin
                                wr_row <= wr_row + 1;
                            end
                        end else begin
                            // Interleave writes row-major: increment col first, then row
                            if ((wr_col + 1) >= COLS) begin
                                wr_col <= 0;
                                if ((wr_row + 1) < ROWS) begin
                                    wr_row <= wr_row + 1;
                                end
                            end else begin
                                wr_col <= wr_col + 1;
                            end
                        end
                    end
                end

                ST_DRAIN: begin
                    out_valid <= 1'b1;
                    out_bit   <= mem[rd_addr];

                    if ((drain_cnt + 1) >= filled_cnt) begin
                        out_last   <= 1'b1;
                        state      <= ST_FILL;
                        wr_row     <= 0;
                        wr_col     <= 0;
                        filled_cnt <= 0;
                        drain_cnt  <= 0;
                    end else begin
                        drain_cnt <= drain_cnt + 1;
                        if (mode_latched) begin
                            // Deinterleave reads row-major: increment col first, then row
                            if ((rd_col + 1) >= COLS) begin
                                rd_col <= 0;
                                if ((rd_row + 1) < ROWS) begin
                                    rd_row <= rd_row + 1;
                                end
                            end else begin
                                rd_col <= rd_col + 1;
                            end
                        end else begin
                            // Interleave reads column-major: increment row first, then col
                            if ((rd_row + 1) >= ROWS) begin
                                rd_row <= 0;
                                if ((rd_col + 1) < COLS) begin
                                    rd_col <= rd_col + 1;
                                end
                            end else begin
                                rd_row <= rd_row + 1;
                            end
                        end
                    end
                end

                default: begin
                    state      <= ST_FILL;
                    filled_cnt <= 0;
                    drain_cnt  <= 0;
                end
            endcase
        end
    end

endmodule

`resetall