// SPDX-License-Identifier: MIT
// Soft-decision Viterbi decoder for K=7, rate-1/2 (G0=133, G1=171 octal)
// Pure Verilog-2001, zero-warning Verilator/Yosys build.

`resetall
`timescale 1ns / 1ps
`default_nettype none

module viterbi #(
    parameter integer SW     = 3,    // soft symbol width (bits)
    parameter integer MAXLEN = 1024  // max frame length (decoded bits + 6 tail)
) (
    input  wire          clk,
    input  wire          rst,      // synchronous, active high
    input  wire          in_valid,
    input  wire [SW-1:0] in_sym0,  // soft estimate of coded bit 0 (G0)
    input  wire [SW-1:0] in_sym1,  // soft estimate of coded bit 1 (G1)
    input  wire          in_last,  // last symbol pair of the frame
    output reg           out_valid,
    output reg           out_bit   // decoded bit (oldest first)
);

    localparam integer NSTATE   = 64;
    localparam integer PMW      = 12;
    localparam [6:0]   G0       = 7'o133;
    localparam [6:0]   G1       = 7'o171;
    localparam [SW-1:0] SMAX    = {SW{1'b1}};
    localparam [PMW-1:0] PM_BIG = 12'd2000;

    function integer clog2_fn;
        input integer value;
        integer v;
        begin
            v = value - 1;
            for (clog2_fn = 0; v > 0; clog2_fn = clog2_fn + 1) begin
                v = v >> 1;
            end
        end
    endfunction

    localparam integer AW = clog2_fn(MAXLEN);

    localparam [1:0] ST_ACCEPT = 2'd0;
    localparam [1:0] ST_TB     = 2'd1;
    localparam [1:0] ST_OUT    = 2'd2;

    reg [1:0]     state;
    reg [PMW-1:0] pm         [0:NSTATE-1];
    reg [31:0]    dec_ram_lo [0:MAXLEN-1];
    reg [31:0]    dec_ram_hi [0:MAXLEN-1];
    reg           out_buf    [0:MAXLEN-1];

    reg [AW:0]    wp;
    reg [AW:0]    len;
    reg [AW:0]    tb_i;
    reg [AW:0]    rd_addr_r;
    reg [5:0]     tb_state;
    reg [AW:0]    op;
    reg [31:0]    dec_rd_lo_q;
    reg [31:0]    dec_rd_hi_q;

    integer j;

    //----------------------------------------------------------------
    // Branch metric unit: soft distance d(sym, bit) = bit ? (SMAX - sym) : sym
    //----------------------------------------------------------------
    wire [SW:0]   d0_0 = {1'b0, in_sym0};
    wire [SW:0]   d0_1 = {1'b0, SMAX - in_sym0};
    wire [SW:0]   d1_0 = {1'b0, in_sym1};
    wire [SW:0]   d1_1 = {1'b0, SMAX - in_sym1};
    wire [SW+1:0] bm4 [0:3];

    assign bm4[0] = {1'b0, d0_0} + {1'b0, d1_0}; // g1g0 = 00
    assign bm4[1] = {1'b0, d0_1} + {1'b0, d1_0}; // g1g0 = 01
    assign bm4[2] = {1'b0, d0_0} + {1'b0, d1_1}; // g1g0 = 10
    assign bm4[3] = {1'b0, d0_1} + {1'b0, d1_1}; // g1g0 = 11

    //----------------------------------------------------------------
    // ACS: 64 parallel butterflies
    //----------------------------------------------------------------
    wire [PMW-1:0]    pmn  [0:NSTATE-1];
    wire [NSTATE-1:0] decw;

    genvar i;
    generate
        for (i = 0; i < NSTATE; i = i + 1) begin : acs
            localparam [6:0] V0 = (i[5:0] << 1);
            localparam [6:0] V1 = (i[5:0] << 1) | 7'd1;
            localparam [5:0] P0 = {i[4:0], 1'b0};
            localparam [5:0] P1 = {i[4:0], 1'b1};
            localparam [1:0] C0 = {^(V0 & G1), ^(V0 & G0)};
            localparam [1:0] C1 = {^(V1 & G1), ^(V1 & G0)};

            wire [PMW-1:0] bm_ext0 = {{(PMW-(SW+2)){1'b0}}, bm4[C0]};
            wire [PMW-1:0] bm_ext1 = {{(PMW-(SW+2)){1'b0}}, bm4[C1]};
            wire [PMW-1:0] m0      = pm[P0] + bm_ext0;
            wire [PMW-1:0] m1      = pm[P1] + bm_ext1;

            assign pmn[i]  = (m1 < m0) ? m1 : m0;
            assign decw[i] = (m1 < m0) ? 1'b1 : 1'b0;
        end
    endgenerate

    // Minimum path metric & best state
    reg [PMW-1:0] minpm;
    reg [5:0]     bestidx;

    always @* begin
        minpm   = pmn[0];
        bestidx = 6'd0;
        for (j = 1; j < NSTATE; j = j + 1) begin
            if (pmn[j] < minpm) begin
                minpm   = pmn[j];
                bestidx = j[5:0];
            end
        end
    end

    wire [63:0] dec_rd_comb = {dec_rd_hi_q, dec_rd_lo_q};
    wire        tb_p        = dec_rd_comb[tb_state];

    //----------------------------------------------------------------
    // Control / datapath
    //----------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            state       <= ST_ACCEPT;
            wp          <= {(AW+1){1'b0}};
            len         <= {(AW+1){1'b0}};
            tb_i        <= {(AW+1){1'b0}};
            rd_addr_r   <= {(AW+1){1'b0}};
            tb_state    <= 6'd0;
            op          <= {(AW+1){1'b0}};
            dec_rd_lo_q <= 32'd0;
            dec_rd_hi_q <= 32'd0;
            out_valid   <= 1'b0;
            out_bit     <= 1'b0;
            for (j = 0; j < NSTATE; j = j + 1) begin
                pm[j] <= (j == 0) ? {PMW{1'b0}} : PM_BIG;
            end
        end else begin
            out_valid   <= 1'b0;
            dec_rd_lo_q <= dec_ram_lo[rd_addr_r[AW-1:0]];
            dec_rd_hi_q <= dec_ram_hi[rd_addr_r[AW-1:0]];

            case (state)
                ST_ACCEPT: begin
                    if (in_valid) begin
                        dec_ram_lo[wp[AW-1:0]] <= decw[31:0];
                        dec_ram_hi[wp[AW-1:0]] <= decw[63:32];
                        for (j = 0; j < NSTATE; j = j + 1) begin
                            pm[j] <= pmn[j] - minpm;
                        end
                        wp <= wp + {{AW{1'b0}}, 1'b1};
                        if (in_last) begin
                            len       <= wp + {{AW{1'b0}}, 1'b1};
                            tb_i      <= wp;
                            rd_addr_r <= wp;
                            tb_state  <= bestidx;
                            state     <= ST_TB;
                        end
                    end
                end

                ST_TB: begin
                    out_buf[tb_i[AW-1:0]] <= tb_state[5];
                    tb_state              <= {tb_state[4:0], tb_p};
                    if (tb_i == {(AW+1){1'b0}}) begin
                        state <= ST_OUT;
                        op    <= {(AW+1){1'b0}};
                    end else begin
                        tb_i      <= tb_i - {{AW{1'b0}}, 1'b1};
                        rd_addr_r <= tb_i - {{AW{1'b0}}, 1'b1};
                    end
                end

                ST_OUT: begin
                    out_valid <= 1'b1;
                    out_bit   <= out_buf[op[AW-1:0]];
                    op        <= op + {{AW{1'b0}}, 1'b1};
                    if (op == (len - {{AW{1'b0}}, 1'b1})) begin
                        state     <= ST_ACCEPT;
                        wp        <= {(AW+1){1'b0}};
                        rd_addr_r <= {(AW+1){1'b0}};
                        for (j = 0; j < NSTATE; j = j + 1) begin
                            pm[j] <= (j == 0) ? {PMW{1'b0}} : PM_BIG;
                        end
                    end
                end

                default: begin
                    state <= ST_ACCEPT;
                    wp    <= {(AW+1){1'b0}};
                end
            endcase
        end
    end

endmodule

`resetall