// Language: Verilog-2001
// K=7, Rate 1/2 Convolutional Encoder (G0 = 133 octal, G1 = 171 octal)
// Automatically appends 6 zero-tail flush bits after in_last so the
// downstream Viterbi trellis terminates cleanly at state 0.

`resetall
`timescale 1ns / 1ps
`default_nettype none

module conv_encoder_k7_r12 (
    input  wire       clk,
    input  wire       rst,

    // Uncoded payload input
    input  wire       in_valid,
    input  wire       in_bit,
    input  wire       in_last,
    output wire       in_ready,

    // Coded symbol pair output (G0, G1)
    output reg        out_valid,
    output reg        out_g0,
    output reg        out_g1,
    output reg        out_last
);

    localparam [6:0] G0 = 7'o133;
    localparam [6:0] G1 = 7'o171;

    localparam [0:0] ST_DATA  = 1'd0;
    localparam [0:0] ST_FLUSH = 1'd1;

    reg       state;
    reg [5:0] shift_reg;
    reg [2:0] flush_cnt;

    wire       enc_in  = (state == ST_DATA) ? in_bit : 1'b0;
    wire       enc_en  = (state == ST_DATA) ? in_valid : 1'b1;
    wire [6:0] tap_vec = {enc_in, shift_reg};

    assign in_ready = (state == ST_DATA);

    always @(posedge clk) begin
        if (rst) begin
            state     <= ST_DATA;
            shift_reg <= 6'd0;
            flush_cnt <= 3'd0;
            out_valid <= 1'b0;
            out_g0    <= 1'b0;
            out_g1    <= 1'b0;
            out_last  <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            out_last  <= 1'b0;

            if (enc_en) begin
                out_valid <= 1'b1;
                out_g0    <= ^(tap_vec & G0);
                out_g1    <= ^(tap_vec & G1);
                shift_reg <= tap_vec[6:1];

                if (state == ST_DATA) begin
                    if (in_last) begin
                        state     <= ST_FLUSH;
                        flush_cnt <= 3'd0;
                    end
                end else begin
                    if (flush_cnt == 3'd5) begin
                        state     <= ST_DATA;
                        shift_reg <= 6'd0;
                        flush_cnt <= 3'd0;
                        out_last  <= 1'b1;
                    end else begin
                        flush_cnt <= flush_cnt + 3'd1;
                    end
                end
            end
        end
    end

endmodule

`resetall