// Language: Verilog-2001
// 16-Tap Parallel Matched Filter (DSSS Soft Correlator)
// Input:  3-bit signed soft chip/sample stream (din_q3, -4 to +3)
// Taps:   16-bit PN sequence (1'b1 -> +1, 1'b0 -> -1)
// Output: Signed 8-bit correlation sum (corr_out) + valid strobe (corr_valid)

`resetall
`timescale 1ns / 1ps
`default_nettype none

module matched_filter_16tap #(
    parameter [15:0] PN_CODE_DEFAULT = 16'hB4E1
) (
    input  wire               clk,
    input  wire               rst,

    // Incoming 3-bit signed soft samples
    input  wire               din_valid,
    input  wire signed [2:0]  din_q3,

    // Optional synchronous PN code reload (oldest chip at bit [15], newest at bit [0])
    input  wire               pn_load,
    input  wire [15:0]        pn_code_in,

    // Correlation output
    output reg                corr_valid,
    output reg  signed [7:0]  corr_out
);

    reg [15:0] pn_reg;

    // 16-sample shift register (sr[0] = newest sample, sr[15] = oldest sample)
    reg signed [2:0] sr0,  sr1,  sr2,  sr3;
    reg signed [2:0] sr4,  sr5,  sr6,  sr7;
    reg signed [2:0] sr8,  sr9,  sr10, sr11;
    reg signed [2:0] sr12, sr13, sr14, sr15;

    reg vld_s1;
    reg vld_s2;

    // Sign-extended 4-bit input & negated input (-4..+3 -> -4..+4)
    wire signed [3:0] x_ext = {din_q3[2], din_q3};
    wire signed [3:0] x_neg = -x_ext;

    // Tap products (each max magnitude 4 * 16 = 64 -> fits easily in signed 8 bits)
    reg signed [7:0] prod0,  prod1,  prod2,  prod3;
    reg signed [7:0] prod4,  prod5,  prod6,  prod7;
    reg signed [7:0] prod8,  prod9,  prod10, prod11;
    reg signed [7:0] prod12, prod13, prod14, prod15;

    // Stage 1 partial sums (8 terms)
    reg signed [7:0] psum0, psum1, psum2, psum3;
    reg signed [7:0] psum4, psum5, psum6, psum7;

    // Combinational stage 2 & stage 3 tree
    wire signed [7:0] qsum0 = psum0 + psum1;
    wire signed [7:0] qsum1 = psum2 + psum3;
    wire signed [7:0] qsum2 = psum4 + psum5;
    wire signed [7:0] qsum3 = psum6 + psum7;

    wire signed [7:0] hsum0 = qsum0 + qsum1;
    wire signed [7:0] hsum1 = qsum2 + qsum3;
    wire signed [7:0] total_sum = hsum0 + hsum1;

    // Helper function for +1 / -1 tap selection
    function signed [7:0] tap_term;
        input signed [2:0] samp;
        input              chip;
        reg signed [3:0] s4;
        reg signed [3:0] s4_neg;
        begin
            s4     = {samp[2], samp};
            s4_neg = -s4;
            if (chip) begin
                tap_term = {{4{s4[3]}}, s4};
            end else begin
                tap_term = {{4{s4_neg[3]}}, s4_neg};
            end
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            pn_reg     <= PN_CODE_DEFAULT;
            sr0        <= 3'sd0; sr1  <= 3'sd0; sr2  <= 3'sd0; sr3  <= 3'sd0;
            sr4        <= 3'sd0; sr5  <= 3'sd0; sr6  <= 3'sd0; sr7  <= 3'sd0;
            sr8        <= 3'sd0; sr9  <= 3'sd0; sr10 <= 3'sd0; sr11 <= 3'sd0;
            sr12       <= 3'sd0; sr13 <= 3'sd0; sr14 <= 3'sd0; sr15 <= 3'sd0;
            prod0      <= 8'sd0; prod1  <= 8'sd0; prod2  <= 8'sd0; prod3  <= 8'sd0;
            prod4      <= 8'sd0; prod5  <= 8'sd0; prod6  <= 8'sd0; prod7  <= 8'sd0;
            prod8      <= 8'sd0; prod9  <= 8'sd0; prod10 <= 8'sd0; prod11 <= 8'sd0;
            prod12     <= 8'sd0; prod13 <= 8'sd0; prod14 <= 8'sd0; prod15 <= 8'sd0;
            psum0      <= 8'sd0; psum1  <= 8'sd0; psum2  <= 8'sd0; psum3  <= 8'sd0;
            psum4      <= 8'sd0; psum5  <= 8'sd0; psum6  <= 8'sd0; psum7  <= 8'sd0;
            vld_s1     <= 1'b0;
            vld_s2     <= 1'b0;
            corr_valid <= 1'b0;
            corr_out   <= 8'sd0;
        end else begin
            if (pn_load) begin
                pn_reg <= pn_code_in;
            end

            vld_s1     <= din_valid;
            vld_s2     <= vld_s1;
            corr_valid <= vld_s2;

            if (din_valid) begin
                sr0  <= din_q3;
                sr1  <= sr0;  sr2  <= sr1;  sr3  <= sr2;
                sr4  <= sr3;  sr5  <= sr4;  sr6  <= sr5;  sr7  <= sr6;
                sr8  <= sr7;  sr9  <= sr8;  sr10 <= sr9;  sr11 <= sr10;
                sr12 <= sr11; sr13 <= sr12; sr14 <= sr13; sr15 <= sr14;

                // Map pn_reg[15] to oldest sample sr15, pn_reg[0] to newest din_q3
                prod0  <= tap_term(din_q3, pn_reg[0]);
                prod1  <= tap_term(sr0,    pn_reg[1]);
                prod2  <= tap_term(sr1,    pn_reg[2]);
                prod3  <= tap_term(sr2,    pn_reg[3]);
                prod4  <= tap_term(sr3,    pn_reg[4]);
                prod5  <= tap_term(sr4,    pn_reg[5]);
                prod6  <= tap_term(sr5,    pn_reg[6]);
                prod7  <= tap_term(sr6,    pn_reg[7]);
                prod8  <= tap_term(sr7,    pn_reg[8]);
                prod9  <= tap_term(sr8,    pn_reg[9]);
                prod10 <= tap_term(sr9,    pn_reg[10]);
                prod11 <= tap_term(sr10,   pn_reg[11]);
                prod12 <= tap_term(sr11,   pn_reg[12]);
                prod13 <= tap_term(sr12,   pn_reg[13]);
                prod14 <= tap_term(sr13,   pn_reg[14]);
                prod15 <= tap_term(sr14,   pn_reg[15]);
            end

            if (vld_s1) begin
                psum0 <= prod0 + prod1;
                psum1 <= prod2 + prod3;
                psum2 <= prod4 + prod5;
                psum3 <= prod6 + prod7;
                psum4 <= prod8 + prod9;
                psum5 <= prod10 + prod11;
                psum6 <= prod12 + prod13;
                psum7 <= prod14 + prod15;
            end

            if (vld_s2) begin
                corr_out <= total_sum;
            end
        end
    end

    // Suppress unused wire warning on x_ext/x_neg when using tap_term helper
    wire signed [3:0] unused_x = x_ext ^ x_neg;

endmodule

`resetall