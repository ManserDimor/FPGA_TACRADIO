`timescale 1ns / 1ps

module VCODriveFilter #(
    parameter pWidth = 32,
    parameter pAlpha = 4,
    parameter pDefaultValue = 32'h5000_0000
)(
    input  wire                  Rst,
    input  wire                  Clk,
    input  wire                  CE,
    input  wire [(pWidth - 1):0] In,
    output wire [(pWidth - 1):0] Out
);

    localparam integer ACC_W = pWidth + pAlpha;
    localparam [ACC_W-1:0] MAX_POS_SAT = {1'b0, {(ACC_W-1){1'b1}}};

    // Pipeline stage 1: capture input In on CE to break PhiErr -> rY combinational depth
    reg  [(pWidth - 1):0] in_r;
    wire                  hold_r;
    wire [ACC_W:0]        A, B, C;
    wire [ACC_W:0]        Sum;
    wire                  CY, OV, UV;
    wire [ACC_W-1:0]      rYIn;
    reg  [ACC_W-1:0]      rY;

    always @(posedge Clk) begin
        if (Rst) begin
            in_r <= {pWidth{1'b0}};
        end else if (CE) begin
            in_r <= In;
        end
    end

    assign hold_r = ~|in_r;

    assign A = {{(pAlpha + 1){in_r[pWidth - 1]}}, in_r};
    assign B = {rY[ACC_W - 1], rY};
    assign C = {{(pAlpha + 1){rY[ACC_W - 1]}}, rY[ACC_W - 1:pAlpha]};

    assign Sum = A + B - C;

    assign CY = Sum[ACC_W];
    assign OV = ~CY & Sum[ACC_W - 1];
    assign UV =  CY & Sum[ACC_W - 1];

    assign rYIn = UV ? {ACC_W{1'b0}} :
                  OV ? MAX_POS_SAT   :
                       Sum[ACC_W - 1:0];

    always @(posedge Clk) begin
        if (Rst) begin
            rY <= {pDefaultValue, {pAlpha{1'b0}}};
        end else if (CE && !hold_r) begin
            rY <= rYIn;
        end
    end

    assign Out = rY[ACC_W - 1:pAlpha];

endmodule