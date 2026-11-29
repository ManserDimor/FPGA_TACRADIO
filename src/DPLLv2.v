////////////////////////////////////////////////////////////////////////////////
//
//  1PPS DPLL Project
//
//  Copyright (C) 2008-2016  Michael A. Morris
//
//  All rights reserved. The source code contained herein is publicly released
//  under the terms and conditions of the GNU General Public License as conveyed
//  in the license provided below.
//
//  This program is free software: you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation, either version 3 of the License, or any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along with
//  this program.  If not, see <http://www.gnu.org/licenses/>, or write to
//
//  Free Software Foundation, Inc.
//  51 Franklin Street, Fifth Floor
//  Boston, MA  02110-1301 USA
//
//  Further, no use of this source code is permitted in any form or means
//  without inclusion of this banner prominently in any derived works.
//
//  Michael A. Morris <morrisma_at_mchsi_dot_com>
//  164 Raleigh Way
//  Huntsville, AL 35811
//  USA
//
////////////////////////////////////////////////////////////////////////////////

`timescale 1ns / 1ps

module DPLLv2 #(
    parameter pPhRefCnt           = 24'd10_000_000, // #cycles in interval
    parameter pMissingPPS_Cnt     = 24'd16_000_000, // #cycles for missing PPS
    parameter pBasePhaseIncrement = 32'h3555_5555,  // 10MHz@48MHz

    parameter pRefScaleFactor     = 1,              // Frequency Scale Factor

    parameter pPosFreqPhiBase     = 32'h0000_0059,  //  1 cycle, 1@48 MHz
    parameter pNegFreqPhiBase     = 32'hFFFF_FFA7,  // -1 cycle, 1@48 MHz

    parameter pAlpha              = 1,              // NCO Filter Time Constant
    parameter pErrCntrLen         = 6               // Phase Error Counter Len
)(
    input  wire                        Rst,            // System Reset
    input  wire                        Clk,            // System Clock, DDS Reference
    output reg                         DPLL_En,        // DPLL Enable
    input  wire                        xPPS_In,        // External Unsynchronized 1PPS Input
    output wire                        xPPS_Out,       // Synchronized External 1PPS Input
    output wire                        iPPS_Out,       // Internal 1PPS Output
    output reg                         CE_NCO,         // NCO Output Clock Enable Out
    output wire                        NCO_Out,        // NCO Output Frequency
    output reg                         xPPS_TFF,       // xPPS Toggle FF output
    output reg                         iPPS_TFF,       // Internal PPS Toggle FF output
    output reg                         PPSGate,        // PPS Select Gate
    output reg                         Lock,           // DPLL Lock Indicator

    output reg  [23:0]                 MissingPlsCntr, // Missing Pulse Counter
    output reg                         xPPS_Missing,   // xPPS Missing Pulse FF

    output reg  [23:0]                 iPPS_Cntr,      // Internal PPS Counter

    output reg                         Up,             // Phase/Frequency Detector Up FF
    output reg                         Dn,             // PFD Dn FF
    output reg  [31:0]                 Err,            // PFD Phase Error Correction Value
    output reg  [31:0]                 PhiErr,         // PFD Phase Adjustment Value

    output reg  [(pErrCntrLen - 1):0] ErrCntr,        // Phase Error Counter
    output reg                         ErrLim,         // Allowable Phase Error Limit FF
    output reg  [3:0]                  LockCntr,       // DPLL Lock Delay Cntr

    output wire [31:0]                 Kphi,           // NCO Frequency Control Word (FCW)
    output wire [31:0]                 NCODrv,         // NCO Loop Filter Output
    output reg  [31:0]                 NCO             // NCO Phase Register
);

////////////////////////////////////////////////////////////////////////////////
//
//  Module Local Signal Declarations
//

    reg     [1:0]  dxPPS_In;            // xPPS_In sampled with CE_NCO
    reg            xPPS;                // External synchronized 1PPS pulse

    wire           CE_DPLL_En;          // DPLL Enable - Clock Enable

    wire           Rst_MissingPlsCntr;  // Missing Pulse Counter Control Signals
    wire           CE_MissingPlsCntr;

    wire           Rst_iPPS_Cntr;       // Reset iPPS Counter
    wire           TC_iPPS_Cntr;        // Terminal Count - iPPS Counter

    reg            iPPS;                // iPPS pulse FF

    wire           Rst_Err;             // PFD Error Register Reset
    wire           CE_Err;              // PFD Error Register Clock Enable
    wire           CE_PhiErr;           // Phase Error Integrator Clock Enable
    wire           CE_NCODrv;           // Loop Filter Clock Enable

    wire    [31:0] Sum;                 // DDS External Summer
    wire           iCE_NCO;             // CE_NCO FF input signal

    wire           Rst_ErrCntr;         // Phase Error Counter Controls
    wire           Ld_ErrCntr;
    wire           CE_ErrCntr;

    wire           Rst_ErrLim;          // Phase Error Limit Controls
    wire           CE_ErrLim;

    wire           Rst_LockCntr;        // DPLL Lock Delay Cntr Control Signals
    wire           CE_LockCntr;
    wire           Dec_LockCntr;
    wire           TC_LockCntr;         // DPLL Lock Delay Cntr Terminal Count

    wire           Rst_PPSGate;         // PPS Gate Controls
    wire           CE_PPSGate;

////////////////////////////////////////////////////////////////////////////////
//
//  Synchronize External 1PPS pulse to CE_NCO
//

always @(posedge Clk) begin
    if (Rst)
        dxPPS_In <= 2'b00;
    else if (CE_NCO)
        dxPPS_In <= {dxPPS_In[0], xPPS_In};
end

always @(posedge Clk) begin
    if (Rst)
        xPPS <= 1'b0;
    else
        xPPS <= iCE_NCO & (dxPPS_In[0] & ~dxPPS_In[1]);
end

assign xPPS_Out = xPPS;

assign CE_DPLL_En = (xPPS | xPPS_Missing | (Lock & Rst_LockCntr));

always @(posedge Clk) begin
    if (Rst)
        DPLL_En <= 1'b0;
    else if (CE_DPLL_En)
        DPLL_En <= xPPS;
end

////////////////////////////////////////////////////////////////////////////////
//
//  Detect Missing xPPS pulses
//

assign Rst_MissingPlsCntr = Rst | xPPS | xPPS_Missing;
assign CE_MissingPlsCntr  = CE_NCO & DPLL_En;

always @(posedge Clk) begin
    if (Rst_MissingPlsCntr)
        MissingPlsCntr <= (pMissingPPS_Cnt - 24'd1);
    else if (CE_MissingPlsCntr)
        MissingPlsCntr <= MissingPlsCntr - 24'd1;
end

always @(posedge Clk) begin
    if (Rst)
        xPPS_Missing <= 1'b0;
    else if (CE_NCO)
        xPPS_Missing <= ~|MissingPlsCntr;
end

////////////////////////////////////////////////////////////////////////////////
//
//  Generate a 1PPS signal based on the internal CE_NCO
//

assign Rst_iPPS_Cntr = (Rst | ((DPLL_En & ~PPSGate) ? CE_LockCntr : iPPS));

always @(posedge Clk) begin
    if (Rst_iPPS_Cntr)
        iPPS_Cntr <= (pPhRefCnt - 24'd1);
    else if (CE_NCO)
        iPPS_Cntr <= (iPPS_Cntr - 24'd1);
end

assign TC_iPPS_Cntr = ~|iPPS_Cntr;

always @(posedge Clk) begin
    if (Rst)
        iPPS <= 1'b0;
    else
        iPPS <= iCE_NCO & TC_iPPS_Cntr;
end

assign iPPS_Out = iPPS;

////////////////////////////////////////////////////////////////////////////////
//
//  Implement Phase/Frequency Detector
//

always @(posedge Clk) begin
    if (Rst | ~DPLL_En)
        {Up, Dn} <= 2'b00;
    else if (DPLL_En)
        case ({Up, Dn, xPPS, iPPS})
            4'b0000 : {Up, Dn} <= 2'b00;
            4'b0001 : {Up, Dn} <= 2'b01;
            4'b0010 : {Up, Dn} <= 2'b10;
            4'b0011 : {Up, Dn} <= 2'b00;
            4'b0100 : {Up, Dn} <= 2'b01;
            4'b0101 : {Up, Dn} <= 2'b01;
            4'b0110 : {Up, Dn} <= 2'b00;
            4'b0111 : {Up, Dn} <= 2'b00;
            4'b1000 : {Up, Dn} <= 2'b10;
            4'b1001 : {Up, Dn} <= 2'b00;
            4'b1010 : {Up, Dn} <= 2'b10;
            4'b1011 : {Up, Dn} <= 2'b00;
            4'b1100 : {Up, Dn} <= 2'b00;
            4'b1101 : {Up, Dn} <= 2'b00;
            4'b1110 : {Up, Dn} <= 2'b00;
            4'b1111 : {Up, Dn} <= 2'b00;
        endcase
end

assign Rst_Err = (Rst | ~DPLL_En | (xPPS & Dn) | (iPPS & Up));
assign CE_Err  = (CE_NCO & ~ErrLim & ((xPPS | Up) | (iPPS | Dn)));

always @(posedge Clk) begin
    if (Rst_Err)
        Err <= 32'd0;
    else if (CE_Err)
        Err <= Err + ((xPPS | Up) ? pPosFreqPhiBase
                                  : (iPPS | Dn) ? pNegFreqPhiBase : 32'd0);
end

////////////////////////////////////////////////////////////////////////////////
//
//  Integrate/Accumulate phase error for NCO Frequency Control Word
//

assign CE_PhiErr = (CE_NCO & ~ErrLim & ((xPPS & Dn) | (iPPS & Up)));

always @(posedge Clk) begin
    if (Rst)
        PhiErr <= 32'd0;
    else if (CE_PhiErr)
        PhiErr <= PhiErr + Err;
end

assign Kphi = pBasePhaseIncrement + PhiErr;

assign CE_NCODrv = CE_NCO;

VCODriveFilter #(
    .pWidth(32),
    .pDefaultValue(pBasePhaseIncrement),
    .pAlpha(pAlpha)
) NCODrv1 (
    .Rst(Rst),
    .Clk(Clk),
    .CE(CE_NCODrv),
    .In(Kphi),
    .Out(NCODrv)
);

////////////////////////////////////////////////////////////////////////////////
//
//  Numerically-Controlled Oscillator (DDS)
//

assign Sum = NCO + NCODrv;

always @(posedge Clk) begin
    if (Rst)
        NCO <= 32'd0;
    else
        NCO <= Sum;
end

assign iCE_NCO = (NCO[31] & ~Sum[31]);

always @(posedge Clk) begin
    if (Rst)
        CE_NCO <= 1'b0;
    else
        CE_NCO <= iCE_NCO;
end

assign NCO_Out = ~NCO[31];

////////////////////////////////////////////////////////////////////////////////
//
//  Develop DPLL Lock Signal and PPSGate
//

assign Rst_ErrCntr = (Rst | ~DPLL_En | (xPPS & iPPS));
assign Ld_ErrCntr  = (CE_NCO & (xPPS ^ iPPS) & (~Up & ~Dn));
assign CE_ErrCntr  = (CE_NCO & ~ErrLim & ((~xPPS & ~iPPS) & (Dn | Up)));

always @(posedge Clk) begin
    if (Rst_ErrCntr)
        ErrCntr <= {pErrCntrLen{1'b0}};
    else if (Ld_ErrCntr)
        ErrCntr <= {{(pErrCntrLen-1){1'b0}}, 1'b1};
    else if (CE_ErrCntr)
        ErrCntr <= ErrCntr + {{(pErrCntrLen-1){1'b0}}, 1'b1};
end

assign Rst_ErrLim = Rst | Ld_ErrCntr;
assign CE_ErrLim  = (Up | Dn);

always @(posedge Clk) begin
    if (Rst_ErrLim)
        ErrLim <= 1'b0;
    else if (CE_ErrLim)
        ErrLim <= &ErrCntr;
end

assign Rst_LockCntr = Rst | ~DPLL_En | (|ErrCntr[(pErrCntrLen - 1):4]);
assign CE_LockCntr  = ((xPPS & Dn) | (iPPS & Up) | (xPPS & iPPS));
assign Dec_LockCntr = ~ErrLim & ~TC_LockCntr & (~|ErrCntr[(pErrCntrLen - 1):4]);

always @(posedge Clk) begin
    if (Rst_LockCntr)
        LockCntr <= 4'hF;
    else if (CE_LockCntr)
        LockCntr <= (Dec_LockCntr ? (LockCntr - 4'd1) : LockCntr);
end

assign TC_LockCntr = ~|LockCntr;

always @(posedge Clk) begin
    if (Rst_LockCntr)
        Lock <= 1'b0;
    else if (CE_LockCntr)
        Lock <= TC_LockCntr;
end

assign Rst_PPSGate = Rst | (xPPS & ~DPLL_En);
assign CE_PPSGate  = CE_LockCntr & TC_LockCntr;

always @(posedge Clk) begin
    if (Rst_PPSGate)
        PPSGate <= 1'b0;
    else if (CE_PPSGate)
        PPSGate <= 1'b1;
end

////////////////////////////////////////////////////////////////////////////////
//
//  Implement TFF for both external and internal 1PPS signals
//

always @(posedge Clk) begin
    if (Rst | (xPPS & ~DPLL_En))
        xPPS_TFF <= 1'b1;
    else if (xPPS & DPLL_En)
        xPPS_TFF <= ~xPPS_TFF;
end

always @(posedge Clk) begin
    if (Rst)
        iPPS_TFF <= 1'b1;
    else if (iPPS_Out)
        iPPS_TFF <= ~iPPS_TFF;
end

endmodule