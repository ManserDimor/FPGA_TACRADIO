`timescale 1ns / 1ps

module pps_dpll_flywheel #(
    parameter integer pAntiSpoofWinCycles = 20,          // 200 ns @ 100 MHz (10 ns/cycle)
    parameter [23:0]  pPhRefCnt           = 24'd10_000,   // Cycles per PPS interval
    parameter [23:0]  pMissingPPS_Cnt     = 24'd15_000,   // Cycles before missing PPS flag
    parameter [31:0]  pBasePhaseIncrement = 32'h028F_5C29,
    parameter integer pRefScaleFactor     = 1,
    parameter [31:0]  pPosFreqPhiBase     = 32'h0000_10C7,
    parameter [31:0]  pNegFreqPhiBase     = 32'hFFFF_EF39,
    parameter integer pAlpha              = 1,
    parameter integer pErrCntrLen         = 16
)(
    input  wire        Clk,
    input  wire        Rst,

    // External GNSS 1PPS & OTA beacon timing inputs
    input  wire        gnss_pps_in,
    input  wire        ota_beacon_valid,
    input  wire        ota_beacon_pulse,
    input  wire        clear_spoof_flag,

    // Flywheel & DPLL status outputs
    output reg  [1:0]  flywheel_state,      // 0: GNSS_LOCKED, 1: TCXO_HOLDOVER, 2: OTA_BEACON_SYNC
    output wire        pps_valid_gnss,
    output reg         spoof_jump_alert,
    output reg         spoof_latched,

    // Direct DPLLv2 observability & synthesized PPS outputs
    output wire        DPLL_En,
    output wire        xPPS_Out,
    output wire        iPPS_Out,
    output wire        CE_NCO,
    output wire        NCO_Out,
    output wire        PPSGate,
    output wire        Lock,
    output wire        xPPS_Missing,
    output wire [31:0] Kphi,
    output wire [31:0] NCODrv,
    output wire [31:0] NCO,
    output wire        pps_flywheel_out
);

    localparam [1:0]  ST_GNSS_LOCKED     = 2'd0;
    localparam [1:0]  ST_TCXO_HOLDOVER   = 2'd1;
    localparam [1:0]  ST_OTA_BEACON_SYNC = 2'd2;

    localparam [26:0] WIN_CYC_27         = pAntiSpoofWinCycles[26:0];
    localparam [26:0] MAX_CNT_27         = 27'h7FF_FFFF;

    // Edge detector on gnss_pps_in in Clk domain
    reg         gnss_pps_d;
    wire        gnss_pps_rise = gnss_pps_in & ~gnss_pps_d;

    // Edge detector on ota_beacon_pulse in Clk domain
    reg         ota_pps_d;
    wire        ota_pps_rise = ota_beacon_valid & ota_beacon_pulse & ~ota_pps_d;

    // Track GNSS acquisition and Clk cycles between iPPS_Out ticks
    reg         gnss_time_acquired;
    reg  [26:0] cyc_since_ipps;
    reg  [26:0] ipps_period_clk;
    reg         ipps_period_valid;

    // Anti-spoof 200 ns window check around predicted iPPS_Out arrival
    wire        near_after_ipps = (cyc_since_ipps >= 27'd1) && (cyc_since_ipps <= WIN_CYC_27);
    wire        near_next_ipps  = ipps_period_valid &&
                                (ipps_period_clk > (WIN_CYC_27 + 27'd1)) &&
                                (cyc_since_ipps >= (ipps_period_clk - WIN_CYC_27)) &&
                                (cyc_since_ipps <= (ipps_period_clk + WIN_CYC_27));

    // Enforce strict 200 ns window once locked with a measured period
    wire        enforce_strict_win = Lock && ipps_period_valid && (flywheel_state == ST_GNSS_LOCKED);
    wire        in_anti_spoof_win  = (!enforce_strict_win) || near_after_ipps || near_next_ipps;

    wire        gnss_pulse_accepted = gnss_pps_rise && in_anti_spoof_win;
    wire        gnss_pulse_rejected = gnss_pps_rise && (!in_anti_spoof_win);

    // Level-gate gnss_pps_in so DPLLv2's CE_NCO-enabled synchronizer sees full pulse width
    reg         gnss_pulse_gate;
    wire        gnss_pps_gated = gnss_pps_in & gnss_pulse_gate;

    // Level-gate ota_beacon_pulse when valid
    wire        ota_pps_gated = ota_beacon_valid & ota_beacon_pulse;

    assign pps_valid_gnss = gnss_pps_gated;

    // Muxed PPS fed to DPLLv2 xPPS_In
    reg dpll_xpps_mux;
    always @(*) begin
        if (flywheel_state == ST_OTA_BEACON_SYNC) begin
            dpll_xpps_mux = gnss_pps_gated ? 1'b1 : ota_pps_gated;
        end else begin
            dpll_xpps_mux = gnss_pps_gated;
        end
    end

    // DPLLv2 core instance (includes VCODriveFilter internally)
    wire                     w_xPPS_TFF;
    wire                     w_iPPS_TFF;
    wire [23:0]              w_MissingPlsCntr;
    wire [23:0]              w_iPPS_Cntr;
    wire                     w_Up;
    wire                     w_Dn;
    wire [31:0]              w_Err;
    wire [31:0]              w_PhiErr;
    wire [(pErrCntrLen-1):0] w_ErrCntr;
    wire                     w_ErrLim;
    wire [3:0]               w_LockCntr;

    DPLLv2 #(
        .pPhRefCnt          (pPhRefCnt),
        .pMissingPPS_Cnt    (pMissingPPS_Cnt),
        .pBasePhaseIncrement(pBasePhaseIncrement),
        .pRefScaleFactor    (pRefScaleFactor),
        .pPosFreqPhiBase    (pPosFreqPhiBase),
        .pNegFreqPhiBase    (pNegFreqPhiBase),
        .pAlpha             (pAlpha),
        .pErrCntrLen        (pErrCntrLen)
    ) u_dpll_core (
        .Rst           (Rst),
        .Clk           (Clk),
        .DPLL_En       (DPLL_En),
        .xPPS_In       (dpll_xpps_mux),
        .xPPS_Out      (xPPS_Out),
        .iPPS_Out      (iPPS_Out),
        .CE_NCO        (CE_NCO),
        .NCO_Out       (NCO_Out),
        .xPPS_TFF      (w_xPPS_TFF),
        .iPPS_TFF      (w_iPPS_TFF),
        .PPSGate       (PPSGate),
        .Lock          (Lock),
        .MissingPlsCntr(w_MissingPlsCntr),
        .xPPS_Missing  (xPPS_Missing),
        .iPPS_Cntr     (w_iPPS_Cntr),
        .Up            (w_Up),
        .Dn            (w_Dn),
        .Err           (w_Err),
        .PhiErr        (w_PhiErr),
        .ErrCntr       (w_ErrCntr),
        .ErrLim        (w_ErrLim),
        .LockCntr      (w_LockCntr),
        .Kphi          (Kphi),
        .NCODrv        (NCODrv),
        .NCO           (NCO)
    );

    // Flywheel state machine, anti-spoof window timer & spoof latch
    always @(posedge Clk) begin
        if (Rst) begin
            gnss_pps_d         <= 1'b0;
            ota_pps_d          <= 1'b0;
            gnss_time_acquired <= 1'b0;
            gnss_pulse_gate    <= 1'b0;
            cyc_since_ipps     <= 27'd0;
            ipps_period_clk    <= 27'd0;
            ipps_period_valid  <= 1'b0;
            flywheel_state     <= ST_TCXO_HOLDOVER;
            spoof_jump_alert   <= 1'b0;
            spoof_latched      <= 1'b0;
        end else begin
            gnss_pps_d       <= gnss_pps_in;
            ota_pps_d        <= ota_beacon_valid & ota_beacon_pulse;
            spoof_jump_alert <= 1'b0;

            if (!gnss_pps_in) begin
                gnss_pulse_gate <= 1'b0;
            end else if (gnss_pulse_accepted) begin
                gnss_pulse_gate <= 1'b1;
            end else if (gnss_pulse_rejected) begin
                gnss_pulse_gate <= 1'b0;
            end

            if (clear_spoof_flag) begin
                spoof_latched <= 1'b0;
            end

            if (iPPS_Out) begin
                if (cyc_since_ipps != 27'd0) begin
                    ipps_period_clk   <= cyc_since_ipps;
                    ipps_period_valid <= 1'b1;
                end
                cyc_since_ipps <= 27'd1;
            end else if (cyc_since_ipps < MAX_CNT_27) begin
                cyc_since_ipps <= cyc_since_ipps + 27'd1;
            end

            if (gnss_pulse_accepted) begin
                gnss_time_acquired <= 1'b1;
            end

            if (gnss_pulse_rejected) begin
                spoof_jump_alert <= 1'b1;
                spoof_latched    <= 1'b1;
            end

            case (flywheel_state)
                ST_GNSS_LOCKED: begin
                    if (xPPS_Missing || gnss_pulse_rejected) begin
                        flywheel_state <= ST_TCXO_HOLDOVER;
                    end
                end

                ST_TCXO_HOLDOVER: begin
                    if (gnss_pulse_accepted && DPLL_En) begin
                        flywheel_state <= ST_GNSS_LOCKED;
                    end else if (ota_pps_rise) begin
                        flywheel_state <= ST_OTA_BEACON_SYNC;
                    end
                end

                ST_OTA_BEACON_SYNC: begin
                    if (gnss_pulse_accepted && DPLL_En) begin
                        flywheel_state <= ST_GNSS_LOCKED;
                    end else if (xPPS_Missing) begin
                        flywheel_state <= ST_TCXO_HOLDOVER;
                    end
                end

                default: begin
                    flywheel_state <= ST_TCXO_HOLDOVER;
                end
            endcase
        end
    end

    assign pps_flywheel_out = (flywheel_state == ST_TCXO_HOLDOVER) ? iPPS_Out : xPPS_Out;

endmodule