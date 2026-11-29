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

    // 2-FF synchronizers & edge detectors for asynchronous timing inputs
    reg  [1:0]  gnss_pps_sync;
    wire        gnss_pps_s      = gnss_pps_sync[1];
    reg         gnss_pps_d;
    wire        gnss_pps_rise   = gnss_pps_s & ~gnss_pps_d;

    reg  [1:0]  ota_pps_sync;
    wire        ota_pps_raw_s   = ota_pps_sync[1];
    reg         ota_pps_d;
    wire        ota_pps_rise    = ota_beacon_valid & ota_pps_raw_s & ~ota_pps_d;

    // Track GNSS acquisition and Clk cycles between iPPS_Out ticks
    reg         gnss_time_acquired;
    reg  [26:0] cyc_since_ipps;
    reg  [26:0] ipps_period_clk;
    reg         ipps_period_valid;

    // Stage 1 pipeline: pre-compute window bounds & narrow range checks
    reg  [26:0] win_lo_q;
    reg  [26:0] win_hi_q;
    reg         win_valid_q;
    reg         strict_win_en_q;
    reg         in_win_stage1_q;

    wire        strict_win_now = Lock && ipps_period_valid && (flywheel_state == ST_GNSS_LOCKED);
    wire        in_post_ipps   = (cyc_since_ipps >= 27'd1) && (cyc_since_ipps <= WIN_CYC_27);
    wire        in_pre_post_next = win_valid_q && (cyc_since_ipps >= win_lo_q) && (cyc_since_ipps <= win_hi_q);
    wire        in_win_comb    = (!strict_win_now) || in_post_ipps || in_pre_post_next;

    // Stage 2 pipeline: capture edge decision in registered strobes
    reg         gnss_edge_q;
    reg         gnss_edge_in_win_q;

    wire        gnss_acc_pulse = gnss_edge_q && gnss_edge_in_win_q;
    wire        gnss_rej_pulse = gnss_edge_q && (~gnss_edge_in_win_q);

    // Level-gate gnss_pps_s so DPLLv2 sees pulse while valid
    reg         gnss_pulse_gate;
    wire        gnss_pps_gated = gnss_pps_s & gnss_pulse_gate;
    wire        ota_pps_gated  = ota_beacon_valid & ota_pps_raw_s;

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

    // DPLLv2 core instance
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

    always @(posedge Clk) begin
        if (Rst) begin
            gnss_pps_sync      <= 2'b00;
            ota_pps_sync       <= 2'b00;
            gnss_pps_d         <= 1'b0;
            ota_pps_d          <= 1'b0;
            gnss_time_acquired <= 1'b0;
            cyc_since_ipps     <= 27'd0;
            ipps_period_clk    <= 27'd0;
            ipps_period_valid  <= 1'b0;
            win_lo_q           <= 27'd0;
            win_hi_q           <= 27'd0;
            win_valid_q        <= 1'b0;
            strict_win_en_q    <= 1'b0;
            in_win_stage1_q    <= 1'b0;
            gnss_edge_q        <= 1'b0;
            gnss_edge_in_win_q <= 1'b0;
            gnss_pulse_gate    <= 1'b0;
            flywheel_state     <= ST_TCXO_HOLDOVER;
            spoof_jump_alert   <= 1'b0;
            spoof_latched      <= 1'b0;
        end else begin
            // Synchronize external timing inputs
            gnss_pps_sync <= {gnss_pps_sync[0], gnss_pps_in};
            ota_pps_sync  <= {ota_pps_sync[0],  ota_beacon_pulse};
            gnss_pps_d    <= gnss_pps_s;
            ota_pps_d     <= ota_beacon_valid & ota_pps_raw_s;

            // Update iPPS period & cycle counter
            if (iPPS_Out) begin
                if (cyc_since_ipps != 27'd0) begin
                    ipps_period_clk   <= cyc_since_ipps;
                    ipps_period_valid <= 1'b1;
                    if (cyc_since_ipps > (WIN_CYC_27 + 27'd1)) begin
                        win_lo_q    <= cyc_since_ipps - WIN_CYC_27;
                        win_hi_q    <= cyc_since_ipps + WIN_CYC_27;
                        win_valid_q <= 1'b1;
                    end else begin
                        win_valid_q <= 1'b0;
                    end
                end
                cyc_since_ipps <= 27'd1;
            end else if (cyc_since_ipps < MAX_CNT_27) begin
                cyc_since_ipps <= cyc_since_ipps + 27'd1;
            end

            // Stage 1: pipeline window & strict-mode check
            strict_win_en_q <= strict_win_now;
            in_win_stage1_q <= in_win_comb;

            // Stage 2: latch edge & window result cleanly
            gnss_edge_q        <= gnss_pps_rise;
            gnss_edge_in_win_q <= in_win_stage1_q;

            // Stage 3: outputs & flywheel state transitions
            spoof_jump_alert <= 1'b0;

            if (!gnss_pps_s) begin
                gnss_pulse_gate <= 1'b0;
            end else if (gnss_acc_pulse) begin
                gnss_pulse_gate <= 1'b1;
            end else if (gnss_rej_pulse) begin
                gnss_pulse_gate <= 1'b0;
            end

            if (clear_spoof_flag) begin
                spoof_latched <= 1'b0;
            end

            if (gnss_acc_pulse) begin
                gnss_time_acquired <= 1'b1;
            end

            if (gnss_rej_pulse) begin
                spoof_jump_alert <= 1'b1;
                spoof_latched    <= 1'b1;
            end

            case (flywheel_state)
                ST_GNSS_LOCKED: begin
                    if (xPPS_Missing || gnss_rej_pulse) begin
                        flywheel_state <= ST_TCXO_HOLDOVER;
                    end
                end

                ST_TCXO_HOLDOVER: begin
                    if (gnss_acc_pulse && DPLL_En) begin
                        flywheel_state <= ST_GNSS_LOCKED;
                    end else if (ota_pps_rise) begin
                        flywheel_state <= ST_OTA_BEACON_SYNC;
                    end
                end

                ST_OTA_BEACON_SYNC: begin
                    if (gnss_acc_pulse && DPLL_En) begin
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