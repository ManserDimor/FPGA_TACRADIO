`timescale 1ns / 1ps

module tb_pps_dpll_flywheel;

    localparam [1:0]  ST_GNSS_LOCKED     = 2'd0;
    localparam [1:0]  ST_TCXO_HOLDOVER   = 2'd1;
    localparam [1:0]  ST_OTA_BEACON_SYNC = 2'd2;

    localparam integer ANTI_SPOOF_WIN_CYC = 20;            // 200 ns @ 100 MHz
    localparam [23:0]  PH_REF_CNT         = 24'd10_000;
    localparam [23:0]  MISSING_PPS_CNT    = 24'd15_000;
    localparam [31:0]  BASE_PHASE_INC     = 32'h028F_5C29;  // ~1 MHz NCO @ 100 MHz Clk
    localparam [31:0]  POS_FREQ_PHI_BASE  = 32'h0000_10C7;
    localparam [31:0]  NEG_FREQ_PHI_BASE  = 32'hFFFF_EF39;

    localparam integer PPS_PERIOD_NS      = 10_000_000;
    localparam integer PPS_WIDTH_NS       = 100_000;

    reg         Clk;
    reg         Rst;
    reg         gnss_pps_in;
    reg         ota_beacon_valid;
    reg         ota_beacon_pulse;
    reg         clear_spoof_flag;

    wire [1:0]  flywheel_state;
    wire        pps_valid_gnss;
    wire        spoof_jump_alert;
    wire        spoof_latched;

    wire        DPLL_En;
    wire        xPPS_Out;
    wire        iPPS_Out;
    wire        CE_NCO;
    wire        NCO_Out;
    wire        PPSGate;
    wire        Lock;
    wire        xPPS_Missing;
    wire [31:0] Kphi;
    wire [31:0] NCODrv;
    wire [31:0] NCO;
    wire        pps_flywheel_out;

    pps_dpll_flywheel #(
        .pAntiSpoofWinCycles(ANTI_SPOOF_WIN_CYC),
        .pPhRefCnt          (PH_REF_CNT),
        .pMissingPPS_Cnt    (MISSING_PPS_CNT),
        .pBasePhaseIncrement(BASE_PHASE_INC),
        .pRefScaleFactor    (1),
        .pPosFreqPhiBase    (POS_FREQ_PHI_BASE),
        .pNegFreqPhiBase    (NEG_FREQ_PHI_BASE),
        .pAlpha             (1),
        .pErrCntrLen        (16)
    ) dut (
        .Clk             (Clk),
        .Rst             (Rst),
        .gnss_pps_in     (gnss_pps_in),
        .ota_beacon_valid(ota_beacon_valid),
        .ota_beacon_pulse(ota_beacon_pulse),
        .clear_spoof_flag(clear_spoof_flag),
        .flywheel_state  (flywheel_state),
        .pps_valid_gnss  (pps_valid_gnss),
        .spoof_jump_alert(spoof_jump_alert),
        .spoof_latched   (spoof_latched),
        .DPLL_En         (DPLL_En),
        .xPPS_Out        (xPPS_Out),
        .iPPS_Out        (iPPS_Out),
        .CE_NCO          (CE_NCO),
        .NCO_Out         (NCO_Out),
        .PPSGate         (PPSGate),
        .Lock            (Lock),
        .xPPS_Missing    (xPPS_Missing),
        .Kphi            (Kphi),
        .NCODrv          (NCODrv),
        .NCO             (NCO),
        .pps_flywheel_out(pps_flywheel_out)
    );

    initial Clk = 1'b0;
    always #5 Clk = ~Clk;

    integer    errors = 0;
    integer    alert_seen_cnt = 0;
    reg [31:0] nco_drv_before_spoof;
    reg [31:0] nco_drv_holdover;

    always @(posedge Clk) begin
        if (Rst) begin
            alert_seen_cnt <= 0;
        end else if (spoof_jump_alert) begin
            alert_seen_cnt <= alert_seen_cnt + 1;
        end
    end

    task send_gnss_pulse;
        input integer offset_ns;
        begin
            if (offset_ns > 0) begin
                #offset_ns;
            end
            @(posedge Clk);
            gnss_pps_in = 1'b1;
            #PPS_WIDTH_NS;
            @(posedge Clk);
            gnss_pps_in = 1'b0;
            if ((PPS_PERIOD_NS - PPS_WIDTH_NS - offset_ns) > 0) begin
                #(PPS_PERIOD_NS - PPS_WIDTH_NS - offset_ns);
            end
        end
    endtask

    task send_ota_beacon_pulse;
        begin
            @(posedge Clk);
            ota_beacon_pulse = 1'b1;
            #PPS_WIDTH_NS;
            @(posedge Clk);
            ota_beacon_pulse = 1'b0;
            #(PPS_PERIOD_NS - PPS_WIDTH_NS);
        end
    endtask

    integer idx;

    initial begin
        Rst              = 1'b1;
        gnss_pps_in      = 1'b0;
        ota_beacon_valid = 1'b0;
        ota_beacon_pulse = 1'b0;
        clear_spoof_flag = 1'b0;

        $display("\n=== pps_dpll_flywheel Verification ===");

        #200;
        @(posedge Clk);
        Rst = 1'b0;
        #1_000;

        // T1: Acquire GNSS lock -> ST_GNSS_LOCKED
        for (idx = 0; idx < 32; idx = idx + 1) begin
            send_gnss_pulse(0);
        end

        if ((flywheel_state == ST_GNSS_LOCKED) && DPLL_En) begin
            $display("[PASS] T1: Entered ST_GNSS_LOCKED with DPLL_En=%b Lock=%b", DPLL_En, Lock);
        end else begin
            $display("[FAIL] T1: Expected ST_GNSS_LOCKED & DPLL_En, got state=%0d DPLL_En=%b Lock=%b",
                     flywheel_state, DPLL_En, Lock);
            errors = errors + 1;
        end

        // T2: 200 ns anti-spoof jump rejection (+5,000 ns = 500 cyc jump)
        nco_drv_before_spoof = NCODrv;
        send_gnss_pulse(5_000);
        @(posedge Clk);
        #1;

        if ((alert_seen_cnt >= 1) && (spoof_latched === 1'b1) && (pps_valid_gnss === 1'b0)) begin
            $display("[PASS] T2: Spoof jump rejected (alerts=%0d, spoof_latched=%b, NCODrv=0x%08h -> 0x%08h)",
                     alert_seen_cnt, spoof_latched, nco_drv_before_spoof, NCODrv);
        end else begin
            $display("[FAIL] T2: Spoof check failed (alerts=%0d, spoof_latched=%b, pps_valid_gnss=%b)",
                     alert_seen_cnt, spoof_latched, pps_valid_gnss);
            errors = errors + 1;
        end

        // Clear spoof latch and send valid GNSS pulses to restore ST_GNSS_LOCKED
        @(posedge Clk);
        clear_spoof_flag = 1'b1;
        @(posedge Clk);
        clear_spoof_flag = 1'b0;
        for (idx = 0; idx < 8; idx = idx + 1) begin
            send_gnss_pulse(0);
        end

        // T3: Missing GNSS PPS -> ST_TCXO_HOLDOVER
        #25_000_000;
        @(posedge Clk);
        #1;
        nco_drv_holdover = NCODrv;

        if (flywheel_state == ST_TCXO_HOLDOVER) begin
            $display("[PASS] T3: Entered ST_TCXO_HOLDOVER on missing GNSS PPS (NCODrv=0x%08h)",
                     nco_drv_holdover);
        end else begin
            $display("[FAIL] T3: Expected ST_TCXO_HOLDOVER (2'd1), got state=%0d", flywheel_state);
            errors = errors + 1;
        end

        // T4: OTA beacon sync -> ST_OTA_BEACON_SYNC
        @(posedge Clk);
        ota_beacon_valid = 1'b1;
        for (idx = 0; idx < 4; idx = idx + 1) begin
            send_ota_beacon_pulse;
        end
        @(posedge Clk);
        #1;

        if (flywheel_state == ST_OTA_BEACON_SYNC) begin
            $display("[PASS] T4: Entered ST_OTA_BEACON_SYNC on valid OTA beacon pulses");
        end else begin
            $display("[FAIL] T4: Expected ST_OTA_BEACON_SYNC (2'd2), got state=%0d", flywheel_state);
            errors = errors + 1;
        end

        // T5: Valid GNSS PPS recovery -> ST_GNSS_LOCKED
        @(posedge Clk);
        ota_beacon_valid = 1'b0;
        for (idx = 0; idx < 8; idx = idx + 1) begin
            send_gnss_pulse(0);
        end
        @(posedge Clk);
        #1;

        if ((flywheel_state == ST_GNSS_LOCKED) && DPLL_En) begin
            $display("[PASS] T5: Returned to ST_GNSS_LOCKED after GNSS PPS recovery (Lock=%b)", Lock);
        end else begin
            $display("[FAIL] T5: Expected ST_GNSS_LOCKED after recovery, got state=%0d DPLL_En=%b",
                     flywheel_state, DPLL_En);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("\n=== Result: ALL PASSED ===\n");
        end else begin
            $display("\n=== Result: FAILURES (%0d) ===\n", errors);
        end
        $finish;
    end

    initial begin
        #1_000_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule