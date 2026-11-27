`timescale 1ns / 1ps

module tb_DPLLv2;

    parameter pAlpha      = 1;      // NCO Loop Filter Time Constant
    parameter pErrCntrLen = 16;     // Phase Error Counter Length

    // Inputs
    reg Rst;
    reg Clk;
    reg xPPS_In;

    // Outputs
    wire DPLL_En;
    wire xPPS_Out;
    wire iPPS_Out;
    wire CE_NCO;
    wire NCO_Out;
    wire xPPS_TFF;
    wire iPPS_TFF;
    wire PPSGate;
    wire Lock;

    wire [23:0] MissingPlsCntr;
    wire xPPS_Missing;

    wire [23:0] iPPS_Cntr;

    wire Up;
    wire Dn;
    wire [31:0] PhiErr;
    wire [31:0] Err;

    wire [(pErrCntrLen - 1):0] ErrCntr;
    wire ErrLim;
    wire [3:0] LockCntr;

    wire [31:0] Kphi;
    wire [31:0] NCODrv;
    wire [31:0] NCO;

    // Instantiate UUT (1 MHz NCO @ 100 MHz Clk, 100 Hz scaled PPS = 10 ms period)
    DPLLv2 #(
        .pPhRefCnt          (24'd10_000),      // 100 Hz PPS rate @ 1 MHz CE_NCO
        .pMissingPPS_Cnt    (24'd15_000),      // 15 ms missing pulse timeout
        .pBasePhaseIncrement(32'h028F_5C29),   // 1 MHz @ 100 MHz
        .pPosFreqPhiBase    (32'h0000_10C7),   // +1 cycle @ 100 MHz, 100 Hz
        .pNegFreqPhiBase    (32'hFFFF_EF39),   // -1 cycle @ 100 MHz, 100 Hz
        .pAlpha             (pAlpha),
        .pErrCntrLen        (pErrCntrLen)
    ) uut (
        .Rst           (Rst),
        .Clk           (Clk),
        .xPPS_In       (xPPS_In),
        .DPLL_En       (DPLL_En),
        .xPPS_Out      (xPPS_Out),
        .iPPS_Out      (iPPS_Out),
        .CE_NCO        (CE_NCO),
        .NCO_Out       (NCO_Out),
        .xPPS_TFF      (xPPS_TFF),
        .iPPS_TFF      (iPPS_TFF),
        .PPSGate       (PPSGate),
        .Lock          (Lock),
        .MissingPlsCntr(MissingPlsCntr),
        .xPPS_Missing  (xPPS_Missing),
        .iPPS_Cntr     (iPPS_Cntr),
        .Up            (Up),
        .Dn            (Dn),
        .Err           (Err),
        .PhiErr        (PhiErr),
        .ErrCntr       (ErrCntr),
        .ErrLim        (ErrLim),
        .LockCntr      (LockCntr),
        .Kphi          (Kphi),
        .NCODrv        (NCODrv),
        .NCO           (NCO)
    );

    // 100 MHz system clock
    always #5 Clk = ~Clk;

    integer errors = 0;
    integer pps_idx;
    reg [31:0] hold_nco_drv;

    task send_pps_pulse;
        begin
            xPPS_In = 1'b1;
            #100_000;          // 100 us pulse width
            xPPS_In = 1'b0;
            #9_900_000;        // remainder of 10 ms period
        end
    endtask

    initial begin
        Rst     = 1'b1;
        Clk     = 1'b0;
        xPPS_In = 1'b0;
        errors  = 0;

        $display("\n=== DPLLv2 Baseline Verification ===");

        #200;
        @(posedge Clk);
        Rst = 1'b0;
        #1_000;

        // Phase 1: Feed 24 periodic PPS pulses to acquire lock
        for (pps_idx = 0; pps_idx < 24; pps_idx = pps_idx + 1) begin
            send_pps_pulse;
        end

        if (DPLL_En && Lock && PPSGate) begin
            $display("[PASS] Phase 1: DPLL locked (DPLL_En=%b, Lock=%b, PPSGate=%b, NCODrv=0x%08h)",
                     DPLL_En, Lock, PPSGate, NCODrv);
        end else begin
            $display("[FAIL] Phase 1: Expected lock (DPLL_En=%b, Lock=%b, PPSGate=%b, ErrCntr=%0d)",
                     DPLL_En, Lock, PPSGate, ErrCntr);
            errors = errors + 1;
        end

        // Phase 2: Suppress xPPS_In for 20 ms (> 15 ms missing threshold) to test coast/holdover
        hold_nco_drv = NCODrv;
        #20_000_000;

        if (!DPLL_En && !Lock) begin
            $display("[PASS] Phase 2: Coast mode entered on missing PPS (DPLL_En=%b, Lock=%b, NCODrv=0x%08h)",
                     DPLL_En, Lock, NCODrv);
        end else begin
            $display("[FAIL] Phase 2: Expected coast mode (DPLL_En=%b, Lock=%b)", DPLL_En, Lock);
            errors = errors + 1;
        end

        // Phase 3: Resume PPS pulses and verify re-lock
        for (pps_idx = 0; pps_idx < 24; pps_idx = pps_idx + 1) begin
            send_pps_pulse;
        end

        if (DPLL_En && Lock) begin
            $display("[PASS] Phase 3: Re-locked after PPS recovery (DPLL_En=%b, Lock=%b, NCODrv=0x%08h)",
                     DPLL_En, Lock, NCODrv);
        end else begin
            $display("[FAIL] Phase 3: Failed to re-lock (DPLL_En=%b, Lock=%b, ErrCntr=%0d)",
                     DPLL_En, Lock, ErrCntr);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("\n=== Result: ALL PASSED ===\n");
        end else begin
            $display("\n=== Result: FAILURES (%0d) ===\n", errors);
        end
        $finish;
    end

    // Global watchdog
    initial begin
        #600_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule