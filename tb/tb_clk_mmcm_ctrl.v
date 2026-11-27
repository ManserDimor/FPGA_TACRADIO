`timescale 1ns / 1ps

module tb_clk_mmcm_ctrl;

    localparam integer LOCK_SETTLE_CYCLES = 16;

    reg  ref_clk;
    reg  ext_rst_n;
    reg  mmcm_pwr_good;
    reg  force_recalib;

    wire clk_sys_100m;
    wire clk_dsp_25m;
    wire clk_chip_1m28;
    wire mmcm_locked;
    wire sys_rst;

    clk_mmcm_ctrl #(
        .LOCK_SETTLE_CYCLES(LOCK_SETTLE_CYCLES),
        .CHIP_DIV_HALF_CYC (39),
        .DSP_DIV_HALF_CYC  (2)
    ) dut (
        .ref_clk      (ref_clk),
        .ext_rst_n    (ext_rst_n),
        .mmcm_pwr_good(mmcm_pwr_good),
        .force_recalib(force_recalib),
        .clk_sys_100m (clk_sys_100m),
        .clk_dsp_25m  (clk_dsp_25m),
        .clk_chip_1m28(clk_chip_1m28),
        .mmcm_locked  (mmcm_locked),
        .sys_rst      (sys_rst)
    );

    initial ref_clk = 1'b0;
    always #5 ref_clk = ~ref_clk;

    integer errors;
    integer cyc_wait;
    integer dsp_edges;
    integer chip_edges;
    reg     prev_dsp;
    reg     prev_chip;

    always @(posedge ref_clk) begin
        if (sys_rst) begin
            dsp_edges  <= 0;
            chip_edges <= 0;
            prev_dsp   <= 1'b0;
            prev_chip  <= 1'b0;
        end else begin
            if (clk_dsp_25m && ~prev_dsp) begin
                dsp_edges <= dsp_edges + 1;
            end
            if (clk_chip_1m28 && ~prev_chip) begin
                chip_edges <= chip_edges + 1;
            end
            prev_dsp  <= clk_dsp_25m;
            prev_chip <= clk_chip_1m28;
        end
    end

    initial begin
        ext_rst_n     = 1'b0;
        mmcm_pwr_good = 1'b1;
        force_recalib = 1'b0;
        errors        = 0;

        $display("\n=== Clock Management & Reset Sequencer Verification ===");

        repeat (4) @(posedge ref_clk);
        @(negedge ref_clk);
        ext_rst_n = 1'b1;
        #1;

        if (!mmcm_locked && (sys_rst === 1'b1)) begin
            $display("[PASS] T1: sys_rst held high while MMCM is locking");
        end else begin
            $display("[FAIL] T1: Expected sys_rst=1 during lock acquisition (locked=%b sys_rst=%b)",
                     mmcm_locked, sys_rst);
            errors = errors + 1;
        end

        cyc_wait = 0;
        while (!mmcm_locked && (cyc_wait < 200)) begin
            @(posedge ref_clk);
            cyc_wait = cyc_wait + 1;
        end
        #1;

        if (mmcm_locked && (sys_rst === 1'b0)) begin
            $display("[PASS] T2: MMCM locked in %0d cycles and released sys_rst", cyc_wait);
        end else begin
            $display("[FAIL] T2: Lock failed (locked=%b sys_rst=%b)", mmcm_locked, sys_rst);
            errors = errors + 1;
        end

        repeat (200) @(posedge ref_clk);
        #1;

        if ((dsp_edges > 20) && (chip_edges > 0)) begin
            $display("[PASS] T3: Divided clocks active (dsp_edges=%0d, chip_edges=%0d)",
                     dsp_edges, chip_edges);
        end else begin
            $display("[FAIL] T3: Divided clock activity missing (dsp=%0d chip=%0d)",
                     dsp_edges, chip_edges);
            errors = errors + 1;
        end

        // Recalibration pulse should drop lock & re-assert sys_rst, then relock
        @(negedge ref_clk);
        force_recalib = 1'b1;
        @(posedge ref_clk);
        @(negedge ref_clk);
        force_recalib = 1'b0;
        @(posedge ref_clk);
        #1;

        if (!mmcm_locked && (sys_rst === 1'b1)) begin
            $display("[PASS] T4: force_recalib dropped lock and asserted sys_rst");
        end else begin
            $display("[FAIL] T4: Expected unlock & sys_rst=1 on recalib");
            errors = errors + 1;
        end

        cyc_wait = 0;
        while (!mmcm_locked && (cyc_wait < 200)) begin
            @(posedge ref_clk);
            cyc_wait = cyc_wait + 1;
        end
        #1;

        if (mmcm_locked && (sys_rst === 1'b0)) begin
            $display("[PASS] T5: Re-locked cleanly after recalibration");
        end else begin
            $display("[FAIL] T5: Re-lock failed after recalibration");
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
        #5_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule