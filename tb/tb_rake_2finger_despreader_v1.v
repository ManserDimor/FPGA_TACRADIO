`timescale 1ns / 1ps
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
module tb_rake_2finger_despreader;
    reg clk_sys = 0;
    always #6.25 clk_sys = ~clk_sys;   // 80 MHz

    reg  rst_n = 0;
    reg  sample_en = 0, burst_active = 0, burst_start = 0, dll_track_en = 0;
    reg  signed [12:0] rx_i_in = 0, rx_q_in = 0;
    reg  chip_en = 0, pn_chip = 0;
    reg  [3:0] finger0_base_offset = 4'd0, finger1_base_offset = 4'd4;
    wire sym_valid;
    wire signed [23:0] mrc_i_out, mrc_q_out;
    wire signed [15:0] dll_offset_f0, dll_offset_f1;

    rake_2finger_despreader dut (
        .clk_sys(clk_sys), .rst_n(rst_n),
        .sample_en(sample_en), .burst_active(burst_active), .burst_start(burst_start),
        .dll_track_en(dll_track_en),
        .rx_i_in(rx_i_in), .rx_q_in(rx_q_in),
        .chip_en(chip_en), .pn_chip(pn_chip),
        .finger0_base_offset(finger0_base_offset),
        .finger1_base_offset(finger1_base_offset),
        .sym_valid(sym_valid), .mrc_i_out(mrc_i_out), .mrc_q_out(mrc_q_out),
        .dll_offset_f0(dll_offset_f0), .dll_offset_f1(dll_offset_f1)
    );

    // ====================================================
    // PN LFSR + 1-step lookahead for TX spreading
    // ====================================================
    reg [5:0] pn_lfsr = 6'h01;
    wire pn_fb      = pn_lfsr[5] ^ pn_lfsr[0];   // bit 0 of next state
    assign pn_chip  = pn_lfsr[0];                 // current PN bit to DUT

    // Because the delay line introduces 1 cycle of latency (finger reads
    // rx_i_in(T-1) at cycle T), the TX must pre-multiply by pn_pm(T+1).
    wire pn_pm_next = pn_fb;

    // ====================================================
    // Chip/sample enable: every 10 clocks (≈8 MHz effective)
    // ====================================================
    integer cc = 0;
    always @(posedge clk_sys) begin
        cc <= (cc + 1) % 10;
        chip_en   <= (cc == 0);
        sample_en <= (cc == 0);
    end

    // ====================================================
    // TX: spread the symbol by PN, advance LFSR
    // ====================================================
    always @(posedge clk_sys) begin
        if (sample_en && burst_active) begin
            rx_i_in <= pn_pm_next ? -13'sd1000 : 13'sd1000;
            rx_q_in <= 13'sd0;
            pn_lfsr <= {pn_lfsr[4:0], pn_fb};
        end
    end

    // ====================================================
    // Testbench helpers
    // ====================================================
    integer errors = 0;
    task fail(input string n); begin $display("[FAIL] %0s", n); errors=errors+1; end endtask
    task pass(input string n); begin $display("[PASS] %0s", n); end endtask

    integer sym_count = 0;
    always @(posedge clk_sys) if (sym_valid) sym_count = sym_count + 1;

    integer mrc_mn = 999_999, mrc_mx = -999_999;
    reg     capture_mrc = 0;
    always @(posedge clk_sys) if (capture_mrc) begin
        if ($signed(mrc_i_out) < mrc_mn) mrc_mn = $signed(mrc_i_out);
        if ($signed(mrc_i_out) > mrc_mx) mrc_mx = $signed(mrc_i_out);
    end

    initial begin
        #200; rst_n = 1;
        #500;
        burst_active = 1;
        burst_start = 1; #12.5; burst_start = 0;

        $display("\n=== RAKE 2-Finger Despreader Testbench ===");

        // -------- T1/T2: run, capture MRC --------
        capture_mrc = 1;
        repeat (10_000) @(posedge clk_sys);
        capture_mrc = 0;

        if (sym_count > 3)
            pass($sformatf("sym_valid fired %0d times", sym_count));
        else
            fail($sformatf("sym_valid fired only %0d times", sym_count));

        // -------- T3: MRC non-zero --------
        if (mrc_mn !== 0 || mrc_mx !== 0)
            pass($sformatf("mrc_i_out non-zero: range [%0d, %0d]", mrc_mn, mrc_mx));
        else
            fail($sformatf("mrc_i_out stuck at zero (range [%0d, %0d])", mrc_mn, mrc_mx));

        // -------- T4: DLL offset bounded --------
        if (dll_offset_f0 > -1000 && dll_offset_f0 < 1000)
            pass($sformatf("dll_offset_f0 = %0d", dll_offset_f0));
        else
            fail($sformatf("dll_offset_f0 out of range: %0d", dll_offset_f0));

        // -------- T5: burst_start resets --------
        burst_start = 1; #12.5; burst_start = 0;
        @(posedge clk_sys);
        #100;
        if (dut.f0_acc_i === 0 && dut.f1_acc_i === 0)
            pass("burst_start resets finger accumulators");
        else
            fail("accumulators not reset");

        $display("\n=== Result: %0s ===\n", errors == 0 ? "ALL PASSED" : "FAILURES");
        $finish;
    end

    initial begin #20_000_000; $display("[FAIL] TIMEOUT"); $finish; end
/* verilator lint_on WIDTHTRUNC */
/* verilator lint_on WIDTHEXPAND */
endmodule