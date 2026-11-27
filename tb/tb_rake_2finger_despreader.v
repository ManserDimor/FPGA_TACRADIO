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
    reg  [3:0] finger0_base_offset = 4'd2, finger1_base_offset = 4'd6;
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

    integer errors = 0;
    task fail(input string n); begin $display("[FAIL] %0s", n); errors=errors+1; end endtask
    task pass(input string n); begin $display("[PASS] %0s", n); end endtask

    // chip_en: pulse every 10 cycles (80 MHz / 10 = 8 MHz, but chip rate cycle count stays consistent)
    integer cc = 0;
    always @(posedge clk_sys) begin
        cc <= (cc + 1) % 10;
        chip_en   <= (cc == 0);
        sample_en <= (cc == 0);
    end

    // PN generator: simple LFSR (test-only; not required to match real design)
    reg [5:0] pn_lfsr = 6'h01;
    always @(posedge clk_sys) if (chip_en && burst_active) begin
        pn_lfsr <= {pn_lfsr[4:0], pn_lfsr[5] ^ pn_lfsr[0]};
    end
    always @(*) pn_chip = pn_lfsr[0];

    integer sym_count = 0;
    always @(posedge clk_sys) if (sym_valid) sym_count = sym_count + 1;

    integer i;
    initial begin
        #200; rst_n = 1;
        #500;
        burst_active = 1;
        burst_start = 1; #12.5; burst_start = 0;

        $display("\n=== RAKE 2-Finger Despreader Testbench ===");

        // T1: Feed constant I=1000, Q=0 with PN synchronized
        for (i = 0; i < 10000; i = i + 1) begin
            @(posedge clk_sys);
            rx_i_in = 13'sd1000;
            rx_q_in = 13'sd0;
        end

        // T2: sym_valid cadence
        if (sym_count > 3)
            pass($sformatf("sym_valid fired %0d times (expected ~10)", sym_count));
        else
            fail($sformatf("sym_valid fired only %0d times", sym_count));

        // T3: MRC output non-zero
        if (mrc_i_out !== 0)
            pass($sformatf("mrc_i_out = %0d (nonzero)", mrc_i_out));
        else
            fail("mrc_i_out stuck at zero");

        // T4: DLL offset is a plausible value
        if (dll_offset_f0 > -1000 && dll_offset_f0 < 1000)
            pass($sformatf("dll_offset_f0 = %0d", dll_offset_f0));
        else
            fail($sformatf("dll_offset_f0 out of range: %0d", dll_offset_f0));

        // T5: burst_start resets state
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