`timescale 1ns / 1ps
module tb_dsss_spreader;
    reg clk_chip = 0;
    always #390.625 clk_chip = ~clk_chip;   // 1.28 MHz

    reg  rst_n = 0;
    reg  chip_en = 1;
    reg  slot_boundary = 0, reseed_en = 0;
    reg  [11:0] transec_seed = 12'h123;
    reg  sym_valid = 0;
    reg  [1:0] sym_in = 2'b00;
    wire chip_valid, chip_i_out, chip_q_out, gold_chip_out, sym_boundary_out;

    dsss_spreader dut (
        .clk_chip(clk_chip), .rst_n(rst_n), .chip_en(chip_en),
        .slot_boundary(slot_boundary), .reseed_en(reseed_en),
        .transec_seed(transec_seed),
        .sym_valid(sym_valid), .sym_in(sym_in),
        .chip_valid(chip_valid), .chip_i_out(chip_i_out), .chip_q_out(chip_q_out),
        .gold_chip_out(gold_chip_out), .sym_boundary_out(sym_boundary_out)
    );

    integer errors = 0;
    integer chip_count, sym_bnd_count, valid_count;
    integer chip_idx_obs;
    reg [63:0] chip_seq_1, chip_seq_2;   // two 64-chip PN snapshots
    integer idx;

    task fail(input string n); begin
        $display("[FAIL] %0s", n); errors = errors + 1;
    end endtask
    task pass(input string n); begin $display("[PASS] %0s", n); end endtask

    // Observe counts between two sym_boundary_out pulses
    always @(posedge clk_chip) if (rst_n && chip_en) begin
        if (chip_valid) valid_count = valid_count + 1;
        if (sym_boundary_out) sym_bnd_count = sym_bnd_count + 1;
    end

    integer i;
    initial begin
        chip_count = 0; sym_bnd_count = 0; valid_count = 0;
        #1000; rst_n = 1;
        #2000;

        $display("\n=== DSSS Spreader Testbench ===");

        // T1: first symbol — assert sym_valid on a chip boundary
        sym_in = 2'b10;   // i=0, q=1
        sym_valid = 1; #781.25; sym_valid = 0;

        // Wait 64 chip cycles for one symbol period
        repeat (65) @(posedge clk_chip);
        valid_count = 0;
        repeat (64) @(posedge clk_chip);

        if (valid_count >= 60 && valid_count <= 64)
            pass($sformatf("chip_valid count in one symbol = %0d (expected ~64)", valid_count));
        else
            fail($sformatf("chip_valid count = %0d (expected 60-64)", valid_count));

        // T2: sym_boundary_out cadence
        if (sym_bnd_count > 0)
            pass($sformatf("sym_boundary_out pulsed %0d times", sym_bnd_count));
        else
            fail("sym_boundary_out never pulsed");

        // T3: capture first 64 PN chips (should be identical for repeated seed)
        // Reseed to same value and capture twice
        @(posedge clk_chip);
        slot_boundary = 1; reseed_en = 1; transec_seed = 12'h155;
        @(posedge clk_chip);
        slot_boundary = 0; reseed_en = 0;
        chip_seq_1 = 64'h0;
        for (i = 0; i < 64; i = i + 1) begin
            @(posedge clk_chip);
            if (chip_valid) chip_seq_1 = {chip_seq_1[62:0], gold_chip_out};
        end

        // Reseed to same value again
        @(posedge clk_chip);
        slot_boundary = 1; reseed_en = 1; transec_seed = 12'h155;
        @(posedge clk_chip);
        slot_boundary = 0; reseed_en = 0;
        chip_seq_2 = 64'h0;
        for (i = 0; i < 64; i = i + 1) begin
            @(posedge clk_chip);
            if (chip_valid) chip_seq_2 = {chip_seq_2[62:0], gold_chip_out};
        end

        if (chip_seq_1 === chip_seq_2)
            pass("same seed produces identical 64-chip sequence");
        else
            fail($sformatf("PN mismatch: %016x vs %016x", chip_seq_1, chip_seq_2));

        // T4: different seed gives different sequence
        @(posedge clk_chip);
        slot_boundary = 1; reseed_en = 1; transec_seed = 12'h2AA;
        @(posedge clk_chip);
        slot_boundary = 0; reseed_en = 0;
        chip_seq_2 = 64'h0;
        for (i = 0; i < 64; i = i + 1) begin
            @(posedge clk_chip);
            if (chip_valid) chip_seq_2 = {chip_seq_2[62:0], gold_chip_out};
        end
        if (chip_seq_1 !== chip_seq_2)
            pass("different seed produces different sequence");
        else
            fail("different seed produced same sequence");

        // T5: zero seed is replaced by default (anti-lockup)
        // Sample at the falling edge of the RESEED cycle — before the LFSR
        // advances on the next rising edge — to observe the loaded default.
        @(negedge clk_chip);
        slot_boundary = 1; reseed_en = 1; transec_seed = 12'h000;
        @(negedge clk_chip);   // one full clk period later, in the middle of the load cycle
        slot_boundary = 0; reseed_en = 0;
        if (dut.lfsr_a === 6'h3F && dut.lfsr_b === 6'h2D)
            pass($sformatf("zero seed replaced by default: A=0x%02X B=0x%02X",
                           dut.lfsr_a, dut.lfsr_b));
        else
            fail($sformatf("LFSR after zero-seed: A=0x%02X B=0x%02X", dut.lfsr_a, dut.lfsr_b));

        $display("\n=== Result: %0s ===\n", errors == 0 ? "ALL PASSED" : "FAILURES");
        $finish;
    end

    initial begin #5_000_000; $display("[FAIL] TIMEOUT"); $finish; end
endmodule