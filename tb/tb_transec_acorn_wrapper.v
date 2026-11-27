`timescale 1ns / 1ps

module tb_transec_acorn_wrapper;
    reg clk_chip = 0;
    always #390.625 clk_chip = ~clk_chip;   // 1.28 MHz

    reg  rst_n = 1'b0;
    reg  chip_en = 1;
    reg  zeroize_req = 0;
    reg  [127:0] key_in = 128'h0123_4567_89AB_CDEF_0123_4567_89AB_CDEF;
    reg  [127:0] iv_in  = 128'hFEDC_BA98_7654_3210_FEDC_BA98_7654_3210;
    reg  load_cfg = 0;
    reg  slot_boundary = 0, reseed_en = 0;
    wire ksg128_valid, ksg128_bit, reseed_busy, key_ready;

    transec_acorn_wrapper dut (
        .clk_chip(clk_chip), .rst_n(rst_n), .chip_en(chip_en),
        .zeroize_req(zeroize_req),
        .key_in(key_in), .iv_in(iv_in), .load_cfg(load_cfg),
        .slot_boundary(slot_boundary), .reseed_en(reseed_en),
        .ksg128_valid(ksg128_valid), .ksg128_bit(ksg128_bit),
        .reseed_busy(reseed_busy), .key_ready(key_ready)
    );

    integer errors = 0;
    task mark_fail;
        begin
            errors = errors + 1;
        end
    endtask

    reg        capture_en = 1'b0;
    integer    ksg_count = 0;
    reg [63:0] ksg_sample = 64'd0;

    always @(posedge clk_chip) begin
        if (!rst_n) begin
            ksg_count  <= 0;
            ksg_sample <= 64'd0;
        end else if (capture_en && ksg128_valid && (ksg_count < 64)) begin
            ksg_sample[63 - ksg_count] <= ksg128_bit;
            ksg_count <= ksg_count + 1;
        end
    end

    task capture_64_bits;
        output [63:0] out_word;
        begin
            @(negedge clk_chip);
            capture_en = 1'b0;
            ksg_count  = 0;
            ksg_sample = 64'd0;
            @(posedge clk_chip);
            @(negedge clk_chip);
            capture_en = 1'b1;
            wait (ksg_count == 64);
            @(negedge clk_chip);
            capture_en = 1'b0;
            out_word   = ksg_sample;
        end
    endtask

    reg [63:0] first_ksg, second_ksg, alt_ksg;

    initial begin
        #1000;
        @(negedge clk_chip);
        rst_n = 1'b1;
        repeat (4) @(posedge clk_chip);

        $display("\n=== TRANSEC ACORN Wrapper Testbench ===");

        // T1: load key/IV
        @(negedge clk_chip);
        load_cfg = 1'b1;
        @(posedge clk_chip);
        @(negedge clk_chip);
        load_cfg = 1'b0;
        @(posedge clk_chip);
        #1;
        if (key_ready) begin
            $display("[PASS] key_ready asserted after load_cfg");
        end else begin
            $display("[FAIL] key_ready not asserted");
            mark_fail;
        end

        // T2 & T3: trigger reseed via slot_boundary and verify reseed_busy
        @(negedge clk_chip);
        slot_boundary = 1'b1;
        reseed_en     = 1'b1;
        @(posedge clk_chip);                   // cycle N: pending_swap <= 1
        @(negedge clk_chip);
        slot_boundary = 1'b0;
        reseed_en     = 1'b0;
        @(posedge clk_chip);                   // cycle N+1: swap fires, reseed_busy <= 1
        #1;
        if (reseed_busy) begin
            $display("[PASS] reseed_busy asserted after reseed trigger");
        end else begin
            $display("[FAIL] reseed_busy not asserted");
            mark_fail;
        end

        // Wait for INIT_STEPS = 1792 cycles + margin
        repeat (1800) @(posedge clk_chip);
        #1;
        if (!reseed_busy) begin
            $display("[PASS] reseed_busy de-asserted after init completes");
        end else begin
            $display("[FAIL] reseed_busy stuck high");
            mark_fail;
        end

        // T4: keystream flows on every chip
        capture_64_bits(first_ksg);
        if (ksg_count == 64 && ksg128_valid === 1'b1) begin
            $display("[PASS] ksg128_valid asserted on every chip");
        end else begin
            $display("[FAIL] ksg128_valid count = %0d (expected 64)", ksg_count);
            mark_fail;
        end

        // T5: determinism — reseed to same state, get same keystream
        @(negedge clk_chip);
        slot_boundary = 1'b1;
        reseed_en     = 1'b1;
        @(posedge clk_chip);
        @(negedge clk_chip);
        slot_boundary = 1'b0;
        reseed_en     = 1'b0;
        repeat (1801) @(posedge clk_chip);
        capture_64_bits(second_ksg);

        if (first_ksg === second_ksg) begin
            $display("[PASS] same state -> same keystream (0x%016h)", first_ksg);
        end else begin
            $display("[FAIL] keystream not deterministic: 0x%016h vs 0x%016h", first_ksg, second_ksg);
            mark_fail;
        end

        // T6: different key -> different keystream
        @(negedge clk_chip);
        key_in   = ~key_in;
        load_cfg = 1'b1;
        @(posedge clk_chip);
        @(negedge clk_chip);
        load_cfg = 1'b0;
        @(negedge clk_chip);
        slot_boundary = 1'b1;
        reseed_en     = 1'b1;
        @(posedge clk_chip);
        @(negedge clk_chip);
        slot_boundary = 1'b0;
        reseed_en     = 1'b0;
        repeat (1800) @(posedge clk_chip);
        capture_64_bits(alt_ksg);

        if (alt_ksg !== first_ksg) begin
            $display("[PASS] different key -> different keystream");
        end else begin
            $display("[FAIL] same keystream despite different key");
            mark_fail;
        end

        // T7: zeroize wipes state and key
        @(negedge clk_chip);
        zeroize_req = 1'b1;
        @(posedge clk_chip);
        @(negedge clk_chip);
        zeroize_req = 1'b0;
        #1;
        if (dut.state_r === 293'd0 && dut.key_r === 128'd0) begin
            $display("[PASS] zeroize cleared state and key");
        end else begin
            $display("[FAIL] zeroize did not clear state");
            mark_fail;
        end

        if (!key_ready) begin
            $display("[PASS] key_ready de-asserted after zeroize");
        end else begin
            $display("[FAIL] key_ready still high after zeroize");
            mark_fail;
        end

        // T8: no keystream after zeroize
        @(negedge clk_chip);
        capture_en = 1'b1;
        ksg_count  = 0;
        repeat (100) @(posedge clk_chip);
        @(negedge clk_chip);
        capture_en = 1'b0;

        if (ksg_count == 0) begin
            $display("[PASS] no keystream after zeroize");
        end else begin
            $display("[FAIL] ksg still active after zeroize: %0d pulses", ksg_count);
            mark_fail;
        end

        if (errors == 0) begin
            $display("\n=== Result: ALL PASSED ===\n");
        end else begin
            $display("\n=== Result: FAILURES ===\n");
        end
        $finish;
    end

    initial begin
        #20_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end
endmodule