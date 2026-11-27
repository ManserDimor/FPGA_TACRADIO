`timescale 1ns / 1ps

module tb_tdma_burst_formatter_deframer;
    reg clk_sys = 0;
    always #5 clk_sys = ~clk_sys;   // 100 MHz

    reg  rst_n = 0;
    reg  ref_1m28_en = 0;
    reg  pps_sync_pulse = 0;
    reg  [31:0] utc_epoch_in = 32'h5A5A_0000;
    reg  [2:0]  tx_slot_grant = 3'd0;
    reg  tx_slot_en = 1;
    reg  relay_mode_en = 0;

    reg  tx_payload_valid = 0;
    reg  tx_payload_bit = 0;
    wire tx_payload_ready;
    reg  [25:0] tx_hdr_meta = 26'h00_A5_B3;

    wire tx_burst_active, tx_slot_boundary, tx_superframe_start;
    wire tx_bit_valid, tx_bit_out;
    wire [127:0] comsec_iv_out;
    wire [2:0] active_slot_id;
    wire [31:0] active_superframe_id;

    // Deframer inputs
    reg  rx_burst_active = 0;
    reg  rx_bit_valid = 0;
    reg  rx_bit_in = 0;
    reg  fec_sync_lock = 1;

    wire rx_frame_valid, rx_crc_ok, rx_payload_valid, rx_payload_bit;
    wire [2:0] rx_slot_id, rx_slot_type;
    wire [25:0] rx_hdr_meta;

    tdma_burst_formatter_deframer dut (
        .clk_sys(clk_sys), .rst_n(rst_n), .ref_1m28_en(ref_1m28_en),
        .pps_sync_pulse(pps_sync_pulse), .utc_epoch_in(utc_epoch_in),
        .tx_slot_grant(tx_slot_grant), .tx_slot_en(tx_slot_en), .relay_mode_en(relay_mode_en),
        .tx_payload_valid(tx_payload_valid), .tx_payload_bit(tx_payload_bit),
        .tx_payload_ready(tx_payload_ready), .tx_hdr_meta(tx_hdr_meta),
        .tx_burst_active(tx_burst_active), .tx_slot_boundary(tx_slot_boundary),
        .tx_superframe_start(tx_superframe_start),
        .tx_bit_valid(tx_bit_valid), .tx_bit_out(tx_bit_out),
        .comsec_iv_out(comsec_iv_out), .active_slot_id(active_slot_id),
        .active_superframe_id(active_superframe_id),
        .rx_burst_active(rx_burst_active), .rx_bit_valid(rx_bit_valid),
        .rx_bit_in(rx_bit_in), .fec_sync_lock(fec_sync_lock),
        .rx_frame_valid(rx_frame_valid), .rx_crc_ok(rx_crc_ok),
        .rx_slot_id(rx_slot_id), .rx_slot_type(rx_slot_type),
        .rx_hdr_meta(rx_hdr_meta),
        .rx_payload_valid(rx_payload_valid), .rx_payload_bit(rx_payload_bit)
    );

    integer errors = 0;
    task mark_fail;
        begin
            errors = errors + 1;
        end
    endtask

    // Pulse ref_1m28_en every cycle for fast simulation
    always @(posedge clk_sys) ref_1m28_en <= 1'b1;

    integer slot_bnd_count = 0, sf_start_count = 0;
    reg burst_started = 0;
    integer ref_cnt = 0;
    always @(posedge clk_sys) if (rst_n) begin
        if (tx_slot_boundary)    slot_bnd_count = slot_bnd_count + 1;
        if (tx_superframe_start) sf_start_count = sf_start_count + 1;
        if (tx_burst_active && !burst_started) begin
            $display("  [info] tx_burst_active rising at ref_cnt=%0d (expect ~%0d)", ref_cnt, 1536);
            burst_started = 1;
        end
        if (ref_1m28_en) ref_cnt = ref_cnt + 1;
    end

    // TX bit capture
    reg [375:0] tx_capture;
    integer tx_bit_cnt = 0;
    always @(posedge clk_sys) if (rst_n && tx_bit_valid && tx_bit_cnt < 376) begin
        tx_capture[375 - tx_bit_cnt] <= tx_bit_out;
        tx_bit_cnt <= tx_bit_cnt + 1;
    end

    // RX payload capture
    reg [319:0] rx_capture;
    integer rx_bit_cnt = 0;
    always @(posedge clk_sys) if (rst_n && rx_payload_valid && rx_bit_cnt < 320) begin
        rx_capture[319 - rx_bit_cnt] <= rx_payload_bit;
        rx_bit_cnt <= rx_bit_cnt + 1;
    end

    integer i;
    reg [319:0] test_payload;
    reg [31:0] hdr;

    initial begin
        for (i = 0; i < 320; i = i + 1) test_payload[i] = (i % 3 == 0) ? 1'b1 : 1'b0;

        #100;
        @(negedge clk_sys);
        rst_n = 1;
        repeat (5) @(negedge clk_sys);

        // Fire PPS synchronously on negedge to reset superframe counter cleanly
        pps_sync_pulse = 1'b1;
        @(negedge clk_sys);
        pps_sync_pulse = 1'b0;

        $display("\n=== TDMA Burst Formatter/Deframer Testbench ===");

        // Preload exact 320 payload bits synchronized to negedge clk_sys
        for (i = 0; i < 320; i = i + 1) begin
            tx_payload_valid = 1'b1;
            tx_payload_bit   = test_payload[319 - i];
            @(negedge clk_sys);
        end
        tx_payload_valid = 1'b0;
        tx_payload_bit   = 1'b0;
        @(posedge clk_sys);
        #1;

        if (tx_payload_ready === 1'b0) begin
            $display("[PASS] payload buffer filled and ready de-asserted");
        end else begin
            $display("[FAIL] tx_payload_ready still high after loading 320 bits (cnt=%0d, exp=320)", dut.tx_pay_load_cnt);
            mark_fail;
        end

		// Wait until all 376 burst bits are emitted and at least 2 slot boundaries occur
        wait (tx_bit_cnt == 376 && slot_bnd_count >= 2);
        repeat (5) @(posedge clk_sys);

        // T1: tx_burst_active was asserted
        if (burst_started) begin
            $display("[PASS] tx_burst_active asserted after guard window");
        end else begin
            $display("[FAIL] tx_burst_active never asserted");
            mark_fail;
        end

        // T2: 376 bits were emitted
        if (tx_bit_cnt == 376) begin
            $display("[PASS] TX emitted %0d bits (expected 376)", tx_bit_cnt);
        end else begin
            $display("[FAIL] TX emitted %0d bits (expected 376)", tx_bit_cnt);
            mark_fail;
        end

        // T3: verify header field
        hdr = tx_capture[375:344];
        if (hdr[31:29] == 3'd0 && hdr[28:26] == 3'd0 && hdr[25:0] == 26'h00A5B3) begin
            $display("[PASS] Header correct: 0x%08X", hdr);
        end else begin
            $display("[FAIL] Header wrong: 0x%08X (expected 0x0000A5B3)", hdr);
            mark_fail;
        end

        // T4: verify payload field
        if (tx_capture[343:24] === test_payload) begin
            $display("[PASS] Payload field matches loaded data");
        end else begin
            $display("[FAIL] Payload field mismatch");
            mark_fail;
        end

        // T5: tail flush bits are all zero
        if (tx_capture[7:0] == 8'h00) begin
            $display("[PASS] Tail flush bits = 0");
        end else begin
            $display("[FAIL] Tail flush bits nonzero");
            mark_fail;
        end

        // T6: slot boundary cadence
        if (slot_bnd_count >= 2) begin
            $display("[PASS] Slot boundaries: %0d (PPS + 1 slot)", slot_bnd_count);
        end else begin
            $display("[FAIL] Slot boundaries: %0d (expected >=2)", slot_bnd_count);
            mark_fail;
        end

        // T7: superframe_start fired
        if (sf_start_count >= 1) begin
            $display("[PASS] Superframe starts: %0d", sf_start_count);
        end else begin
            $display("[FAIL] Superframe start never pulsed");
            mark_fail;
        end

        // === Phase 2: Deframer test (feed the same 376-bit stream into RX) ===
        $display("\n[Phase 2] Deframer test (feed same bits)");
        rx_bit_cnt = 0;
        @(negedge clk_sys);
        rx_burst_active = 1'b1;
        for (i = 0; i < 376; i = i + 1) begin
            rx_bit_valid = 1'b1;
            rx_bit_in    = tx_capture[375 - i];
            @(negedge clk_sys);
        end
        rx_bit_valid    = 1'b0;
        rx_burst_active = 1'b0;

        // Wait for payload drain (320 cycles)
        repeat (400) @(posedge clk_sys);

        // T8: frame_valid, crc_ok
        if (rx_crc_ok) begin
            $display("[PASS] RX CRC check passed");
        end else begin
            $display("[FAIL] RX CRC check failed");
            mark_fail;
        end

        // T9: header fields parsed
        if (rx_slot_type == 3'd0 && rx_slot_id == 3'd0 && rx_hdr_meta == 26'h00A5B3) begin
            $display("[PASS] RX header parsed correctly");
        end else begin
            $display("[FAIL] RX header wrong: type=%0d id=%0d meta=0x%06X",
                rx_slot_type, rx_slot_id, rx_hdr_meta);
            mark_fail;
        end

        // T10: payload streamed out
        if (rx_capture === test_payload) begin
            $display("[PASS] RX payload matches TX payload");
        end else begin
            $display("[FAIL] RX payload mismatch");
            mark_fail;
        end

        $display("\n=== Result: %0s ===\n", errors == 0 ? "ALL PASSED" : "FAILURES");
        $finish;
    end

    initial begin #50_000_000; $display("[FAIL] TIMEOUT"); $finish; end
endmodule