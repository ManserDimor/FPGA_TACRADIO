`timescale 1ns / 1ps

module tb_acorn_128v2_core;

    localparam integer INIT_STEPS = 1792;
    localparam integer TAG_STEPS  = 512;
    localparam integer MSG_LEN    = 32;

    reg          clk;
    reg          rst;
    reg          key_clear_strobe;
    reg          crypto_enable_n;
    reg          load_key_iv;
    reg  [127:0] key_in;
    reg  [127:0] iv_in;
    reg          decrypt_mode;
    reg          data_valid;
    reg          data_bit;
    reg          data_is_ad;
    reg          data_last;
    reg          start_tag;

    wire         ready_for_data;
    wire         init_done;
    wire         data_out_valid;
    wire         data_out_bit;
    wire         tag_valid;
    wire [127:0] tag_out;
    wire         zeroized_state_flag;

    acorn_128v2_core #(
        .INIT_STEPS(INIT_STEPS),
        .TAG_STEPS (TAG_STEPS)
    ) dut (
        .clk                (clk),
        .rst                (rst),
        .key_clear_strobe   (key_clear_strobe),
        .crypto_enable_n    (crypto_enable_n),
        .load_key_iv        (load_key_iv),
        .key_in             (key_in),
        .iv_in              (iv_in),
        .decrypt_mode       (decrypt_mode),
        .data_valid         (data_valid),
        .data_bit           (data_bit),
        .data_is_ad         (data_is_ad),
        .data_last          (data_last),
        .ready_for_data     (ready_for_data),
        .start_tag          (start_tag),
        .init_done          (init_done),
        .data_out_valid     (data_out_valid),
        .data_out_bit       (data_out_bit),
        .tag_valid          (tag_valid),
        .tag_out            (tag_out),
        .zeroized_state_flag(zeroized_state_flag)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg         pt_bits    [0:MSG_LEN-1];
    reg         ct_bits    [0:MSG_LEN-1];
    reg         dec_bits   [0:MSG_LEN-1];
    reg [127:0] enc_tag;

    integer errors;
    integer idx;
    integer cyc_cnt;
    integer ct_idx;
    integer dec_idx;

    always @(posedge clk) begin
        if (rst || key_clear_strobe) begin
            ct_idx  <= 0;
            dec_idx <= 0;
        end else if (data_out_valid) begin
            if (!decrypt_mode) begin
                ct_bits[ct_idx] <= data_out_bit;
                ct_idx          <= ct_idx + 1;
            end else begin
                dec_bits[dec_idx] <= data_out_bit;
                dec_idx           <= dec_idx + 1;
            end
        end
    end

    initial begin
        rst              = 1'b1;
        key_clear_strobe = 1'b0;
        crypto_enable_n  = 1'b1;
        load_key_iv      = 1'b0;
        key_in           = 128'h00010203_04050607_08090A0B_0C0D0E0F;
        iv_in            = 128'hF0E1D2C3_B4A59687_78695A4B_3C2D1E0F;
        decrypt_mode     = 1'b0;
        data_valid       = 1'b0;
        data_bit         = 1'b0;
        data_is_ad       = 1'b0;
        data_last        = 1'b0;
        start_tag        = 1'b0;
        enc_tag          = 128'd0;
        errors           = 0;

        for (idx = 0; idx < MSG_LEN; idx = idx + 1) begin
            pt_bits[idx]  = idx[0] ^ idx[2];
            ct_bits[idx]  = 1'b0;
            dec_bits[idx] = 1'b0;
        end

        $display("\n=== ACORN-128v2 COMSEC AEAD Core Verification ===");

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Load Key & IV and wait for initialization
        @(negedge clk);
        load_key_iv = 1'b1;
        @(posedge clk);
        @(negedge clk);
        load_key_iv = 1'b0;

        cyc_cnt = 0;
        while (!init_done && (cyc_cnt < 10_000)) begin
            @(posedge clk);
            cyc_cnt = cyc_cnt + 1;
        end

        if (init_done && ready_for_data) begin
            $display("[PASS] T1: Initialized ACORN-128v2 state in %0d cycles", cyc_cnt);
        end else begin
            $display("[FAIL] T1: Initialization timed out");
            errors = errors + 1;
        end

        // Stream 32-bit payload for encryption
        for (idx = 0; idx < MSG_LEN; idx = idx + 1) begin
            @(negedge clk);
            data_valid = 1'b1;
            data_is_ad = 1'b0;
            data_bit   = pt_bits[idx];
            data_last  = (idx == (MSG_LEN - 1));
            @(posedge clk);
        end
        @(negedge clk);
        data_valid = 1'b0;
        data_last  = 1'b0;
        start_tag  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        start_tag  = 1'b0;

        cyc_cnt = 0;
        while (!tag_valid && (cyc_cnt < 5_000)) begin
            @(posedge clk);
            cyc_cnt = cyc_cnt + 1;
        end
        #1;
        enc_tag = tag_out;

        if (tag_valid && (ct_idx == MSG_LEN) && (enc_tag != 128'd0)) begin
            $display("[PASS] T2: Encrypted %0d bits and generated 128-bit tag 0x%h", ct_idx, enc_tag);
        end else begin
            $display("[FAIL] T2: Encryption/tag failed (tag_valid=%b ct_idx=%0d)", tag_valid, ct_idx);
            errors = errors + 1;
        end

        // Re-initialize and decrypt ciphertext -> verify exact plaintext & tag match
        @(negedge clk);
        decrypt_mode = 1'b1;
        load_key_iv  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        load_key_iv  = 1'b0;

        cyc_cnt = 0;
        while (!init_done && (cyc_cnt < 10_000)) begin
            @(posedge clk);
            cyc_cnt = cyc_cnt + 1;
        end

        for (idx = 0; idx < MSG_LEN; idx = idx + 1) begin
            @(negedge clk);
            data_valid = 1'b1;
            data_is_ad = 1'b0;
            data_bit   = ct_bits[idx];
            data_last  = (idx == (MSG_LEN - 1));
            @(posedge clk);
        end
        @(negedge clk);
        data_valid = 1'b0;
        data_last  = 1'b0;
        start_tag  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        start_tag  = 1'b0;

        cyc_cnt = 0;
        while (!tag_valid && (cyc_cnt < 5_000)) begin
            @(posedge clk);
            cyc_cnt = cyc_cnt + 1;
        end
        #1;

        begin : verify_dec_blk
            integer mis;
            mis = 0;
            if (dec_idx != MSG_LEN) mis = mis + 1;
            for (idx = 0; idx < MSG_LEN; idx = idx + 1) begin
                if (dec_bits[idx] !== pt_bits[idx]) mis = mis + 1;
            end
            if ((mis == 0) && (tag_out == enc_tag)) begin
                $display("[PASS] T3: Decrypted plaintext and 128-bit tag matched identically");
            end else begin
                $display("[FAIL] T3: Decryption mismatch (mis=%0d tag_match=%b)", mis, (tag_out == enc_tag));
                errors = errors + 1;
            end
        end

        // Zeroization test: assert key_clear_strobe & crypto_enable_n=0
        @(negedge clk);
        key_clear_strobe = 1'b1;
        crypto_enable_n  = 1'b0;
        repeat (3) @(posedge clk);
        @(negedge clk);
        key_clear_strobe = 1'b0;
        @(posedge clk);
        #1;

        if (zeroized_state_flag && (tag_out == 128'd0) && !tag_valid) begin
            $display("[PASS] T4: Tamper zeroization wiped tag/state and inhibited outputs");
        end else begin
            $display("[FAIL] T4: Zeroization check failed (flag=%b tag_valid=%b)", zeroized_state_flag, tag_valid);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("\n=== Result: ALL PASSED ===\n");
        end else begin
            $display("\n=== Result: FAILURES (%0d) ===\n", errors);
        end
        $finish;
    end

endmodule