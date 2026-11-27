`timescale 1ns / 1ps

module tb_block_interleaver;

    localparam integer ROWS      = 8;
    localparam integer COLS      = 16;
    localparam integer BLK_BITS  = ROWS * COLS;

    reg  clk;
    reg  rst;
    reg  deinterleave_mode;
    reg  in_valid;
    reg  in_bit;
    reg  in_last;
    wire in_ready;

    wire out_valid;
    wire out_bit;
    wire out_last;

    block_interleaver #(
        .ROWS(ROWS),
        .COLS(COLS)
    ) dut (
        .clk              (clk),
        .rst              (rst),
        .deinterleave_mode(deinterleave_mode),
        .in_valid         (in_valid),
        .in_bit           (in_bit),
        .in_last          (in_last),
        .in_ready         (in_ready),
        .out_valid        (out_valid),
        .out_bit          (out_bit),
        .out_last         (out_last)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg tx_orig  [0:BLK_BITS-1];
    reg tx_ileav [0:BLK_BITS-1];
    reg rx_deilv [0:BLK_BITS-1];

    integer tx_cnt;
    reg     tx_done;
    integer rx_cnt;
    reg     rx_done;

    always @(posedge clk) begin
        if (rst) begin
            tx_cnt  <= 0;
            tx_done <= 1'b0;
            rx_cnt  <= 0;
            rx_done <= 1'b0;
        end else if (out_valid) begin
            if (!deinterleave_mode) begin
                tx_ileav[tx_cnt] <= out_bit;
                tx_cnt           <= tx_cnt + 1;
                if (out_last) begin
                    tx_done <= 1'b1;
                end
            end else begin
                rx_deilv[rx_cnt] <= out_bit;
                rx_cnt           <= rx_cnt + 1;
                if (out_last) begin
                    rx_done <= 1'b1;
                end
            end
        end
    end

    integer errors;
    integer idx;
    integer cyc;
    integer mismatches;

    initial begin
        rst               = 1'b1;
        deinterleave_mode = 1'b0;
        in_valid          = 1'b0;
        in_bit            = 1'b0;
        in_last           = 1'b0;
        errors            = 0;

        for (idx = 0; idx < BLK_BITS; idx = idx + 1) begin
            tx_orig[idx]  = idx[0] ^ idx[3] ^ idx[6];
            tx_ileav[idx] = 1'b0;
            rx_deilv[idx] = 1'b0;
        end

        $display("\n=== Block Interleaver / Deinterleaver Verification (%0dx%0d = %0d bits) ===",
                 ROWS, COLS, BLK_BITS);

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Pass 1: Interleave 128-bit block
        deinterleave_mode = 1'b0;
        tx_done           = 1'b0;
        for (idx = 0; idx < BLK_BITS; idx = idx + 1) begin
            @(negedge clk);
            in_valid = 1'b1;
            in_bit   = tx_orig[idx];
            in_last  = (idx == (BLK_BITS - 1));
            @(posedge clk);
        end
        @(negedge clk);
        in_valid = 1'b0;
        in_last  = 1'b0;

        cyc = 0;
        while (!tx_done && (cyc < 2000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        @(posedge clk);
        #1;

        if (tx_done && (tx_cnt == BLK_BITS)) begin
            $display("[PASS] T1: Interleaved %0d bits cleanly", tx_cnt);
        end else begin
            $display("[FAIL] T1: Interleave failed (done=%b cnt=%0d)", tx_done, tx_cnt);
            errors = errors + 1;
        end

        // Pass 2: Deinterleave interleaved stream -> must match tx_orig
        @(negedge clk);
        deinterleave_mode = 1'b1;
        rx_done           = 1'b0;
        for (idx = 0; idx < BLK_BITS; idx = idx + 1) begin
            @(negedge clk);
            in_valid = 1'b1;
            in_bit   = tx_ileav[idx];
            in_last  = (idx == (BLK_BITS - 1));
            @(posedge clk);
        end
        @(negedge clk);
        in_valid = 1'b0;
        in_last  = 1'b0;

        cyc = 0;
        while (!rx_done && (cyc < 2000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        @(posedge clk);
        #1;

        mismatches = 0;
        if (rx_cnt != BLK_BITS) mismatches = mismatches + 1;
        for (idx = 0; idx < BLK_BITS; idx = idx + 1) begin
            if (rx_deilv[idx] !== tx_orig[idx]) begin
                mismatches = mismatches + 1;
            end
        end

        if (rx_done && (mismatches == 0)) begin
            $display("[PASS] T2: Deinterleaved output matched all %0d original bits", BLK_BITS);
        end else begin
            $display("[FAIL] T2: Deinterleave mismatch count=%0d (rx_cnt=%0d)", mismatches, rx_cnt);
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