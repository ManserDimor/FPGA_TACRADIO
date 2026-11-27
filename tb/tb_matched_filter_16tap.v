`timescale 1ns / 1ps

module tb_matched_filter_16tap;

    localparam [15:0]        PN_TEST       = 16'hB4E1;
    localparam signed [7:0] EXPECTED_PEAK = 8'sd48;
    localparam signed [7:0] RELOAD_PEAK   = 8'sd32;

    reg              clk;
    reg              rst;
    reg              din_valid;
    reg signed [2:0] din_q3;
    reg              pn_load;
    reg [15:0]       pn_code_in;

    wire             corr_valid;
    wire signed [7:0] corr_out;

    matched_filter_16tap #(
        .PN_CODE_DEFAULT(PN_TEST)
    ) dut (
        .clk        (clk),
        .rst        (rst),
        .din_valid  (din_valid),
        .din_q3     (din_q3),
        .pn_load    (pn_load),
        .pn_code_in (pn_code_in),
        .corr_valid (corr_valid),
        .corr_out   (corr_out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer           errors;
    reg signed [7:0]  peak_seen;
    integer           idx;

    task push_chip;
        input              chip_bit;
        input signed [2:0] amp;
        begin
            @(negedge clk);
            din_valid = 1'b1;
            din_q3    = chip_bit ? amp : (-amp);
            @(posedge clk);
            #1;
            if (corr_valid && (corr_out > peak_seen)) begin
                peak_seen = corr_out;
            end
        end
    endtask

    task push_zero_flush;
        input integer count;
        integer k;
        begin
            for (k = 0; k < count; k = k + 1) begin
                @(negedge clk);
                din_valid = 1'b1;
                din_q3    = 3'sd0;
                @(posedge clk);
                #1;
            end
        end
    endtask

    initial begin
        rst        = 1'b1;
        din_valid  = 1'b0;
        din_q3     = 3'sd0;
        pn_load    = 1'b0;
        pn_code_in = 16'd0;
        errors     = 0;
        peak_seen  = -8'sd128;

        $display("\n=== 16-Tap Parallel Matched Filter Verification ===");

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Push 16 non-matching chips first
        for (idx = 0; idx < 16; idx = idx + 1) begin
            push_chip(~PN_TEST[15 - idx], 3'sd2);
        end

        // Push exact 16-chip PN_TEST sequence (bit 15 first, bit 0 last) with +3 soft amplitude
        for (idx = 0; idx < 16; idx = idx + 1) begin
            push_chip(PN_TEST[15 - idx], 3'sd3);
        end

        // Flush pipeline tail
        @(negedge clk);
        din_valid = 1'b0;
        din_q3    = 3'sd0;
        repeat (6) begin
            @(posedge clk);
            #1;
            if (corr_valid && (corr_out > peak_seen)) begin
                peak_seen = corr_out;
            end
        end

        if (peak_seen == EXPECTED_PEAK) begin
            $display("[PASS] T1: Matched peak reached +%0d (expected +%0d)", peak_seen, EXPECTED_PEAK);
        end else begin
            $display("[FAIL] T1: Expected peak +%0d, got +%0d", EXPECTED_PEAK, peak_seen);
            errors = errors + 1;
        end

        // Flush stale T1 chips before loading new PN code
        push_zero_flush(20);

        // Test dynamic PN code reload (all-ones 16'hFFFF -> peak = 16 * (+2) = +32)
        peak_seen = -8'sd128;
        @(negedge clk);
        pn_load    = 1'b1;
        pn_code_in = 16'hFFFF;
        @(posedge clk);
        @(negedge clk);
        pn_load    = 1'b0;

        for (idx = 0; idx < 16; idx = idx + 1) begin
            push_chip(1'b1, 3'sd2);
        end

        @(negedge clk);
        din_valid = 1'b0;
        din_q3    = 3'sd0;
        repeat (6) begin
            @(posedge clk);
            #1;
            if (corr_valid && (corr_out > peak_seen)) begin
                peak_seen = corr_out;
            end
        end

        if (peak_seen == RELOAD_PEAK) begin
            $display("[PASS] T2: Reloaded PN code produced expected peak +%0d", peak_seen);
        end else begin
            $display("[FAIL] T2: Expected peak +%0d after PN reload, got +%0d", RELOAD_PEAK, peak_seen);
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