`timescale 1ns / 1ps

module tb_tamper_zeroize_ctrl;

    localparam integer TAMPER_WIDTH       = 4;
    localparam integer GLITCH_FILT_CYCLES = 4;
    localparam [31:0]  ERASE_CYCLES       = 32'd250_000;  // 2.5 ms @ 100 MHz
    localparam [31:0]  VERIFY_CYCLES      = 32'd50_000;   // 0.5 ms @ 100 MHz
    localparam [31:0]  MAX_BUDGET_CYCLES  = 32'd1_000_000; // 10.0 ms @ 100 MHz

    reg                    clk;
    reg                    rst;
    reg [TAMPER_WIDTH-1:0] tamper_sensors_in;
    reg                    zeroize_cmd;
    reg                    clear_tamper_cmd;

    wire                   tamper_detected;
    wire                   tamper_latched;
    wire                   zeroize_active;
    wire                   key_clear_strobe;
    wire                   crypto_enable_n;
    wire                   zeroize_done;
    wire [31:0]            zeroize_elapsed_cycles;

    tamper_zeroize_ctrl #(
        .TAMPER_WIDTH      (TAMPER_WIDTH),
        .GLITCH_FILT_CYCLES(GLITCH_FILT_CYCLES),
        .ERASE_CYCLES      (ERASE_CYCLES),
        .VERIFY_CYCLES     (VERIFY_CYCLES)
    ) dut (
        .clk                   (clk),
        .rst                   (rst),
        .tamper_sensors_in     (tamper_sensors_in),
        .zeroize_cmd           (zeroize_cmd),
        .clear_tamper_cmd      (clear_tamper_cmd),
        .tamper_detected       (tamper_detected),
        .tamper_latched        (tamper_latched),
        .zeroize_active        (zeroize_active),
        .key_clear_strobe      (key_clear_strobe),
        .crypto_enable_n       (crypto_enable_n),
        .zeroize_done          (zeroize_done),
        .zeroize_elapsed_cycles(zeroize_elapsed_cycles)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer errors;
    integer clear_strobe_cnt;
    integer cyc_wait;

    always @(posedge clk) begin
        if (rst) begin
            clear_strobe_cnt <= 0;
        end else if (key_clear_strobe) begin
            clear_strobe_cnt <= clear_strobe_cnt + 1;
        end
    end

    initial begin
        rst               = 1'b1;
        tamper_sensors_in = 4'b0000;
        zeroize_cmd       = 1'b0;
        clear_tamper_cmd  = 1'b0;
        errors            = 0;

        $display("\n=== Tamper Zeroization Controller Verification (<10 ms Budget) ===");

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (4) @(posedge clk);
        #1;

        if ((crypto_enable_n === 1'b1) && !zeroize_active && !zeroize_done) begin
            $display("[PASS] T1: Idle state allows crypto operation (crypto_enable_n=1)");
        end else begin
            $display("[FAIL] T1: Unexpected idle state (crypto_en_n=%b active=%b done=%b)",
                     crypto_enable_n, zeroize_active, zeroize_done);
            errors = errors + 1;
        end

        // Trigger enclosure tamper sensor bit 2
        @(negedge clk);
        tamper_sensors_in = 4'b0100;

        cyc_wait = 0;
        while (!zeroize_done && (cyc_wait < 2_000_000)) begin
            @(posedge clk);
            cyc_wait = cyc_wait + 1;
        end
        #1;

        if (zeroize_done && (zeroize_elapsed_cycles < MAX_BUDGET_CYCLES) &&
            (crypto_enable_n === 1'b0) && (clear_strobe_cnt >= ERASE_CYCLES)) begin
            $display("[PASS] T2: Zeroized in %0d cycles (<10 ms), strobes=%0d, crypto_enable_n=0",
                     zeroize_elapsed_cycles, clear_strobe_cnt);
        end else begin
            $display("[FAIL] T2: Zeroize check failed (done=%b elapsed=%0d strobes=%0d crypto_en_n=%b)",
                     zeroize_done, zeroize_elapsed_cycles, clear_strobe_cnt, crypto_enable_n);
            errors = errors + 1;
        end

        // Attempt to clear while sensor is still asserted -> must remain latched & zeroized
        @(negedge clk);
        clear_tamper_cmd = 1'b1;
        repeat (3) @(posedge clk);
        @(negedge clk);
        clear_tamper_cmd = 1'b0;
        @(posedge clk);
        #1;

        if (tamper_latched && zeroize_done && (crypto_enable_n === 1'b0)) begin
            $display("[PASS] T3: Blocked clear while tamper sensor still active");
        end else begin
            $display("[FAIL] T3: Clear should be blocked while tamper sensor active");
            errors = errors + 1;
        end

        // Release tamper sensor and issue clear_tamper_cmd -> returns cleanly to idle
        @(negedge clk);
        tamper_sensors_in = 4'b0000;
        repeat (5) @(posedge clk);
        @(negedge clk);
        clear_tamper_cmd = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        clear_tamper_cmd = 1'b0;
        repeat (4) @(posedge clk);
        #1;

        if (!tamper_latched && !zeroize_done && (crypto_enable_n === 1'b1)) begin
            $display("[PASS] T4: Cleared tamper latch and restored normal ready state");
        end else begin
            $display("[FAIL] T4: Expected clean recovery (latched=%b done=%b crypto_en_n=%b)",
                     tamper_latched, zeroize_done, crypto_enable_n);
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
        #50_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule