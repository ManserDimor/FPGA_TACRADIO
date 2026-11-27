`timescale 1ns / 1ps

module tb_tdma_scheduler;

    localparam integer INDEX_WIDTH       = 8;
    localparam integer NUM_SLOTS         = 6;
    localparam integer EXPECTED_MAX_SLOT = (NUM_SLOTS > 0) ? (NUM_SLOTS - 1) : 0;
    localparam [29:0]  SCHEDULE_NS       = 30'd120_000_000;  // 120 ms superframe
    localparam [29:0]  SLOT_NS           = 30'd20_000_000;   // 20 ms slot period
    localparam [29:0]  ACTIVE_NS         = 30'd18_800_000;   // 18.80 ms active (1.20 ms guard)

    reg                   clk;
    reg                   rst;
    reg  [95:0]           input_ts_96;
    reg                   input_ts_step;
    reg                   enable;
    reg  [79:0]           input_schedule_start;
    reg                   input_schedule_start_valid;
    reg  [79:0]           input_schedule_period;
    reg                   input_schedule_period_valid;
    reg  [79:0]           input_timeslot_period;
    reg                   input_timeslot_period_valid;
    reg  [79:0]           input_active_period;
    reg                   input_active_period_valid;

    wire                  locked;
    wire                  error;
    wire                  schedule_start;
    wire [INDEX_WIDTH-1:0] timeslot_index;
    wire                  timeslot_start;
    wire                  timeslot_end;
    wire                  timeslot_active;

    tdma_scheduler #(
        .INDEX_WIDTH       (INDEX_WIDTH),
        .NUM_SLOTS         (NUM_SLOTS),
        .SCHEDULE_START_S  (48'd0),
        .SCHEDULE_START_NS (30'd0),
        .SCHEDULE_PERIOD_S (48'd0),
        .SCHEDULE_PERIOD_NS(SCHEDULE_NS),
        .TIMESLOT_PERIOD_S (48'd0),
        .TIMESLOT_PERIOD_NS(SLOT_NS),
        .ACTIVE_PERIOD_S   (48'd0),
        .ACTIVE_PERIOD_NS  (ACTIVE_NS)
    ) dut (
        .clk                          (clk),
        .rst                          (rst),
        .input_ts_96                  (input_ts_96),
        .input_ts_step                (input_ts_step),
        .enable                       (enable),
        .input_schedule_start         (input_schedule_start),
        .input_schedule_start_valid   (input_schedule_start_valid),
        .input_schedule_period        (input_schedule_period),
        .input_schedule_period_valid  (input_schedule_period_valid),
        .input_timeslot_period        (input_timeslot_period),
        .input_timeslot_period_valid  (input_timeslot_period_valid),
        .input_active_period          (input_active_period),
        .input_active_period_valid    (input_active_period_valid),
        .locked                       (locked),
        .error                        (error),
        .schedule_start               (schedule_start),
        .timeslot_index               (timeslot_index),
        .timeslot_start               (timeslot_start),
        .timeslot_end                 (timeslot_end),
        .timeslot_active              (timeslot_active)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg [47:0] cur_s;
    reg [29:0] cur_ns;

    task advance_ms;
        input integer ms_count;
        integer k;
        reg [30:0] sum_ns;
        begin
            for (k = 0; k < ms_count; k = k + 1) begin
                sum_ns = {1'b0, cur_ns} + 31'd1_000_000;
                if (sum_ns >= 31'd1_000_000_000) begin
                    cur_s  = cur_s + 48'd1;
                    cur_ns = sum_ns[29:0] - 30'd1_000_000_000;
                end else begin
                    cur_ns = sum_ns[29:0];
                end
                @(negedge clk);
                input_ts_96 = {cur_s, 2'b00, cur_ns, 16'd0};
                @(posedge clk);
                #1;
            end
        end
    endtask

    integer errors;
    integer sched_start_cnt;
    integer saw_guard_gap;
    reg [INDEX_WIDTH-1:0] max_slot_seen;

    always @(posedge clk) begin
        if (rst) begin
            sched_start_cnt <= 0;
            saw_guard_gap   <= 0;
            max_slot_seen   <= {INDEX_WIDTH{1'b0}};
        end else begin
            if (schedule_start) begin
                sched_start_cnt <= sched_start_cnt + 1;
            end
            if (locked && !timeslot_active) begin
                saw_guard_gap <= 1;
            end
            if (locked && (timeslot_index > max_slot_seen)) begin
                max_slot_seen <= timeslot_index;
            end
        end
    end

    initial begin
        rst                          = 1'b1;
        cur_s                        = 48'd0;
        cur_ns                       = 30'd0;
        input_ts_96                  = 96'd0;
        input_ts_step                = 1'b0;
        enable                       = 1'b1;
        input_schedule_start         = 80'd0;
        input_schedule_start_valid   = 1'b0;
        input_schedule_period        = 80'd0;
        input_schedule_period_valid  = 1'b0;
        input_timeslot_period        = 80'd0;
        input_timeslot_period_valid  = 1'b0;
        input_active_period          = 80'd0;
        input_active_period_valid    = 1'b0;
        errors                       = 0;

        $display("\n=== tdma_scheduler Verification (120 ms / 6-Slot Frame) ===");

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        advance_ms(250);

        if (locked && (sched_start_cnt >= 1)) begin
            $display("[PASS] T1: Scheduler locked and asserted schedule_start (count=%0d)", sched_start_cnt);
        end else begin
            $display("[FAIL] T1: Expected locked & schedule_start, got locked=%b cnt=%0d",
                     locked, sched_start_cnt);
            errors = errors + 1;
        end

        if (max_slot_seen == EXPECTED_MAX_SLOT[INDEX_WIDTH-1:0]) begin
            $display("[PASS] T2: Timeslot index cycled cleanly through 0..%0d", EXPECTED_MAX_SLOT);
        end else begin
            $display("[FAIL] T2: Expected max slot %0d, saw %0d", EXPECTED_MAX_SLOT, max_slot_seen);
            errors = errors + 1;
        end

        if (saw_guard_gap == 1) begin
            $display("[PASS] T3: Guard window observed between active slot and next slot boundary");
        end else begin
            $display("[FAIL] T3: Expected guard gap when timeslot_active=0");
            errors = errors + 1;
        end

        @(negedge clk);
        input_ts_step = 1'b1;
        @(posedge clk);
        @(negedge clk);
        input_ts_step = 1'b0;
        @(posedge clk);
        #1;

        if (error === 1'b1) begin
            $display("[PASS] T4: input_ts_step asserted error flag");
        end else begin
            $display("[FAIL] T4: Expected error=1 on input_ts_step, got %b", error);
            errors = errors + 1;
        end

        advance_ms(130);
        if (error === 1'b0) begin
            $display("[PASS] T5: error flag cleared on next schedule boundary");
        end else begin
            $display("[FAIL] T5: Expected error=0 after recovery, got %b", error);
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
        #500_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule