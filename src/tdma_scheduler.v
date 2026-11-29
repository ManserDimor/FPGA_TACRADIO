// SPDX-License-Identifier: BSD-2-Clause-Views
/*
 * Copyright (c) 2019-2023 The Regents of the University of California
 * Adapted for 6-slot / 120 ms tactical TDMA scheduling in pure Verilog-2001.
 * Registered 31-bit ns sum + registered ns overflow carry + 12-bit seconds stages
 * + registered compare/enable decode for >100 MHz timing closure on Gowin GW2AR-18.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module tdma_scheduler #
(
    parameter INDEX_WIDTH = 8,
    parameter NUM_SLOTS = 6,
    parameter SCHEDULE_START_S = 48'h0,
    parameter SCHEDULE_START_NS = 30'h0,
    parameter SCHEDULE_PERIOD_S = 48'd0,
    parameter SCHEDULE_PERIOD_NS = 30'd120_000_000,
    parameter TIMESLOT_PERIOD_S = 48'd0,
    parameter TIMESLOT_PERIOD_NS = 30'd20_000_000,
    parameter ACTIVE_PERIOD_S = 48'd0,
    parameter ACTIVE_PERIOD_NS = 30'd18_800_000
)
(
    input  wire                   clk,
    input  wire                   rst,

    input  wire [95:0]            input_ts_96,
    input  wire                   input_ts_step,

    input  wire                   enable,
    input  wire [79:0]            input_schedule_start,
    input  wire                   input_schedule_start_valid,
    input  wire [79:0]            input_schedule_period,
    input  wire                   input_schedule_period_valid,
    input  wire [79:0]            input_timeslot_period,
    input  wire                   input_timeslot_period_valid,
    input  wire [79:0]            input_active_period,
    input  wire                   input_active_period_valid,

    output wire                   locked,
    output wire                   error,

    output wire                   schedule_start,
    output wire [INDEX_WIDTH-1:0] timeslot_index,
    output wire                   timeslot_start,
    output wire                   timeslot_end,
    output wire                   timeslot_active
);

localparam [3:0]
    STATE_IDLE       = 4'd0,
    STATE_WAIT       = 4'd1,
    STATE_SCH_SUM    = 4'd2,
    STATE_SCH_NS     = 4'd3,
    STATE_SCH_LO     = 4'd4,
    STATE_SCH_MID    = 4'd5,
    STATE_SCH_HI     = 4'd6,
    STATE_ACT_SUM    = 4'd7,
    STATE_ACT_NS     = 4'd8,
    STATE_ACT_LO     = 4'd9,
    STATE_ACT_MID    = 4'd10,
    STATE_ACT_HI     = 4'd11,
    STATE_SLOT_SUM   = 4'd12,
    STATE_SLOT_NS    = 4'd13,
    STATE_SLOT_LO    = 4'd14,
    STATE_SLOT_MID   = 4'd15;

localparam [INDEX_WIDTH-1:0] MAX_SLOT_IDX = (NUM_SLOTS > 0) ? (NUM_SLOTS - 1) : 0;

reg [3:0] state_reg = STATE_IDLE, state_next;

reg [47:0] time_s_reg = 48'd0;
reg [30:0] time_ns_reg = 31'd0;

reg [47:0] first_slot_s_reg = 48'd0, first_slot_s_next;
reg [30:0] first_slot_ns_reg = 31'd0, first_slot_ns_next;

reg [47:0] next_slot_s_reg = 48'd0, next_slot_s_next;
reg [30:0] next_slot_ns_reg = 31'd0, next_slot_ns_next;

reg [47:0] active_end_s_reg = 48'd0, active_end_s_next;
reg [30:0] active_end_ns_reg = 31'd0, active_end_ns_next;

reg [47:0] schedule_start_s_reg = SCHEDULE_START_S;
reg [30:0] schedule_start_ns_reg = {1'b0, SCHEDULE_START_NS};

reg [47:0] schedule_period_s_reg = SCHEDULE_PERIOD_S;
reg [30:0] schedule_period_ns_reg = {1'b0, SCHEDULE_PERIOD_NS};

reg [47:0] timeslot_period_s_reg = TIMESLOT_PERIOD_S;
reg [30:0] timeslot_period_ns_reg = {1'b0, TIMESLOT_PERIOD_NS};

reg [47:0] active_period_s_reg = ACTIVE_PERIOD_S;
reg [30:0] active_period_ns_reg = {1'b0, ACTIVE_PERIOD_NS};

reg [30:0] ns_sum31_reg       = 31'd0, ns_sum31_next;
reg [30:0] slot_ns_sum31_reg  = 31'd0, slot_ns_sum31_next;
reg [29:0] ts_ns_inc_reg      = 30'd0, ts_ns_inc_next;
reg [30:0] ts_ns_ovf_reg      = 31'd0, ts_ns_ovf_next;
reg        ns_ovf_cy_reg      = 1'b0,  ns_ovf_cy_next;

reg [11:0] s_b11_0_reg   = 12'd0, s_b11_0_next;
reg        s_cy12_reg    = 1'b0,  s_cy12_next;
reg [11:0] s_b23_12_reg  = 12'd0, s_b23_12_next;
reg        s_cy24_reg    = 1'b0,  s_cy24_next;

reg locked_reg = 1'b0, locked_next;
reg locked_int_reg = 1'b0, locked_int_next;
reg error_reg = 1'b0, error_next;
reg schedule_running_reg = 1'b0, schedule_running_next;

reg schedule_start_reg = 1'b0, schedule_start_next;
reg [INDEX_WIDTH-1:0] timeslot_index_reg = {INDEX_WIDTH{1'b0}}, timeslot_index_next;
reg timeslot_start_reg = 1'b0, timeslot_start_next;
reg timeslot_end_reg = 1'b0, timeslot_end_next;
reg timeslot_active_reg = 1'b0, timeslot_active_next;

// Pipelined compare & gated enable decode registers
reg cmp_past_first_reg   = 1'b0, cmp_past_first_next;
reg cmp_past_next_reg    = 1'b0, cmp_past_next_next;
reg cmp_past_act_end_reg = 1'b0, cmp_past_act_end_next;
reg en_locked_int_reg    = 1'b0, en_locked_int_next;
reg en_locked_reg        = 1'b0, en_locked_next;
reg active_prev_reg      = 1'b0, active_prev_next;
reg at_max_slot_reg      = 1'b0, at_max_slot_next;

assign locked          = locked_reg;
assign error           = error_reg;
assign schedule_start  = schedule_start_reg;
assign timeslot_index  = timeslot_index_reg;
assign timeslot_start  = timeslot_start_reg;
assign timeslot_end    = timeslot_end_reg;
assign timeslot_active = timeslot_active_reg;

wire [30:0] ns_norm_val = !ts_ns_ovf_reg[30] ? ts_ns_ovf_reg : {1'b0, ts_ns_inc_reg};

// Stage 1: 31-bit nanosecond sums
wire [30:0] sched_ns_sum31 = {1'b0, first_slot_ns_reg[29:0]} + {1'b0, schedule_period_ns_reg[29:0]};
wire [30:0] act_ns_sum31   = {1'b0, next_slot_ns_reg[29:0]}  + {1'b0, active_period_ns_reg[29:0]};
wire [30:0] slot_ns_sum31  = {1'b0, next_slot_ns_reg[29:0]}  + {1'b0, timeslot_period_ns_reg[29:0]};

// Stage 2: 31-bit subtraction from registered ns_sum31_reg
wire [30:0] ns_ovf31 = ns_sum31_reg - 31'd1_000_000_000;

// Stage 3: 12-bit low seconds sum using registered ns_ovf_cy_reg
wire [12:0] sched_b11_0_13 = {1'b0, first_slot_s_reg[11:0]} + {1'b0, schedule_period_s_reg[11:0]} + {12'd0, ns_ovf_cy_reg};
wire [12:0] act_b11_0_13   = {1'b0, next_slot_s_reg[11:0]}  + {1'b0, active_period_s_reg[11:0]}   + {12'd0, ns_ovf_cy_reg};
wire [12:0] slot_b11_0_13  = {1'b0, next_slot_s_reg[11:0]}  + {1'b0, timeslot_period_s_reg[11:0]} + {12'd0, ns_ovf_cy_reg};

// Stage 4: 12-bit mid seconds sum [23:12] using registered s_cy12_reg
wire [12:0] sched_b23_12_13 = {1'b0, first_slot_s_reg[23:12]} + {1'b0, schedule_period_s_reg[23:12]} + {12'd0, s_cy12_reg};
wire [12:0] act_b23_12_13   = {1'b0, next_slot_s_reg[23:12]}  + {1'b0, active_period_s_reg[23:12]}   + {12'd0, s_cy12_reg};
wire [12:0] slot_b23_12_13  = {1'b0, next_slot_s_reg[23:12]}  + {1'b0, timeslot_period_s_reg[23:12]} + {12'd0, s_cy12_reg};

// Stage 5: 24-bit high seconds sum [47:24] using registered s_cy24_reg
wire [23:0] sched_hi_24  = first_slot_s_reg[47:24] + schedule_period_s_reg[47:24] + {23'd0, s_cy24_reg};
wire [23:0] active_hi_24 = next_slot_s_reg[47:24]  + active_period_s_reg[47:24]   + {23'd0, s_cy24_reg};
wire [23:0] slot_hi_24   = next_slot_s_reg[47:24]  + timeslot_period_s_reg[47:24] + {23'd0, s_cy24_reg};

// Boundary comparison terms (registered in STATE_WAIT)
wire past_first_slot = (time_s_reg > first_slot_s_reg) ||
                       ((time_s_reg == first_slot_s_reg) && (time_ns_reg > first_slot_ns_reg));

wire past_next_slot  = (time_s_reg > next_slot_s_reg) ||
                       ((time_s_reg == next_slot_s_reg) && (time_ns_reg > next_slot_ns_reg));

wire past_active_end = timeslot_active_reg &&
                       ((time_s_reg > active_end_s_reg) ||
                        ((time_s_reg == active_end_s_reg) && (time_ns_reg > active_end_ns_reg)));

always @* begin
    state_next = STATE_IDLE;

    first_slot_s_next  = first_slot_s_reg;
    first_slot_ns_next = first_slot_ns_reg;

    next_slot_s_next  = next_slot_s_reg;
    next_slot_ns_next = next_slot_ns_reg;

    active_end_s_next  = active_end_s_reg;
    active_end_ns_next = active_end_ns_reg;

    ns_sum31_next      = ns_sum31_reg;
    slot_ns_sum31_next = slot_ns_sum31_reg;
    ts_ns_inc_next     = ts_ns_inc_reg;
    ts_ns_ovf_next     = ts_ns_ovf_reg;
    ns_ovf_cy_next     = ns_ovf_cy_reg;

    s_b11_0_next  = s_b11_0_reg;
    s_cy12_next   = s_cy12_reg;
    s_b23_12_next = s_b23_12_reg;
    s_cy24_next   = s_cy24_reg;

    locked_next           = locked_reg;
    locked_int_next       = locked_int_reg;
    error_next            = error_reg;
    schedule_running_next = schedule_running_reg;

    schedule_start_next  = 1'b0;
    timeslot_index_next  = timeslot_index_reg;
    timeslot_start_next  = 1'b0;
    timeslot_end_next    = 1'b0;
    timeslot_active_next = timeslot_active_reg;

    cmp_past_first_next   = 1'b0;
    cmp_past_next_next    = 1'b0;
    cmp_past_act_end_next = 1'b0;
    en_locked_int_next    = enable && locked_int_reg;
    en_locked_next        = enable && locked_reg;
    active_prev_next      = timeslot_active_reg;
    at_max_slot_next      = (NUM_SLOTS > 0) && (timeslot_index_reg >= MAX_SLOT_IDX);

    if (input_schedule_start_valid || input_schedule_period_valid || input_ts_step) begin
        timeslot_index_next  = {INDEX_WIDTH{1'b0}};
        timeslot_start_next  = 1'b0;
        timeslot_end_next    = timeslot_active_reg;
        timeslot_active_next = 1'b0;
        error_next           = input_ts_step;
        state_next           = STATE_IDLE;
    end else begin
        case (state_reg)
            STATE_IDLE: begin
                first_slot_s_next     = schedule_start_s_reg;
                first_slot_ns_next    = schedule_start_ns_reg;
                next_slot_s_next      = schedule_start_s_reg;
                next_slot_ns_next     = schedule_start_ns_reg;
                timeslot_index_next   = {INDEX_WIDTH{1'b0}};
                timeslot_start_next   = 1'b0;
                timeslot_end_next     = timeslot_active_reg;
                timeslot_active_next  = 1'b0;
                locked_next           = 1'b0;
                locked_int_next       = 1'b0;
                schedule_running_next = 1'b0;
                state_next            = STATE_WAIT;
            end

            STATE_WAIT: begin
                cmp_past_first_next   = past_first_slot;
                cmp_past_next_next    = past_next_slot;
                cmp_past_act_end_next = past_active_end;
                en_locked_int_next    = enable && locked_int_reg;
                en_locked_next        = enable && locked_reg;
                active_prev_next      = timeslot_active_reg;
                at_max_slot_next      = (NUM_SLOTS > 0) && (timeslot_index_reg >= MAX_SLOT_IDX);

                if (cmp_past_first_reg) begin
                    schedule_start_next   = en_locked_int_reg;
                    timeslot_index_next   = {INDEX_WIDTH{1'b0}};
                    timeslot_start_next   = en_locked_int_reg;
                    timeslot_end_next     = active_prev_reg;
                    timeslot_active_next  = en_locked_int_reg;
                    schedule_running_next = 1'b1;
                    locked_next           = locked_int_reg;
                    error_next            = error_reg && !locked_int_reg;
                    ns_sum31_next         = sched_ns_sum31;
                    state_next            = STATE_SCH_SUM;
                end else if (cmp_past_next_reg) begin
                    if (at_max_slot_reg) begin
                        timeslot_index_next = {INDEX_WIDTH{1'b0}};
                    end else begin
                        timeslot_index_next = timeslot_index_reg + {{(INDEX_WIDTH-1){1'b0}}, 1'b1};
                    end
                    timeslot_start_next  = en_locked_reg;
                    timeslot_end_next    = active_prev_reg;
                    timeslot_active_next = en_locked_reg;
                    ns_sum31_next        = act_ns_sum31;
                    slot_ns_sum31_next   = slot_ns_sum31;
                    state_next           = STATE_ACT_SUM;
                end else if (cmp_past_act_end_reg) begin
                    timeslot_end_next    = 1'b1;
                    timeslot_active_next = 1'b0;
                    state_next           = STATE_WAIT;
                end else begin
                    locked_int_next = schedule_running_reg;
                    state_next      = STATE_WAIT;
                end
            end

            // Schedule rollover update (first_slot & next_slot)
            STATE_SCH_SUM: begin
                ts_ns_inc_next = ns_sum31_reg[29:0];
                ts_ns_ovf_next = ns_ovf31;
                ns_ovf_cy_next = ~ns_ovf31[30];
                state_next     = STATE_SCH_NS;
            end
            STATE_SCH_NS: begin
                first_slot_ns_next = ns_norm_val;
                next_slot_ns_next  = ns_norm_val;
                state_next         = STATE_SCH_LO;
            end
            STATE_SCH_LO: begin
                s_b11_0_next = sched_b11_0_13[11:0];
                s_cy12_next  = sched_b11_0_13[12];
                state_next   = STATE_SCH_MID;
            end
            STATE_SCH_MID: begin
                s_b23_12_next = sched_b23_12_13[11:0];
                s_cy24_next   = sched_b23_12_13[12];
                state_next    = STATE_SCH_HI;
            end
            STATE_SCH_HI: begin
                first_slot_s_next = {sched_hi_24, s_b23_12_reg, s_b11_0_reg};
                next_slot_s_next  = {sched_hi_24, s_b23_12_reg, s_b11_0_reg};
                state_next        = STATE_WAIT;
            end

            // Active end update (active_end)
            STATE_ACT_SUM: begin
                ts_ns_inc_next = ns_sum31_reg[29:0];
                ts_ns_ovf_next = ns_ovf31;
                ns_ovf_cy_next = ~ns_ovf31[30];
                state_next     = STATE_ACT_NS;
            end
            STATE_ACT_NS: begin
                active_end_ns_next = ns_norm_val;
                state_next         = STATE_ACT_LO;
            end
            STATE_ACT_LO: begin
                s_b11_0_next = act_b11_0_13[11:0];
                s_cy12_next  = act_b11_0_13[12];
                state_next   = STATE_ACT_MID;
            end
            STATE_ACT_MID: begin
                s_b23_12_next = act_b23_12_13[11:0];
                s_cy24_next   = act_b23_12_13[12];
                state_next    = STATE_ACT_HI;
            end
            STATE_ACT_HI: begin
                active_end_s_next = {active_hi_24, s_b23_12_reg, s_b11_0_reg};
                ns_sum31_next     = slot_ns_sum31_reg;
                state_next        = STATE_SLOT_SUM;
            end

            // Next slot boundary update (next_slot)
            STATE_SLOT_SUM: begin
                ts_ns_inc_next = ns_sum31_reg[29:0];
                ts_ns_ovf_next = ns_ovf31;
                ns_ovf_cy_next = ~ns_ovf31[30];
                state_next     = STATE_SLOT_NS;
            end
            STATE_SLOT_NS: begin
                next_slot_ns_next = ns_norm_val;
                state_next        = STATE_SLOT_LO;
            end
            STATE_SLOT_LO: begin
                s_b11_0_next = slot_b11_0_13[11:0];
                s_cy12_next  = slot_b11_0_13[12];
                state_next   = STATE_SLOT_MID;
            end
            STATE_SLOT_MID: begin
                s_b23_12_next = slot_b23_12_13[11:0];
                s_cy24_next   = slot_b23_12_13[12];
                next_slot_s_next = {slot_hi_24, slot_b23_12_13[11:0], s_b11_0_reg};
                state_next       = STATE_WAIT;
            end

            default: begin
                state_next = STATE_IDLE;
            end
        endcase
    end
end

always @(posedge clk) begin
    if (rst) begin
        state_reg <= STATE_IDLE;

        time_s_reg  <= 48'd0;
        time_ns_reg <= 31'd0;

        first_slot_s_reg  <= 48'd0;
        first_slot_ns_reg <= 31'd0;

        next_slot_s_reg  <= 48'd0;
        next_slot_ns_reg <= 31'd0;

        active_end_s_reg  <= 48'd0;
        active_end_ns_reg <= 31'd0;

        schedule_start_s_reg  <= SCHEDULE_START_S;
        schedule_start_ns_reg <= {1'b0, SCHEDULE_START_NS};

        schedule_period_s_reg  <= SCHEDULE_PERIOD_S;
        schedule_period_ns_reg <= {1'b0, SCHEDULE_PERIOD_NS};

        timeslot_period_s_reg  <= TIMESLOT_PERIOD_S;
        timeslot_period_ns_reg <= {1'b0, TIMESLOT_PERIOD_NS};

        active_period_s_reg  <= ACTIVE_PERIOD_S;
        active_period_ns_reg <= {1'b0, ACTIVE_PERIOD_NS};

        ns_sum31_reg      <= 31'd0;
        slot_ns_sum31_reg <= 31'd0;
        ts_ns_inc_reg     <= 30'd0;
        ts_ns_ovf_reg     <= 31'd0;
        ns_ovf_cy_reg     <= 1'b0;

        s_b11_0_reg  <= 12'd0;
        s_cy12_reg   <= 1'b0;
        s_b23_12_reg <= 12'd0;
        s_cy24_reg   <= 1'b0;

        locked_reg           <= 1'b0;
        locked_int_reg       <= 1'b0;
        error_reg            <= 1'b0;
        schedule_running_reg <= 1'b0;

        schedule_start_reg   <= 1'b0;
        timeslot_index_reg   <= {INDEX_WIDTH{1'b0}};
        timeslot_start_reg   <= 1'b0;
        timeslot_end_reg     <= 1'b0;
        timeslot_active_reg  <= 1'b0;

        cmp_past_first_reg   <= 1'b0;
        cmp_past_next_reg    <= 1'b0;
        cmp_past_act_end_reg <= 1'b0;
        en_locked_int_reg    <= 1'b0;
        en_locked_reg        <= 1'b0;
        active_prev_reg      <= 1'b0;
        at_max_slot_reg      <= 1'b0;
    end else begin
        state_reg <= state_next;

        time_s_reg  <= input_ts_96[95:48];
        time_ns_reg <= {1'b0, input_ts_96[45:16]};

        if (input_schedule_start_valid) begin
            schedule_start_s_reg  <= input_schedule_start[79:32];
            schedule_start_ns_reg <= {1'b0, input_schedule_start[29:0]};
        end

        if (input_schedule_period_valid) begin
            schedule_period_s_reg  <= input_schedule_period[79:32];
            schedule_period_ns_reg <= {1'b0, input_schedule_period[29:0]};
        end

        if (input_timeslot_period_valid) begin
            timeslot_period_s_reg  <= input_timeslot_period[79:32];
            timeslot_period_ns_reg <= {1'b0, input_timeslot_period[29:0]};
        end

        if (input_active_period_valid) begin
            active_period_s_reg  <= input_active_period[79:32];
            active_period_ns_reg <= {1'b0, input_active_period[29:0]};
        end

        first_slot_s_reg  <= first_slot_s_next;
        first_slot_ns_reg <= first_slot_ns_next;

        next_slot_s_reg  <= next_slot_s_next;
        next_slot_ns_reg <= next_slot_ns_next;

        active_end_s_reg  <= active_end_s_next;
        active_end_ns_reg <= active_end_ns_next;

        ns_sum31_reg      <= ns_sum31_next;
        slot_ns_sum31_reg <= slot_ns_sum31_next;
        ts_ns_inc_reg     <= ts_ns_inc_next;
        ts_ns_ovf_reg     <= ts_ns_ovf_next;
        ns_ovf_cy_reg     <= ns_ovf_cy_next;

        s_b11_0_reg  <= s_b11_0_next;
        s_cy12_reg   <= s_cy12_next;
        s_b23_12_reg <= s_b23_12_next;
        s_cy24_reg   <= s_cy24_next;

        locked_reg           <= locked_next;
        locked_int_reg       <= locked_int_next;
        error_reg            <= error_next;
        schedule_running_reg <= schedule_running_next;

        schedule_start_reg   <= schedule_start_next;
        timeslot_index_reg   <= timeslot_index_next;
        timeslot_start_reg   <= timeslot_start_next;
        timeslot_end_reg     <= timeslot_end_next;
        timeslot_active_reg  <= timeslot_active_next;

        cmp_past_first_reg   <= cmp_past_first_next;
        cmp_past_next_reg    <= cmp_past_next_next;
        cmp_past_act_end_reg <= cmp_past_act_end_next;
        en_locked_int_reg    <= en_locked_int_next;
        en_locked_reg        <= en_locked_next;
        active_prev_reg      <= active_prev_next;
        at_max_slot_reg      <= at_max_slot_next;
    end
end

endmodule

`resetall