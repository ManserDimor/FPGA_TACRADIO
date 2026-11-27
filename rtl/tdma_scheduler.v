// SPDX-License-Identifier: BSD-2-Clause-Views
/*
 * Copyright (c) 2019-2023 The Regents of the University of California
 * Adapted for 6-slot / 120 ms tactical TDMA scheduling in pure Verilog-2001.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module tdma_scheduler #
(
    // Timeslot index width
    parameter INDEX_WIDTH = 8,
    // Number of slots per schedule superframe (6 slots x 20 ms = 120 ms)
    parameter NUM_SLOTS = 6,
    // Schedule absolute PTP start time, seconds part
    parameter SCHEDULE_START_S = 48'h0,
    // Schedule absolute PTP start time, nanoseconds part
    parameter SCHEDULE_START_NS = 30'h0,
    // Schedule period, seconds part
    parameter SCHEDULE_PERIOD_S = 48'd0,
    // Schedule period, nanoseconds part (120,000,000 ns = 120 ms)
    parameter SCHEDULE_PERIOD_NS = 30'd120_000_000,
    // Timeslot period, seconds part
    parameter TIMESLOT_PERIOD_S = 48'd0,
    // Timeslot period, nanoseconds part (20,000,000 ns = 20 ms)
    parameter TIMESLOT_PERIOD_NS = 30'd20_000_000,
    // Timeslot active period, seconds part
    parameter ACTIVE_PERIOD_S = 48'd0,
    // Timeslot active period, nanoseconds part (18,800,000 ns = 18.80 ms active, 1.20 ms guard)
    parameter ACTIVE_PERIOD_NS = 30'd18_800_000
)
(
    input  wire                   clk,
    input  wire                   rst,

    /*
     * Timestamp input from PTP / flywheel timebase
     */
    input  wire [95:0]            input_ts_96,
    input  wire                   input_ts_step,

    /*
     * Control
     */
    input  wire                   enable,
    input  wire [79:0]            input_schedule_start,
    input  wire                   input_schedule_start_valid,
    input  wire [79:0]            input_schedule_period,
    input  wire                   input_schedule_period_valid,
    input  wire [79:0]            input_timeslot_period,
    input  wire                   input_timeslot_period_valid,
    input  wire [79:0]            input_active_period,
    input  wire                   input_active_period_valid,

    /*
     * Status
     */
    output wire                   locked,
    output wire                   error,

    /*
     * TDMA schedule outputs
     */
    output wire                   schedule_start,
    output wire [INDEX_WIDTH-1:0] timeslot_index,
    output wire                   timeslot_start,
    output wire                   timeslot_end,
    output wire                   timeslot_active
);

localparam [2:0]
    STATE_IDLE              = 3'd0,
    STATE_UPDATE_SCHEDULE_1 = 3'd1,
    STATE_UPDATE_SCHEDULE_2 = 3'd2,
    STATE_UPDATE_SLOT_1     = 3'd3,
    STATE_UPDATE_SLOT_2     = 3'd4,
    STATE_UPDATE_SLOT_3     = 3'd5,
    STATE_WAIT              = 3'd6;

localparam [INDEX_WIDTH-1:0] MAX_SLOT_IDX = (NUM_SLOTS > 0) ? (NUM_SLOTS - 1) : 0;

reg [2:0] state_reg = STATE_IDLE, state_next;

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

reg [29:0] ts_ns_inc_reg = 30'd0, ts_ns_inc_next;
reg [30:0] ts_ns_ovf_reg = 31'd0, ts_ns_ovf_next;

reg locked_reg = 1'b0, locked_next;
reg locked_int_reg = 1'b0, locked_int_next;
reg error_reg = 1'b0, error_next;
reg schedule_running_reg = 1'b0, schedule_running_next;

reg schedule_start_reg = 1'b0, schedule_start_next;
reg [INDEX_WIDTH-1:0] timeslot_index_reg = {INDEX_WIDTH{1'b0}}, timeslot_index_next;
reg timeslot_start_reg = 1'b0, timeslot_start_next;
reg timeslot_end_reg = 1'b0, timeslot_end_next;
reg timeslot_active_reg = 1'b0, timeslot_active_next;

assign locked         = locked_reg;
assign error          = error_reg;
assign schedule_start = schedule_start_reg;
assign timeslot_index = timeslot_index_reg;
assign timeslot_start = timeslot_start_reg;
assign timeslot_end   = timeslot_end_reg;
assign timeslot_active = timeslot_active_reg;

always @* begin
    state_next = STATE_IDLE;

    first_slot_s_next  = first_slot_s_reg;
    first_slot_ns_next = first_slot_ns_reg;

    next_slot_s_next  = next_slot_s_reg;
    next_slot_ns_next = next_slot_ns_reg;

    active_end_s_next  = active_end_s_reg;
    active_end_ns_next = active_end_ns_reg;

    ts_ns_inc_next = ts_ns_inc_reg;
    ts_ns_ovf_next = ts_ns_ovf_reg;

    locked_next           = locked_reg;
    locked_int_next       = locked_int_reg;
    error_next            = error_reg;
    schedule_running_next = schedule_running_reg;

    schedule_start_next  = 1'b0;
    timeslot_index_next  = timeslot_index_reg;
    timeslot_start_next  = 1'b0;
    timeslot_end_next    = 1'b0;
    timeslot_active_next = timeslot_active_reg;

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
            STATE_UPDATE_SCHEDULE_1: begin
                ts_ns_inc_next = first_slot_ns_reg[29:0] + schedule_period_ns_reg[29:0];
                ts_ns_ovf_next = {1'b0, first_slot_ns_reg[29:0]} + {1'b0, schedule_period_ns_reg[29:0]} - 31'd1_000_000_000;
                state_next     = STATE_UPDATE_SCHEDULE_2;
            end
            STATE_UPDATE_SCHEDULE_2: begin
                if (!ts_ns_ovf_reg[30]) begin
                    first_slot_s_next  = first_slot_s_reg + schedule_period_s_reg + 48'd1;
                    first_slot_ns_next = ts_ns_ovf_reg;
                end else begin
                    first_slot_s_next  = first_slot_s_reg + schedule_period_s_reg;
                    first_slot_ns_next = {1'b0, ts_ns_inc_reg};
                end
                next_slot_s_next  = first_slot_s_reg;
                next_slot_ns_next = first_slot_ns_reg;
                state_next        = STATE_UPDATE_SLOT_1;
            end
            STATE_UPDATE_SLOT_1: begin
                ts_ns_inc_next = next_slot_ns_reg[29:0] + active_period_ns_reg[29:0];
                ts_ns_ovf_next = {1'b0, next_slot_ns_reg[29:0]} + {1'b0, active_period_ns_reg[29:0]} - 31'd1_000_000_000;
                state_next     = STATE_UPDATE_SLOT_2;
            end
            STATE_UPDATE_SLOT_2: begin
                if (!ts_ns_ovf_reg[30]) begin
                    active_end_s_next  = next_slot_s_reg + active_period_s_reg + 48'd1;
                    active_end_ns_next = ts_ns_ovf_reg;
                end else begin
                    active_end_s_next  = next_slot_s_reg + active_period_s_reg;
                    active_end_ns_next = {1'b0, ts_ns_inc_reg};
                end
                ts_ns_inc_next = next_slot_ns_reg[29:0] + timeslot_period_ns_reg[29:0];
                ts_ns_ovf_next = {1'b0, next_slot_ns_reg[29:0]} + {1'b0, timeslot_period_ns_reg[29:0]} - 31'd1_000_000_000;
                state_next     = STATE_UPDATE_SLOT_3;
            end
            STATE_UPDATE_SLOT_3: begin
                if (!ts_ns_ovf_reg[30]) begin
                    next_slot_s_next  = next_slot_s_reg + timeslot_period_s_reg + 48'd1;
                    next_slot_ns_next = ts_ns_ovf_reg;
                end else begin
                    next_slot_s_next  = next_slot_s_reg + timeslot_period_s_reg;
                    next_slot_ns_next = {1'b0, ts_ns_inc_reg};
                end
                state_next = STATE_WAIT;
            end
            STATE_WAIT: begin
                if ((time_s_reg > first_slot_s_reg) ||
                    ((time_s_reg == first_slot_s_reg) && (time_ns_reg > first_slot_ns_reg))) begin
                    schedule_start_next   = enable && locked_int_reg;
                    timeslot_index_next   = {INDEX_WIDTH{1'b0}};
                    timeslot_start_next   = enable && locked_int_reg;
                    timeslot_end_next     = timeslot_active_reg;
                    timeslot_active_next  = enable && locked_int_reg;
                    schedule_running_next = 1'b1;
                    locked_next           = locked_int_reg;
                    error_next            = error_reg && !locked_int_reg;
                    state_next            = STATE_UPDATE_SCHEDULE_1;
                end else if ((time_s_reg > next_slot_s_reg) ||
                           ((time_s_reg == next_slot_s_reg) && (time_ns_reg > next_slot_ns_reg))) begin
                    if ((NUM_SLOTS > 0) && (timeslot_index_reg >= MAX_SLOT_IDX)) begin
                        timeslot_index_next = {INDEX_WIDTH{1'b0}};
                    end else begin
                        timeslot_index_next = timeslot_index_reg + {{(INDEX_WIDTH-1){1'b0}}, 1'b1};
                    end
                    timeslot_start_next  = enable && locked_reg;
                    timeslot_end_next    = timeslot_active_reg;
                    timeslot_active_next = enable && locked_reg;
                    state_next           = STATE_UPDATE_SLOT_1;
                end else if (timeslot_active_reg &&
                           ((time_s_reg > active_end_s_reg) ||
                            ((time_s_reg == active_end_s_reg) && (time_ns_reg > active_end_ns_reg)))) begin
                    timeslot_end_next    = 1'b1;
                    timeslot_active_next = 1'b0;
                    state_next           = STATE_WAIT;
                end else begin
                    locked_int_next = schedule_running_reg;
                    state_next      = STATE_WAIT;
                end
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

        ts_ns_inc_reg <= 30'd0;
        ts_ns_ovf_reg <= 31'd0;

        locked_reg           <= 1'b0;
        locked_int_reg       <= 1'b0;
        error_reg            <= 1'b0;
        schedule_running_reg <= 1'b0;

        schedule_start_reg   <= 1'b0;
        timeslot_index_reg   <= {INDEX_WIDTH{1'b0}};
        timeslot_start_reg   <= 1'b0;
        timeslot_end_reg     <= 1'b0;
        timeslot_active_reg  <= 1'b0;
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

        ts_ns_inc_reg <= ts_ns_inc_next;
        ts_ns_ovf_reg <= ts_ns_ovf_next;

        locked_reg           <= locked_next;
        locked_int_reg       <= locked_int_next;
        error_reg            <= error_next;
        schedule_running_reg <= schedule_running_next;

        schedule_start_reg   <= schedule_start_next;
        timeslot_index_reg   <= timeslot_index_next;
        timeslot_start_reg   <= timeslot_start_next;
        timeslot_end_reg     <= timeslot_end_next;
        timeslot_active_reg  <= timeslot_active_next;
    end
end

endmodule

`resetall