// Language: Verilog-2001
// Drop-in Tamper Detection & Zeroization Controller for TACRadio_top

`resetall
`timescale 1ns / 1ps
`default_nettype none

module tamper_zeroize_ctrl #(
    parameter integer TAMPER_WIDTH      = 4,
    parameter integer GLITCH_FILT_CYCLES = 4,
    parameter [31:0]  ERASE_CYCLES      = 32'd250_000,
    parameter [31:0]  VERIFY_CYCLES     = 32'd50_000
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire [TAMPER_WIDTH-1:0]  tamper_sensors_in,
    input  wire                     zeroize_cmd,
    input  wire                     clear_tamper_cmd,
    output reg                      tamper_detected,
    output reg                      tamper_latched,
    output reg                      zeroize_active,
    output reg                      key_clear_strobe,
    output reg                      crypto_enable_n,
    output reg                      zeroize_done,
    output reg  [31:0]              zeroize_elapsed_cycles
);

    localparam [1:0] ST_IDLE   = 2'd0;
    localparam [1:0] ST_ERASE  = 2'd1;
    localparam [1:0] ST_VERIFY = 2'd2;
    localparam [1:0] ST_DONE   = 2'd3;

    // 2-FF input synchronizers for external tamper & command inputs
    reg [TAMPER_WIDTH-1:0] sync_tamper_s1, sync_tamper_s2;
    reg                    sync_zeroize_s1, sync_zeroize_s2;
    reg                    sync_clear_s1, sync_clear_s2;

    always @(posedge clk) begin
        if (rst) begin
            sync_tamper_s1  <= {TAMPER_WIDTH{1'b0}};
            sync_tamper_s2  <= {TAMPER_WIDTH{1'b0}};
            sync_zeroize_s1 <= 1'b0;
            sync_zeroize_s2 <= 1'b0;
            sync_clear_s1   <= 1'b0;
            sync_clear_s2   <= 1'b0;
        end else begin
            sync_tamper_s1  <= tamper_sensors_in;
            sync_tamper_s2  <= sync_tamper_s1;
            sync_zeroize_s1 <= zeroize_cmd;
            sync_zeroize_s2 <= sync_zeroize_s1;
            sync_clear_s1   <= clear_tamper_cmd;
            sync_clear_s2   <= sync_clear_s1;
        end
    end

    // Glitch filter on synchronized tamper sensor bus
    wire any_tamper_raw = |sync_tamper_s2;
    reg [15:0] filt_cnt;
    reg        filt_trig;

    always @(posedge clk) begin
        if (rst) begin
            filt_cnt  <= 16'd0;
            filt_trig <= 1'b0;
        end else if (any_tamper_raw) begin
            if (filt_cnt >= GLITCH_FILT_CYCLES[15:0]) begin
                filt_trig <= 1'b1;
            end else begin
                filt_cnt  <= filt_cnt + 16'd1;
                filt_trig <= 1'b0;
            end
        end else begin
            filt_cnt  <= 16'd0;
            filt_trig <= 1'b0;
        end
    end

    reg [1:0]  state_q;
    reg [31:0] phase_cnt_q;
    reg [31:0] elapsed_q;

    // Pre-registered terminal flags to avoid wide comparator chains in state logic
    wire erase_limit_reached  = (phase_cnt_q >= ERASE_CYCLES);
    wire verify_limit_reached = (phase_cnt_q >= VERIFY_CYCLES);
    wire trigger_event        = filt_trig || sync_zeroize_s2;

    always @(posedge clk) begin
        if (rst) begin
            state_q                <= ST_IDLE;
            phase_cnt_q            <= 32'd0;
            elapsed_q              <= 32'd0;
            tamper_detected        <= 1'b0;
            tamper_latched         <= 1'b0;
            zeroize_active         <= 1'b0;
            key_clear_strobe       <= 1'b0;
            crypto_enable_n        <= 1'b0;
            zeroize_done           <= 1'b0;
            zeroize_elapsed_cycles <= 32'd0;
        end else begin
            // Default single-cycle pulses / non-sticky updates
            key_clear_strobe <= 1'b0;
            tamper_detected  <= filt_trig;

            if (filt_trig) begin
                tamper_latched <= 1'b1;
            end else if (sync_clear_s2 && (state_q == ST_IDLE || state_q == ST_DONE)) begin
                tamper_latched <= 1'b0;
            end

            case (state_q)
                ST_IDLE: begin
                    zeroize_active <= 1'b0;
                    zeroize_done   <= 1'b0;
                    phase_cnt_q    <= 32'd0;
                    elapsed_q      <= 32'd0;

                    if (trigger_event) begin
                        state_q          <= ST_ERASE;
                        zeroize_active   <= 1'b1;
                        crypto_enable_n  <= 1'b1; // Disable crypto immediately
                        key_clear_strobe <= 1'b1;
                        phase_cnt_q      <= 32'd1;
                        elapsed_q        <= 32'd1;
                    end else begin
                        crypto_enable_n  <= 1'b0;
                    end
                end

                ST_ERASE: begin
                    zeroize_active  <= 1'b1;
                    crypto_enable_n <= 1'b1;
                    elapsed_q       <= elapsed_q + 32'd1;

                    if (erase_limit_reached) begin
                        state_q     <= ST_VERIFY;
                        phase_cnt_q <= 32'd0;
                    end else begin
                        phase_cnt_q <= phase_cnt_q + 32'd1;
                    end
                end

                ST_VERIFY: begin
                    zeroize_active  <= 1'b1;
                    crypto_enable_n <= 1'b1;
                    elapsed_q       <= elapsed_q + 32'd1;

                    if (verify_limit_reached) begin
                        state_q                <= ST_DONE;
                        zeroize_active         <= 1'b0;
                        zeroize_done           <= 1'b1;
                        zeroize_elapsed_cycles <= elapsed_q + 32'd1;
                    end else begin
                        phase_cnt_q <= phase_cnt_q + 32'd1;
                    end
                end

                ST_DONE: begin
                    zeroize_active  <= 1'b0;
                    zeroize_done           <= 1'b1;
                    crypto_enable_n <= 1'b1;

                    // Allow clear_tamper_cmd when tamper sensor is no longer active
                    if (sync_clear_s2 && !any_tamper_raw && !sync_zeroize_s2) begin
                        state_q         <= ST_IDLE;
                        zeroize_done    <= 1'b0;
                        crypto_enable_n <= 1'b0;
                        phase_cnt_q     <= 32'd0;
                        elapsed_q       <= 32'd0;
                    end
                end

                default: begin
                    state_q         <= ST_IDLE;
                    crypto_enable_n <= 1'b1;
                end
            endcase
        end
    end

endmodule

`resetall