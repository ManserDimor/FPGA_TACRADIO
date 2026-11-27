// Language: Verilog-2001
// Tamper Monitor & <10 ms Key Zeroization Controller (Cryptech-inspired)
// Pure Verilog-2001, zero-warning Verilator / Yosys build.

`resetall
`timescale 1ns / 1ps
`default_nettype none

module tamper_zeroize_ctrl #(
    parameter integer TAMPER_WIDTH        = 4,
    parameter integer GLITCH_FILT_CYCLES  = 4,            // 40 ns @ 100 MHz
    parameter [31:0]  ERASE_CYCLES        = 32'd250_000,  // 2.5 ms @ 100 MHz (<10 ms)
    parameter [31:0]  VERIFY_CYCLES       = 32'd50_000    // 0.5 ms @ 100 MHz
) (
    input  wire                      clk,
    input  wire                      rst,

    // Raw asynchronous/external tamper sensors (enclosure, voltage, temp, debug)
    input  wire [TAMPER_WIDTH-1:0]   tamper_sensors_in,
    // Optional explicit host/HW zeroize command (e.g., emergency or anti-spoof escalation)
    input  wire                      zeroize_cmd,
    // Clear latch command (only honored when zeroized and sensors are clear)
    input  wire                      clear_tamper_cmd,

    // Status & key-erasure control outputs
    output reg                       tamper_detected,
    output reg                       tamper_latched,
    output reg                       zeroize_active,
    output reg                       key_clear_strobe,
    output wire                      crypto_enable_n,
    output reg                       zeroize_done,
    output reg  [31:0]               zeroize_elapsed_cycles
);

    localparam [1:0]
        ST_IDLE         = 2'd0,
        ST_ERASE_ACTIVE = 2'd1,
        ST_VERIFY_DONE  = 2'd2,
        ST_ZEROIZED     = 2'd3;

    reg [1:0] state;

    // 2-FF synchronizer for tamper sensors
    reg [TAMPER_WIDTH-1:0] sync_ff1;
    reg [TAMPER_WIDTH-1:0] sync_ff2;

    // Glitch filter counter
    integer filt_cnt;
    reg     filt_alarm;

    reg [31:0] phase_cnt;

    // Crypto blocks are inhibited whenever tamper is latched or zeroization is active/complete
    assign crypto_enable_n = ~(tamper_latched || zeroize_active || zeroize_done);

    always @(posedge clk) begin
        if (rst) begin
            state                  <= ST_IDLE;
            sync_ff1               <= {TAMPER_WIDTH{1'b0}};
            sync_ff2               <= {TAMPER_WIDTH{1'b0}};
            filt_cnt               <= 0;
            filt_alarm             <= 1'b0;
            phase_cnt              <= 32'd0;
            tamper_detected        <= 1'b0;
            tamper_latched         <= 1'b0;
            zeroize_active         <= 1'b0;
            key_clear_strobe       <= 1'b0;
            zeroize_done           <= 1'b0;
            zeroize_elapsed_cycles <= 32'd0;
        end else begin
            // Synchronize external tamper inputs
            sync_ff1 <= tamper_sensors_in;
            sync_ff2 <= sync_ff1;

            // Glitch filter on active-high tamper bus
            if (|sync_ff2) begin
                if (filt_cnt < GLITCH_FILT_CYCLES) begin
                    filt_cnt <= filt_cnt + 1;
                end
                if (filt_cnt >= (GLITCH_FILT_CYCLES - 1)) begin
                    filt_alarm <= 1'b1;
                end
            end else begin
                filt_cnt   <= 0;
                filt_alarm <= 1'b0;
            end

            tamper_detected <= filt_alarm || zeroize_cmd;

            if (filt_alarm || zeroize_cmd) begin
                tamper_latched <= 1'b1;
            end else if ((state == ST_ZEROIZED) && clear_tamper_cmd && (~(|sync_ff2))) begin
                tamper_latched <= 1'b0;
            end

            if (zeroize_active || (state == ST_ERASE_ACTIVE)) begin
                zeroize_elapsed_cycles <= zeroize_elapsed_cycles + 32'd1;
            end

            case (state)
                ST_IDLE: begin
                    zeroize_active   <= 1'b0;
                    key_clear_strobe <= 1'b0;
                    zeroize_done     <= 1'b0;
                    phase_cnt        <= 32'd0;

                    if (filt_alarm || zeroize_cmd) begin
                        state                  <= ST_ERASE_ACTIVE;
                        zeroize_active         <= 1'b1;
                        key_clear_strobe       <= 1'b1;
                        zeroize_elapsed_cycles <= 32'd1;
                        phase_cnt              <= 32'd1;
                    end
                end

                ST_ERASE_ACTIVE: begin
                    zeroize_active   <= 1'b1;
                    key_clear_strobe <= 1'b1;
                    zeroize_done     <= 1'b0;

                    if (phase_cnt >= ERASE_CYCLES) begin
                        state            <= ST_VERIFY_DONE;
                        key_clear_strobe <= 1'b0;
                        phase_cnt        <= 32'd0;
                    end else begin
                        phase_cnt <= phase_cnt + 32'd1;
                    end
                end

                ST_VERIFY_DONE: begin
                    zeroize_active   <= 1'b1;
                    key_clear_strobe <= 1'b0;

                    if (phase_cnt >= VERIFY_CYCLES) begin
                        state          <= ST_ZEROIZED;
                        zeroize_active <= 1'b0;
                        zeroize_done   <= 1'b1;
                        phase_cnt      <= 32'd0;
                    end else begin
                        phase_cnt <= phase_cnt + 32'd1;
                    end
                end

                ST_ZEROIZED: begin
                    zeroize_active   <= 1'b0;
                    key_clear_strobe <= 1'b0;
                    zeroize_done     <= 1'b1;

                    // Re-trigger erasure if a fresh zeroize_cmd arrives while already zeroized
                    if (zeroize_cmd) begin
                        state                  <= ST_ERASE_ACTIVE;
                        zeroize_active         <= 1'b1;
                        key_clear_strobe       <= 1'b1;
                        zeroize_done           <= 1'b0;
                        zeroize_elapsed_cycles <= 32'd1;
                        phase_cnt              <= 32'd1;
                    end else if (clear_tamper_cmd && (~tamper_latched)) begin
                        state                  <= ST_IDLE;
                        zeroize_done           <= 1'b0;
                        zeroize_elapsed_cycles <= 32'd0;
                        phase_cnt              <= 32'd0;
                    end
                end

                default: begin
                    state            <= ST_IDLE;
                    zeroize_active   <= 1'b0;
                    key_clear_strobe <= 1'b0;
                    zeroize_done     <= 1'b0;
                end
            endcase
        end
    end

endmodule

`resetall