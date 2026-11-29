`timescale 1ns / 1ps

module dsss_spreader #(
    parameter SF_CHIPS      = 64,       // 64 chips per symbol (20.06 dB processing gain)
    parameter SYM_W         = 2,        // OQPSK symbol width (2 bits: {q_bit, i_bit})
    parameter SEED_W        = 12,       // 6-bit LFSR_A seed + 6-bit LFSR_B seed
    parameter LFSR_A_INIT   = 6'h3F,     // Non-zero initial state for 6-bit m-sequence A
    parameter LFSR_B_INIT   = 6'h2D      // Non-zero initial state for 6-bit m-sequence B
)(
    input  wire                 clk_chip,       // Chip clock (1.28 MHz) or synchronous DSP clock
    input  wire                 rst_n,          // Active-low asynchronous reset
    input  wire                 chip_en,        // 1-cycle enable per chip (tie to 1'b1 if clk_chip == 1.28 MHz)

    // TDMA slot boundary & TRANSEC reseed interface
    input  wire                 slot_boundary,  // Pulses at TDMA slot boundary (20 ms)
    input  wire                 reseed_en,      // Loads new Gold code seed from TRANSEC stream
    input  wire [SEED_W-1:0]    transec_seed,   // {seed_b[5:0], seed_a[5:0]} from ACORN-128v2 TRANSEC core

    // OQPSK symbol input (20 ksym/s)
    input  wire                 sym_valid,      // Asserted with new OQPSK symbol at symbol boundary
    input  wire [SYM_W-1:0]     sym_in,         // Input OQPSK symbol ({q_sym, i_sym})

    // Spread OQPSK chip outputs (1.28 Mcps)
    output reg                  chip_valid,
    output reg                  chip_i_out,     // Spread I-branch chip
    output reg                  chip_q_out,     // Spread Q-branch chip
    output reg                  gold_chip_out,  // Raw 64-chip Gold spreading sequence bit
    output reg                  sym_boundary_out
);

    localparam integer CHIP_CNT_W = 6; // clog2(64) = 6
	//localparam [CHIP_CNT_W-1:0] SF_MAX = SF_CHIPS - 1;
	localparam [CHIP_CNT_W-1:0] SF_MAX = CHIP_CNT_W'(SF_CHIPS - 1);
	//localparam [CHIP_CNT_W-1:0] SF_MAX = 6'd63;

    // Two 6-bit maximal-length LFSRs (period 2^6 - 1 = 63; padded with 1 zero-chip for 64-chip cycle)
    reg [5:0] lfsr_a;
    reg [5:0] lfsr_b;
    reg [CHIP_CNT_W-1:0] chip_idx;

    // Latched OQPSK symbol pair for the current 64-chip symbol period
    reg [SYM_W-1:0] sym_hold;
    reg             burst_active_q;

    // LFSR feedback terms:
    // LFSR A: x^6 + x + 1 -> taps at bit 5 and bit 0
    // LFSR B: x^6 + x^5 + x^4 + x + 1 -> taps at bits 5, 4, 3, and 0
    wire fb_a = lfsr_a[5] ^ lfsr_a[0];
    wire fb_b = lfsr_b[5] ^ lfsr_b[4] ^ lfsr_b[3] ^ lfsr_b[0];

    // Gold code bit before 64-chip period alignment
    wire gold_raw = lfsr_a[5] ^ lfsr_b[5];

    // Effective seed values (prevent all-zero lockup state on either 6-bit LFSR)
    wire [5:0] seed_a_eff = (transec_seed[5:0]  == 6'h00) ? LFSR_A_INIT : transec_seed[5:0];
    wire [5:0] seed_b_eff = (transec_seed[11:6] == 6'h00) ? LFSR_B_INIT : transec_seed[11:6];

    always @(posedge clk_chip or negedge rst_n) begin
        if (!rst_n) begin
            lfsr_a           <= LFSR_A_INIT;
            lfsr_b           <= LFSR_B_INIT;
            chip_idx         <= {CHIP_CNT_W{1'b0}};
            sym_hold         <= {SYM_W{1'b0}};
            burst_active_q   <= 1'b0;
            chip_valid       <= 1'b0;
            chip_i_out       <= 1'b0;
            chip_q_out       <= 1'b0;
            gold_chip_out    <= 1'b0;
            sym_boundary_out <= 1'b0;
        end else begin
            chip_valid       <= 1'b0;
            sym_boundary_out <= 1'b0;

            if (sym_valid) begin
                sym_hold       <= sym_in;
                burst_active_q <= 1'b1;
            end

            if (chip_en) begin
                // Reseed Gold code LFSRs synchronously at TDMA slot boundary when requested
                if (slot_boundary && reseed_en) begin
                    lfsr_a        <= seed_a_eff;
                    lfsr_b        <= seed_b_eff;
                    chip_idx      <= {CHIP_CNT_W{1'b0}};
                    gold_chip_out <= seed_a_eff[5] ^ seed_b_eff[5];
                    if (burst_active_q) begin
                        chip_valid <= 1'b1;
                        chip_i_out <= sym_hold[0] ^ (seed_a_eff[5] ^ seed_b_eff[5]);
                        chip_q_out <= sym_hold[1] ^ (seed_a_eff[5] ^ seed_b_eff[5]);
                    end
                end else begin
                    // Advance 64-chip symbol counter and LFSR pair
                    if (chip_idx == SF_MAX) begin
                        chip_idx         <= {CHIP_CNT_W{1'b0}};
                        sym_boundary_out <= 1'b1;
                    end else begin
                        chip_idx <= chip_idx + 1'b1;
                    end

                    lfsr_a <= {lfsr_a[4:0], fb_a};
                    lfsr_b <= {lfsr_b[4:0], fb_b};

                    // 64th chip (index 63) inserts 1'b0 balance bit; indices 0..62 use Gold sequence
                    gold_chip_out <= (chip_idx == SF_MAX) ? 1'b0 : gold_raw;

                    if (burst_active_q) begin
                        chip_valid <= 1'b1;
                        if (chip_idx == SF_MAX) begin
                            chip_i_out <= sym_hold[0] ^ 1'b0;
                            chip_q_out <= sym_hold[1] ^ 1'b0;
                        end else begin
                            chip_i_out <= sym_hold[0] ^ gold_raw;
                            chip_q_out <= sym_hold[1] ^ gold_raw;
                        end
                    end
                end
            end
        end
    end

endmodule