`timescale 1ns / 1ps

module oqpsk_modulator #(
    parameter IN_W      = 16,       // Signed symbol input width
    parameter OUT_W     = 16,       // Signed baseband output width
    parameter SPS       = 4,        // Samples per symbol (must match demod Gardner cadence)
    parameter Q_OFFSET  = 2,        // Q-channel T/2 offset in samples (SPS/2 for OQPSK)
    parameter CNT_W     = 2         // log2(SPS) for SPS=4
)(
    input  wire                       clk_sys,
    input  wire                       rst_n,

    // Burst & mode control (from TDMA / MAC) — identical to demod
    input  wire                       sym_en,         // 1-cycle strobe at 4x symbol rate (80 ksps)
    input  wire                       burst_active,
    input  wire                       burst_start,

    // Input symbols at 20 ksym/s (I and Q rails)
    input  wire signed [IN_W-1:0]     tx_i_in,
    input  wire signed [IN_W-1:0]     tx_q_in,

    // RRC pulse-shape coefficients (Q1.15 signed, same tap set as demod MF)
    input  wire signed [15:0]         rrc_c0,
    input  wire signed [15:0]         rrc_c1,
    input  wire signed [15:0]         rrc_c2,
    input  wire signed [15:0]         rrc_c3,
    input  wire signed [15:0]         rrc_c4,

    // Baseband sample output at 4x symbol rate (80 ksps)
    output reg                        sample_valid,
    output reg  signed [OUT_W-1:0]    tx_i_out,
    output reg  signed [OUT_W-1:0]    tx_q_out,

    // 13-bit LVDS-compatible outputs for AT86RF215IQ (two's complement, saturated)
    output reg  signed [12:0]         lvds_i_out,
    output reg  signed [12:0]         lvds_q_out,

    // Diagnostics
    output reg  [CNT_W-1:0]           sps_phase_out
);

    // -------------------------------------------------------------------------
    // 1. Sample-phase counter and Q-channel symbol latch (T/2 offset source)
    // -------------------------------------------------------------------------
    reg [CNT_W-1:0]       sps_cnt;
    reg signed [IN_W-1:0] sym_q_hold;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sps_cnt    <= {CNT_W{1'b0}};
            sym_q_hold <= {IN_W{1'b0}};
        end else begin
            if (burst_start) begin
                sps_cnt    <= {CNT_W{1'b0}};
                sym_q_hold <= {IN_W{1'b0}};
            end else if (sym_en) begin
                sps_cnt <= sps_cnt + {{(CNT_W-1){1'b0}}, 1'b1};
                if (sps_cnt == {CNT_W{1'b0}}) begin
                    sym_q_hold <= tx_q_in;   // latched at phase 0 for use at phase Q_OFFSET
                end
            end
        end
    end

    // Impulse trains: I at phase 0, Q at phase Q_OFFSET (T/2 offset)
    wire signed [IN_W-1:0] i_imp = (sps_cnt == {CNT_W{1'b0}})      ? tx_i_in  : {IN_W{1'b0}};
    wire signed [IN_W-1:0] q_imp = (sps_cnt == Q_OFFSET[CNT_W-1:0]) ? sym_q_hold : {IN_W{1'b0}};

    reg signed [IN_W-1:0] i_imp_r, q_imp_r;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            i_imp_r <= {IN_W{1'b0}};
            q_imp_r <= {IN_W{1'b0}};
        end else if (burst_start) begin
            i_imp_r <= {IN_W{1'b0}};
            q_imp_r <= {IN_W{1'b0}};
        end else if (sym_en) begin
            i_imp_r <= i_imp;
            q_imp_r <= q_imp;
        end
    end

    // -------------------------------------------------------------------------
    // 2. Pipelined 5-tap symmetric RRC pulse-shape filter
    //    Stage 2a: Tap shift + partial sums (taps 0..2 vs taps 3..4)
    //    Stage 2b: Final accumulator sum into 36-bit signed i_acc / q_acc
    // -------------------------------------------------------------------------
    reg signed [IN_W-1:0] i_d0, i_d1, i_d2, i_d3, i_d4;
    reg signed [IN_W-1:0] q_d0, q_d1, q_d2, q_d3, q_d4;

    wire signed [31:0] i_prod0 = i_d0 * rrc_c0;
    wire signed [31:0] i_prod1 = i_d1 * rrc_c1;
    wire signed [31:0] i_prod2 = i_d2 * rrc_c2;
    wire signed [31:0] i_prod3 = i_d3 * rrc_c3;
    wire signed [31:0] i_prod4 = i_d4 * rrc_c4;

    wire signed [31:0] q_prod0 = q_d0 * rrc_c0;
    wire signed [31:0] q_prod1 = q_d1 * rrc_c1;
    wire signed [31:0] q_prod2 = q_d2 * rrc_c2;
    wire signed [31:0] q_prod3 = q_d3 * rrc_c3;
    wire signed [31:0] q_prod4 = q_d4 * rrc_c4;

    wire signed [35:0] i_p0 = {{4{i_prod0[31]}}, i_prod0};
    wire signed [35:0] i_p1 = {{4{i_prod1[31]}}, i_prod1};
    wire signed [35:0] i_p2 = {{4{i_prod2[31]}}, i_prod2};
    wire signed [35:0] i_p3 = {{4{i_prod3[31]}}, i_prod3};
    wire signed [35:0] i_p4 = {{4{i_prod4[31]}}, i_prod4};

    wire signed [35:0] q_p0 = {{4{q_prod0[31]}}, q_prod0};
    wire signed [35:0] q_p1 = {{4{q_prod1[31]}}, q_prod1};
    wire signed [35:0] q_p2 = {{4{q_prod2[31]}}, q_prod2};
    wire signed [35:0] q_p3 = {{4{q_prod3[31]}}, q_prod3};
    wire signed [35:0] q_p4 = {{4{q_prod4[31]}}, q_prod4};

    reg signed [35:0]     i_part_lo, i_part_hi;
    reg signed [35:0]     q_part_lo, q_part_hi;
    reg                   p1_valid;

    reg signed [35:0]     i_acc, q_acc;
    reg                   f_valid;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            i_d0 <= {IN_W{1'b0}}; i_d1 <= {IN_W{1'b0}}; i_d2 <= {IN_W{1'b0}};
            i_d3 <= {IN_W{1'b0}}; i_d4 <= {IN_W{1'b0}};
            q_d0 <= {IN_W{1'b0}}; q_d1 <= {IN_W{1'b0}}; q_d2 <= {IN_W{1'b0}};
            q_d3 <= {IN_W{1'b0}}; q_d4 <= {IN_W{1'b0}};
            i_part_lo <= 36'sd0; i_part_hi <= 36'sd0;
            q_part_lo <= 36'sd0; q_part_hi <= 36'sd0;
            p1_valid  <= 1'b0;
            i_acc     <= 36'sd0; q_acc     <= 36'sd0;
            f_valid   <= 1'b0;
        end else begin
            p1_valid <= 1'b0;
            f_valid  <= 1'b0;

            if (burst_start) begin
                i_d0 <= {IN_W{1'b0}}; i_d1 <= {IN_W{1'b0}}; i_d2 <= {IN_W{1'b0}};
                i_d3 <= {IN_W{1'b0}}; i_d4 <= {IN_W{1'b0}};
                q_d0 <= {IN_W{1'b0}}; q_d1 <= {IN_W{1'b0}}; q_d2 <= {IN_W{1'b0}};
                q_d3 <= {IN_W{1'b0}}; q_d4 <= {IN_W{1'b0}};
                i_part_lo <= 36'sd0; i_part_hi <= 36'sd0;
                q_part_lo <= 36'sd0; q_part_hi <= 36'sd0;
                i_acc     <= 36'sd0; q_acc     <= 36'sd0;
            end else begin
                if (sym_en && burst_active) begin
                    i_d4 <= i_d3; i_d3 <= i_d2; i_d2 <= i_d1; i_d1 <= i_d0; i_d0 <= i_imp_r;
                    q_d4 <= q_d3; q_d3 <= q_d2; q_d2 <= q_d1; q_d1 <= q_d0; q_d0 <= q_imp_r;

                    i_part_lo <= i_p0 + i_p1 + i_p2;
                    i_part_hi <= i_p3 + i_p4;
                    q_part_lo <= q_p0 + q_p1 + q_p2;
                    q_part_hi <= q_p3 + q_p4;
                    p1_valid  <= 1'b1;
                end

                if (p1_valid) begin
                    i_acc   <= i_part_lo + i_part_hi;
                    q_acc   <= q_part_lo + q_part_hi;
                    f_valid <= 1'b1;
                end
            end
        end
    end

    wire signed [20:0] i_filt_wide = i_acc[35:15];
    wire signed [20:0] q_filt_wide = q_acc[35:15];

    wire signed [IN_W-1:0] i_filt = (i_filt_wide > 21'sd32767)  ? 16'sd32767  :
                                    (i_filt_wide < -21'sd32768) ? -16'sd32768 :
                                    i_filt_wide[IN_W-1:0];
    wire signed [IN_W-1:0] q_filt = (q_filt_wide > 21'sd32767)  ? 16'sd32767  :
                                    (q_filt_wide < -21'sd32768) ? -16'sd32768 :
                                    q_filt_wide[IN_W-1:0];

    // -------------------------------------------------------------------------
    // 3. Output registers with sign extension and 13-bit LVDS saturation
    // -------------------------------------------------------------------------
    wire signed [OUT_W-1:0] i_out_w = {{(OUT_W-IN_W){i_filt[IN_W-1]}}, i_filt};
    wire signed [OUT_W-1:0] q_out_w = {{(OUT_W-IN_W){q_filt[IN_W-1]}}, q_filt};

    wire signed [IN_W-1:0] i_div8 = {{3{i_filt[IN_W-1]}}, i_filt[IN_W-1:3]};
    wire signed [IN_W-1:0] q_div8 = {{3{q_filt[IN_W-1]}}, q_filt[IN_W-1:3]};

    wire signed [12:0] i_sat = (i_div8 > 16'sd4095)  ? 13'sd4095  :
                               (i_div8 < -16'sd4096) ? -13'sd4096 :
                               i_div8[12:0];
    wire signed [12:0] q_sat = (q_div8 > 16'sd4095)  ? 13'sd4095  :
                               (q_div8 < -16'sd4096) ? -13'sd4096 :
                               q_div8[12:0];

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sample_valid  <= 1'b0;
            tx_i_out      <= {OUT_W{1'b0}};
            tx_q_out      <= {OUT_W{1'b0}};
            lvds_i_out    <= 13'sd0;
            lvds_q_out    <= 13'sd0;
            sps_phase_out <= {CNT_W{1'b0}};
        end else begin
            sample_valid <= f_valid;
            if (f_valid) begin
                tx_i_out   <= i_out_w;
                tx_q_out   <= q_out_w;
                lvds_i_out <= i_sat;
                lvds_q_out <= q_sat;
            end
            sps_phase_out <= sps_cnt;
        end
    end

endmodule