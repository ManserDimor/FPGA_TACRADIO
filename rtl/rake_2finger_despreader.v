`timescale 1ns / 1ps
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
module rake_2finger_despreader #(
    parameter DATA_W           = 13,
    parameter ACC_W            = 24,
    parameter SF_CHIPS         = 64,       // 64 chips per symbol (1.28 Mcps / 20 ksym/s)
    parameter DELAY_LINE_DEPTH = 16,       // Covers >= 1.56 us at 2.56 MSPS or 4.0 MSPS
    parameter PTR_W            = 4,        // clog2(DELAY_LINE_DEPTH) = 4 for depth 16
    parameter DLL_KP_SHIFT     = 6,        // Proportional loop gain = 2^-DLL_KP_SHIFT
    parameter DLL_KI_SHIFT     = 10,       // Integral loop gain = 2^-DLL_KI_SHIFT
    parameter CHAN_ALPHA_SHIFT = 3         // Channel filter weight = 2^-CHAN_ALPHA_SHIFT
)(
    input  wire                        clk_sys,
    input  wire                        rst_n,

    // Sample-rate & symbol/burst timing controls
    input  wire                        sample_en,
    input  wire                        burst_active,
    input  wire                        burst_start,
    input  wire                        dll_track_en,

    // Incoming baseband I/Q samples (13-bit signed)
    input  wire signed [DATA_W-1:0]    rx_i_in,
    input  wire signed [DATA_W-1:0]    rx_q_in,

    // TRANSEC spreading chip stream (1.28 Mcps) & chip strobe
    input  wire                        chip_en,
    input  wire                        pn_chip,

    // Fixed PRake finger sample offsets (within 1.56 us window)
    input  wire [PTR_W-1:0]            finger0_base_offset,
    input  wire [PTR_W-1:0]            finger1_base_offset,

    // MRC despread symbol output (20 ksym/s)
    output reg                         sym_valid,
    output reg  signed [ACC_W-1:0]     mrc_i_out,
    output reg  signed [ACC_W-1:0]     mrc_q_out,

    // Diagnostic / DLL phase offset telemetry (signed Q8.8 sample units)
    output wire signed [15:0]          dll_offset_f0,
    output wire signed [15:0]          dll_offset_f1
);

    localparam integer CNT_W = 6; // clog2(64) = 6

    // -------------------------------------------------------------------------
    // 1. Sample Delay Line (covers >= 1.56 us multipath window)
    // -------------------------------------------------------------------------
    reg signed [DATA_W-1:0] shift_i [0:DELAY_LINE_DEPTH-1];
    reg signed [DATA_W-1:0] shift_q [0:DELAY_LINE_DEPTH-1];
    integer k;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < DELAY_LINE_DEPTH; k = k + 1) begin
                shift_i[k] <= {DATA_W{1'b0}};
                shift_q[k] <= {DATA_W{1'b0}};
            end
        end else if (burst_start) begin
            for (k = 0; k < DELAY_LINE_DEPTH; k = k + 1) begin
                shift_i[k] <= {DATA_W{1'b0}};
                shift_q[k] <= {DATA_W{1'b0}};
            end
        end else if (sample_en && burst_active) begin
            shift_i[0] <= rx_i_in;
            shift_q[0] <= rx_q_in;
            for (k = 1; k < DELAY_LINE_DEPTH; k = k + 1) begin
                shift_i[k] <= shift_i[k-1];
                shift_q[k] <= shift_q[k-1];
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2. Chip & Symbol Boundary Counter (64 chips / symbol)
    // -------------------------------------------------------------------------
    reg [CNT_W-1:0] chip_cnt;
    reg             symbol_boundary;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            chip_cnt        <= {CNT_W{1'b0}};
            symbol_boundary <= 1'b0;
        end else begin
            symbol_boundary <= 1'b0;
            if (burst_start) begin
                chip_cnt <= {CNT_W{1'b0}};
            end else if (chip_en && burst_active) begin
                if (chip_cnt == SF_CHIPS - 1) begin
                    chip_cnt        <= {CNT_W{1'b0}};
                    symbol_boundary <= 1'b1;
                end else begin
                    chip_cnt <= chip_cnt + 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. Finger 0 & Finger 1 Correlators + Early-Late DLL + Channel Est.
    // -------------------------------------------------------------------------
    // Finger 0 state
    reg signed [ACC_W-1:0] f0_acc_i, f0_acc_q;
    reg signed [ACC_W-1:0] f0_early_i, f0_early_q;
    reg signed [ACC_W-1:0] f0_late_i, f0_late_q;
    reg signed [31:0]      f0_dll_int;
    reg signed [15:0]      f0_dll_off;
    reg signed [15:0]      f0_ch_i, f0_ch_q;
    reg signed [ACC_W-1:0] f0_sym_i, f0_sym_q;

    // Finger 1 state
    reg signed [ACC_W-1:0] f1_acc_i, f1_acc_q;
    reg signed [ACC_W-1:0] f1_early_i, f1_early_q;
    reg signed [ACC_W-1:0] f1_late_i, f1_late_q;
    reg signed [31:0]      f1_dll_int;
    reg signed [15:0]      f1_dll_off;
    reg signed [15:0]      f1_ch_i, f1_ch_q;
    reg signed [ACC_W-1:0] f1_sym_i, f1_sym_q;

    reg sym_latch_en;

    // Tap indices & samples
    integer idx0_on, idx0_er, idx0_lt;
    integer idx1_on, idx1_er, idx1_lt;
    reg signed [15:0] f0_s_on_i, f0_s_on_q, f0_s_er_i, f0_s_er_q, f0_s_lt_i, f0_s_lt_q;
    reg signed [15:0] f1_s_on_i, f1_s_on_q, f1_s_er_i, f1_s_er_q, f1_s_lt_i, f1_s_lt_q;

    always @(*) begin
        idx0_on = finger0_base_offset + (f0_dll_off >>> 8);
        if (idx0_on < 0) idx0_on = 0;
        if (idx0_on >= DELAY_LINE_DEPTH) idx0_on = DELAY_LINE_DEPTH - 1;
        idx0_er = (idx0_on > 0) ? (idx0_on - 1) : 0;
        idx0_lt = (idx0_on < DELAY_LINE_DEPTH - 1) ? (idx0_on + 1) : (DELAY_LINE_DEPTH - 1);

        idx1_on = finger1_base_offset + (f1_dll_off >>> 8);
        if (idx1_on < 0) idx1_on = 0;
        if (idx1_on >= DELAY_LINE_DEPTH) idx1_on = DELAY_LINE_DEPTH - 1;
        idx1_er = (idx1_on > 0) ? (idx1_on - 1) : 0;
        idx1_lt = (idx1_on < DELAY_LINE_DEPTH - 1) ? (idx1_on + 1) : (DELAY_LINE_DEPTH - 1);

        f0_s_on_i = {{(16-DATA_W){shift_i[idx0_on][DATA_W-1]}}, shift_i[idx0_on]};
        f0_s_on_q = {{(16-DATA_W){shift_q[idx0_on][DATA_W-1]}}, shift_q[idx0_on]};
        f0_s_er_i = {{(16-DATA_W){shift_i[idx0_er][DATA_W-1]}}, shift_i[idx0_er]};
        f0_s_er_q = {{(16-DATA_W){shift_q[idx0_er][DATA_W-1]}}, shift_q[idx0_er]};
        f0_s_lt_i = {{(16-DATA_W){shift_i[idx0_lt][DATA_W-1]}}, shift_i[idx0_lt]};
        f0_s_lt_q = {{(16-DATA_W){shift_q[idx0_lt][DATA_W-1]}}, shift_q[idx0_lt]};

        f1_s_on_i = {{(16-DATA_W){shift_i[idx1_on][DATA_W-1]}}, shift_i[idx1_on]};
        f1_s_on_q = {{(16-DATA_W){shift_q[idx1_on][DATA_W-1]}}, shift_q[idx1_on]};
        f1_s_er_i = {{(16-DATA_W){shift_i[idx1_er][DATA_W-1]}}, shift_i[idx1_er]};
        f1_s_er_q = {{(16-DATA_W){shift_q[idx1_er][DATA_W-1]}}, shift_q[idx1_er]};
        f1_s_lt_i = {{(16-DATA_W){shift_i[idx1_lt][DATA_W-1]}}, shift_i[idx1_lt]};
        f1_s_lt_q = {{(16-DATA_W){shift_q[idx1_lt][DATA_W-1]}}, shift_q[idx1_lt]};
    end

    reg signed [31:0] e0_early, e0_late, ted0_err, int0_next;
    reg signed [31:0] e1_early, e1_late, ted1_err, int1_next;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sym_latch_en <= 1'b0;
            f0_acc_i <= 0; f0_acc_q <= 0; f0_early_i <= 0; f0_early_q <= 0; f0_late_i <= 0; f0_late_q <= 0;
            f0_dll_int <= 0; f0_dll_off <= 0; f0_ch_i <= 16'sd256; f0_ch_q <= 0; f0_sym_i <= 0; f0_sym_q <= 0;
            f1_acc_i <= 0; f1_acc_q <= 0; f1_early_i <= 0; f1_early_q <= 0; f1_late_i <= 0; f1_late_q <= 0;
            f1_dll_int <= 0; f1_dll_off <= 0; f1_ch_i <= 16'sd256; f1_ch_q <= 0; f1_sym_i <= 0; f1_sym_q <= 0;
        end else begin
            sym_latch_en <= 1'b0;

            if (burst_start) begin
                f0_acc_i <= 0; f0_acc_q <= 0; f0_early_i <= 0; f0_early_q <= 0; f0_late_i <= 0; f0_late_q <= 0;
                f0_dll_int <= 0; f0_dll_off <= 0; f0_ch_i <= 16'sd256; f0_ch_q <= 0;
                f1_acc_i <= 0; f1_acc_q <= 0; f1_early_i <= 0; f1_early_q <= 0; f1_late_i <= 0; f1_late_q <= 0;
                f1_dll_int <= 0; f1_dll_off <= 0; f1_ch_i <= 16'sd256; f1_ch_q <= 0;
            end else if (symbol_boundary) begin
                sym_latch_en <= 1'b1;

                // Finger 0 latch & update
                f0_sym_i <= f0_acc_i;
                f0_sym_q <= f0_acc_q;
                e0_early  = ((f0_early_i >>> 8) * (f0_early_i >>> 8)) + ((f0_early_q >>> 8) * (f0_early_q >>> 8));
                e0_late   = ((f0_late_i  >>> 8) * (f0_late_i  >>> 8)) + ((f0_late_q  >>> 8) * (f0_late_q  >>> 8));
                ted0_err  = e0_early - e0_late;
                if (dll_track_en) begin
                    int0_next  = f0_dll_int + (ted0_err >>> DLL_KI_SHIFT);
                    f0_dll_int <= int0_next;
                    //f0_dll_off <= (int0_next >>> 8) + (ted0_err >>> DLL_KP_SHIFT);
					f0_dll_off <= ((int0_next >>> 8) + (ted0_err >>> DLL_KP_SHIFT)) >>> 0;
                end
                f0_ch_i <= f0_ch_i + (((f0_acc_i >>> 12) - f0_ch_i) >>> CHAN_ALPHA_SHIFT);
                f0_ch_q <= f0_ch_q + (((f0_acc_q >>> 12) - f0_ch_q) >>> CHAN_ALPHA_SHIFT);
                f0_acc_i <= 0; f0_acc_q <= 0; f0_early_i <= 0; f0_early_q <= 0; f0_late_i <= 0; f0_late_q <= 0;

                // Finger 1 latch & update
                f1_sym_i <= f1_acc_i;
                f1_sym_q <= f1_acc_q;
                e1_early  = ((f1_early_i >>> 8) * (f1_early_i >>> 8)) + ((f1_early_q >>> 8) * (f1_early_q >>> 8));
                e1_late   = ((f1_late_i  >>> 8) * (f1_late_i  >>> 8)) + ((f1_late_q  >>> 8) * (f1_late_q  >>> 8));
                ted1_err  = e1_early - e1_late;
                if (dll_track_en) begin
                    int1_next  = f1_dll_int + (ted1_err >>> DLL_KI_SHIFT);
                    f1_dll_int <= int1_next;
                    //f1_dll_off <= (int1_next >>> 8) + (ted1_err >>> DLL_KP_SHIFT);
					f0_dll_off <= ((int1_next >>> 8) + (ted1_err >>> DLL_KP_SHIFT)) >>> 0;
                end
                f1_ch_i <= f1_ch_i + (((f1_acc_i >>> 12) - f1_ch_i) >>> CHAN_ALPHA_SHIFT);
                f1_ch_q <= f1_ch_q + (((f1_acc_q >>> 12) - f1_ch_q) >>> CHAN_ALPHA_SHIFT);
                f1_acc_i <= 0; f1_acc_q <= 0; f1_early_i <= 0; f1_early_q <= 0; f1_late_i <= 0; f1_late_q <= 0;
            end else if (chip_en && burst_active) begin
                if (!pn_chip) begin
                    f0_acc_i   <= f0_acc_i   + f0_s_on_i;
                    f0_acc_q   <= f0_acc_q   + f0_s_on_q;
                    f0_early_i <= f0_early_i + f0_s_er_i;
                    f0_early_q <= f0_early_q + f0_s_er_q;
                    f0_late_i  <= f0_late_i  + f0_s_lt_i;
                    f0_late_q  <= f0_late_q  + f0_s_lt_q;

                    f1_acc_i   <= f1_acc_i   + f1_s_on_i;
                    f1_acc_q   <= f1_acc_q   + f1_s_on_q;
                    f1_early_i <= f1_early_i + f1_s_er_i;
                    f1_early_q <= f1_early_q + f1_s_er_q;
                    f1_late_i  <= f1_late_i  + f1_s_lt_i;
                    f1_late_q  <= f1_late_q  + f1_s_lt_q;
                end else begin
                    f0_acc_i   <= f0_acc_i   - f0_s_on_i;
                    f0_acc_q   <= f0_acc_q   - f0_s_on_q;
                    f0_early_i <= f0_early_i - f0_s_er_i;
                    f0_early_q <= f0_early_q - f0_s_er_q;
                    f0_late_i  <= f0_late_i  - f0_s_lt_i;
                    f0_late_q  <= f0_late_q  - f0_s_lt_q;

                    f1_acc_i   <= f1_acc_i   - f1_s_on_i;
                    f1_acc_q   <= f1_acc_q   - f1_s_on_q;
                    f1_early_i <= f1_early_i - f1_s_er_i;
                    f1_early_q <= f1_early_q - f1_s_er_q;
                    f1_late_i  <= f1_late_i  - f1_s_lt_i;
                    f1_late_q  <= f1_late_q  - f1_s_lt_q;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Maximal Ratio Combining (MRC): sum_{f=0}^{1} conj(h_f) * z_f
    // -------------------------------------------------------------------------
    reg signed [47:0] mrc_prod_i_f0, mrc_prod_q_f0;
    reg signed [47:0] mrc_prod_i_f1, mrc_prod_q_f1;
    reg signed [47:0] mrc_sum_i, mrc_sum_q;
    reg               mrc_pipe_vld;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            mrc_prod_i_f0 <= 0;
            mrc_prod_q_f0 <= 0;
            mrc_prod_i_f1 <= 0;
            mrc_prod_q_f1 <= 0;
            mrc_sum_i     <= 0;
            mrc_sum_q     <= 0;
            mrc_pipe_vld  <= 1'b0;
            sym_valid     <= 1'b0;
            mrc_i_out     <= 0;
            mrc_q_out     <= 0;
        end else begin
            mrc_prod_i_f0 <= (f0_ch_i * f0_sym_i) + (f0_ch_q * f0_sym_q);
            mrc_prod_q_f0 <= (f0_ch_i * f0_sym_q) - (f0_ch_q * f0_sym_i);

            mrc_prod_i_f1 <= (f1_ch_i * f1_sym_i) + (f1_ch_q * f1_sym_q);
            mrc_prod_q_f1 <= (f1_ch_i * f1_sym_q) - (f1_ch_q * f1_sym_i);
            mrc_pipe_vld  <= sym_latch_en;

            mrc_sum_i     <= mrc_prod_i_f0 + mrc_prod_i_f1;
            mrc_sum_q     <= mrc_prod_q_f0 + mrc_prod_q_f1;
            sym_valid     <= mrc_pipe_vld;

            mrc_i_out     <= mrc_sum_i >>> 8;
            mrc_q_out     <= mrc_sum_q >>> 8;
        end
    end

    assign dll_offset_f0 = f0_dll_off;
    assign dll_offset_f1 = f1_dll_off;

/* verilator lint_on WIDTHTRUNC */
/* verilator lint_on WIDTHEXPAND */
endmodule