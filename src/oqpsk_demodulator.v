`timescale 1ns / 1ps

module oqpsk_demodulator #(
    parameter IN_W            = 16,          // Signed input width from RAKE/MRC or baseband I/Q
    parameter OUT_W           = 16,          // Signed recovered symbol soft-decision width
    parameter COSTAS_KP_SHIFT = 5,           // Proportional carrier loop gain = 2^-COSTAS_KP_SHIFT
    parameter COSTAS_KI_SHIFT = 9,           // Integral carrier loop gain = 2^-COSTAS_KI_SHIFT
    parameter TIMING_KP_SHIFT = 6,           // Proportional timing loop gain = 2^-TIMING_KP_SHIFT
    parameter TIMING_KI_SHIFT = 10,          // Integral timing loop gain = 2^-TIMING_KI_SHIFT
    parameter SLIP_THRESH     = 32'sd268435456 // Phase step threshold for cycle-slip detection
)(
    input  wire                      clk_sys,       // System/DSP clock
    input  wire                      rst_n,         // Active-low asynchronous reset

    // Burst & mode control (from TDMA / MAC)
    input  wire                      sym_en,        // 1-cycle strobe at oversampled symbol rate (>= 80 ksps / 4x 20 ksym/s)
    input  wire                      burst_active,  // High during 18.80 ms active TDMA burst
    input  wire                      burst_start,   // 1-cycle pulse at start of active burst
    input  wire                      acq_mode,      // 1 = fast acquisition loop gains, 0 = steady tracking loop gains

    // Input baseband/despread I/Q stream
    input  wire signed [IN_W-1:0]    rx_i_in,
    input  wire signed [IN_W-1:0]    rx_q_in,

    // RRC matched filter coefficients (programmable / fixed tap set, Q1.15 signed)
    input  wire signed [15:0]        rrc_c0,
    input  wire signed [15:0]        rrc_c1,
    input  wire signed [15:0]        rrc_c2,
    input  wire signed [15:0]        rrc_c3,
    input  wire signed [15:0]        rrc_c4,

    // Recovered OQPSK symbol outputs (20 ksym/s)
    output reg                       sym_valid,
    output reg  signed [OUT_W-1:0]   demod_i_out,
    output reg  signed [OUT_W-1:0]   demod_q_out,
    output reg                       hard_i_bit,
    output reg                       hard_q_bit,

    // Loop status / diagnostics
    output reg                       cycle_slip_detected,
    output reg  signed [31:0]        nco_freq_out
);

    // -------------------------------------------------------------------------
    // 1. 5-Tap Symmetric RRC Matched Filter (alpha = 0.25) for I and Q
    // -------------------------------------------------------------------------
    reg signed [IN_W-1:0] mf_i_d0, mf_i_d1, mf_i_d2, mf_i_d3, mf_i_d4;
    reg signed [IN_W-1:0] mf_q_d0, mf_q_d1, mf_q_d2, mf_q_d3, mf_q_d4;

    reg signed [35:0] mf_i_acc, mf_q_acc;
    reg               mf_vld;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            mf_i_d0 <= 0; mf_i_d1 <= 0; mf_i_d2 <= 0; mf_i_d3 <= 0; mf_i_d4 <= 0;
            mf_q_d0 <= 0; mf_q_d1 <= 0; mf_q_d2 <= 0; mf_q_d3 <= 0; mf_q_d4 <= 0;
            mf_i_acc <= 0; mf_q_acc <= 0;
            mf_vld   <= 1'b0;
        end else begin
            mf_vld <= 1'b0;
            if (burst_start) begin
                mf_i_d0 <= 0; mf_i_d1 <= 0; mf_i_d2 <= 0; mf_i_d3 <= 0; mf_i_d4 <= 0;
                mf_q_d0 <= 0; mf_q_d1 <= 0; mf_q_d2 <= 0; mf_q_d3 <= 0; mf_q_d4 <= 0;
                mf_i_acc <= 0; mf_q_acc <= 0;
            end else if (sym_en && burst_active) begin
                mf_i_d4 <= mf_i_d3; mf_i_d3 <= mf_i_d2; mf_i_d2 <= mf_i_d1; mf_i_d1 <= mf_i_d0; mf_i_d0 <= rx_i_in;
                mf_q_d4 <= mf_q_d3; mf_q_d3 <= mf_q_d2; mf_q_d2 <= mf_q_d1; mf_q_d1 <= mf_q_d0; mf_q_d0 <= rx_q_in;

                mf_i_acc <= (mf_i_d0 * rrc_c0) + (mf_i_d1 * rrc_c1) + (mf_i_d2 * rrc_c2) +
                            (mf_i_d3 * rrc_c3) + (mf_i_d4 * rrc_c4);
                mf_q_acc <= (mf_q_d0 * rrc_c0) + (mf_q_d1 * rrc_c1) + (mf_q_d2 * rrc_c2) +
                            (mf_q_d3 * rrc_c3) + (mf_q_d4 * rrc_c4);
                mf_vld   <= 1'b1;
            end
        end
    end

    //wire signed [IN_W-1:0] filt_i = mf_i_acc >>> 15;
    //wire signed [IN_W-1:0] filt_q = mf_q_acc >>> 15;
	wire signed [IN_W-1:0] filt_i = mf_i_acc[30:15];
	wire signed [IN_W-1:0] filt_q = mf_q_acc[30:15];

    // -------------------------------------------------------------------------
    // 2. Carrier NCO & Complex Derotation (Costas Loop)
    //    32-bit phase accumulator; top 8 bits address 256-entry sin/cos LUT
    //    Quarter-wave symmetric integer table in Q1.14 (max amplitude = 16383)
    // -------------------------------------------------------------------------
    reg signed [31:0] carrier_phase;
    reg signed [31:0] carrier_freq_int;
    reg signed [31:0] carrier_freq_tot;

    reg signed [15:0] cos_lut [0:255];
    reg signed [15:0] sin_lut [0:255];
    reg signed [15:0] q_sin_lut [0:63];
    integer lut_idx;
    integer q_idx;
    integer quad;
    integer ang_q;
    integer s_val, c_val;
	
	/* verilator lint_off WIDTHEXPAND */
	/* verilator lint_off WIDTHTRUNC */
    initial begin
        // 64-entry first-quadrant sine table (0 to pi/2), scaled to 16383
        for (q_idx = 0; q_idx < 64; q_idx = q_idx + 1) begin
            // Parabolic approximation to sin(pi/2 * x) with x = (q_idx + 0.5)/64 in Q15
            // sin_q15 ~= 16383 * (1 - ((64 - (2*q_idx + 1))^2) / 4096)
            ang_q = 64 - (2 * q_idx + 1);
            q_sin_lut[q_idx] = 16'sd16383 - ((ang_q * ang_q) >>> 2);
        end

        for (lut_idx = 0; lut_idx < 256; lut_idx = lut_idx + 1) begin
            quad = lut_idx[7:6];
            case (quad)
                2'd0: begin
                    s_val = q_sin_lut[lut_idx[5:0]];
                    c_val = q_sin_lut[63 - lut_idx[5:0]];
                end
                2'd1: begin
                    s_val = q_sin_lut[63 - lut_idx[5:0]];
                    c_val = -q_sin_lut[lut_idx[5:0]];
                end
                2'd2: begin
                    s_val = -q_sin_lut[lut_idx[5:0]];
                    c_val = -q_sin_lut[63 - lut_idx[5:0]];
                end
                default: begin
                    s_val = -q_sin_lut[63 - lut_idx[5:0]];
                    c_val = q_sin_lut[lut_idx[5:0]];
                end
            endcase
            sin_lut[lut_idx] = s_val[15:0];
            cos_lut[lut_idx] = c_val[15:0];
        end
    end
	/* verilator lint_on WIDTHTRUNC */
	/* verilator lint_on WIDTHEXPAND */

    wire [7:0] nco_addr = carrier_phase[31:24];
    wire signed [15:0] lo_cos = cos_lut[nco_addr];
    wire signed [15:0] lo_sin = sin_lut[nco_addr];

    // Derotate: (filt_i + j*filt_q) * (lo_cos - j*lo_sin)
    reg signed [35:0] derot_i_reg, derot_q_reg;
    reg               derot_vld;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            derot_i_reg <= 0;
            derot_q_reg <= 0;
            derot_vld   <= 1'b0;
        end else begin
            derot_vld <= 1'b0;
            if (burst_start) begin
                derot_i_reg <= 0;
                derot_q_reg <= 0;
            end else if (mf_vld && burst_active) begin
                derot_i_reg <= (filt_i * lo_cos) + (filt_q * lo_sin);
                derot_q_reg <= (filt_q * lo_cos) - (filt_i * lo_sin);
                derot_vld   <= 1'b1;
            end
        end
    end

    //wire signed [IN_W-1:0] derot_i = derot_i_reg >>> 29;
    //wire signed [IN_W-1:0] derot_q = derot_q_reg >>> 29;
	
	//wire signed [IN_W-1:0] derot_i = derot_i_reg[44:29];
	//wire signed [IN_W-1:0] derot_q = derot_q_reg[44:29];
	
	wire signed [IN_W-1:0] derot_i = {{(IN_W-7){derot_i_reg[35]}}, derot_i_reg[35:29]};
	wire signed [IN_W-1:0] derot_q = {{(IN_W-7){derot_q_reg[35]}}, derot_q_reg[35:29]};

    // -------------------------------------------------------------------------
    // 3. OQPSK T/2 Offset Alignment & Gardner Timing Error Detector (TED)
    //    4 samples/symbol cadence: sample 0 = strobed, sample 2 = mid-point
    //    Q channel is delayed by 2 samples (T/2 = half symbol period)
    // -------------------------------------------------------------------------
    reg [1:0]           s4_cnt;
    reg signed [IN_W-1:0] i_d0, i_d1, i_d2, i_d3;
    reg signed [IN_W-1:0] q_d0, q_d1, q_d2, q_d3, q_d4, q_d5;

    reg signed [31:0] costas_err;
    reg signed [31:0] gardner_err_i, gardner_err_q, gardner_err;
    reg signed [31:0] timing_int;
    reg signed [31:0] prev_phase_step;

	///////////////////////////////////////////////
	wire signed [16:0] i_err_d    = {i_d0[IN_W-1],   i_d0}   - {i_d2[IN_W-1],   i_d2};
	wire signed [16:0] q_err_d    = {q_d2[IN_W-1],   q_d2}   - {q_d4[IN_W-1],   q_d4};
	wire signed [16:0] i_d1_s     = {i_d0[IN_W-1],   i_d1};
	wire signed [16:0] q_d3_s     = {q_d2[IN_W-1],   q_d3};
	wire signed [16:0] q_d2_s     = {q_d2[IN_W-1],   q_d2};
	wire signed [16:0] i_d0_s     = {i_d0[IN_W-1],   i_d0};
	///////////////////////////////////////////////

    wire [3:0] kp_eff_c = acq_mode ? (COSTAS_KP_SHIFT - 2) : COSTAS_KP_SHIFT;
    wire [3:0] ki_eff_c = acq_mode ? (COSTAS_KI_SHIFT - 2) : COSTAS_KI_SHIFT;
    wire [3:0] kp_eff_t = acq_mode ? (TIMING_KP_SHIFT - 2) : TIMING_KP_SHIFT;
    wire [3:0] ki_eff_t = acq_mode ? (TIMING_KI_SHIFT - 2) : TIMING_KI_SHIFT;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            s4_cnt              <= 2'd0;
            i_d0 <= 0; i_d1 <= 0; i_d2 <= 0; i_d3 <= 0;
            q_d0 <= 0; q_d1 <= 0; q_d2 <= 0; q_d3 <= 0; q_d4 <= 0; q_d5 <= 0;
            costas_err          <= 0;
            gardner_err_i       <= 0;
            gardner_err_q       <= 0;
            gardner_err         <= 0;
            timing_int          <= 0;
            carrier_phase       <= 0;
            carrier_freq_int    <= 0;
            carrier_freq_tot    <= 0;
            prev_phase_step     <= 0;
            cycle_slip_detected <= 1'b0;
            sym_valid           <= 1'b0;
            demod_i_out         <= 0;
            demod_q_out         <= 0;
            hard_i_bit          <= 1'b0;
            hard_q_bit          <= 1'b0;
            nco_freq_out        <= 0;
        end else begin
            sym_valid           <= 1'b0;
            cycle_slip_detected <= 1'b0;

            if (burst_start) begin
                s4_cnt           <= 2'd0;
                i_d0 <= 0; i_d1 <= 0; i_d2 <= 0; i_d3 <= 0;
                q_d0 <= 0; q_d1 <= 0; q_d2 <= 0; q_d3 <= 0; q_d4 <= 0; q_d5 <= 0;
                costas_err       <= 0;
                gardner_err      <= 0;
                timing_int       <= 0;
                carrier_phase    <= 0;
                carrier_freq_int <= 0;
                carrier_freq_tot <= 0;
                prev_phase_step  <= 0;
            end else if (derot_vld && burst_active) begin
                i_d3 <= i_d2; i_d2 <= i_d1; i_d1 <= i_d0; i_d0 <= derot_i;
                q_d5 <= q_d4; q_d4 <= q_d3; q_d3 <= q_d2; q_d2 <= q_d1; q_d1 <= q_d0; q_d0 <= derot_q;

                if (s4_cnt == 2'd3) begin
                    //gardner_err_i <= (i_d0 - i_d2) * i_d1;
                    //gardner_err_q <= (q_d2 - q_d4) * q_d3;
                    //gardner_err   <= ((i_d0 - i_d2) * i_d1) + ((q_d2 - q_d4) * q_d3);

                    //timing_int <= timing_int + (gardner_err >>> ki_eff_t);

                    //costas_err <= (i_d0 >= 0 ? q_d2 : -q_d2) - (q_d2 >= 0 ? i_d0 : -i_d0);
					gardner_err_i <= i_err_d * i_d1_s;
					gardner_err_q <= q_err_d * q_d3_s;
					gardner_err   <= (i_err_d * i_d1_s) + (q_err_d * q_d3_s);

					//costas_err <= (i_d0_s >= 0 ? q_d2_s : -q_d2_s)
					//			- (q_d2_s >= 0 ? i_d0_s : -i_d0_s);
					///wire signed [31:0] q_d2_ext = {{15{q_d2_s[16]}}, q_d2_s};
					///wire signed [31:0] i_d0_ext = {{15{i_d0_s[16]}}, i_d0_s};
					///costas_err <= (i_d0_ext >= 0 ? q_d2_ext : -q_d2_ext)
					///			- (q_d2_ext >= 0 ? i_d0_ext : -i_d0_ext);
					
					/* verilator lint_off WIDTHEXPAND */
					costas_err <= (i_d0_s >= 0 ? q_d2_s : -q_d2_s)
								- (q_d2_s >= 0 ? i_d0_s : -i_d0_s);
					/* verilator lint_on WIDTHEXPAND */

                    carrier_freq_int <= carrier_freq_int + (costas_err >>> ki_eff_c);
                    carrier_freq_tot <= carrier_freq_int + (costas_err >>> kp_eff_c);

                    if (((carrier_freq_tot - prev_phase_step) > SLIP_THRESH) ||
                        ((prev_phase_step - carrier_freq_tot) > SLIP_THRESH)) begin
                        cycle_slip_detected <= 1'b1;
                    end
                    prev_phase_step <= carrier_freq_tot;

                    sym_valid   <= 1'b1;
                    demod_i_out <= {{(OUT_W-IN_W){i_d0[IN_W-1]}}, i_d0};
                    demod_q_out <= {{(OUT_W-IN_W){q_d2[IN_W-1]}}, q_d2};
                    hard_i_bit  <= (i_d0 < 0) ? 1'b1 : 1'b0;
                    hard_q_bit  <= (q_d2 < 0) ? 1'b1 : 1'b0;
                end

                carrier_phase <= carrier_phase + carrier_freq_tot + (timing_int >>> kp_eff_t);
                nco_freq_out  <= carrier_freq_tot;
                s4_cnt        <= s4_cnt + 2'd1;
            end
        end
    end

endmodule