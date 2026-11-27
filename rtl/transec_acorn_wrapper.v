`timescale 1ns / 1ps

module transec_acorn_wrapper #(
    parameter KEY_W      = 128,
    parameter IV_W       = 128,
    parameter STATE_W    = 293,
    parameter INIT_STEPS = 1792
)(
    input  wire              clk_chip,        // 1.28 MHz chip clock (or strobe-gated clock)
    input  wire              rst_n,           // Active-low reset
    input  wire              chip_en,         // 1-cycle enable at 1.28 MHz chip rate
    input  wire              zeroize_req,     // Immediate state/key wipe

    // Key & IV configuration inputs (128-bit key + 128-bit slot-derived IV)
    input  wire [KEY_W-1:0]  key_in,
    input  wire [IV_W-1:0]   iv_in,
    input  wire              load_cfg,        // Loads new key/IV into shadow staging registers

    // TDMA slot boundary reseed interface (20 ms slot edge)
    input  wire              slot_boundary,   // Pulses at TDMA slot boundary
    input  wire              reseed_en,       // Triggers deterministic reseed at slot_boundary

    // Bit-serial TRANSEC keystream output (1.28 MHz)
    output reg               ksg128_valid,
    output reg               ksg128_bit,
    output reg               reseed_busy,
    output reg               key_ready
);

    reg [STATE_W-1:0] state_r;
    reg [STATE_W-1:0] shadow_state_r;
    reg [KEY_W-1:0]   key_r;
    reg [IV_W-1:0]    iv_r;

    reg [1:0]         op_mode;
    reg [11:0]        init_step_cnt;
    reg               pending_swap;

    function maj3;
        input a;
        input b;
        input c;
        begin
            maj3 = (a & b) ^ (a & c) ^ (b & c);
        end
    endfunction

    function ch3;
        input x;
        input y;
        input z;
        begin
            ch3 = (x & y) ^ ((~x) & z);
        end
    endfunction

    wire s0   = state_r[0];
    wire s10  = state_r[10];
    wire s12  = state_r[12];
    wire s23  = state_r[23];
    wire s30  = state_r[30];
    wire s61  = state_r[61];
    wire s66  = state_r[66];
    wire s85  = state_r[85];
    wire s107 = state_r[107];
    wire s111 = state_r[111];
    wire s122 = state_r[122];
    wire s154 = state_r[154];
    wire s161 = state_r[161];
    wire s177 = state_r[177];
    wire s193 = state_r[193];
    wire s196 = state_r[196];
    wire s212 = state_r[212];
    wire s225 = state_r[225];
    wire s230 = state_r[230];
    wire s235 = state_r[235];
    wire s238 = state_r[238];
    wire s264 = state_r[264];
    wire s275 = state_r[275];
    wire s289 = state_r[289];
    wire s292 = state_r[292];

    wire ks_term1 = s12 ^ s154;
    wire ks_term2 = maj3(s235, s61, s193);
    wire ks_term3 = ch3(s230, s111, s66);
    wire ks_bit   = ks_term1 ^ ks_term2 ^ ks_term3;

    wire fb5 = s238 ^ s264 ^ s275 ^ s289 ^ s292 ^ ks_bit;
    wire fb4 = s193 ^ s196 ^ s212 ^ s225 ^ s238;
    wire fb3 = s154 ^ s161 ^ s177 ^ s193;
    wire fb2 = s107 ^ s111 ^ s122 ^ s154;
    wire fb1 = s61  ^ s66  ^ s85  ^ s107;
    wire fb0 = s0   ^ s10  ^ s23  ^ s30  ^ s61;

    wire [STATE_W-1:0] state_next_serial = {
        fb5,
        state_r[292:239],
        fb4,
        state_r[237:194],
        fb3,
        state_r[192:155],
        fb2,
        state_r[153:108],
        fb1,
        state_r[106:62],
        fb0,
        state_r[60:1]
    };

    always @(posedge clk_chip) begin
        if (!rst_n || zeroize_req) begin
            state_r        <= {STATE_W{1'b0}};
            shadow_state_r <= {STATE_W{1'b0}};
            key_r          <= {KEY_W{1'b0}};
            iv_r           <= {IV_W{1'b0}};
            op_mode        <= 2'd0;
            init_step_cnt  <= 12'd0;
            pending_swap   <= 1'b0;
            ksg128_valid   <= 1'b0;
            ksg128_bit     <= 1'b0;
            reseed_busy    <= 1'b0;
            key_ready      <= 1'b0;
        end else begin
            ksg128_valid <= 1'b0;

            if (load_cfg) begin
                key_r          <= key_in;
                iv_r           <= iv_in;
                shadow_state_r <= {key_in ^ iv_in, key_in, iv_in[36:0]};
                key_ready      <= 1'b1;
            end

            if (slot_boundary && reseed_en && key_ready) begin
                pending_swap <= 1'b1;
                //reseed_busy  <= 1'b1;
            end

			if (chip_en) begin
				if (pending_swap) begin                    // ← drop "&& slot_boundary"
					state_r       <= shadow_state_r;
					init_step_cnt <= 12'd0;
					op_mode       <= 2'd1;
					pending_swap  <= 1'b0;
					reseed_busy   <= 1'b1;
				end else if (op_mode == 2'd1) begin
					state_r <= state_next_serial;
					if (init_step_cnt == (INIT_STEPS - 1)) begin
						op_mode       <= 2'd0;
						init_step_cnt <= 12'd0;
						reseed_busy   <= 1'b0;
					end else begin
						init_step_cnt <= init_step_cnt + 12'd1;
					end
				end else if (key_ready) begin
					state_r      <= state_next_serial;
					ksg128_bit   <= ks_bit;
					ksg128_valid <= 1'b1;
					// NOTE: do NOT touch reseed_busy here — it's set/cleared above
				end
			end
        end
    end

endmodule