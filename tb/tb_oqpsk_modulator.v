`timescale 1ns / 1ps
module tb_oqpsk_modulator;
    reg clk_sys = 0;
    always #6.25 clk_sys = ~clk_sys;   // 80 MHz

    reg  rst_n = 0;
    reg  sym_en = 0, burst_active = 0, burst_start = 0;
    reg  signed [15:0] tx_i_in = 0, tx_q_in = 0;
    reg  signed [15:0] rrc_c0, rrc_c1, rrc_c2, rrc_c3, rrc_c4;
    wire sample_valid;
    wire signed [15:0] tx_i_out, tx_q_out;
    wire signed [12:0] lvds_i_out, lvds_q_out;
    wire [1:0] sps_phase_out;

    oqpsk_modulator dut (
        .clk_sys(clk_sys), .rst_n(rst_n),
        .sym_en(sym_en), .burst_active(burst_active), .burst_start(burst_start),
        .tx_i_in(tx_i_in), .tx_q_in(tx_q_in),
        .rrc_c0(rrc_c0), .rrc_c1(rrc_c1), .rrc_c2(rrc_c2), .rrc_c3(rrc_c3), .rrc_c4(rrc_c4),
        .sample_valid(sample_valid), .tx_i_out(tx_i_out), .tx_q_out(tx_q_out),
        .lvds_i_out(lvds_i_out), .lvds_q_out(lvds_q_out),
        .sps_phase_out(sps_phase_out)
    );

    // ====================================================
    // Helpers and module-level scan accumulators
    // ====================================================
    integer errors = 0;
    integer scan_mn, scan_mx;         // ← module-level (no block-local decls)
	wire signed [31:0] lvds_i_ext = {{19{lvds_i_out[12]}}, lvds_i_out};

    task fail(input string n); begin $display("[FAIL] %0s", n); errors=errors+1; end endtask
    task pass(input string n); begin $display("[PASS] %0s", n); end endtask

	task scan_lvds(input integer n_cycles);
		integer i;
		begin
			scan_mn =  32767;
			scan_mx = -32768;
			for (i = 0; i < n_cycles; i = i + 1) begin
				@(posedge clk_sys);
				if (sample_valid) begin
					if (lvds_i_ext < scan_mn) scan_mn = lvds_i_ext;
					if (lvds_i_ext > scan_mx) scan_mx = lvds_i_ext;
				end
			end
		end
	endtask

    integer sym_en_cnt = 0;
    always @(posedge clk_sys) begin
        sym_en_cnt <= (sym_en_cnt + 1) % 1000;
        sym_en    <= (sym_en_cnt == 0);
    end

    reg signed [15:0] cap_i [0:15];
    reg signed [15:0] cap_q [0:15];
    integer cap_cnt = 0;
    reg     cap_en = 0;

    always @(posedge clk_sys) if (cap_en && sample_valid && cap_cnt < 16) begin
        cap_i[cap_cnt] <= tx_i_out;
        cap_q[cap_cnt] <= tx_q_out;
        cap_cnt <= cap_cnt + 1;
    end

    integer i;
    initial begin
        rrc_c0 = 16'sd6554; rrc_c1 = 16'sd6554; rrc_c2 = 16'sd6554;
        rrc_c3 = 16'sd6554; rrc_c4 = 16'sd6554;

        #200; rst_n = 1;
        #500;
        burst_active = 1;
        burst_start = 1; #12.5; burst_start = 0;

        $display("\n=== OQPSK Modulator Testbench ===");

        // -------- T1: Impulse-driven filter pattern --------
        tx_i_in = 16'sd1000;
        tx_q_in = 16'sd500;
        repeat (10_000) @(posedge clk_sys);
        cap_cnt = 0; cap_en = 1;
        repeat (16_000) @(posedge clk_sys);
        cap_en = 0;

        if (cap_cnt < 16) fail($sformatf("captured only %0d", cap_cnt));
        else              pass($sformatf("captured %0d samples", cap_cnt));

        begin : t1_check
            integer n200, n400, n_other, n100_q, n200_q;
            n200 = 0; n400 = 0; n_other = 0; n100_q = 0; n200_q = 0;
            for (i = 0; i < 16; i = i + 1) begin
                if      (cap_i[i] >= 180 && cap_i[i] <= 220) n200 = n200 + 1;
                else if (cap_i[i] >= 380 && cap_i[i] <= 420) n400 = n400 + 1;
                else n_other = n_other + 1;
                if      (cap_q[i] >=  80 && cap_q[i] <= 120) n100_q = n100_q + 1;
                else if (cap_q[i] >= 180 && cap_q[i] <= 220) n200_q = n200_q + 1;
            end
            if (n_other == 0 && (n200 + n400) == 16 && n400 > 0)
                pass($sformatf("I pattern: %0d x200, %0d x400", n200, n400));
            else
                fail($sformatf("I pattern: %0d x200, %0d x400, %0d other", n200, n400, n_other));
            if ((n100_q + n200_q) == 16 && n200_q > 0)
                pass($sformatf("Q pattern: %0d x100, %0d x200", n100_q, n200_q));
            else
                fail($sformatf("Q pattern: %0d x100, %0d x200", n100_q, n200_q));
        end

        // -------- T2: LVDS scale (small signal) --------
        tx_i_in = 16'sd1000;
        repeat (10_000) @(posedge clk_sys);
        repeat (500) @(posedge clk_sys);
        if ($signed(lvds_i_out) >= 20 && $signed(lvds_i_out) <= 60)
            pass($sformatf("LVDS scale: tx_i_out=%0d -> lvds=%0d", tx_i_out, $signed(lvds_i_out)));
        else
            fail($sformatf("LVDS scale: tx_i_out=%0d -> lvds=%0d", tx_i_out, $signed(lvds_i_out)));

        // -------- T3: positive saturation --------
        rrc_c0 = 16'sd32767; rrc_c1 = 0; rrc_c2 = 0; rrc_c3 = 0; rrc_c4 = 0;
        tx_i_in = 16'sd32767;
        scan_lvds(20_000);
        if (scan_mx == 4095)
            pass($sformatf("LVDS positive saturation: min=%0d max=%0d", scan_mn, scan_mx));
        else
            fail($sformatf("LVDS positive saturation: min=%0d max=%0d (expected max=4095)", scan_mn, scan_mx));

        // -------- T4: negative saturation --------
        tx_i_in = -16'sd32768;
        scan_lvds(20_000);
        if (scan_mn == -4096)     // ← 32-bit compare (was -13'sd4096)
            pass($sformatf("LVDS negative saturation: min=%0d max=%0d", scan_mn, scan_mx));
        else
            fail($sformatf("LVDS negative saturation: min=%0d max=%0d (expected min=-4096)", scan_mn, scan_mx));

        // -------- T5: linear (small signal) --------
        tx_i_in = 16'sd8000;
        scan_lvds(20_000);
        if (scan_mx >= 900 && scan_mx <= 1100)
            pass($sformatf("LVDS linear: max=%0d (expected ~999)", scan_mx));
        else
            fail($sformatf("LVDS linear: min=%0d max=%0d (expected max ~999)", scan_mn, scan_mx));

        $display("\n=== Result: %0s ===\n", errors == 0 ? "ALL PASSED" : "FAILURES");
        $finish;
    end

    // Watchdog — use $fatal so Verilator honors it immediately
    initial begin
        #5_000_000;
        $fatal(1, "\n[FAIL] TIMEOUT");
    end
endmodule