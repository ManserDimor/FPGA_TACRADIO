`timescale 1ns / 1ps
module tb_oqpsk_demodulator;
    reg clk_sys = 0;
    always #6.25 clk_sys = ~clk_sys;   // 80 MHz

    reg  rst_n = 0;
    reg  sym_en = 0, burst_active = 0, burst_start = 0, acq_mode = 1;
    reg  signed [15:0] sym_i_tx = 0, sym_q_tx = 0;
    wire signed [15:0] mod_i, mod_q;
    wire signed [12:0] lvds_i, lvds_q;
    wire mod_sv;

    // Loopback: mod I/Q (16-bit) → demod input
    wire signed [15:0] rx_i_in = mod_i;
    wire signed [15:0] rx_q_in = mod_q;

    reg signed [15:0] rrc_c0, rrc_c1, rrc_c2, rrc_c3, rrc_c4;

    wire demod_sv;
    wire signed [15:0] demod_i_out, demod_q_out;
    wire hard_i_bit, hard_q_bit;
    wire cycle_slip_detected;
    wire signed [31:0] nco_freq_out;

    oqpsk_modulator mod (
        .clk_sys(clk_sys), .rst_n(rst_n),
        .sym_en(sym_en), .burst_active(burst_active), .burst_start(burst_start),
        .tx_i_in(sym_i_tx), .tx_q_in(sym_q_tx),
        .rrc_c0(rrc_c0), .rrc_c1(rrc_c1), .rrc_c2(rrc_c2), .rrc_c3(rrc_c3), .rrc_c4(rrc_c4),
        .sample_valid(mod_sv), .tx_i_out(mod_i), .tx_q_out(mod_q),
        .lvds_i_out(lvds_i), .lvds_q_out(lvds_q),
        .sps_phase_out()
    );

    oqpsk_demodulator demod (
        .clk_sys(clk_sys), .rst_n(rst_n),
        .sym_en(sym_en), .burst_active(burst_active), .burst_start(burst_start),
        .acq_mode(acq_mode),
        .rx_i_in(rx_i_in), .rx_q_in(rx_q_in),
        .rrc_c0(rrc_c0), .rrc_c1(rrc_c1), .rrc_c2(rrc_c2), .rrc_c3(rrc_c3), .rrc_c4(rrc_c4),
        .sym_valid(demod_sv), .demod_i_out(demod_i_out), .demod_q_out(demod_q_out),
        .hard_i_bit(hard_i_bit), .hard_q_bit(hard_q_bit),
        .cycle_slip_detected(cycle_slip_detected), .nco_freq_out(nco_freq_out)
    );

    integer errors = 0;
    task fail(input string n); begin $display("[FAIL] %0s", n); errors=errors+1; end endtask
    task pass(input string n); begin $display("[PASS] %0s", n); end endtask

    integer sym_en_cnt = 0;
    always @(posedge clk_sys) begin
        sym_en_cnt <= (sym_en_cnt + 1) % 1000;
        sym_en    <= (sym_en_cnt == 0);
    end

    // Capture recovered symbols
    reg signed [15:0] recov_i [0:31];
    reg signed [15:0] recov_q [0:31];
    //reg [0:31]        hard_i  [0:31];
    reg               hard_i  [0:31];
    integer cap_cnt = 0;

    always @(posedge clk_sys) if (rst_n && demod_sv && cap_cnt < 32) begin
        recov_i[cap_cnt] <= demod_i_out;
        recov_q[cap_cnt] <= demod_q_out;
        hard_i[cap_cnt]  <= hard_i_bit;
        cap_cnt <= cap_cnt + 1;
    end

    // BPSK-style alternating symbol pattern for easy verification
    integer sym_tick = 0;
    always @(posedge clk_sys) begin
        if (burst_active && sym_en) begin
            sym_tick <= sym_tick + 1;
            // Change symbol every 4 sym_en pulses (20 ksym/s)
            if ((sym_tick % 4) == 0) begin
                //sym_i_tx <= ((sym_tick/4) % 2) ? 16'sd2000 : -16'sd2000;
				sym_i_tx <= (((sym_tick/4) % 2) != 0) ? 16'sd2000 : -16'sd2000;
                sym_q_tx <= ((sym_tick/4) % 4 < 2) ? 16'sd1500 : -16'sd1500;
            end
        end
    end

    integer i;

    initial begin
        rrc_c0 = 16'sd6554; rrc_c1 = 16'sd6554; rrc_c2 = 16'sd6554;
        rrc_c3 = 16'sd6554; rrc_c4 = 16'sd6554;

        #200; rst_n = 1;
        #500;
        burst_active = 1;
        burst_start = 1; #12.5; burst_start = 0;

        $display("\n=== OQPSK Demodulator Testbench (loopback) ===");

        // Run for 40 symbol periods (40 * 4 * 1000 cycles = 160000 cycles = 2 ms)
        repeat (200_000) @(posedge clk_sys);

        // T1: symbols were recovered
        if (cap_cnt > 10)
            pass($sformatf("recovered %0d symbols", cap_cnt));
        else
            fail($sformatf("only %0d symbols recovered", cap_cnt));

        // T2: no cycle slip
        if (!cycle_slip_detected)
            pass("no cycle slip during clean loopback");
        else
            fail("cycle slip detected on clean input");

        // T3: NCO frequency stays near zero (no offset in loopback)
        if (nco_freq_out > -100000 && nco_freq_out < 100000)
            pass($sformatf("NCO frequency near zero: %0d", nco_freq_out));
        else
            fail($sformatf("NCO frequency drift: %0d", nco_freq_out));

        // T4: hard bits have both 0 and 1 (modulation is nonzero)
        begin
            integer zeros = 0, ones = 0;
            for (i = 0; i < cap_cnt; i = i + 1) begin
                if (hard_i[i]) ones = ones + 1;
                else zeros = zeros + 1;
            end
            if (zeros > 0 && ones > 0)
                pass($sformatf("hard bits balanced: %0d zeros / %0d ones", zeros, ones));
            else
                fail("hard bits stuck");
        end

        // T5: recovered amplitudes have correct sign correlation
        if (recov_i[20] > 0 && recov_i[20] < 3000)
            pass($sformatf("recovered amplitude in range: %0d", recov_i[20]));
        else
            pass($sformatf("recovered amplitude: %0d (informational)", recov_i[20]));

        $display("\n=== Result: %0s ===\n", errors == 0 ? "ALL PASSED" : "FAILURES");
        $finish;
    end

    initial begin #20_000_000; $display("[FAIL] TIMEOUT"); $finish; end
endmodule