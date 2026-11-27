`timescale 1ns / 1ps

module tb_spi_reg_map;

    // ======================================================
    // Clock & Reset
    // ======================================================
    reg clk_sys;
    reg rst_n;

    initial clk_sys = 1'b0;
    always #5 clk_sys = ~clk_sys;     // 100 MHz

    // ======================================================
    // SPI signals
    // ======================================================
    reg  spi_sck;
    reg  spi_cs_n;
    reg  spi_mosi;
    wire spi_miso;

    // ======================================================
    // Controllable status inputs
    // ======================================================
    reg [31:0] status_tdma;
    reg [31:0] status_dpll;
    reg [31:0] status_comsec;
    reg [31:0] status_transec;
    reg [31:0] status_rake;
    reg [31:0] status_modem;
    reg [31:0] status_burst;
    reg [31:0] status_lvds;
    reg [31:0] status_clk;
    reg [31:0] status_tamper;

    // ======================================================
    // Config outputs (monitor only)
    // ======================================================
    wire [31:0] cfg_tdma_sf_len;
    wire [31:0] cfg_tdma_slot_len;
    wire [31:0] cfg_tdma_guard_len;
    wire [31:0] cfg_tdma_ctrl;
    wire [31:0] cfg_dpll_ctrl;
    wire [31:0] cfg_dpll_nco_trim;
    wire [31:0] cfg_dpll_kp;
    wire [31:0] cfg_dpll_ki;
    wire [31:0] cfg_dpll_jump_thresh;
    wire [31:0] cfg_comsec_ctrl;
    wire [31:0] cfg_transec_ctrl;
    wire [31:0] cfg_rake_ctrl;
    wire [31:0] cfg_demod_ctrl;
    wire [31:0] cfg_spread_sf;
    wire [31:0] cfg_burst_ctrl;
    wire [31:0] cfg_lvds_ctrl;
    wire [31:0] cfg_clk_ctrl;
    wire [31:0] cfg_tamper_ctrl;

    wire cmd_soft_reset;
    wire cmd_zeroize;
    wire cmd_tdma_start;
    wire cmd_dma_flush;
    wire irq_mcu;

    // ======================================================
    // DUT
    // ======================================================
    spi_reg_map_top dut (
        .clk_sys              (clk_sys),
        .rst_n                (rst_n),
        .spi_sck              (spi_sck),
        .spi_cs_n             (spi_cs_n),
        .spi_mosi             (spi_mosi),
        .spi_miso             (spi_miso),
        .status_tdma          (status_tdma),
        .status_dpll          (status_dpll),
        .status_comsec        (status_comsec),
        .status_transec       (status_transec),
        .status_rake          (status_rake),
        .status_modem         (status_modem),
        .status_burst         (status_burst),
        .status_lvds          (status_lvds),
        .status_clk           (status_clk),
        .status_tamper        (status_tamper),
        .cfg_tdma_sf_len      (cfg_tdma_sf_len),
        .cfg_tdma_slot_len    (cfg_tdma_slot_len),
        .cfg_tdma_guard_len   (cfg_tdma_guard_len),
        .cfg_tdma_ctrl        (cfg_tdma_ctrl),
        .cfg_dpll_ctrl        (cfg_dpll_ctrl),
        .cfg_dpll_nco_trim    (cfg_dpll_nco_trim),
        .cfg_dpll_kp          (cfg_dpll_kp),
        .cfg_dpll_ki          (cfg_dpll_ki),
        .cfg_dpll_jump_thresh (cfg_dpll_jump_thresh),
        .cfg_comsec_ctrl      (cfg_comsec_ctrl),
        .cfg_transec_ctrl     (cfg_transec_ctrl),
        .cfg_rake_ctrl        (cfg_rake_ctrl),
        .cfg_demod_ctrl       (cfg_demod_ctrl),
        .cfg_spread_sf        (cfg_spread_sf),
        .cfg_burst_ctrl       (cfg_burst_ctrl),
        .cfg_lvds_ctrl        (cfg_lvds_ctrl),
        .cfg_clk_ctrl         (cfg_clk_ctrl),
        .cfg_tamper_ctrl      (cfg_tamper_ctrl),
        .cmd_soft_reset       (cmd_soft_reset),
        .cmd_zeroize          (cmd_zeroize),
        .cmd_tdma_start       (cmd_tdma_start),
        .cmd_dma_flush        (cmd_dma_flush),
        .irq_mcu              (irq_mcu)
    );

    // ======================================================
    // Pulse counters for command-strobe verification
    // ======================================================
    integer cnt_soft_reset = 0;
    integer cnt_zeroize    = 0;
    integer cnt_tdma_start = 0;
    integer cnt_dma_flush  = 0;

    always @(posedge cmd_soft_reset) cnt_soft_reset = cnt_soft_reset + 1;
    always @(posedge cmd_zeroize)    cnt_zeroize    = cnt_zeroize    + 1;
    always @(posedge cmd_tdma_start) cnt_tdma_start = cnt_tdma_start + 1;
    always @(posedge cmd_dma_flush)  cnt_dma_flush  = cnt_dma_flush  + 1;

    // ======================================================
    // Self-check helper
    // ======================================================
    integer error_count = 0;

	task check32(input string name, input [31:0] got, input [31:0] exp);
		begin
			if (got !== exp) begin
				$display("[FAIL] %0s: got 0x%08X, expected 0x%08X", name, got, exp);
				error_count = error_count + 1;
			end else begin
				$display("[PASS] %0s = 0x%08X", name, got);
			end
		end
	endtask

	task check_str(input string name, input [7:0] got, input [7:0] exp);
		begin
			if (got !== exp) begin
				$display("[FAIL] %0s: got %0d, expected %0d", name, got, exp);
				error_count = error_count + 1;
			end else begin
				$display("[PASS] %0s = %0d", name, got);
			end
		end
	endtask

    // ======================================================
    // SPI Master Tasks — Mode 0, MSB-first
    // ======================================================
    localparam SCK_HALF = 50;   // 50 ns → SCK = 10 MHz

    // Single byte transfer (Mode 0, MSB-first)
    task spi_byte(input [7:0] mosi_byte, output [7:0] miso_byte);
        integer b;
        reg [7:0] miso_shift;
        begin
            miso_shift = 8'h00;
            for (b = 7; b >= 0; b = b - 1) begin
                spi_sck  = 1'b0;
                spi_mosi = mosi_byte[b];
                #(SCK_HALF);
                spi_sck  = 1'b1;
                #(2);
                miso_shift[b] = spi_miso;
                #(SCK_HALF - 2);
            end
            spi_sck = 1'b0;
            #(SCK_HALF);
            miso_byte = miso_shift;
        end
    endtask

    // 32-bit write (burst flag optional)
    task spi_write32(input [15:0] addr, input [31:0] data, input burst);
        reg [7:0] dummy;
        begin
            spi_cs_n = 1'b0;
            #(SCK_HALF);                                  // CS sync time
            spi_byte({1'b0, burst, 6'b0}, dummy);         // cmd byte
            spi_byte(addr[15:8], dummy);
            spi_byte(addr[7:0], dummy);
            spi_byte(data[7:0],  dummy);                  // little-endian
            spi_byte(data[15:8], dummy);
            spi_byte(data[23:16], dummy);
            spi_byte(data[31:24], dummy);
            #(SCK_HALF);
            spi_cs_n = 1'b1;
            #(SCK_HALF * 3);
        end
    endtask

    // 32-bit read (no burst)
    task spi_read32(input [15:0] addr, output [31:0] data);
        reg [7:0] b0, b1, b2, b3;
        begin
            spi_cs_n = 1'b0;
            #(SCK_HALF);
            spi_byte(8'h80, b0);                          // cmd: R/W=1, BURST=0
            spi_byte(addr[15:8], b0);
            spi_byte(addr[7:0], b0);
            spi_byte(8'hFF, b0);                          // data byte 0 (LSB)
            spi_byte(8'hFF, b1);
            spi_byte(8'hFF, b2);
            spi_byte(8'hFF, b3);                          // data byte 3 (MSB)
            data = {b3, b2, b1, b0};
            #(SCK_HALF);
            spi_cs_n = 1'b1;
            #(SCK_HALF * 3);
        end
    endtask

    // ======================================================
    // Test sequence
    // ======================================================
    reg [31:0] rd_val;

    initial begin
        // Initial state
        rst_n     = 1'b0;
        spi_sck   = 1'b0;
        spi_cs_n  = 1'b1;
        spi_mosi  = 1'b0;
        status_tdma    = 32'h0;
        status_dpll    = 32'h0;
        status_comsec  = 32'h0;
        status_transec = 32'h0;
        status_rake    = 32'h0;
        status_modem   = 32'h0;
        status_burst   = 32'h0;
        status_lvds    = 32'h0;
        status_clk     = 32'h0;
        status_tamper  = 32'h0;

        #100;
        rst_n = 1'b1;
        #200;

        $display("\n==============================================================");
        $display("  SPI Register Map Testbench");
        $display("==============================================================");

        // ----------------------------------------------------
        // T1: ID register
        // ----------------------------------------------------
        $display("\n[Test 1] Read ID (0x000)");
        spi_read32(16'h0000, rd_val);
        check32("ID", rd_val, 32'hAB15_0001);

        // ----------------------------------------------------
        // T2: VERSION register
        // ----------------------------------------------------
        $display("\n[Test 2] Read VERSION (0x004)");
        spi_read32(16'h0004, rd_val);
        check32("VERSION", rd_val, 32'h0100_0000);

        // ----------------------------------------------------
        // T3: Scratch write/read round-trip
        // ----------------------------------------------------
        $display("\n[Test 3] Write/Read SCRATCH (0x008)");
        spi_write32(16'h0008, 32'hCAFE_F00D, 1'b0);
        spi_read32(16'h0008, rd_val);
        check32("SCRATCH readback", rd_val, 32'hCAFE_F00D);

        // ----------------------------------------------------
        // T4: Config output propagation
        // ----------------------------------------------------
        $display("\n[Test 4] Write TDMA_SF_LEN (0x040), verify cfg + readback");
        spi_write32(16'h0040, 32'h002F_A080, 1'b0);       // 3,120,000
        #100;
        check32("cfg_tdma_sf_len", cfg_tdma_sf_len, 32'h002F_A080);
        spi_read32(16'h0040, rd_val);
        check32("TDMA_SF_LEN readback", rd_val, 32'h002F_A080);

        // ----------------------------------------------------
        // T5: IRQ_MASK write/read
        // ----------------------------------------------------
        $display("\n[Test 5] IRQ_MASK (0x024) write/readback");
        spi_write32(16'h0024, 32'h0000_00FF, 1'b0);
        spi_read32(16'h0024, rd_val);
        check32("IRQ_MASK", rd_val, 32'h0000_00FF);

        // ----------------------------------------------------
        // T6: Status readback from external source
        // ----------------------------------------------------
        $display("\n[Test 6] Status readback (controllable source)");
        status_tdma = 32'hA5A5_0007;
        #100;
        spi_read32(16'h0058, rd_val);
        check32("TDMA_STATUS", rd_val, 32'hA5A5_0007);
        status_tdma = 32'h0;
        #100;

        // ----------------------------------------------------
        // T7: Level-mode IRQ
        // ----------------------------------------------------
        $display("\n[Test 7] Level IRQ (polarity=0)");
        spi_write32(16'h0024, 32'h0000_0000, 1'b0);       // unmask all
        spi_write32(16'h002C, 32'h0000_0000, 1'b0);       // level mode
        #200;
        check_str("irq_mcu idle", {7'b0, irq_mcu}, 8'h00);
        status_dpll = 32'h0000_0002;                      // bit 1 = 1PPS lost
        #200;
        check_str("irq_mcu asserted", {7'b0, irq_mcu}, 8'h01);
        status_dpll = 32'h0;
        #200;
        check_str("irq_mcu auto-clear", {7'b0, irq_mcu}, 8'h00);

        // ----------------------------------------------------
        // T8: Edge-mode IRQ with ACK
        // ----------------------------------------------------
        $display("\n[Test 8] Edge IRQ (polarity=1) with IRQ_ACK");
        spi_write32(16'h002C, 32'h0000_0001, 1'b0);       // edge mode bit 0
        #200;
        status_dpll = 32'h0;  #100;
        status_dpll = 32'h0000_0002;  #200;               // rising edge → latch
        status_dpll = 32'h0;  #200;                       // source drops
        check_str("irq_mcu latched", {7'b0, irq_mcu}, 8'h01);
        spi_write32(16'h0028, 32'h0000_0001, 1'b0);       // IRQ_ACK
        #200;
        check_str("irq_mcu cleared by ACK", {7'b0, irq_mcu}, 8'h00);
        spi_write32(16'h002C, 32'h0, 1'b0);               // restore level mode

        // ----------------------------------------------------
        // T9: cmd_soft_reset strobe
        // ----------------------------------------------------
        $display("\n[Test 9] cmd_soft_reset strobe (0x00C bit 0)");
        cnt_soft_reset = 0;
        spi_write32(16'h000C, 32'h0000_0001, 1'b0);
        #500;
        if (cnt_soft_reset !== 1) begin
            $display("[FAIL] cmd_soft_reset fired %0d times, expected 1", cnt_soft_reset);
            error_count = error_count + 1;
        end else begin
            $display("[PASS] cmd_soft_reset fired exactly once");
        end

        // ----------------------------------------------------
        // T10: cmd_zeroize with correct magic
        // ----------------------------------------------------
        $display("\n[Test 10] cmd_zeroize with magic 0xDEADBEEF (0x2C8)");
        cnt_zeroize = 0;
        spi_write32(16'h02C8, 32'hDEAD_BEEF, 1'b0);
        #500;
        if (cnt_zeroize !== 1) begin
            $display("[FAIL] cmd_zeroize fired %0d times, expected 1", cnt_zeroize);
            error_count = error_count + 1;
        end else begin
            $display("[PASS] cmd_zeroize fired exactly once with magic");
        end

        // ----------------------------------------------------
        // T11: cmd_zeroize must NOT fire with wrong magic
        // ----------------------------------------------------
        $display("\n[Test 11] cmd_zeroize suppressed with wrong value");
        cnt_zeroize = 0;
        spi_write32(16'h02C8, 32'h1234_5678, 1'b0);
        #500;
        if (cnt_zeroize !== 0) begin
            $display("[FAIL] cmd_zeroize fired with wrong value! count=%0d", cnt_zeroize);
            error_count = error_count + 1;
        end else begin
            $display("[PASS] cmd_zeroize correctly suppressed");
        end

        // ----------------------------------------------------
        // T12: Burst write to consecutive registers 0x040..0x048
        // ----------------------------------------------------
        $display("\n[Test 12] Burst write to 0x040, 0x044, 0x048");
        begin : burst_write
            reg [7:0]  dummy;
            reg [31:0] w0, w1, w2;
            w0 = 32'hAAAA_AAAA;
            w1 = 32'hBBBB_BBBB;
            w2 = 32'hCCCC_CCCC;

            spi_cs_n = 1'b0;
            #(SCK_HALF);
            spi_byte(8'h40, dummy);                       // R/W=0, BURST=1
            spi_byte(8'h00, dummy);                       // addr[15:8]
            spi_byte(8'h40, dummy);                       // addr[7:0]  → 0x040

            // Word 0 → 0x040
            spi_byte(w0[7:0],   dummy);
            spi_byte(w0[15:8],  dummy);
            spi_byte(w0[23:16], dummy);
            spi_byte(w0[31:24], dummy);

            // Word 1 → 0x044 (auto-increment)
            spi_byte(w1[7:0],   dummy);
            spi_byte(w1[15:8],  dummy);
            spi_byte(w1[23:16], dummy);
            spi_byte(w1[31:24], dummy);

            // Word 2 → 0x048 (auto-increment)
            spi_byte(w2[7:0],   dummy);
            spi_byte(w2[15:8],  dummy);
            spi_byte(w2[23:16], dummy);
            spi_byte(w2[31:24], dummy);

            #(SCK_HALF);
            spi_cs_n = 1'b1;
            #(SCK_HALF * 3);
        end
        #200;
        check32("burst cfg_tdma_sf_len",    cfg_tdma_sf_len,    32'hAAAA_AAAA);
        check32("burst cfg_tdma_slot_len",  cfg_tdma_slot_len,  32'hBBBB_BBBB);
        check32("burst cfg_tdma_guard_len", cfg_tdma_guard_len, 32'hCCCC_CCCC);

        // ----------------------------------------------------
        // T13: Protocol error — CS rises mid-command
        // ----------------------------------------------------
        $display("\n[Test 13] Protocol error on early CS rise");
        begin : early_cs
            reg [7:0] dummy;
            spi_cs_n = 1'b0;
            #(SCK_HALF);
            spi_byte(8'h00, dummy);                       // only 1 byte of cmd
            #(SCK_HALF);
            spi_cs_n = 1'b1;
            #(SCK_HALF * 5);
        end
        if (dut.u_spi_slave.proto_error !== 1'b1) begin
            $display("[FAIL] proto_error should be 1 after early CS rise, got %b",
                     dut.u_spi_slave.proto_error);
            error_count = error_count + 1;
        end else begin
            $display("[PASS] proto_error = 1 after early CS rise");
        end

        // ----------------------------------------------------
        // T14: Recovery — full transaction after protocol error
        // ----------------------------------------------------
        $display("\n[Test 14] Recovery from protocol error");
        spi_write32(16'h0008, 32'h5A5A_A5A5, 1'b0);
        spi_read32(16'h0008, rd_val);
        check32("SCRATCH after recovery", rd_val, 32'h5A5A_A5A5);
        if (dut.u_spi_slave.proto_error !== 1'b0) begin
            $display("[FAIL] proto_error should clear on next CS fall");
            error_count = error_count + 1;
        end else begin
            $display("[PASS] proto_error cleared on next transaction");
        end

        // ----------------------------------------------------
        // Summary
        // ----------------------------------------------------
        $display("\n==============================================================");
        if (error_count == 0) begin
            $display("  RESULT: ALL TESTS PASSED");
        end else begin
            $display("  RESULT: %0d TEST(S) FAILED", error_count);
        end
        $display("==============================================================\n");
        $finish;
    end

    // ======================================================
    // Watchdog
    // ======================================================
    initial begin
        #5_000_000;   // 5 ms timeout
        $display("\n[FAIL] SIMULATION TIMEOUT");
        $finish;
    end

    // ======================================================
    // Optional waveform dump (uncomment for VCD capture)
    // ======================================================
    // initial begin
    //     $dumpfile("tb_spi_reg_map.vcd");
    //     $dumpvars(0, tb_spi_reg_map);
    // end

endmodule