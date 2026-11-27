`timescale 1ns / 1ps

module tb_fec_k7_r12;

    localparam integer SW     = 3;
    localparam integer MAXLEN = 1024;
    localparam [SW-1:0] SHI   = {SW{1'b1}};
    localparam [SW-1:0] SLO   = {SW{1'b0}};

    reg           clk;
    reg           rst;

    // Encoder ports
    reg           enc_in_valid;
    reg           enc_in_bit;
    reg           enc_in_last;
    wire          enc_in_ready;
    wire          enc_out_valid;
    wire          enc_out_g0;
    wire          enc_out_g1;
    wire          enc_out_last;

    // Decoder ports
    reg           dec_in_valid;
    reg  [SW-1:0] dec_in_sym0;
    reg  [SW-1:0] dec_in_sym1;
    reg           dec_in_last;
    wire          dec_out_valid;
    wire          dec_out_bit;

    conv_encoder_k7_r12 u_enc (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (enc_in_valid),
        .in_bit    (enc_in_bit),
        .in_last   (enc_in_last),
        .in_ready  (enc_in_ready),
        .out_valid (enc_out_valid),
        .out_g0    (enc_out_g0),
        .out_g1    (enc_out_g1),
        .out_last  (enc_out_last)
    );

    viterbi #(
        .SW     (SW),
        .MAXLEN (MAXLEN)
    ) u_dec (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (dec_in_valid),
        .in_sym0   (dec_in_sym0),
        .in_sym1   (dec_in_sym1),
        .in_last   (dec_in_last),
        .out_valid (dec_out_valid),
        .out_bit   (dec_out_bit)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg          orig     [0:MAXLEN-1];
    reg [SW-1:0] cap_sym0 [0:MAXLEN-1];
    reg [SW-1:0] cap_sym1 [0:MAXLEN-1];
    reg          dec_bits [0:MAXLEN-1];

    integer cap_cnt;
    reg     cap_done;
    integer odx;

    // Capture encoded symbol stream from hardware encoder
    always @(posedge clk) begin
        if (rst) begin
            cap_cnt  <= 0;
            cap_done <= 1'b0;
        end else if (enc_out_valid) begin
            cap_sym0[cap_cnt] <= enc_out_g0 ? SHI : SLO;
            cap_sym1[cap_cnt] <= enc_out_g1 ? SHI : SLO;
            cap_cnt           <= cap_cnt + 1;
            if (enc_out_last) begin
                cap_done <= 1'b1;
            end
        end
    end

    // Capture decoded bit stream from hardware Viterbi decoder
    always @(posedge clk) begin
        if (rst) begin
            odx <= 0;
        end else if (dec_out_valid) begin
            dec_bits[odx] <= dec_out_bit;
            odx           <= odx + 1;
        end
    end

    integer    errors;
    integer    test_num;
    reg [31:0] lfsr;

    task run_burst;
        input integer     ndata;
        input integer     nerr;
        input [8*20-1:0]  tag;
        integer           i;
        integer           k;
        integer           bad;
        integer           pos;
        reg               which;
        begin
            test_num = test_num + 1;

            // Reset encoder & decoder between independent frames
            @(negedge clk);
            rst          = 1'b1;
            enc_in_valid = 1'b0;
            enc_in_bit   = 1'b0;
            enc_in_last  = 1'b0;
            dec_in_valid = 1'b0;
            dec_in_sym0  = SLO;
            dec_in_sym1  = SLO;
            dec_in_last  = 1'b0;
            @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            @(posedge clk);

            // Generate pseudo-random payload
            for (i = 0; i < ndata; i = i + 1) begin
                lfsr    = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                orig[i] = lfsr[0];
            end

            // Feed payload into conv_encoder_k7_r12
            for (k = 0; k < ndata; k = k + 1) begin
                @(negedge clk);
                enc_in_valid = 1'b1;
                enc_in_bit   = orig[k];
                enc_in_last  = (k == (ndata - 1));
                @(posedge clk);
            end
            @(negedge clk);
            enc_in_valid = 1'b0;
            enc_in_bit   = 1'b0;
            enc_in_last  = 1'b0;

            // Wait for 6-bit zero-tail flush completion
            while (!cap_done) begin
                @(posedge clk);
            end
            @(posedge clk);

            // Inject channel errors onto captured soft symbols
            for (bad = 0; bad < nerr; bad = bad + 1) begin
                lfsr  = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                pos   = lfsr % cap_cnt;
                which = lfsr[8];
                if (which) begin
                    cap_sym0[pos] = (cap_sym0[pos] == SHI) ? SLO : SHI;
                end else begin
                    cap_sym1[pos] = (cap_sym1[pos] == SHI) ? SLO : SHI;
                end
            end

            // Stream coded symbols into Viterbi decoder
            for (k = 0; k < cap_cnt; k = k + 1) begin
                @(negedge clk);
                dec_in_valid = 1'b1;
                dec_in_sym0  = cap_sym0[k];
                dec_in_sym1  = cap_sym1[k];
                dec_in_last  = (k == (cap_cnt - 1));
                @(posedge clk);
            end
            @(negedge clk);
            dec_in_valid = 1'b0;
            dec_in_last  = 1'b0;

            // Wait for traceback + output
            k = 0;
            while ((odx < cap_cnt) && (k < (4 * MAXLEN))) begin
                @(posedge clk);
                k = k + 1;
            end
            @(posedge clk);

            bad = 0;
            if (cap_cnt != (ndata + 6)) begin
                bad = bad + 1;
            end
            if (odx != (ndata + 6)) begin
                bad = bad + 1;
            end else begin
                for (i = 0; i < ndata; i = i + 1) begin
                    if (dec_bits[i] !== orig[i]) begin
                        bad = bad + 1;
                    end
                end
                for (i = ndata; i < (ndata + 6); i = i + 1) begin
                    if (dec_bits[i] !== 1'b0) begin
                        bad = bad + 1;
                    end
                end
            end

            if (bad != 0) begin
                errors = errors + 1;
                $display("[FAIL] %0s: ndata=%0d nerr=%0d mismatches=%0d (cap=%0d odx=%0d)",
                         tag, ndata, nerr, bad, cap_cnt, odx);
            end else begin
                $display("[PASS] %0s: ndata=%0d (+6 tail) nerr=%0d", tag, ndata, nerr);
            end
        end
    endtask

    initial begin
        rst          = 1'b1;
        enc_in_valid = 1'b0;
        enc_in_bit   = 1'b0;
        enc_in_last  = 1'b0;
        dec_in_valid = 1'b0;
        dec_in_sym0  = SLO;
        dec_in_sym1  = SLO;
        dec_in_last  = 1'b0;
        errors       = 0;
        test_num     = 0;
        lfsr         = 32'h1234_5678;

        $display("\n=== K=7 Rate-1/2 Convolutional Encoder + Viterbi Verification ===");

        run_burst(32,  0, "T1_32b_clean");
        run_burst(64,  3, "T2_64b_3err");
        run_burst(100, 5, "T3_100b_5err");
        run_burst(376, 8, "T4_TDMA_376b_8err");

        if (errors == 0) begin
            $display("\n=== Result: ALL PASSED (%0d tests) ===\n", test_num);
        end else begin
            $display("\n=== Result: FAILURES (%0d of %0d) ===\n", errors, test_num);
        end
        $finish;
    end

    initial begin
        #5_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule