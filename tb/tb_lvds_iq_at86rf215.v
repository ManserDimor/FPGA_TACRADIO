`timescale 1ns / 1ps

module tb_lvds_iq_at86rf215;

    localparam integer DATA_WIDTH = 13;

    reg                  clk;
    reg                  rst;
    reg                  tx_iq_valid;
    reg [DATA_WIDTH-1:0] tx_i_13;
    reg [DATA_WIDTH-1:0] tx_q_13;
    wire                 tx_iq_ready;

    wire                 lvds_tx_clk_p;
    wire                 lvds_tx_clk_n;
    wire                 lvds_tx_i_p;
    wire                 lvds_tx_i_n;
    wire                 lvds_tx_q_p;
    wire                 lvds_tx_q_n;
    wire                 lvds_tx_frm;

    wire                 rx_iq_valid;
    wire [DATA_WIDTH-1:0] rx_i_13;
    wire [DATA_WIDTH-1:0] rx_q_13;
    wire                 rx_frame_err;

    lvds_iq_at86rf215 #(
        .DATA_WIDTH(DATA_WIDTH)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .tx_iq_valid  (tx_iq_valid),
        .tx_i_13      (tx_i_13),
        .tx_q_13      (tx_q_13),
        .tx_iq_ready  (tx_iq_ready),
        .lvds_tx_clk_p(lvds_tx_clk_p),
        .lvds_tx_clk_n(lvds_tx_clk_n),
        .lvds_tx_i_p  (lvds_tx_i_p),
        .lvds_tx_i_n  (lvds_tx_i_n),
        .lvds_tx_q_p  (lvds_tx_q_p),
        .lvds_tx_q_n  (lvds_tx_q_n),
        .lvds_tx_frm  (lvds_tx_frm),
        .lvds_rx_clk_p(lvds_tx_clk_p),
        .lvds_rx_clk_n(lvds_tx_clk_n),
        .lvds_rx_i_p  (lvds_tx_i_p),
        .lvds_rx_i_n  (lvds_tx_i_n),
        .lvds_rx_q_p  (lvds_tx_q_p),
        .lvds_rx_q_n  (lvds_tx_q_n),
        .lvds_rx_frm  (lvds_tx_frm),
        .rx_iq_valid  (rx_iq_valid),
        .rx_i_13      (rx_i_13),
        .rx_q_13      (rx_q_13),
        .rx_frame_err (rx_frame_err)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg [DATA_WIDTH-1:0] exp_i [0:7];
    reg [DATA_WIDTH-1:0] exp_q [0:7];

    integer errors;
    integer sent_idx;
    integer rcv_idx;
    integer frame_err_cnt;

    always @(posedge clk) begin
        if (rst) begin
            rcv_idx       <= 0;
            frame_err_cnt <= 0;
        end else begin
            if (rx_frame_err) begin
                frame_err_cnt <= frame_err_cnt + 1;
            end
            if (rx_iq_valid) begin
                if ((rcv_idx < 8) && (rx_i_13 === exp_i[rcv_idx]) && (rx_q_13 === exp_q[rcv_idx])) begin
                    $display("[OK] Sample %0d: I=0x%04h Q=0x%04h", rcv_idx, rx_i_13, rx_q_13);
                end else begin
                    $display("[FAIL] Sample %0d mismatch: got I=0x%04h Q=0x%04h", rcv_idx, rx_i_13, rx_q_13);
                    errors = errors + 1;
                end
                rcv_idx <= rcv_idx + 1;
            end
        end
    end

    integer wait_cyc;

    initial begin
        rst         = 1'b1;
        tx_iq_valid = 1'b0;
        tx_i_13     = 13'd0;
        tx_q_13     = 13'd0;
        errors      = 0;

        exp_i[0] = 13'h1AAA; exp_q[0] = 13'h0555;
        exp_i[1] = 13'h1FFF; exp_q[1] = 13'h0000;
        exp_i[2] = 13'h0001; exp_q[2] = 13'h1FFE;
        exp_i[3] = 13'h1555; exp_q[3] = 13'h0AAA;
        exp_i[4] = 13'h0C3C; exp_q[4] = 13'h13C3;
        exp_i[5] = 13'h1800; exp_q[5] = 13'h07FF;
        exp_i[6] = 13'h03FF; exp_q[6] = 13'h1C00;
        exp_i[7] = 13'h1234; exp_q[7] = 13'h0DEF;

        $display("\n=== 13-bit LVDS I/Q Interface Verification (AT86RF215IQ) ===");

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        for (sent_idx = 0; sent_idx < 8; sent_idx = sent_idx + 1) begin
            wait_cyc = 0;
            while (!tx_iq_ready && (wait_cyc < 100)) begin
                @(posedge clk);
                wait_cyc = wait_cyc + 1;
            end
            @(negedge clk);
            tx_iq_valid = 1'b1;
            tx_i_13     = exp_i[sent_idx];
            tx_q_13     = exp_q[sent_idx];
            @(posedge clk);
            @(negedge clk);
            tx_iq_valid = 1'b0;

            repeat (14) @(posedge clk);
        end

        repeat (20) @(posedge clk);
        #1;

        if ((rcv_idx == 8) && (frame_err_cnt == 0) && (errors == 0)) begin
            $display("\n=== Result: ALL PASSED (8/8 13-bit I/Q samples) ===\n");
        end else begin
            $display("\n=== Result: FAILURES (errors=%0d rcv=%0d frm_err=%0d) ===\n",
                     errors, rcv_idx, frame_err_cnt);
        end
        $finish;
    end

    initial begin
        #5_000_000;
        $display("[FAIL] TIMEOUT");
        $finish;
    end

endmodule