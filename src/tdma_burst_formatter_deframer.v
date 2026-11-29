`timescale 1ns / 1ps

module tdma_burst_formatter_deframer #(
    parameter CLK_REF_HZ      = 1280000,
    parameter SUPERFRAME_CYC  = 153600,
    parameter SLOT_CYC        = 25600,
    parameter GUARD_CYC       = 1536,
    parameter ACTIVE_CYC      = 24064,
    parameter PAYLOAD_BITS    = 320,
    parameter HEADER_BITS     = 32,
    parameter CRC_BITS        = 16,
    parameter TAIL_FLUSH_BITS = 8
)(
    input  wire         clk_sys,
    input  wire         rst_n,
    input  wire         ref_1m28_en,

    input  wire         pps_sync_pulse,
    input  wire [31:0]  utc_epoch_in,
    input  wire [2:0]   tx_slot_grant,
    input  wire         tx_slot_en,
    input  wire         relay_mode_en,

    input  wire         tx_payload_valid,
    input  wire         tx_payload_bit,
    output wire         tx_payload_ready,
    input  wire [25:0]  tx_hdr_meta,

    output reg          tx_burst_active,
    output reg          tx_slot_boundary,
    output reg          tx_superframe_start,
    output reg          tx_bit_valid,
    output reg          tx_bit_out,

    output reg  [127:0] comsec_iv_out,
    output reg  [2:0]   active_slot_id,
    output reg  [31:0]  active_superframe_id,

    input  wire         rx_burst_active,
    input  wire         rx_bit_valid,
    input  wire         rx_bit_in,
    input  wire         fec_sync_lock,

    output reg          rx_frame_valid,
    output reg          rx_crc_ok,
    output reg  [2:0]   rx_slot_id,
    output reg  [2:0]   rx_slot_type,
    output reg  [25:0]  rx_hdr_meta,
    output reg          rx_payload_valid,
    output reg          rx_payload_bit
);

    // -------------------------------------------------------------------------
    // 1. Superframe & Slot Timing
    // -------------------------------------------------------------------------
	localparam [17:0] SUPERFRAME_MAX     = 18'd153600 - 18'd1;
    localparam [14:0] SLOT_MAX           = 15'd25600  - 15'd1;
    localparam [14:0] GUARD_END          = 15'd1536;
    localparam [14:0] ACTIVE_END         = 15'd1536 + 15'd24064;
    localparam [5:0]  CYC_PER_BURST_BIT  = 6'd63;
    localparam [9:0]  HDR_END_BIT        = 10'd32;
    localparam [9:0]  PAY_END_BIT        = 10'd352;
    localparam [9:0]  CRC_END_BIT        = 10'd368;
    localparam [9:0]  BURST_LAST_BIT     = 10'd375;
    localparam [8:0]  PAY_LAST_IDX       = 9'd319;

    reg [17:0] sf_cnt;
    reg [14:0] slot_phase_cnt;
    reg [2:0]  slot_idx;
    reg [31:0] superframe_cnt;

    wire [2:0] cur_slot_type = (slot_idx == 3'd0) ? 3'd0 :
                               (slot_idx == 3'd5) ? 3'd5 : 3'd1;

    wire in_guard_window  = (slot_phase_cnt < GUARD_END);
    wire in_active_window = (slot_phase_cnt >= GUARD_END) &&
                            (slot_phase_cnt < ACTIVE_END);

    reg [5:0]  bit_sub_cnt;
    reg [9:0]  tx_bit_idx;

    reg [PAYLOAD_BITS-1:0] tx_pay_shift;
    reg [8:0]              tx_pay_load_cnt;
    reg                    tx_pay_ready_r;

    reg [15:0] tx_crc;

    wire [31:0] tx_header_word = {cur_slot_type, slot_idx, tx_hdr_meta};

    wire [8:0] pay_bit_offset = tx_bit_idx[8:0] - 9'd32;
    wire [3:0] crc_bit_offset = tx_bit_idx[3:0];

    reg tx_current_bit;
    always @(*) begin
        if (tx_bit_idx < HDR_END_BIT) begin
            tx_current_bit = tx_header_word[5'd31 - tx_bit_idx[4:0]];
        end else if (tx_bit_idx < PAY_END_BIT) begin
            tx_current_bit = tx_pay_shift[PAY_LAST_IDX - pay_bit_offset];
        end else if (tx_bit_idx < CRC_END_BIT) begin
            tx_current_bit = tx_crc[4'd15 - crc_bit_offset];
        end else begin
            tx_current_bit = 1'b0;
        end
    end

    function [15:0] step_crc16;
        input [15:0] crc_cur;
        input        bit_in;
        reg          fb;
        begin
            fb = crc_cur[15] ^ bit_in;
            step_crc16 = {crc_cur[14:0], 1'b0} ^ (fb ? 16'h1021 : 16'h0000);
        end
    endfunction

    wire [15:0] crc_next = step_crc16(tx_crc, tx_current_bit);

    assign tx_payload_ready = tx_pay_ready_r;

    // -------------------------------------------------------------------------
    // 2. TX Superframe, Slot Sequencer & Burst Formatter
    // -------------------------------------------------------------------------
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sf_cnt               <= 17'd0;
            slot_phase_cnt       <= 15'd0;
            slot_idx             <= 3'd0;
            superframe_cnt       <= 32'd0;
            tx_slot_boundary     <= 1'b0;
            tx_superframe_start  <= 1'b0;
            tx_burst_active      <= 1'b0;
            tx_bit_valid         <= 1'b0;
            tx_bit_out           <= 1'b0;
            bit_sub_cnt          <= 6'd0;
            tx_bit_idx           <= 10'd0;
            tx_pay_shift         <= {PAYLOAD_BITS{1'b0}};
            tx_pay_load_cnt      <= 9'd0;
            tx_pay_ready_r       <= 1'b1;
            tx_crc               <= 16'hFFFF;
            comsec_iv_out        <= 128'd0;
            active_slot_id       <= 3'd0;
            active_superframe_id <= 32'd0;
        end else begin
            tx_slot_boundary     <= 1'b0;
            tx_superframe_start  <= 1'b0;
            tx_bit_valid         <= 1'b0;

            if (tx_payload_valid && tx_pay_ready_r) begin
                tx_pay_shift    <= {tx_pay_shift[PAYLOAD_BITS-2:0], tx_payload_bit};
                tx_pay_load_cnt <= tx_pay_load_cnt + 9'd1;
                if (tx_pay_load_cnt == PAY_LAST_IDX) begin
                    tx_pay_ready_r <= 1'b0;
                end
            end

            if (pps_sync_pulse) begin
                sf_cnt               <= 18'd0;
                slot_phase_cnt       <= 15'd0;
                slot_idx             <= 3'd0;
                tx_slot_boundary     <= 1'b1;
                tx_superframe_start  <= 1'b1;
                active_slot_id       <= 3'd0;
                active_superframe_id <= superframe_cnt;
                comsec_iv_out        <= {utc_epoch_in, superframe_cnt, 5'd0, 3'd0, 56'd0};
            end else if (ref_1m28_en) begin
                if (sf_cnt == SUPERFRAME_MAX) begin
                    sf_cnt               <= 18'd0;
                    slot_phase_cnt       <= 15'd0;
                    slot_idx             <= 3'd0;
                    superframe_cnt       <= superframe_cnt + 32'd1;
                    tx_slot_boundary     <= 1'b1;
                    tx_superframe_start  <= 1'b1;
                    active_slot_id       <= 3'd0;
                    active_superframe_id <= superframe_cnt + 32'd1;
                    comsec_iv_out        <= {utc_epoch_in, (superframe_cnt + 32'd1), 5'd0, 3'd0, 56'd0};
                end else begin
                    sf_cnt <= sf_cnt + 18'd1;

                    if (slot_phase_cnt == SLOT_MAX) begin
                        slot_phase_cnt   <= 15'd0;
                        slot_idx         <= slot_idx + 3'd1;
                        tx_slot_boundary <= 1'b1;
                        active_slot_id   <= slot_idx + 3'd1;
                        comsec_iv_out    <= {utc_epoch_in, superframe_cnt, 5'd0, (slot_idx + 3'd1), 56'd0};
                    end else begin
                        slot_phase_cnt <= slot_phase_cnt + 15'd1;
                    end
                end

                if (!in_guard_window && in_active_window && tx_slot_en && (slot_idx == tx_slot_grant)) begin
                    if (!tx_burst_active) begin
                        tx_burst_active <= 1'b1;
                        bit_sub_cnt     <= 6'd0;
                        tx_bit_idx      <= 10'd0;
                        tx_crc          <= 16'hFFFF;
                    end else begin
                        if (bit_sub_cnt == 6'd0) begin
                            tx_bit_valid <= 1'b1;
                            tx_bit_out   <= tx_current_bit;
                            if (tx_bit_idx < PAY_END_BIT) begin
                                tx_crc <= crc_next;
                            end
                        end

                        if (bit_sub_cnt == CYC_PER_BURST_BIT) begin
                            bit_sub_cnt <= 6'd0;
                            if (tx_bit_idx < BURST_LAST_BIT) begin
                                tx_bit_idx <= tx_bit_idx + 10'd1;
                            end
                            if (tx_bit_idx == BURST_LAST_BIT) begin
                                tx_pay_load_cnt <= 9'd0;
                                tx_pay_ready_r  <= 1'b1;
                            end
                        end else begin
                            bit_sub_cnt <= bit_sub_cnt + 6'd1;
                        end
                    end
                end else begin
                    tx_burst_active <= 1'b0;
                    bit_sub_cnt     <= 6'd0;
                    tx_bit_idx      <= 10'd0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. RX Burst Deframer
    // -------------------------------------------------------------------------
    reg [9:0]  rx_bit_cnt;
    reg [31:0] rx_hdr_shift;
    reg [15:0] rx_crc_calc;
    reg [15:0] rx_crc_rcvd;
    reg [PAYLOAD_BITS-1:0] rx_pay_buf;
    reg [8:0]  rx_pay_out_idx;
    reg        rx_draining_pay;

    wire [15:0] rx_crc_step = step_crc16(rx_crc_calc, rx_bit_in);

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            rx_bit_cnt       <= 10'd0;
            rx_hdr_shift     <= 32'd0;
            rx_crc_calc      <= 16'hFFFF;
            rx_crc_rcvd      <= 16'd0;
            rx_pay_buf       <= {PAYLOAD_BITS{1'b0}};
            rx_frame_valid   <= 1'b0;
            rx_crc_ok        <= 1'b0;
            rx_slot_id       <= 3'd0;
            rx_slot_type     <= 3'd0;
            rx_hdr_meta      <= 26'd0;
            rx_payload_valid <= 1'b0;
            rx_payload_bit   <= 1'b0;
            rx_pay_out_idx   <= 9'd0;
            rx_draining_pay  <= 1'b0;
        end else begin
            rx_frame_valid   <= 1'b0;
            rx_payload_valid <= 1'b0;

            if (!rx_burst_active && !rx_draining_pay) begin
                rx_bit_cnt  <= 10'd0;
                rx_crc_calc <= 16'hFFFF;
            end else if (rx_burst_active && rx_bit_valid) begin
                if (rx_bit_cnt < HDR_END_BIT) begin
                    rx_hdr_shift <= {rx_hdr_shift[30:0], rx_bit_in};
                    rx_crc_calc  <= rx_crc_step;
                end else if (rx_bit_cnt < PAY_END_BIT) begin
                    rx_pay_buf  <= {rx_pay_buf[PAYLOAD_BITS-2:0], rx_bit_in};
                    rx_crc_calc <= rx_crc_step;
                end else if (rx_bit_cnt < CRC_END_BIT) begin
                    rx_crc_rcvd <= {rx_crc_rcvd[14:0], rx_bit_in};
                end

                if (rx_bit_cnt == (CRC_END_BIT - 10'd1)) begin
                    rx_slot_type    <= rx_hdr_shift[31:29];
                    rx_slot_id      <= rx_hdr_shift[28:26];
                    rx_hdr_meta     <= rx_hdr_shift[25:0];
                    rx_crc_ok       <= (rx_crc_calc == {rx_crc_rcvd[14:0], rx_bit_in}) && fec_sync_lock;
                    rx_frame_valid  <= 1'b1;
                    rx_pay_out_idx  <= 9'd0;
                    rx_draining_pay <= 1'b1;
                end

                rx_bit_cnt <= rx_bit_cnt + 10'd1;
            end

            if (rx_draining_pay) begin
                rx_payload_valid <= 1'b1;
                rx_payload_bit   <= rx_pay_buf[PAY_LAST_IDX - rx_pay_out_idx];
                if (rx_pay_out_idx == PAY_LAST_IDX) begin
                    rx_draining_pay <= 1'b0;
                end else begin
                    rx_pay_out_idx  <= rx_pay_out_idx + 9'd1;
                end
            end
        end
    end

endmodule