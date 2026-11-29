`timescale 1ns / 1ps

module spi_slave #(
    parameter ADDR_W = 16
)(
    input  wire              clk_sys,
    input  wire              rst_n,
    input  wire              spi_sck,
    input  wire              spi_cs_n,
    input  wire              spi_mosi,
    output reg               spi_miso,
    output reg  [ADDR_W-1:0] reg_addr,
    output reg  [31:0]       reg_wdata,
    output reg  [3:0]        reg_wstrb,
    output reg               reg_wr,
    output reg               reg_rd,
    input  wire [31:0]       reg_rdata,
    output reg               busy,
    output reg               proto_error
);

    reg [2:0] sck_sync, cs_sync, mosi_sync;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sck_sync  <= 3'b000;
            cs_sync   <= 3'b111;
            mosi_sync <= 3'b000;
        end else begin
            sck_sync  <= {sck_sync[1:0], spi_sck};
            cs_sync   <= {cs_sync[1:0], spi_cs_n};
            mosi_sync <= {mosi_sync[1:0], spi_mosi};
        end
    end

    wire cs_fall   = (cs_sync[2:1] == 2'b10);
    wire cs_rise   = (cs_sync[2:1] == 2'b01);
    wire cs_active = ~cs_sync[1];
    wire sck_rise  = (sck_sync[2:1] == 2'b01);
    wire sck_fall  = (sck_sync[2:1] == 2'b10);

    localparam [2:0] S_IDLE    = 3'd0;
    localparam [2:0] S_CMD     = 3'd1;
    localparam [2:0] S_WR_DATA = 3'd2;
    localparam [2:0] S_RD_DATA = 3'd3;
    localparam [2:0] S_DONE    = 3'd4;

    reg [2:0]  state;
    reg [1:0]  byte_cnt;
    reg [2:0]  bit_cnt;
    reg [7:0]  shift_in;
    reg [23:0] cmd_shift;
    reg [31:0] wdata_buf;
    reg [31:0] tx_data_reg;
    reg        tx_load_pend;
    reg        rw_flag;
    reg        burst_flag;

    wire [4:0] bit_inv = 5'd7 - {2'b00, bit_cnt};
    wire [4:0] bit_sel = {byte_cnt, 3'b000} + bit_inv;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            byte_cnt     <= 2'd0;
            bit_cnt      <= 3'd0;
            shift_in     <= 8'h00;
            cmd_shift    <= 24'h0;
            wdata_buf    <= 32'h0;
            tx_data_reg  <= 32'h0;
            tx_load_pend <= 1'b0;
            rw_flag      <= 1'b0;
            burst_flag   <= 1'b0;
            spi_miso     <= 1'b0;
            reg_addr     <= {ADDR_W{1'b0}};
            reg_wdata    <= 32'h0;
            reg_wstrb    <= 4'h0;
            reg_wr       <= 1'b0;
            reg_rd       <= 1'b0;
            busy         <= 1'b0;
            proto_error  <= 1'b0;
        end else begin
            reg_wr <= 1'b0;
            reg_rd <= 1'b0;

            // Capture registered reg_rdata one cycle after reg_rd fires
            if (tx_load_pend) begin
                tx_data_reg  <= reg_rdata;
                tx_load_pend <= 1'b0;
            end

            if (cs_fall) begin
                state        <= S_CMD;
                byte_cnt     <= 2'd0;
                bit_cnt      <= 3'd0;
                shift_in     <= 8'h00;
                tx_load_pend <= 1'b0;
                spi_miso     <= 1'b0;
                busy         <= 1'b1;
                proto_error  <= 1'b0;
            end

            if (cs_rise) begin
                if (state != S_IDLE && state != S_DONE) proto_error <= 1'b1;
                state        <= S_IDLE;
                tx_load_pend <= 1'b0;
                busy         <= 1'b0;
                reg_wr       <= 1'b0;
                reg_rd       <= 1'b0;
                spi_miso     <= 1'b0;
            end

            if (sck_rise && cs_active) begin
                case (state)
                    S_CMD: begin
                        shift_in <= {shift_in[6:0], mosi_sync[1]};
                        if (bit_cnt == 3'd7) begin
                            bit_cnt <= 3'd0;
                            case (byte_cnt)
                                2'd0: cmd_shift[23:16] <= {shift_in[6:0], mosi_sync[1]};
                                2'd1: cmd_shift[15:8]  <= {shift_in[6:0], mosi_sync[1]};
                                2'd2: cmd_shift[7:0]   <= {shift_in[6:0], mosi_sync[1]};
                                default: cmd_shift[7:0] <= {shift_in[6:0], mosi_sync[1]};
                            endcase
                            if (byte_cnt == 2'd2) begin
                                rw_flag    <= cmd_shift[23];
                                burst_flag <= cmd_shift[22];
                                reg_addr   <= {cmd_shift[15:8], shift_in[6:0], mosi_sync[1]};
                                byte_cnt   <= 2'd0;
                                if (cmd_shift[23]) begin
                                    reg_rd       <= 1'b1;
                                    tx_load_pend <= 1'b1;
                                    state        <= S_RD_DATA;
                                end else begin
                                    state        <= S_WR_DATA;
                                end
                            end else begin
                                byte_cnt <= byte_cnt + 1'b1;
                            end
                        end else begin
                            bit_cnt <= bit_cnt + 1'b1;
                        end
                    end

                    S_WR_DATA: begin
                        shift_in <= {shift_in[6:0], mosi_sync[1]};
                        if (bit_cnt == 3'd7) begin
                            bit_cnt <= 3'd0;
                            case (byte_cnt)
                                2'd0: wdata_buf[7:0]   <= {shift_in[6:0], mosi_sync[1]};
                                2'd1: wdata_buf[15:8]  <= {shift_in[6:0], mosi_sync[1]};
                                2'd2: wdata_buf[23:16] <= {shift_in[6:0], mosi_sync[1]};
                                2'd3: wdata_buf[31:24] <= {shift_in[6:0], mosi_sync[1]};
                                default: wdata_buf[31:24] <= {shift_in[6:0], mosi_sync[1]};
                            endcase
                            if (byte_cnt == 2'd3) begin
                                reg_wdata <= {shift_in[6:0], mosi_sync[1], wdata_buf[23:0]};
                                reg_wstrb <= 4'b1111;
                                reg_wr    <= 1'b1;
                                byte_cnt  <= 2'd0;
                                if (!burst_flag) state <= S_DONE;
                            end else begin
                                byte_cnt <= byte_cnt + 1'b1;
                            end
                        end else begin
                            bit_cnt <= bit_cnt + 1'b1;
                        end
                    end

                    S_RD_DATA: ; // driven on falling edges only
                    S_DONE:    ; // wait for CS high
                    default:   state <= S_IDLE;
                endcase
            end

            // Burst address auto-increment one cycle after reg_wr pulses
            if (reg_wr && burst_flag && cs_active) begin
                reg_addr <= reg_addr + {{(ADDR_W-3){1'b0}}, 3'd4};
            end

            if (sck_fall && cs_active && state == S_RD_DATA && !tx_load_pend) begin
                spi_miso <= tx_data_reg[bit_sel];
                if (bit_cnt == 3'd7) begin
                    bit_cnt <= 3'd0;
                    if (byte_cnt == 2'd3) begin
                        state <= S_DONE;
                    end else begin
                        byte_cnt <= byte_cnt + 1'b1;
                    end
                end else begin
                    bit_cnt <= bit_cnt + 1'b1;
                end
            end
        end
    end

endmodule