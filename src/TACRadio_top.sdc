# ==============================================================================
# Gowin Timing Constraints (.sdc) - TACRadio_top
# Target Device: GW2AR-LV18QN88C8/I7
# ==============================================================================

# ------------------------------------------------------------------------------
# 1. Primary & Derived Clocks
# ------------------------------------------------------------------------------
create_clock -name ref_clk -period 10.000 -waveform {0.000 5.000} \
    [get_ports {ref_clk}]

# Update to create_generated_clock if driven by a PLL/CLKDIV output pin
create_clock -name lvds_tx_clk_p_d -period 10.000 -waveform {0.000 5.000} \
    [get_nets {u_clk_mmcm_ctrl/lvds_tx_clk_p_d}]

# LVDS RX clock from AT86RF215IQ (set period to actual RX bit/frame clock)
create_clock -name lvds_rx_clk_p -period 10.000 -waveform {0.000 5.000} \
    [get_ports {lvds_rx_clk_p}]

# External SPI slave clock (example: 20 MHz = 50.000 ns)
create_clock -name spi_sclk -period 50.000 -waveform {0.000 25.000} \
    [get_ports {spi_sclk}]

# ------------------------------------------------------------------------------
# 2. Clock Groups & Uncertainty
# ------------------------------------------------------------------------------
set_clock_groups -asynchronous \
    -group {ref_clk lvds_tx_clk_p_d} \
    -group {lvds_rx_clk_p} \
    -group {spi_sclk}

set_clock_uncertainty -setup 0.250 [get_clocks {ref_clk lvds_tx_clk_p_d lvds_rx_clk_p}]
set_clock_uncertainty -hold  0.100 [get_clocks {ref_clk lvds_tx_clk_p_d lvds_rx_clk_p}]
set_clock_uncertainty -setup 0.200 [get_clocks {spi_sclk}]
set_clock_uncertainty -hold  0.100 [get_clocks {spi_sclk}]

# ------------------------------------------------------------------------------
# 3. SPI Slave I/O Constraints
# ------------------------------------------------------------------------------
set_input_delay  -clock spi_sclk -max 3.000 [get_ports {spi_cs_n spi_mosi}]
set_input_delay  -clock spi_sclk -min 0.500 [get_ports {spi_cs_n spi_mosi}]
set_output_delay -clock spi_sclk -max 4.000 [get_ports {spi_miso}]
set_output_delay -clock spi_sclk -min -1.000 [get_ports {spi_miso}]

# ------------------------------------------------------------------------------
# 4. LVDS I/O Constraints (AT86RF215IQ)
# ------------------------------------------------------------------------------
set_input_delay  -clock lvds_rx_clk_p -max 1.500 \
    [get_ports {lvds_rx_i_p lvds_rx_i_n lvds_rx_q_p lvds_rx_q_n lvds_rx_frm}]
set_input_delay  -clock lvds_rx_clk_p -min -0.500 \
    [get_ports {lvds_rx_i_p lvds_rx_i_n lvds_rx_q_p lvds_rx_q_n lvds_rx_frm}]

set_output_delay -clock lvds_tx_clk_p_d -max 1.500 \
    [get_ports {lvds_tx_clk_p lvds_tx_clk_n lvds_tx_i_p lvds_tx_i_n lvds_tx_q_p lvds_tx_q_n lvds_tx_frm}]
set_output_delay -clock lvds_tx_clk_p_d -min -0.500 \
    [get_ports {lvds_tx_clk_p lvds_tx_clk_n lvds_tx_i_p lvds_tx_i_n lvds_tx_q_p lvds_tx_q_n lvds_tx_frm}]

# ------------------------------------------------------------------------------
# 5. Asynchronous Inputs & Baseband / Status Ports
# ------------------------------------------------------------------------------
set_false_path -from [get_ports { \
    ext_rst_n \
    mmcm_pwr_good \
    force_recalib \
    pps_in \
    pps_valid_in \
    tamper_sensors_in[*] \
    zeroize_cmd_in \
    clear_tamper_cmd_in \
}]

set_input_delay  -clock lvds_tx_clk_p_d -max 2.000 \
    [get_ports {tx_data_valid tx_data_bit tx_data_is_ad tx_data_last}]
set_input_delay  -clock lvds_tx_clk_p_d -min 0.500 \
    [get_ports {tx_data_valid tx_data_bit tx_data_is_ad tx_data_last}]

set_output_delay -clock lvds_tx_clk_p_d -max 2.000 \
    [get_ports { \
        tx_data_ready \
        rx_dec_valid \
        rx_dec_bit \
        mmcm_locked \
        timing_locked \
        anti_spoof_alert \
        tdma_locked \
        tdma_error \
        tdma_schedule_start \
        tdma_slot_index[*] \
        tdma_slot_active \
        zeroize_active \
        zeroize_done \
        crypto_enable_n \
        correlator_peak_strobe \
    }]
set_output_delay -clock lvds_tx_clk_p_d -min -0.500 \
    [get_ports { \
        tx_data_ready \
        rx_dec_valid \
        rx_dec_bit \
        mmcm_locked \
        timing_locked \
        anti_spoof_alert \
        tdma_locked \
        tdma_error \
        tdma_schedule_start \
        tdma_slot_index[*] \
        tdma_slot_active \
        zeroize_active \
        zeroize_done \
        crypto_enable_n \
        correlator_peak_strobe \
    }]