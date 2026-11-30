# ==============================================================================
# Gowin Timing Constraints (.sdc) - TACRadio_top
# Target Device: GW2AR-LV18QN88C8/I7
# ==============================================================================

# ------------------------------------------------------------------------------
# 1. Primary & Derived Clocks
# ------------------------------------------------------------------------------
create_clock -name ref_clk -period 10.000 -waveform {0.000 5.000} \
    [get_ports {ref_clk}]

# Derived system / LVDS TX clock (verify -divide_by N and exact source pin/net
# in Gowin Timing Constraints Editor; clk_sys_100m_raw divides ref_clk in RTL)
create_generated_clock -name lvds_tx_clk_p_d \
    -source [get_ports {ref_clk}] \
    -divide_by 2 \
    [get_nets {u_clk_mmcm_ctrl/lvds_tx_clk_p_d}]

# LVDS RX clock from AT86RF215IQ (64 MHz DDR = 15.625 ns period; adjust if different)
create_clock -name lvds_rx_clk_p -period 15.625 -waveform {0.000 7.812} \
    [get_ports {lvds_rx_clk_p}]

# External SPI slave clock (20 MHz = 50.000 ns)
create_clock -name spi_sclk -period 50.000 -waveform {0.000 25.000} \
    [get_ports {spi_sclk}]

# ------------------------------------------------------------------------------
# 2. Clock Groups & Uncertainty (Safer PVT Margin)
# ------------------------------------------------------------------------------
# ref_clk and lvds_tx_clk_p_d share a synchronous generated relationship
set_clock_groups -asynchronous \
    -group {ref_clk lvds_tx_clk_p_d} \
    -group {lvds_rx_clk_p} \
    -group {spi_sclk}

# Increased setup/hold uncertainty for process, voltage, and temperature headroom
set_clock_uncertainty -setup 0.450 [get_clocks {ref_clk lvds_tx_clk_p_d}]
set_clock_uncertainty -hold  0.150 [get_clocks {ref_clk lvds_tx_clk_p_d}]

set_clock_uncertainty -setup 0.400 [get_clocks {lvds_rx_clk_p}]
set_clock_uncertainty -hold  0.150 [get_clocks {lvds_rx_clk_p}]

set_clock_uncertainty -setup 0.300 [get_clocks {spi_sclk}]
set_clock_uncertainty -hold  0.120 [get_clocks {spi_sclk}]

# ------------------------------------------------------------------------------
# 3. SPI Slave I/O Constraints
# ------------------------------------------------------------------------------
set_input_delay  -clock spi_sclk -max 3.000 [get_ports {spi_cs_n spi_mosi}]
set_input_delay  -clock spi_sclk -min 0.500 [get_ports {spi_cs_n spi_mosi}]
set_output_delay -clock spi_sclk -max 4.000 [get_ports {spi_miso}]
set_output_delay -clock spi_sclk -min -1.000 [get_ports {spi_miso}]

# ------------------------------------------------------------------------------
# 4. LVDS I/O Constraints (AT86RF215IQ - DDR Rising & Falling Edges)
# ------------------------------------------------------------------------------
# RX DDR inputs sampled on both edges of lvds_rx_clk_p
set_input_delay  -clock lvds_rx_clk_p -max 1.500 \
    [get_ports {lvds_rx_i_p lvds_rx_i_n lvds_rx_q_p lvds_rx_q_n lvds_rx_frm}]
set_input_delay  -clock lvds_rx_clk_p -min -0.500 \
    [get_ports {lvds_rx_i_p lvds_rx_i_n lvds_rx_q_p lvds_rx_q_n lvds_rx_frm}]
set_input_delay  -clock lvds_rx_clk_p -clock_fall -max 1.500 -add_delay \
    [get_ports {lvds_rx_i_p lvds_rx_i_n lvds_rx_q_p lvds_rx_q_n lvds_rx_frm}]
set_input_delay  -clock lvds_rx_clk_p -clock_fall -min -0.500 -add_delay \
    [get_ports {lvds_rx_i_p lvds_rx_i_n lvds_rx_q_p lvds_rx_q_n lvds_rx_frm}]

# TX DDR outputs launched relative to lvds_tx_clk_p_d
set_output_delay -clock lvds_tx_clk_p_d -max 1.500 \
    [get_ports {lvds_tx_clk_p lvds_tx_clk_n lvds_tx_i_p lvds_tx_i_n lvds_tx_q_p lvds_tx_q_n lvds_tx_frm}]
set_output_delay -clock lvds_tx_clk_p_d -min -0.500 \
    [get_ports {lvds_tx_clk_p lvds_tx_clk_n lvds_tx_i_p lvds_tx_i_n lvds_tx_q_p lvds_tx_q_n lvds_tx_frm}]
set_output_delay -clock lvds_tx_clk_p_d -clock_fall -max 1.500 -add_delay \
    [get_ports {lvds_tx_clk_p lvds_tx_clk_n lvds_tx_i_p lvds_tx_i_n lvds_tx_q_p lvds_tx_q_n lvds_tx_frm}]
set_output_delay -clock lvds_tx_clk_p_d -clock_fall -min -0.500 -add_delay \
    [get_ports {lvds_tx_clk_p lvds_tx_clk_n lvds_tx_i_p lvds_tx_i_n lvds_tx_q_p lvds_tx_q_n lvds_tx_frm}]

# ------------------------------------------------------------------------------
# 5. Synchronous Baseband Data Ports (Domain-Separated)
# ------------------------------------------------------------------------------
# TX baseband payload inputs (clocked in lvds_tx_clk_p_d domain)
set_input_delay  -clock lvds_tx_clk_p_d -max 2.000 \
    [get_ports {tx_data_valid tx_data_bit tx_data_is_ad tx_data_last}]
set_input_delay  -clock lvds_tx_clk_p_d -min 0.500 \
    [get_ports {tx_data_valid tx_data_bit tx_data_is_ad tx_data_last}]

set_output_delay -clock lvds_tx_clk_p_d -max 2.000 [get_ports {tx_data_ready}]
set_output_delay -clock lvds_tx_clk_p_d -min -0.500 [get_ports {tx_data_ready}]

# RX decoded baseband outputs (re-homed to lvds_rx_clk_p if not CDC-crossed to TX domain)
set_output_delay -clock lvds_rx_clk_p -max 2.000 \
    [get_ports {rx_dec_valid rx_dec_bit correlator_peak_strobe}]
set_output_delay -clock lvds_rx_clk_p -min -0.500 \
    [get_ports {rx_dec_valid rx_dec_bit correlator_peak_strobe}]

# ------------------------------------------------------------------------------
# 6. Asynchronous Inputs & Quasi-Static Status / Control Outputs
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

# Quasi-static lock, alarm, TDMA status, and zeroize flags (no single-cycle TX setup pressure)
set_false_path -to [get_ports { \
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
}]
