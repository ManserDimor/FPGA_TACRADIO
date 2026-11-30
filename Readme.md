# TACRadio FPGA Firmware (`TACRadio_top`)

## Overview
**TACRadio_top** is the top-level FPGA design targeting the **Gowin GW2AR-LV18QN88C8/I7** device. It implements the baseband, timing synchronization, TDMA framing, and LVDS IQ transceiver interface for an **AT86RF215IQ** RF front-end.

---

## Target Hardware & Toolchain
* **FPGA Device:** Gowin `GW2AR-LV18QN88C8/I7`
* **RF Transceiver:** Microchip AT86RF215IQ (LVDS IQ DDR Interface)
* **EDA Toolchain:** Gowin EDA (GowinSynthesis & Gowin Place-and-Route / Timing Analyzer)
* **Constraints File:** `TACRadio_top.sdc`

---

## System Architecture & Key Modules

### 1. Clocking & Reset Management (`clk_mmcm_ctrl`)
* **Primary Reference (`ref_clk`):** 100 MHz (`10.000 ns` period) master clock input.
* **Derived System / LVDS TX Clock (`clk_sys_100m` / `lvds_tx_clk_p_d`):** Generated from `ref_clk` via clock division and global clock buffering (`CLKBUF`).
* **Lock & Reset Handling:** `mmcm_locked` and reset signals are treated as quasi-static control flags and must be locally synchronized (2–3 flip-flop chains) inside each destination clock domain to avoid cross-domain single-cycle setup bottlenecks and high-fanout routing congestion.

### 2. Precision Timing & Flywheel Synchronization (`VCODriveFilter`, `DPLLv2`, `pps_dpll_flywheel`)
* **1PPS Discipline:** Locks internal timing to an external 1 pulse-per-second reference (`pps_in`, `pps_valid_in`).
* **Holdover / Flywheel:** Maintains phase and frequency coherence (`timing_locked`) during 1PPS dropout and monitors for timing anomalies (`anti_spoof_alert`).

### 3. AT86RF215IQ LVDS IQ Interface (`lvds_iq_at86rf215`)
* **Transmit Path (`lvds_tx_*`):** Serializes baseband I/Q samples (`tx_data_bit`, `tx_data_valid`, `tx_data_is_ad`, `tx_data_last`) into DDR differential LVDS streams (`lvds_tx_i_p/n`, `lvds_tx_q_p/n`, `lvds_tx_frm`) accompanied by a source-synchronous clock (`lvds_tx_clk_p/n`).
* **Receive Path (`lvds_rx_*`):** Captures incoming DDR LVDS I/Q frames from the AT86RF215IQ on `lvds_rx_clk_p` and reconstructs parallel I/Q samples for downstream demodulation and correlation (`correlator_peak_strobe`, `rx_dec_valid`, `rx_dec_bit`).

### 4. TDMA MAC, Interleaving & Security
* **TDMA Scheduler:** Manages slot timing and frame synchronization (`tdma_locked`, `tdma_error`, `tdma_schedule_start`, `tdma_slot_index[*]`, `tdma_slot_active`).
* **Baseband Processing (`block_interleaver`):** Interleaves/de-interleaves baseband frames for channel robustness.
* **SPI Control Interface (`spi_sclk`, `spi_cs_n`, `spi_mosi`, `spi_miso`):** External 20 MHz (`50.000 ns`) SPI slave interface for configuration and status readout.
* **Tamper & Zeroization:** Monitors physical tamper inputs (`tamper_sensors_in[*]`) and executes cryptographic key zeroization (`zeroize_cmd_in`, `zeroize_active`, `zeroize_done`, `crypto_enable_n`).

---

## Clock Domains & Timing Constraints (`TACRadio_top.sdc`)

| Clock Name | Source | Nominal Period / Freq | Clock Group | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `ref_clk` | Port `ref_clk` | `10.000 ns` (100 MHz) | Synchronous Group 1 | Primary reference input |
| `lvds_tx_clk_p_d` | Net `u_clk_mmcm_ctrl/lvds_tx_clk_p_d` | Derived (`-divide_by 2`) | Synchronous Group 1 | Defined via `create_generated_clock` |
| `lvds_rx_clk_p` | Port `lvds_rx_clk_p` | `15.625 ns` (64 MHz DDR) | Asynchronous Group 2 | Source-synchronous RX clock from RFIC |
| `spi_sclk` | Port `spi_sclk` | `50.000 ns` (20 MHz) | Asynchronous Group 3 | External SPI host clock |

### Timing & PVT Margin Guidelines
1. **Generated Clocks:** Derived clocks sharing a deterministic phase/frequency relationship with `ref_clk` are constrained with `create_generated_clock` rather than independent `create_clock` statements.
2. **Clock Domain Crossing (CDC):** `ref_clk`/`lvds_tx_clk_p_d`, `lvds_rx_clk_p`, and `spi_sclk` are separated via `set_clock_groups -asynchronous`. All signals crossing between these domains require proper RTL synchronizers or asynchronous FIFOs.
3. **DDR I/O Timing:** Both rising and falling clock edges (`-clock_fall -add_delay`) are constrained on the AT86RF215IQ LVDS TX and RX buses.
4. **Quasi-Static Status & Asynchronous Inputs:** Asynchronous external triggers (`ext_rst_n`, `pps_in`, `tamper_sensors_in[*]`, etc.) and slow status outputs (`mmcm_locked`, `timing_locked`, `tdma_locked`, `zeroize_*`, etc.) are excluded from tight single-cycle setup checks via `set_false_path` to prevent routing congestion on critical datapaths.
5. **PVT Headroom:** Setup uncertainty is budgeted at `0.400–0.450 ns` and hold uncertainty at `0.150 ns` on high-speed domains to ensure reliable timing closure across process, voltage, and temperature variations.

---

## Build & Verification Checklist
- [ ] **Synthesize in Gowin EDA:** Confirm zero unresolved net/pin warnings when loading `TACRadio_top.sdc`.
- [ ] **Verify Generated Clock Ratio:** Check `u_clk_mmcm_ctrl/lvds_tx_clk_p_d` in the Gowin Timing Constraints Editor to confirm the exact `-divide_by` factor matches RTL.
- [ ] **Audit Reset & Lock Fanout:** Ensure `clk_sys_100m_raw` / `lvds_tx_clk_p_d` has no combinational self-reset loops and that `mmcm_locked` is locally synchronized before high-fanout blocks (`block_interleaver`).
- [ ] **Check Post-Route Timing Report:** Verify positive Worst Negative Slack (WNS) and Total Negative Slack (TNS) across both setup and hold corners.
