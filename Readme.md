# TACRadio FPGA Firmware (`TACRadio_top` — Gowin Arora `GW2AR-LV18QN88C8/I7` Port)

## Overview

**TACRadio_top** is the top-level FPGA design targeted to the **Xilinx / AMD Artix-7 (`xc7a35t`)** platform (e.g., `xc7a35ticsg324-1L` or `xc7a35tfgg484-2`). It implements the baseband processing, 1PPS precision timing and flywheel synchronization, TDMA framing, cryptographic zeroization, and LVDS IQ transceiver interface for an **AT86RF215IQ** RF front-end.
![Yosys post synthsis diagram](./TACRadio_top.svg)
## Target Hardware & Toolchain

* **FPGA Device:** Xilinx / AMD Artix-7 `xc7a35t` (Speed Grade `-1` / `-1L` / `-2`)
* **RF Transceiver:** Microchip AT86RF215IQ (LVDS IQ DDR Interface)
* **EDA Toolchain:** Xilinx Vivado Design Suite (Vivado Synthesis, Implementation, and Static Timing Analysis)
* **Constraints File:** `TACRadio_top_xc7a35t.xdc` (Xilinx Design Constraints)

## Artix-7 (`xc7a35t`) Architecture & Primitive Mapping

When targeting Artix-7 instead of Gowin, clock management, global clock routing, and differential I/O primitives map directly to dedicated 7-Series hardware resources:

### 1. Clocking & Reset Management (`clk_mmcm_ctrl`)
* **Clock Generation (`MMCME2_BASE` / `PLLE2_BASE`):** Replaces Gowin clock dividers/PLLs with a dedicated Artix-7 MMCM or PLL to generate clean phase-aligned clocks from `ref_clk` (100 MHz, `10.000 ns`).
* **Global Clock Distribution (`BUFG` / `BUFR`):** Drives `clk_sys_100m` and the LVDS TX clock across low-skew global clock trees (`BUFG`), avoiding fabric-routed clock nets.
* **Lock & Reset Synchronization (`xpm_cdc_async_rst` / `xpm_cdc_single`):** `mmcm_locked` and asynchronous resets (`ext_rst_n`) are synchronized locally into each clock domain using 2–3 stage `ASYNC_REG = TRUE` flip-flop chains to prevent metastability and high-fanout setup violations into `block_interleaver` and the TX datapath.

### 2. Precision Timing & Flywheel Synchronization (`VCODriveFilter`, `DPLLv2`, `pps_dpll_flywheel`)
* **1PPS Discipline:** Locks internal timing to an external 1 pulse-per-second reference (`pps_in`, `pps_valid_in`).
* **Holdover / Flywheel:** Maintains phase and frequency coherence (`timing_locked`) during 1PPS dropout and asserts `anti_spoof_alert` upon timing anomalies.

### 3. AT86RF215IQ LVDS IQ Interface (`lvds_iq_at86rf215`)
* **Differential I/O Buffers (`IBUFDS` / `OBUFDS`):** Instantiates dedicated 7-Series differential input/output buffers in `LVDS_25` (HR bank with `VCCO = 2.5V`) for all `_p`/`_n` pairs (`lvds_tx_clk_p/n`, `lvds_tx_i_p/n`, `lvds_tx_q_p/n`, `lvds_rx_clk_p/n`, `lvds_rx_i_p/n`, `lvds_rx_q_p/n`).
* **DDR Serialization / Deserialization (`ODDR` / `IDDR`):** Uses dedicated IOB `ODDR` (`SAME_EDGE` or `OPPOSITE_EDGE`) and `IDDR` primitives at the pad boundary to eliminate fabric skew and guarantee clean DDR setup/hold windows across PVT corners.

### 4. TDMA MAC, Interleaving & Security
* **TDMA Scheduler:** Manages slot timing and frame synchronization (`tdma_locked`, `tdma_error`, `tdma_schedule_start`, `tdma_slot_index[*]`, `tdma_slot_active`).
* **Baseband Processing (`block_interleaver`):** Maps naturally into Artix-7 36Kb/18Kb Block RAM (`RAMB36E1` / `RAMB18E1`) or distributed LUTRAM.
* **SPI Control Interface (`spi_sclk`, `spi_cs_n`, `spi_mosi`, `spi_miso`):** External 20 MHz (`50.000 ns`) SPI slave interface for configuration and status readout.
* **Tamper & Zeroization:** Monitors physical tamper inputs (`tamper_sensors_in[*]`) and executes cryptographic key zeroization (`zeroize_cmd_in`, `zeroize_active`, `zeroize_done`, `crypto_enable_n`).

## Clock Domains & Vivado XDC Timing Strategy

| Clock Name | Source | Nominal Period / Freq | Vivado Clock Group | XDC Constraint Approach |
| :--- | :--- | :--- | :--- | :--- |
| `ref_clk` | Port `ref_clk` | `10.000 ns` (100 MHz) | Synchronous Group 1 | `create_clock -period 10.000 [get_ports ref_clk]` |
| `lvds_tx_clk` | MMCM `CLKOUT0` | Derived (e.g., 50 / 100 MHz) | Synchronous Group 1 | Auto-derived by MMCM or `create_generated_clock` |
| `lvds_rx_clk_p` | Port `lvds_rx_clk_p` | `15.625 ns` (64 MHz DDR) | Asynchronous Group 2 | `create_clock -period 15.625 [get_ports lvds_rx_clk_p]` |
| `spi_sclk` | Port `spi_sclk` | `50.000 ns` (20 MHz) | Asynchronous Group 3 | `create_clock -period 50.000 [get_ports spi_sclk]` |

### Vivado Timing & PVT Margin Guidelines

1. **Auto-Derived MMCM Clocks:** When using an Artix-7 `MMCME2_BASE` / Clocking Wizard IP, Vivado automatically generates derived clocks on `CLKOUT*` pins—avoid creating duplicate `create_clock` constraints on MMCM outputs.
2. **Asynchronous Clock Groups (`set_clock_groups -asynchronous`):** Isolate `{ref_clk lvds_tx_clk}`, `{lvds_rx_clk_p}`, and `{spi_sclk}`, and ensure every CDC signal uses `ASYNC_REG = TRUE` synchronizer chains or XPM CDC macros.
3. **DDR I/O Constraints:** Constrain both rising and falling edges (`-clock_fall -add_delay`) on `lvds_rx_*` inputs and `lvds_tx_*` outputs, locking `IDDR`/`ODDR` registers into IOBs (`set_property IOB TRUE`).
4. **False Paths on Quasi-Static I/O:** Apply `set_false_path` to asynchronous external inputs (`ext_rst_n`, `pps_in`, `tamper_sensors_in[*]`, etc.) and slow status outputs (`mmcm_locked`, `timing_locked`, `tdma_locked`, `zeroize_*`, `crypto_enable_n`).
5. **PVT Signoff:** Vivado performs multi-corner timing analysis across Slow (max) and Fast (min) process/voltage/temperature corners automatically; verify positive Worst Negative Slack (WNS > 0.5 ns recommended) and Worst Hold Slack (WHS > 0.1 ns) after `route_design`.

## Artix-7 Build & Verification Checklist

* [ ] **Bank Voltage & I/O Standards:** Verify that all LVDS pins are placed on 2.5V HR I/O banks (`IOSTANDARD LVDS_25`) with internal `DIFF_TERM TRUE` enabled on RX pairs.
* [ ] **Replace Fabric Clock Dividers:** Ensure `clk_sys_100m_raw` / `lvds_tx_clk_p_d` uses an `MMCME2` + `BUFG` rather than fabric flip-flop clock routing.
* [ ] **CDC & `ASYNC_REG` Check:** Run `report_cdc` in Vivado and confirm zero unsafe clock domain crossings and `ASYNC_REG = TRUE` on all synchronizer chains.
* [ ] **Post-Route Multi-Corner Timing:** Run `report_timing_summary` across both Slow and Fast corners to verify positive WNS and WHS with margin.
