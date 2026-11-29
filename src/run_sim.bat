@echo off
setlocal enabledelayedexpansion

:: Usage:
::   run_sim.bat [both^|iverilog^|verilator] [--fast] [--trace]
:: Examples:
::   run_sim.bat both --fast
::   run_sim.bat iverilog --trace
::   run_sim.bat verilator --fast --trace

set "SIM_TARGET=both"
set "FAST_MODE=0"
set "TRACE_MODE=0"

:parse_args
if "%~1"=="" goto parse_done
if /I "%~1"=="both"      ( set "SIM_TARGET=both"      & shift & goto parse_args )
if /I "%~1"=="iverilog"  ( set "SIM_TARGET=iverilog"  & shift & goto parse_args )
if /I "%~1"=="verilator" ( set "SIM_TARGET=verilator" & shift & goto parse_args )
if /I "%~1"=="--fast"    ( set "FAST_MODE=1"          & shift & goto parse_args )
if /I "%~1"=="--trace"   ( set "TRACE_MODE=1"         & shift & goto parse_args )
if /I "%~1"=="-h"        goto usage
if /I "%~1"=="--help"    goto usage
echo Unknown argument: %~1
goto usage

:usage
echo Usage:
echo   run_sim.bat [both^|iverilog^|verilator] [--fast] [--trace]
echo Examples:
echo   run_sim.bat both --fast
echo   run_sim.bat iverilog --trace
echo   run_sim.bat verilator --fast --trace
exit /b 0

:parse_done

set "TB_FILE=tb_TACRadio_top_vcd.v"
:: set "TB_FILE=tb_TACRadio_top.v"
set "TOP_MODULE=tb_TACRadio_top"
set "BUILD_DIR=sim_build"

set "RTL_FILES=TACRadio_top.v acorn_128v2_core.v block_interleaver.v clk_mmcm_ctrl.v conv_encoder_k7_r12.v DPLLv2.v dsss_spreader.v lvds_iq_at86rf215.v matched_filter_16tap.v oqpsk_demodulator.v oqpsk_modulator.v pps_dpll_flywheel.v rake_2finger_despreader.v reg_file.v spi_reg_map_top.v spi_slave.v tamper_zeroize_ctrl.v tdma_burst_formatter_deframer.v tdma_scheduler.v transec_acorn_wrapper.v VCODriveFilter.v viterbi.v"

for %%F in (%TB_FILE% %RTL_FILES%) do (
    if not exist "%%F" (
        echo [ERROR] Missing source file: %%F 1>&2
        exit /b 1
    )
)

if not exist "%BUILD_DIR%" mkdir "%BUILD_DIR%"

if /I "%SIM_TARGET%"=="iverilog" (
    call :run_iverilog
    if errorlevel 1 exit /b 1
    goto end
)
if /I "%SIM_TARGET%"=="verilator" (
    call :run_verilator
    if errorlevel 1 exit /b 1
    goto end
)
if /I "%SIM_TARGET%"=="both" (
    call :run_iverilog
    if errorlevel 1 exit /b 1
    call :run_verilator
    if errorlevel 1 exit /b 1
    goto end
)

:end
echo === Simulation script completed cleanly ===
exit /b 0

:run_iverilog
echo === [Icarus Verilog] Compiling ^& running %TB_FILE% ===
set "IV_FLAGS=-g2012 -Wall -s %TOP_MODULE% -o %BUILD_DIR%\sim_iverilog.vvp"
if "%FAST_MODE%"=="1" set "IV_FLAGS=!IV_FLAGS! -P%TOP_MODULE%.dut.VITERBI_MAXLEN=256 -P%TOP_MODULE%.dut.NUM_REGS=64"
if "%TRACE_MODE%"=="1" set "IV_FLAGS=!IV_FLAGS! -DENABLE_VCD"
iverilog !IV_FLAGS! %TB_FILE% %RTL_FILES%
if errorlevel 1 exit /b 1
vvp %BUILD_DIR%\sim_iverilog.vvp
if errorlevel 1 exit /b 1
exit /b 0

:run_verilator
echo === [Verilator] Building ^& running %TB_FILE% ===
if not defined VERILATOR_ROOT set "VERILATOR_ROOT=C:\oss-cad-suite-20260404\share\verilator"
set "V_FLAGS=--binary --timing --top-module %TOP_MODULE% --Mdir %BUILD_DIR%\obj_vsim --prefix Vsim -j 0 -Wno-fatal --timescale 1ns/1ps"
if "%FAST_MODE%"=="1" set "V_FLAGS=!V_FLAGS! -GVITERBI_MAXLEN=256 -GNUM_REGS=64"
if "%TRACE_MODE%"=="1" set "V_FLAGS=!V_FLAGS! --trace-vcd -DENABLE_VCD"
verilator_bin !V_FLAGS! %TB_FILE% %RTL_FILES%
if errorlevel 1 exit /b 1
if exist "%BUILD_DIR%\obj_vsim\Vsim.exe" (
    call "%BUILD_DIR%\obj_vsim\Vsim.exe"
) else (
    call "%BUILD_DIR%\obj_vsim\Vsim"
)
if errorlevel 1 exit /b 1
exit /b 0
