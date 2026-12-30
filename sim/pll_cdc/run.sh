#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"

# Strict -Wall lint on each owned SV module (zero warnings)
verilator --lint-only -Wall --top-module IBMRS6K7248_pll_ctrl \
	../../rtl/IBMRS6K7248_pll_ctrl.sv
verilator --lint-only -Wall --top-module IBMRS6K7248_bus_cdc \
	../../rtl/machine/IBMRS6K7248_bus_cdc.sv

# Compile and run combined PLL controller (+ real sys/pll_cfg) & bus CDC testbench.
# sys/pll_cfg/*.v is vendor-generated Verilog-2001 so vendor-file warnings are scoped via waiver below.
verilator --cc --exe --build -j 0 -Wall \
	--top-module pll_cdc_tb \
	-Mdir build \
	-Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-BLKSEQ -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	-Wno-SYNCASYNCNET -Wno-DECLFILENAME -Wno-INITIALDLY -Wno-PROCASSINIT \
	-Wno-DEFPARAM -Wno-PINMISSING -Wno-TIMESCALEMOD -Wno-GENUNNAMED \
	-Wno-UNDRIVEN -Wno-COMBDLY \
	pll_cdc_tb.sv \
	../../rtl/IBMRS6K7248_pll_ctrl.sv \
	../../rtl/machine/IBMRS6K7248_bus_cdc.sv \
	../../sys/pll_cfg/pll_cfg.v \
	../../sys/pll_cfg/altera_pll_reconfig_top.v \
	../../sys/pll_cfg/altera_pll_reconfig_core.v \
	tb_pll_cdc.cpp \
	-o pll_cdc_tb

./build/pll_cdc_tb
