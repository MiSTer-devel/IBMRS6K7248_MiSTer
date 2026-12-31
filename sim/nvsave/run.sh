#!/bin/bash
# build and run the NVRAM keeper's bench (tb_nvsave.cpp) with Verilator, in sim/nvsave/build
set -e
cd "$(dirname "$0")"
verilator --cc --exe --build -O2 \
	-Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-SYMRSVDWORD -Wno-PROCASSINIT -Wno-MULTIDRIVEN \
	--top-module nvtb -Mdir build nvtb.sv ../../rtl/IBMRS6K7248_nvsave.sv ../../rtl/machine/IBMRS6K7248_rtc.sv \
	tb_nvsave.cpp -o nvsave_tb > build.log 2>&1 || { head -n 50 build.log; exit 1; }
./build/nvsave_tb
