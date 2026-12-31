#!/bin/bash
# Build and run the ATAPI CD-ROM bench (tb_atapi.cpp: IBMRS6K7248_atapi driving IBMRS6K7248_scsitgt)
set -e
cd "$(dirname "$0")"
M=../../rtl/machine
verilator --lint-only -Wall $M/IBMRS6K7248_atapi.sv
mkdir -p build
verilator --cc --exe --build -O2 -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
	--top-module atapitb -Mdir build atapitb.sv $M/IBMRS6K7248_atapi.sv $M/IBMRS6K7248_scsitgt.sv tb_atapi.cpp \
	-o atapi_tb > build/build.log 2>&1 || { head -n 80 build/build.log; exit 1; }
./build/atapi_tb
