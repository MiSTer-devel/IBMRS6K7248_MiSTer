#!/bin/bash
# Build and run the IDE hard disk, Fire Coral, and Power Series 850 machine-wiring bench
set -e
cd "$(dirname "$0")"
M=../../rtl/machine
verilator --lint-only -Wall $M/IBMRS6K7248_idehd.sv
verilator --lint-only -Wall $M/IBMRS6K7248_atapi.sv
verilator --lint-only -Wall $M/IBMRS6K7248_firecoral.sv
MACH_DEPS="$M/IBMRS6K7248_uart.sv $M/IBMRS6K7248_sio.sv $M/IBMRS6K7248_fdc.sv $M/IBMRS6K7248_pic.sv \
	$M/IBMRS6K7248_pit.sv $M/IBMRS6K7248_rtc.sv $M/IBMRS6K7248_eeprom.sv $M/IBMRS6K7248_kbc.sv \
	$M/IBMRS6K7248_dma.sv $M/IBMRS6K7248_mpc105.sv $M/IBMRS6K7248_firecoral.sv $M/IBMRS6K7248_s3ge.sv \
	$M/IBMRS6K7248_s3.sv $M/IBMRS6K7248_ncr810.sv $M/IBMRS6K7248_scsitgt.sv $M/IBMRS6K7248_atapi.sv \
	$M/IBMRS6K7248_idehd.sv $M/IBMRS6K7248_machine.sv"
mkdir -p build
verilator --cc --exe --build -O2 -DIBMRS6K7248_ATAPI=1 -DIBMRS6K7248_LITE=1 \
	-Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-SYMRSVDWORD -Wno-PROCASSINIT -Wno-MULTIDRIVEN \
	--top-module idehdtb -Mdir build idehdtb.sv $MACH_DEPS tb_idehd.cpp \
	-o idehd_tb > build/build.log 2>&1 || { head -n 80 build/build.log; exit 1; }
./build/idehd_tb
