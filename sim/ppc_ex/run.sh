#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

VERILATOR="${VERILATOR:-verilator}"
BUILD="${BUILD:-build}"
mkdir -p "$BUILD"

SRCS=(
    ../../rtl/DSPPC604/DSPPC604_pkg.sv
    ../../rtl/DSPPC604/DSPPC604_lzc.sv
    ../../rtl/DSPPC604/DSPPC604_alu.sv
    ../../rtl/DSPPC604/DSPPC604_div.sv
    ../../rtl/DSPPC604/DSPPC604_fpu.sv
    ../../rtl/DSPPC604/DSPPC604_fpscr.sv
    ../../rtl/ppc604/ppc604_alu_rot.sv
    ../../rtl/ppc604/ppc604_div_r4.sv
    ../../rtl/ppc604/ppc604_fpu_wrap.sv
    ../../rtl/ppc604/ppc604_spr_pmu_wb.sv
    ppc_ex_tb.sv
)

"$VERILATOR" --cc --exe --build -j 0 \
    -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-SYMRSVDWORD \
    --top-module ppc_ex_tb \
    -Mdir "$BUILD" -o ppc_ex_tb \
    -CFLAGS "-std=c++17 -O2" \
    "${SRCS[@]}" tb_ppc_ex.cpp

"./$BUILD/ppc_ex_tb"
