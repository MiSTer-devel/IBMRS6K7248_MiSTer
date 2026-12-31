#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"

VERILATOR="${VERILATOR:-verilator}"
EXTRA_SV=()
EXTRA_DEF=()

if [ -n "${QNEXT_SIM_MODELS:-}" ] && [ -f "${QNEXT_SIM_MODELS}/qnext_mister_bfms.sv" ]; then
	EXTRA_SV+=("${QNEXT_SIM_MODELS}/qnext_mister_bfms.sv")
	EXTRA_DEF+=("+define+USE_QNEXT_BFMS" "-I${QNEXT_SIM_MODELS}")
fi

for SLOG2 in 8 10 11; do
	MDIR="obj_dir_s${SLOG2}"
	rm -rf "$MDIR"
	"$VERILATOR" --cc --exe -Wall \
		--top-module l2_ddr3_tb \
		-GSETS_LOG2="$SLOG2" \
		"${EXTRA_DEF[@]}" \
		-CFLAGS "-std=c++17 -O2 -DTB_SETS_LOG2=${SLOG2}" \
		-Mdir "$MDIR" -o "l2_ddr3_tb_s${SLOG2}" \
		../../rtl/machine/IBMRS6K7248_ddrarb.sv \
		../../rtl/machine/IBMRS6K7248_l2cache.sv \
		"${EXTRA_SV[@]}" \
		l2_ddr3_tb.sv \
		tb_l2_ddr3.cpp
	make -s -C "$MDIR" -f Vl2_ddr3_tb.mk -j "${JOBS:-4}"
	"./$MDIR/l2_ddr3_tb_s${SLOG2}"
	rm -rf "$MDIR"
done
