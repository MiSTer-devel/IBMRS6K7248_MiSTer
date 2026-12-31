#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SIM_BIN="${SIM_BIN:-$HERE/../build/machine_tb}"
RUN_SUP=0
if [[ "${1:-}" == "--all" ]]; then
    RUN_SUP=1
fi

make -C "$HERE" all

if [[ ! -x "$SIM_BIN" ]]; then
    echo "ERROR: machine_tb binary not found at $SIM_BIN" >&2
    exit 2
fi

run_rom() {
    local name="$1"
    local expect="$2"
    local cycles="${3:-2000000}"
    local log="$HERE/${name}.log"
    echo "=== Running ${name}.rom (cycles=${cycles}) ==="
    "$SIM_BIN" --rom "$HERE/${name}.rom" --ram 8 --cycles "$cycles" --stall 100000 > "$log" 2>&1
    cat "$log"
    if grep -q "COM1| FAIL" "$log"; then
        echo "RESULT ${name}: FAIL" >&2
        return 1
    fi
    if ! grep -q "$expect" "$log"; then
        echo "RESULT ${name}: MISSING '$expect'" >&2
        return 1
    fi
    echo "RESULT ${name}: PASS"
}

run_rom ppc604_base_isa "BASE_ISA PASS" 2000000
if [[ "$RUN_SUP" -eq 1 ]]; then
    run_rom ppc604_sup_full "SUP_FULL PASS" 2000000
fi
