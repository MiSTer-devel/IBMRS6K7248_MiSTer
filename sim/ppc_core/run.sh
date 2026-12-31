#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SUITE="$HERE/../ppc_isa_suite"

make -C "$SUITE" all
make -C "$HERE" lint
make -C "$HERE" all

"$HERE/obj_dir/Vppc604_core" \
	--base-rom "$SUITE/ppc604_base_isa.rom" \
	--sup-rom "$SUITE/ppc604_sup_full.rom" \
	"$@"
