VERILATOR ?= verilator
OBJ_DIR   ?= obj_dir
BIN       := $(OBJ_DIR)/Vppc604_core

ROOT      := ../..
RTL_DSP   := $(ROOT)/rtl/DSPPC604
RTL_PPC   := $(ROOT)/rtl/ppc604

SV_SRCS := \
	$(RTL_DSP)/DSPPC604_pkg.sv \
	$(RTL_DSP)/DSPPC604_decode.sv \
	$(RTL_DSP)/DSPPC604_seq.sv \
	$(RTL_DSP)/DSPPC604_mul.sv \
	$(RTL_DSP)/DSPPC604_lzc.sv \
	$(RTL_DSP)/DSPPC604_fpscr.sv \
	$(RTL_DSP)/DSPPC604_perf.sv \
	$(RTL_PPC)/ppc604_pkg.sv \
	$(RTL_PPC)/ppc604_if_vipt.sv \
	$(RTL_PPC)/ppc604_id_rf.sv \
	$(RTL_PPC)/ppc604_alu_rot.sv \
	$(RTL_PPC)/ppc604_div_r4.sv \
	$(RTL_PPC)/ppc604_fpu_wrap.sv \
	$(RTL_PPC)/ppc604_mmu.sv \
	$(RTL_PPC)/ppc604_dcache_vipt.sv \
	$(RTL_PPC)/ppc604_spr_pmu_wb.sv \
	$(RTL_PPC)/ppc604_core.sv

WARN := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM

all: $(BIN)

lint:
	$(VERILATOR) --lint-only $(WARN) --top-module ppc604_core $(SV_SRCS)

$(BIN): $(SV_SRCS) tb_ppc_core.cpp Makefile
	$(VERILATOR) --cc --exe --build -j 0 $(WARN) \
		--top-module ppc604_core \
		-GPERF=1 -GLE_MODE=1 \
		--Mdir $(OBJ_DIR) \
		-CFLAGS "-O2 -std=c++17" \
		$(SV_SRCS) tb_ppc_core.cpp

clean:
	rm -rf $(OBJ_DIR) *.log *.vcd *.fst

.PHONY: all lint clean
