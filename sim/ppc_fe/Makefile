VERILATOR ?= verilator
BUILD     ?= build

HERE      := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
ROOT      := $(abspath $(HERE)/../..)

RTL_SRCS  := \
	$(ROOT)/rtl/DSPPC604/DSPPC604_pkg.sv \
	$(ROOT)/rtl/DSPPC604/DSPPC604_decode.sv \
	$(ROOT)/rtl/DSPPC604/DSPPC604_seq.sv \
	$(ROOT)/rtl/ppc604/ppc604_pkg.sv \
	$(ROOT)/rtl/ppc604/ppc604_if_vipt.sv \
	$(ROOT)/rtl/ppc604/ppc604_id_rf.sv \
	$(HERE)/ppc_fe_tb.sv

VFLAGS    := --cc --exe --build -j 4 -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL \
             --top-module ppc_fe_tb --Mdir $(BUILD) -CFLAGS "-O2 -std=c++17"

all: $(BUILD)/Vppc_fe_tb

$(BUILD)/Vppc_fe_tb: $(RTL_SRCS) $(HERE)/tb_ppc_fe.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) $(HERE)/tb_ppc_fe.cpp

test: $(BUILD)/Vppc_fe_tb
	./$(BUILD)/Vppc_fe_tb

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
