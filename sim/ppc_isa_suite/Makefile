CLANG   ?= clang
OBJCOPY ?= llvm-objcopy
PYTHON  ?= python3

# 512 KB bare-metal ROM images mapped at 0xFFF00000
ASFLAGS := --target=powerpc-unknown-linux-gnu -mcpu=604 -c

all: ppc604_base_isa.rom ppc604_sup_full.rom

ppc604_base_isa.o: ppc604_base_isa.S ppc604_common.inc
	$(CLANG) $(ASFLAGS) -o $@ $<

ppc604_base_isa.rom: ppc604_base_isa.o
	$(OBJCOPY) -O binary -j .text $< ppc604_base_isa.bin
	$(PYTHON) -I -c "b=open('ppc604_base_isa.bin','rb').read(); assert len(b) <= 0x80000, len(b); open('$@','wb').write(b + b'\xff'*(0x80000-len(b)))"

ppc604_sup_full.o: ppc604_sup_full.S ppc604_common.inc
	$(CLANG) $(ASFLAGS) -o $@ $<

ppc604_sup_full.rom: ppc604_sup_full.o
	$(OBJCOPY) -O binary -j .text $< ppc604_sup_full.bin
	$(PYTHON) -I -c "b=open('ppc604_sup_full.bin','rb').read(); assert len(b) <= 0x80000, len(b); open('$@','wb').write(b + b'\xff'*(0x80000-len(b)))"

clean:
	rm -f *.o *.elf *.bin *.rom *.log com1_*.txt

.PHONY: all clean
