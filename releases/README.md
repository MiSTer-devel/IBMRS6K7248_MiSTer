# IBMRS6K7248 Release Notes

## 2026-12-31

File: `releases/IBMRS6K7248_20261231.rbf`
Commit: `44eff99c56aaae1861efb277210453588bbd58ef` (source `f77fb7a1f7ea4c82ea96de101929f960ed3dc8c6`, fitter seed 6)
MD5: `3c8a223ecfd6e661f3453e7fd7d7468c`
SHA-256: `6a72863c42dfd0961c22312d66aaa28895824d9244e9fc8ac004d7d4ff1d5aed`

This single bitstream replaces the earlier separate 70 MHz and 90 MHz releases. It defaults to 109.1 MHz with full 4-corner static timing closure across every clock domain and allows live runtime CPU speed switching from the OSD (66.7, 80, 100, 109.1, 120, and 133.3 MHz).

Main changes compared to `releases/IBMRS6K7248_20261109.rbf`:

- Replaced the 6-stage scalar CPU with an 8-stage pipelined PowerPC 604/604e core featuring virtually indexed physically tagged L1 caches, an even/odd banked register file, a radix-4 integer divider, a pipelined IEEE-754 floating-point unit, 128-entry 2-way ITLB and DTLB arrays, hardware breakpoints, trace exceptions, and active performance monitor counters.
- Added switchable processor identity via the Model menu: 7248-100, 7248-120, 7248-133 (604e with 32 KB instruction and data L1 caches and audio enabled), and Power Series 850.
- Decoupled the motherboard peripherals and audio onto a dedicated 60 MHz bus clock driven from a single 1200 MHz PLL VCO, with live counter reconfiguration for glitch-free CPU speed changes and no HDMI drop.
- Added a 128 KB 4-way write-back snooping L2 cache on-chip and moved system memory and ROM to HPS DDR3 (up to 192 MB RAM, no external SDRAM board required).
- Fixed IDE hard disk, ATAPI CD-ROM, and Power Series 850 interrupt/taskfile handling for reliable OS/2 Warp PowerPC booting.
- Fixed an instruction-cache word-parity selection bug across ITLB misses and 604e 4 KB virtual synonym lookups.
- Trimmed ALM usage across both the CPU and 60 MHz peripherals so the full design fits at 91.2% ALMs with zero dropped M10K blocks and zero MLABs.

4-corner TimeQuest STA summary (seed 6, 0.000 ns Setup, Hold, Recovery, Removal, and MPW TNS across every clock domain):

| Clock Domain | Target MHz | Slow 100C Fmax | Slow -40C Fmax | Worst Setup Slack | Worst Hold Slack |
| --- | ---: | ---: | ---: | ---: | ---: |
| clk_cpu | 109.09 | 110.56 MHz | 113.15 MHz | +0.121 ns | +0.148 ns |
| clk_bus | 60.00 | 66.74 MHz | 65.20 MHz | +1.328 ns | +0.118 ns |
| clk_mem | 100.00 | 109.29 MHz | 106.30 MHz | +0.593 ns | +0.120 ns |
| pll_hdmi | 148.54 | 155.04 MHz | 152.42 MHz | +0.171 ns | +0.119 ns |

Cyclone V resource utilization: 38,224 / 41,910 ALMs (91.2%), 47,818 registers, 483 / 553 M10K blocks (87.3%), 46 / 112 DSP blocks (41.1%), 0 MLAB bits, 70.0% peak interconnect.
