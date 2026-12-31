# IBMRS6K7248 Release Notes

## 2026-12-31

File: `releases/IBMRS6K7248_20261231.rbf`
Commit: `7ebb5f9e0bb2a6274e61fa98f1cb1d5d2c7067db` (source `4744f0234a71bb564a5a67f4e25a3351c4c2e527`, fitter seed 7)
MD5: `ec525cb23de0cf7d6f249d7d549be152`
SHA-256: `d10b299cf9ad11f11660462a06a2a3a10e435e8514542d02b8c7a0625a85ef2c`

This single bitstream replaces the earlier separate 70 MHz and 90 MHz releases. It defaults to 109.1 MHz with full 4-corner static timing closure across every clock domain and allows live runtime CPU speed switching from the OSD (66.7, 80, 100, 109.1, 120, and 133.3 MHz).

Main changes compared to `releases/IBMRS6K7248_20261109.rbf`:

- Replaced the 6-stage scalar CPU with an 8-stage pipelined PowerPC 604/604e core featuring virtually indexed physically tagged L1 caches, an even/odd banked register file, a radix-4 integer divider, a pipelined IEEE-754 floating-point unit, 128-entry 2-way ITLB and DTLB arrays, hardware breakpoints, trace exceptions, and active performance monitor counters.
- Added switchable processor identity via the Model menu: 7248-100, 7248-120, 7248-133 (604e with 32 KB instruction and data L1 caches and audio enabled), and Power Series 850.
- Decoupled the motherboard peripherals and audio onto a dedicated 60 MHz bus clock driven from a single 1200 MHz PLL VCO, with live counter reconfiguration for glitch-free CPU speed changes and no HDMI drop.
- Added a 128 KB 4-way write-back snooping L2 cache on-chip and moved system memory and ROM to HPS DDR3 (up to 192 MB RAM, no external SDRAM board required).
- Fixed IDE hard disk, ATAPI CD-ROM, and Power Series 850 interrupt/taskfile handling for reliable OS/2 Warp PowerPC booting.
- Fixed an instruction-cache word-parity selection bug across ITLB misses and 604e 4 KB virtual synonym lookups.
- Added an unconditional L1I-miss to L1D clean-push snoop with redirect guard so dirty code written into write-back L1D without per-line flush (such as firmware loaders and OS/2 Stage-2) stays coherent in both 16 KB 604 and 32 KB 604e modes.
- Trimmed ALM usage across both the CPU and 60 MHz peripherals so the full design fits at 90.6% ALMs with zero dropped M10K blocks and zero MLABs.

4-corner TimeQuest STA summary (seed 7, design-wide Setup WNS +0.099 ns, Hold WNS +0.107 ns, 0.000 ns Setup, Hold, Recovery, Removal, and MPW TNS across every clock domain):

| Clock Domain | Target MHz | Slow 100C Fmax | Slow -40C Fmax | Worst Setup Slack |
| --- | ---: | ---: | ---: | ---: |
| clk_cpu | 109.09 | 110.29 MHz | 111.76 MHz | +0.099 ns |
| clk_bus | 60.00 | 69.06 MHz | 68.23 MHz | — |
| clk_mem | 100.00 | 108.23 MHz | 108.08 MHz | — |
| pll_hdmi | 148.54 | 161.52 MHz | 156.40 MHz | +0.338 ns |

Cyclone V resource utilization: 37,955 / 41,910 ALMs (90.6%), 47,348 registers, 483 / 553 M10K blocks (87.3%), 46 / 112 DSP blocks (41.1%), 0 MLAB bits, 60.0% peak interconnect.
