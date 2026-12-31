# IBMRS6K7248 Release Notes

## 2026-12-31

File: `releases/IBMRS6K7248_20261231.rbf`
Commit: `7238971b8424f72694a87a34bb4c0d4cc93b9a24` (source `d98964353b87b6cb6ce10b166faafa5e955f3548`, fitter seed 8)
MD5: `dc271c98365bf7fca4c71c98da7bb8a6`
SHA-256: `a7702bdad987e8dceed71bde9c1c7ca1af1d282819803a3033441a09803efae2`

This single bitstream replaces the earlier separate 70 MHz and 90 MHz releases. It defaults to 109.1 MHz with full 4-corner static timing closure across every clock domain and allows live runtime CPU speed switching from the OSD (66.7, 80, 100, 109.1, 120, and 133.3 MHz).

Main changes compared to `releases/IBMRS6K7248_20261109.rbf`:

- Replaced the 6-stage scalar CPU with an 8-stage pipelined PowerPC 604/604e core featuring virtually indexed physically tagged L1 caches, an even/odd banked register file, a radix-4 integer divider, a pipelined IEEE-754 floating-point unit, 128-entry 2-way ITLB and DTLB arrays, hardware breakpoints, trace exceptions, and active performance monitor counters.
- Added switchable processor identity via the Model menu: 7248-100, 7248-120, 7248-133 (604e with 32 KB instruction and data L1 caches and audio enabled), and Power Series 850.
- Decoupled the motherboard peripherals and audio onto a dedicated 60 MHz bus clock driven from a single 1200 MHz PLL VCO, with live counter reconfiguration for glitch-free CPU speed changes and no HDMI drop.
- Added a 128 KB 4-way write-back snooping L2 cache on-chip and moved system memory and ROM to HPS DDR3 (up to 192 MB RAM, no external SDRAM board required).
- Fixed IDE hard disk, ATAPI CD-ROM, and Power Series 850 interrupt/taskfile handling for reliable OS/2 Warp PowerPC booting.
- Fixed an instruction-cache word-parity selection bug across ITLB misses and 604e 4 KB virtual synonym lookups.
- Added an unconditional L1I-miss to L1D clean-push snoop with redirect guard so dirty code written into write-back L1D without per-line flush (such as firmware loaders and OS/2 Stage-2) stays coherent in both 16 KB 604 and 32 KB 604e modes.
- Fixed BTB branch-folding edge cases: isolated fold entries by `MSR[LE]` with commit-edge `IR`/`LE` sampling, prevented not-taken folded immediate branches from reusing evicted BTB targets, enforced disjoint Way-0/Way-1 hits with in-place same-tag overwrite, disabled folding when uncached or instruction cache is off, stepped the fold epoch on DMA write snoops, and guarded sweep wrap.
- Trimmed ALM usage across both the CPU and 60 MHz peripherals so the full design fits at 91.3% ALMs with zero dropped M10K blocks and zero MLABs.

4-corner TimeQuest STA summary (seed 8, 0.000 ns Setup, Hold, Recovery, Removal, and MPW TNS across every clock domain):

| Clock Domain | Target MHz | Slow 100C Fmax | Slow -40C Fmax | Worst Setup Slack | Worst Hold Slack |
| --- | ---: | ---: | ---: | ---: | ---: |
| clk_cpu | 109.09 | 112.12 MHz | 113.95 MHz | +0.247 ns | +0.069 ns |
| clk_bus | 60.00 | 66.33 MHz | 65.34 MHz | +1.361 ns | +0.120 ns |
| clk_mem | 100.00 | 110.41 MHz | 103.06 MHz | +0.297 ns | +0.120 ns |
| pll_hdmi | 148.54 | 157.48 MHz | 156.79 MHz | +0.354 ns | +0.110 ns |

Cyclone V resource utilization: 38,247 / 41,910 ALMs (91.3%), 47,803 registers, 483 / 553 M10K blocks (87.3%), 46 / 112 DSP blocks (41.1%), 0 MLAB bits, 65.0% peak interconnect.
