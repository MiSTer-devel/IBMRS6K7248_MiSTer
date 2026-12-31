# IBM RS/6000 43P 7248 for MiSTer

This fork upgrades the IBM RS/6000 43P Model 7248 ("Carolina") MiSTer core with an 8-stage pipelined PowerPC 604/604e processor, a 60 MHz decoupled system bus with live OSD clock switching, an on-chip 128 KB write-back snooping L2 cache, and up to 192 MB of system RAM backed directly by HPS DDR3 with no external SDRAM module required.

The core boots the original 7248 firmware and also presents as the related IBM Power Series 850 (IDE hard disk and ATAPI CD-ROM). AIX 4.3.3, AIX 5.1, Windows NT 4.0 PowerPC, OS/2 Warp PowerPC Edition, and Solaris 2.5.1 PowerPC are supported (Solaris requires Sun's IBM OpenFirmware boot diskette).

## Release

The latest build lives in `releases/IBMRS6K7248_20261231.rbf` alongside release notes and checksums in `releases/README.md` and a starter NVRAM file in `releases/IBMRS6K7248_default.nvr`. Copy the `.rbf` to `/media/fat/_Computer/IBMRS6K7248.rbf` (or `/media/fat/_Test/`), place the required 512 KB `boot.rom` firmware image in `/media/fat/games/IBMRS6K7248/`, and store disk, CD, floppy, and per-OS NVRAM images in the same folder.

A single bitstream replaces the earlier separate 70 MHz and 90 MHz builds. It powers on at 109.1 MHz with full 4-corner timing closure and lets the OSD switch live between 66.7, 80, 100, 109.1, 120, and 133.3 MHz without resetting HDMI output. The Model menu selects between 7248-100, 7248-120, 7248-133 (604e mode with 32 KB L1 caches and audio enabled), and Power Series 850.

## Hardware Architecture

To approach real Carolina speeds on Cyclone V fabric, the CPU uses an 8-stage scalar pipeline with zero-cycle branch folding, virtually indexed physically tagged 4-way L1 instruction and data caches (16 KB each in 604 mode, 32 KB each with 4 KB synonym protection in 604e mode), an even/odd banked register file, a 2-entry coalescing store buffer, a radix-4 integer divider, and a pipelined IEEE-754 floating-point unit. Instruction and data translation use 128-entry 2-way set-associative TLBs with hardware page-table walks and referenced/changed updates, alongside full block address translation, hardware address breakpoints, single-step and branch trace exceptions, and active performance monitor counters.

A single 1200 MHz PLL VCO drives the 60 MHz motherboard bus, the 100 MHz HPS DDR3 arbiter, and the dynamically reconfigurable CPU clock. An on-chip 128 KB 4-way write-back snooping L2 cache sits in the CPU clock domain and bursts 32-byte lines over 64-bit HPS DDR3. Video scanout keeps highest arbiter priority ahead of Ethernet mailbox traffic, ROM loading, and L2/DMA transfers. Because main memory and ROM reside in HPS DDR3 above the scaler framebuffer window, 192 MB works on any DE10-Nano without an SDRAM board.

## Cyclone V Fit and 4-Corner Timing

Measured on Quartus Prime 17.0.2 Lite Edition (seed 7) with full 4-corner TimeQuest analysis (-40 C to 100 C, Slow and Fast corners):

| Metric | Used | Available | Utilization |
| --- | ---: | ---: | ---: |
| ALMs | 37,955 | 41,910 | 90.6% |
| Registers | 47,348 | — | — |
| M10K blocks | 483 | 553 | 87.3% |
| DSP blocks | 46 | 112 | 41.1% |
| MLAB bits | 0 | — | 0.0% |
| Peak interconnect | — | — | 60.0% |

| Clock Domain | Target MHz | Slow 100C Fmax | Slow -40C Fmax | Worst Setup Slack | TNS |
| --- | ---: | ---: | ---: | ---: | ---: |
| clk_cpu | 109.09 | 110.29 MHz | 111.76 MHz | +0.099 ns | 0.000 ns |
| clk_bus | 60.00 | 69.06 MHz | 68.23 MHz | — | 0.000 ns |
| clk_mem | 100.00 | 108.23 MHz | 108.08 MHz | — | 0.000 ns |
| pll_hdmi | 148.54 | 161.52 MHz | 156.40 MHz | +0.338 ns | 0.000 ns |

Across all four corners and every clock domain, design-wide worst Setup slack is +0.099 ns, worst Hold slack is +0.107 ns, and all Setup, Hold, Recovery, Removal, and Minimum Pulse Width checks pass with 0.000 ns TNS, zero dropped M10K inferences, and zero DRC errors.

## Accuracy, Tradeoffs, and Known Limitations

- The processor is scalar rather than 4-wide out-of-order so that it fits comfortably inside Cyclone V logic resources and closes timing above 109 MHz across all corners, relying on branch folding and deep pipelining instead of reservation stations.
- The on-chip write-back L2 cache is 128 KB (rather than 256 KB or 512 KB) to keep M10K utilization at 87.3% alongside 32 KB L1 caches and peripheral buffers.
- System RAM is capped at 192 MB (three 64 MB SIMM pairs) for compatibility with unmodified v1.12 firmware.
- 120 MHz and 133.3 MHz OSD presets are provided for experimentation at room temperature; 109.1 MHz is the highest divider closed across all four industrial temperature corners.
- FM audio uses OPL2 synthesis only (no OPL3 second bank or 4-operator voices).
- IDE operates in PIO mode without DMA, so OS/2 disk throughput is slower than SCSI guests.
- High-dot-clock graphics modes above 100 MHz (1280x1024 and up) run more slowly than 640x480 or 800x600.
- Solaris console text does not return cleanly after exiting X11.
- No parallel port, second floppy drive, or ISA Plug and Play support is implemented.

## Attribution and License

Built on upstream `MiSTer-devel/IBMRS6K7248_MiSTer` and the `JTOPL` FM synthesizer by Jose Tejada (jotego). Because `JTOPL` is licensed under GPL-3.0, the combined core is distributed under GPL-3.0-or-later. See `LICENSE` and `docs/UPSTREAM_README.md` for full upstream setup instructions and OS installation notes.
