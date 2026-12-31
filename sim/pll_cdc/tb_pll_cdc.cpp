// Standalone Verilator testbench for:
//   1) IBMRS6K7248_pll_ctrl against real sys/pll_cfg/pll_cfg.v
//   2) IBMRS6K7248_bus_cdc across randomized clk_cpu/clk_bus ratios,
//      simultaneous CPU MMIO + DMA snoop deadlock stress, ext_irq sync,
//      and loss-free 16.666667 MHz tb_tick crossing.

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <random>
#include <vector>
#include <verilated.h>
#include "Vpll_cdc_tb.h"

static void fail(const char *msg) {
	std::fprintf(stderr, "FAIL: %s\n", msg);
	std::exit(1);
}

static void set_wdata(Vpll_cdc_tb *dut, const uint32_t w[8]) {
	for (int i = 0; i < 8; i++) dut->c_wdata[i] = w[i];
}

static void set_bus_rdata(Vpll_cdc_tb *dut, const uint32_t w[8]) {
	for (int i = 0; i < 8; i++) dut->bus_c_rdata[i] = w[i];
}

// ============================================================================
// Part 1: IBMRS6K7248_pll_ctrl + real sys/pll_cfg/pll_cfg.v verification
// ============================================================================
struct SpeedPreset {
	uint8_t  sel;
	uint8_t  div;
	uint8_t  hi;
	uint8_t  lo;
	uint8_t  odd;
	uint8_t  hid1;
	const char *label;
};

static const SpeedPreset kPresets[] = {
	{ 1, 10, 5, 5, 0, 0x4, "120.0 MHz (C1=10)" },
	{ 2,  9, 5, 4, 1, 0x4, "133.3 MHz (C1=9)"  },
	{ 3, 12, 6, 6, 0, 0xC, "100.0 MHz (C1=12)" },
	{ 4, 15, 8, 7, 1, 0xC, "80.0 MHz  (C1=15)" },
	{ 5, 18, 9, 9, 0, 0x0, "66.7 MHz  (C1=18)" },
	{ 0, 11, 6, 5, 1, 0x4, "109.1 MHz (C1=11)" },
};

static void test_pll_ctrl(Vpll_cdc_tb *dut) {
	std::printf("=== Test 1: IBMRS6K7248_pll_ctrl + real sys/pll_cfg.v ===\n");

	dut->mgmt_clk      = 0;
	dut->mgmt_reset    = 1;
	dut->pll_locked_in = 0;
	dut->speed_sel     = 0; // Matches INIT_DIV=11 -> must NOT reconfig on boot
	dut->pause_ack     = 0;
	dut->clk_cpu       = 0;
	dut->reset_cpu     = 1;
	dut->clk_bus       = 0;
	dut->reset_bus     = 1;
	dut->eval();

	// Track Avalon-MM stability and handshake invariants on every mgmt_clk edge
	bool     prev_wr = false;
	uint8_t  prev_addr = 0;
	uint32_t prev_wdata = 0;
	bool     prev_wait = false;
	int      pause_delay = 0;
	int      lock_drop_cycles = 0;

	auto tick_mgmt = [&]() {
		// Check Avalon-MM master hold rule before posedge
		if (!dut->mgmt_reset && prev_wr && prev_wait) {
			if (!dut->mgmt_write || dut->mgmt_address != prev_addr || dut->mgmt_writedata != prev_wdata) {
				fail("Avalon-MM violation: master changed write/address/writedata while waitrequest=1");
			}
		}

		// Protocol invariant: START_REG (0x02) write must never happen without pause_req && pause_ack
		if (!dut->mgmt_reset && dut->mgmt_write && dut->mgmt_address == 0x02) {
			if (!dut->pause_req || !dut->pause_ack) {
				fail("START_REG written without active pause_req && pause_ack");
			}
			// Simulate brief PLL lock dip on START_REG when requested
			if (lock_drop_cycles > 0) {
				dut->pll_locked_in = 0;
			}
		}

		// Protocol invariant: pause_req must stay asserted while waitrequest=1 during active reconfig
		if (!dut->mgmt_reset && dut->pll_busy && !dut->pause_req && dut->mgmt_waitrequest) {
			fail("pause_req dropped while mgmt_waitrequest still asserted");
		}

		prev_wr    = dut->mgmt_write != 0;
		prev_addr  = dut->mgmt_address;
		prev_wdata = dut->mgmt_writedata;
		prev_wait  = dut->mgmt_waitrequest != 0;

		dut->mgmt_clk = 1;
		dut->eval();
		dut->mgmt_clk = 0;
		dut->eval();

		if (lock_drop_cycles > 0 && !dut->pll_locked_in) {
			lock_drop_cycles--;
			if (lock_drop_cycles == 0) dut->pll_locked_in = 1;
		}
	};

	// Hold mgmt_reset for 10 cycles
	for (int i = 0; i < 10; i++) tick_mgmt();
	dut->mgmt_reset = 0;

	// Lock PLL after 20 cycles, wait for altera_pll_reconfig_core init (~420 cycles)
	for (int i = 0; i < 20; i++) tick_mgmt();
	dut->pll_locked_in = 1;

	int init_cycles = 0;
	while (dut->mgmt_waitrequest && init_cycles < 1000) {
		tick_mgmt();
		init_cycles++;
	}
	if (dut->mgmt_waitrequest) fail("pll_cfg never finished DPRIO initialization");
	// Allow 2 cycles for registered mdio_dis deassertion & DPRIO slave capture
	tick_mgmt();
	tick_mgmt();
	if (!dut->dprio_init_seen) fail("fpll_dprio_init never released mdio_dis");

	// Run 50 idle cycles with speed_sel=0 (INIT_DIV=11): must NOT trigger any DPRIO write
	uint32_t base_writes = dut->dprio_write_count;
	for (int i = 0; i < 50; i++) {
		tick_mgmt();
		if (dut->pll_busy || dut->pause_req || dut->dprio_write_count != base_writes) {
			fail("Spurious reconfiguration when speed_sel matches INIT_DIV");
		}
	}
	if (dut->active_div != 11 || dut->hid1_pll_cfg != 0x4) {
		fail("Wrong initial active_div or hid1_pll_cfg");
	}
	std::printf("  Boot init OK (%d mgmt_clk cycles, 0 spurious writes, C1=11 HID1=0x%x)\n",
		init_cycles, dut->hid1_pll_cfg);

	// Sweep all 6 presets (with varying CPU pause_ack latency and simulated PLL lock dip)
	int case_idx = 0;
	for (const auto &p : kPresets) {
		uint32_t writes_before = dut->dprio_write_count;
		int cpu_pause_lat = 5 + (case_idx * 13) % 45;
		lock_drop_cycles  = (case_idx % 2 == 0) ? 12 : 0; // test lock-loss recovery on alternate switches
		dut->speed_sel    = p.sel;

		int cyc = 0;
		bool saw_pause_req = false;
		bool saw_waitreq   = false;
		int  ack_countdown = cpu_pause_lat;

		while (cyc < 2000) {
			tick_mgmt();
			cyc++;

			if (dut->pause_req) {
				saw_pause_req = true;
				if (ack_countdown > 0) ack_countdown--;
				else dut->pause_ack = 1;
			} else {
				dut->pause_ack = 0;
				ack_countdown = cpu_pause_lat;
			}

			if (saw_pause_req && dut->mgmt_waitrequest) saw_waitreq = true;

			if (saw_pause_req && !dut->pll_busy && !dut->pause_req && !dut->pause_ack) {
				break;
			}
		}

		if (cyc >= 2000) fail("Timed out waiting for PLL C1 reconfiguration to complete");
		if (!saw_pause_req) fail("pause_req was never asserted");
		if (!saw_waitreq)   fail("pll_cfg never asserted mgmt_waitrequest on START_REG");
		if (dut->dprio_write_count < writes_before + 3) fail("Expected >= 3 DPRIO writes for C1 (hilo/bypass/odd)");

		uint16_t exp_c1     = (uint16_t(p.hi) << 8) | uint16_t(p.lo);
		uint16_t exp_bypass = 0xA521; // C1 bypass (bit 2) = 0; all other bits untouched
		uint16_t exp_odd    = 0x5A00 | (p.odd ? 0x0004 : 0x0000); // bit 2 = C1 odd_div

		if (dut->dprio_c1 != exp_c1) {
			std::fprintf(stderr, "C1 mismatch for %s: got 0x%04x, exp 0x%04x\n", p.label, dut->dprio_c1, exp_c1);
			fail("DPRIO C1 hi/lo mismatch");
		}
		if (dut->dprio_bypass_0_3 != exp_bypass) {
			std::fprintf(stderr, "Bypass reg mismatch for %s: got 0x%04x, exp 0x%04x\n", p.label, dut->dprio_bypass_0_3, exp_bypass);
			fail("DPRIO bypass reg corrupted");
		}
		if (dut->dprio_odd_0_3 != exp_odd) {
			std::fprintf(stderr, "Odd reg mismatch for %s: got 0x%04x, exp 0x%04x\n", p.label, dut->dprio_odd_0_3, exp_odd);
			fail("DPRIO odd_div reg mismatch");
		}
		if (dut->dprio_c0 != 0x0A0A || dut->dprio_c2 != 0x0606 || dut->dprio_m != 0x0C0C || dut->dprio_n != 0x0000) {
			fail("Non-C1 PLL DPRIO register (C0, C2, M, or N) was modified!");
		}
		if (dut->active_div != p.div || dut->hid1_pll_cfg != p.hid1) {
			std::fprintf(stderr, "Readback mismatch for %s: div=%u (exp %u) hid1=0x%x (exp 0x%x)\n",
				p.label, dut->active_div, p.div, dut->hid1_pll_cfg, p.hid1);
			fail("active_div or hid1_pll_cfg mismatch");
		}

		std::printf("  Preset %-18s: PASS (C1=0x%04x odd=%u HID1=0x%x in %d cyc)\n",
			p.label, dut->dprio_c1, (dut->dprio_odd_0_3 >> 2) & 1, dut->hid1_pll_cfg, cyc);
		case_idx++;
	}

	// Rapid double-change test: change speed_sel mid-reconfig (1->4 while 1 is running)
	dut->speed_sel = 1; // 120 MHz
	int cyc = 0;
	bool switched_mid = false;
	while (cyc < 3000) {
		tick_mgmt();
		cyc++;
		if (dut->pause_req) {
			dut->pause_ack = 1;
			if (!switched_mid) {
				dut->speed_sel = 4; // immediately request 80 MHz while 120 MHz switch is active
				switched_mid = true;
			}
		} else {
			dut->pause_ack = 0;
		}
		if (switched_mid && dut->active_div == 15 && !dut->pll_busy && !dut->pause_req) break;
	}
	if (dut->active_div != 15 || dut->dprio_c1 != 0x0807 || dut->dprio_odd_0_3 != 0x5A04) {
		fail("Back-to-back mid-reconfig speed change failed");
	}
	std::printf("  Mid-reconfig back-to-back change (109.1 -> 120 -> 80 MHz): PASS\n");
}

// ============================================================================
// Part 2: IBMRS6K7248_bus_cdc dual-clock deadlock, data integrity & tb_tick
// ============================================================================
struct ClockRatio {
	uint64_t cpu_half_ps;
	uint64_t bus_half_ps;
	const char *name;
};

// Bus = 60.0 MHz -> full period = 16667 ps (half = 8333 ps)
static const ClockRatio kRatios[] = {
	{ 7500,  8333, "66.67 MHz CPU / 60.0 MHz Bus (C1=18)" },
	{ 6250,  8333, "80.00 MHz CPU / 60.0 MHz Bus (C1=15)" },
	{ 5000,  8333, "100.0 MHz CPU / 60.0 MHz Bus (C1=12)" },
	{ 4583,  8333, "109.1 MHz CPU / 60.0 MHz Bus (C1=11)" },
	{ 4167,  8333, "120.0 MHz CPU / 60.0 MHz Bus (C1=10)" },
	{ 3750,  8333, "133.3 MHz CPU / 60.0 MHz Bus (C1=9)"  },
	{ 11111, 8333, "45.00 MHz CPU / 60.0 MHz Bus (slow-CPU stress)" },
};

static void test_bus_cdc_ratio(Vpll_cdc_tb *dut, const ClockRatio &ratio, uint32_t seed) {
	std::mt19937 rng(seed);

	// Reset both clock domains cleanly
	dut->clk_cpu       = 0;
	dut->clk_bus       = 0;
	dut->reset_cpu     = 1;
	dut->reset_bus     = 1;
	dut->c_req         = 0;
	dut->c_we          = 0;
	dut->c_line        = 0;
	dut->c_addr        = 0;
	dut->c_be          = 0;
	dut->cpu_snoop_ack = 0;
	dut->bus_c_ack     = 0;
	dut->bus_snoop_req = 0;
	dut->bus_snoop_we  = 0;
	dut->bus_snoop_addr = 0;
	dut->bus_ext_irq   = 0;
	dut->bus_tb_tick   = 0;
	uint32_t zero8[8]  = {0};
	set_wdata(dut, zero8);
	set_bus_rdata(dut, zero8);
	dut->eval();

	uint64_t t_now      = 0;
	uint64_t t_next_cpu = ratio.cpu_half_ps;
	// Random initial phase offset between clk_cpu and clk_bus
	uint64_t t_next_bus = 1 + (rng() % ratio.bus_half_ps);

	int cpu_reset_left = 10;
	int bus_reset_left = 10 + int(rng() % 5); // test staggered reset release

	// CPU request generator state
	bool     cpu_req_active = false;
	bool     cpu_req_is_wb  = false; // writeback triggered by snoop
	bool     exp_c_we = false, exp_c_line = false;
	uint32_t exp_c_addr = 0;
	uint8_t  exp_c_be = 0;
	uint32_t exp_c_wdata[8] = {0};
	uint32_t exp_c_rdata[8] = {0};
	int      cpu_req_wait   = 0;
	int      cpu_tx_count   = 0;
	int      cpu_wb_count   = 0;
	int      cpu_idle_cd    = 0;

	// CPU snoop responder state
	bool     cpu_snoop_working = false;
	bool     cpu_snoop_need_wb = false;
	int      cpu_snoop_delay   = 0;
	int      cpu_snoop_seen    = 0;

	// Bus-side CPU responder state (models dm_hold stalling bus_c_ack!)
	bool     bus_c_working   = false;
	int      bus_c_delay     = 0;
	int      bus_c_seen      = 0;
	bool     bus_c_stall_mode = false; // when true, dm_hold stalls bus_c_ack!

	// Bus-side DMA snoop generator state
	bool     dm_hold         = false; // active DMA snoop waiting on bus_snoop_ack
	bool     exp_snoop_we    = false;
	uint32_t exp_snoop_addr  = 0;
	int      dm_wait         = 0;
	int      dm_tx_count     = 0;
	int      dm_idle_cd      = 2;
	int      collision_count = 0;

	// ext_irq and tb_tick trackers
	uint32_t ext_nco_acc     = 0;
	const uint32_t TB_INC    = uint32_t((uint64_t(16666667) << 32) / 60000000ULL);
	uint64_t bus_tb_ticks    = 0;
	uint64_t cpu_tb_ticks    = 0;
	uint64_t cpu_nco_ticks   = 0;
	uint64_t bus_cycles      = 0;
	int      irq_toggle_cd   = 37;
	int      irq_mismatch_cyc = 0;
	bool     drain_mode      = false;
	int      drain_bus_cycs  = 0;

	// Simulate a brief 400 ns clk_cpu pause mid-run (like live PLL C1 switch)
	bool     cpu_paused      = false;
	uint64_t pause_end_ps    = 0;
	bool     did_pause_test  = false;

	const int TARGET_CPU_TX = 400;
	const int TARGET_DM_TX  = 400;
	uint64_t  max_events    = 600000;

	for (uint64_t ev = 0; ev < max_events; ev++) {
		bool do_cpu = (t_next_cpu <= t_next_bus);
		bool do_bus = (t_next_bus <= t_next_cpu);
		t_now = do_cpu ? t_next_cpu : t_next_bus;

		if (do_cpu) t_next_cpu += ratio.cpu_half_ps;
		if (do_bus) t_next_bus += ratio.bus_half_ps;

		// Pause clk_cpu briefly once mid-test (only when idle on c_req to mirror pause_req/pause_ack)
		if (do_cpu && !did_pause_test && !dut->reset_cpu && !dut->reset_bus &&
		    cpu_tx_count > 150 && !cpu_req_active && !dut->c_req && !dut->clk_cpu) {
			did_pause_test = true;
			cpu_paused     = true;
			pause_end_ps   = t_now + 400000ULL; // 400 ns pause (~6-7 tb_ticks accumulate in Gray counter)
		}
		if (cpu_paused && t_now >= pause_end_ps) {
			cpu_paused = false;
		}

		bool cpu_posedge = false;
		bool bus_posedge = false;

		if (do_cpu && !cpu_paused) {
			dut->clk_cpu = !dut->clk_cpu;
			cpu_posedge  = (dut->clk_cpu != 0);
		}
		if (do_bus) {
			dut->clk_bus = !dut->clk_bus;
			bus_posedge  = (dut->clk_bus != 0);
		}

		dut->eval();

		// ---- CPU posedge logic ----------------------------------------------
		if (cpu_posedge) {
			if (cpu_reset_left > 0) {
				cpu_reset_left--;
				if (cpu_reset_left == 0) dut->reset_cpu = 0;
			} else {
				// Count timebase ticks
				if (dut->cpu_tb_tick)     cpu_tb_ticks++;
				if (dut->cpu_tb_tick_nco) cpu_nco_ticks++;

				// Check ext_irq tracking (must match within 6 clk_cpu cycles)
				if (dut->cpu_ext_irq != dut->bus_ext_irq) {
					irq_mismatch_cyc++;
					if (irq_mismatch_cyc > 12) fail("ext_irq 2-FF synchronizer failed to converge");
				} else {
					irq_mismatch_cyc = 0;
				}

				// Handle c_ack
				if (dut->c_ack) {
					if (!cpu_req_active) fail("Spurious c_ack when no CPU request active");
					if (!exp_c_we) {
						for (int w = 0; w < 8; w++) {
							if (dut->c_rdata[w] != exp_c_rdata[w]) {
								std::fprintf(stderr, "c_rdata[%d] mismatch: got 0x%08x exp 0x%08x\n",
									w, dut->c_rdata[w], exp_c_rdata[w]);
								fail("CPU read data corrupted across bus CDC");
							}
						}
					}
					cpu_req_active = false;
					dut->c_req     = 0;
					if (cpu_req_is_wb) {
						cpu_req_is_wb     = false;
						cpu_snoop_need_wb = false;
						cpu_wb_count++;
					} else {
						cpu_tx_count++;
					}
					cpu_idle_cd = int(rng() % 4);
				} else if (cpu_req_active) {
					cpu_req_wait++;
					if (cpu_req_wait > 600) {
						std::fprintf(stderr, "DEADLOCK on c_req! dm_hold=%d bus_c_req=%d cpu_snoop_req=%d bus_c_stall=%d\n",
							dm_hold, dut->bus_c_req, dut->cpu_snoop_req, bus_c_stall_mode);
						fail("CPU request watchdog timeout (deadlock)");
					}
				}

				// Handle cpu_snoop_req (MUST make progress even while c_req is active!)
				dut->cpu_snoop_ack = 0;
				if (dut->cpu_snoop_req) {
					if (!cpu_snoop_working) {
						// Verify snoop payload integrity
						if (dut->cpu_snoop_we != exp_snoop_we || dut->cpu_snoop_addr != exp_snoop_addr) {
							fail("Snoop payload corrupted across bus CDC");
						}
						cpu_snoop_working = true;
						cpu_snoop_delay   = int(rng() % 6);
						// When not in stall-by-dm_hold mode AND c_req is idle, sometimes do a dirty WB first
						cpu_snoop_need_wb = (!bus_c_stall_mode && !cpu_req_active && !dut->c_ack && (rng() % 3 == 0));
						if (cpu_snoop_need_wb) {
							cpu_req_active = true;
							cpu_req_is_wb  = true;
							cpu_req_wait   = 0;
							exp_c_we       = true;
							exp_c_line     = true;
							exp_c_addr     = (exp_snoop_addr << 3);
							exp_c_be       = 0xF;
							for (int w = 0; w < 8; w++) exp_c_wdata[w] = rng();
							dut->c_req     = 1;
							dut->c_we      = 1;
							dut->c_line    = 1;
							dut->c_addr    = exp_c_addr;
							dut->c_be      = exp_c_be;
							set_wdata(dut, exp_c_wdata);
						}
					} else if (!cpu_snoop_need_wb) {
						if (cpu_snoop_delay > 0) {
							cpu_snoop_delay--;
						} else {
							dut->cpu_snoop_ack = 1;
							cpu_snoop_working  = false;
							cpu_snoop_seen++;
						}
					}
				} else {
					cpu_snoop_working = false;
				}

				// Launch new random CPU request (if not draining and idle)
				if (!drain_mode && !cpu_req_active && !dut->c_ack && cpu_tx_count < TARGET_CPU_TX) {
					if (cpu_idle_cd > 0) {
						cpu_idle_cd--;
					} else {
						cpu_req_active = true;
						cpu_req_is_wb  = false;
						cpu_req_wait   = 0;
						exp_c_we       = (rng() & 1) != 0;
						exp_c_line     = (rng() & 1) != 0;
						exp_c_addr     = rng() & 0x3FFFFFFFU;
						exp_c_be       = uint8_t(1 + (rng() % 15));
						for (int w = 0; w < 8; w++) exp_c_wdata[w] = rng();
						dut->c_req     = 1;
						dut->c_we      = exp_c_we ? 1 : 0;
						dut->c_line    = exp_c_line ? 1 : 0;
						dut->c_addr    = exp_c_addr;
						dut->c_be      = exp_c_be;
						set_wdata(dut, exp_c_wdata);
					}
				}
			}
		}

		// ---- Bus posedge logic ----------------------------------------------
		if (bus_posedge) {
			if (bus_reset_left > 0) {
				bus_reset_left--;
				if (bus_reset_left == 0) dut->reset_bus = 0;
			} else {
				bus_cycles++;

				// Drive 16.666667 MHz NCO into bus_tb_tick (unless draining at end)
				if (!drain_mode) {
					uint64_t sum = uint64_t(ext_nco_acc) + uint64_t(TB_INC);
					ext_nco_acc  = uint32_t(sum & 0xFFFFFFFFULL);
					dut->bus_tb_tick = (sum >> 32) ? 1 : 0;
					if (dut->bus_tb_tick) bus_tb_ticks++;
				} else {
					dut->bus_tb_tick = 0;
					drain_bus_cycs++;
				}

				// Periodically toggle bus_ext_irq
				if (!drain_mode) {
					if (--irq_toggle_cd <= 0) {
						dut->bus_ext_irq = !dut->bus_ext_irq;
						irq_toggle_cd    = 15 + int(rng() % 50);
						irq_mismatch_cyc = 0;
					}
				}

				// Handle bus_snoop_ack
				if (dut->bus_snoop_ack) {
					if (!dm_hold) fail("Spurious bus_snoop_ack when dm_hold=0");
					dm_hold           = false;
					dut->bus_snoop_req = 0;
					dm_tx_count++;
					dm_idle_cd        = int(rng() % 3);
				} else if (dm_hold) {
					dm_wait++;
					if (dm_wait > 600) {
						std::fprintf(stderr, "DEADLOCK on bus_snoop_req! cpu_req=%d bus_c_req=%d cpu_snoop_req=%d\n",
							cpu_req_active, dut->bus_c_req, dut->cpu_snoop_req);
						fail("DMA snoop watchdog timeout (deadlock)");
					}
				}

				// Launch new DMA snoop (deliberately colliding with CPU requests!)
				if (!drain_mode && !dm_hold && !dut->bus_snoop_ack && dm_tx_count < TARGET_DM_TX) {
					if (dm_idle_cd > 0) {
						dm_idle_cd--;
					} else {
						dm_hold            = true;
						dm_wait            = 0;
						exp_snoop_we       = (rng() & 1) != 0;
						exp_snoop_addr     = rng() & 0x07FFFFFFU;
						dut->bus_snoop_req  = 1;
						dut->bus_snoop_we   = exp_snoop_we ? 1 : 0;
						dut->bus_snoop_addr = exp_snoop_addr;
						// Alternate between worst-case stall (dm_hold blocks bus_c_ack) and non-stalling (allows snoop WB)
						bus_c_stall_mode   = ((dm_tx_count & 1) == 0);
					}
				}

				// Handle bus_c_req
				dut->bus_c_ack = 0;
				if (dut->bus_c_req) {
					if (dm_hold) collision_count++;
					if (!bus_c_working) {
						// Verify CPU request payload integrity
						if (dut->bus_c_we != exp_c_we || dut->bus_c_line != exp_c_line ||
						    dut->bus_c_addr != exp_c_addr || dut->bus_c_be != exp_c_be) {
							fail("CPU request control/addr/be corrupted across bus CDC");
						}
						if (exp_c_we) {
							for (int w = 0; w < 8; w++) {
								if (dut->bus_c_wdata[w] != exp_c_wdata[w]) {
									fail("CPU write data corrupted across bus CDC");
								}
							}
						}
						bus_c_working = true;
						bus_c_delay   = int(rng() % 5);
						for (int w = 0; w < 8; w++) exp_c_rdata[w] = rng();
						set_bus_rdata(dut, exp_c_rdata);
					} else {
						// Deadlock torture: when bus_c_stall_mode && dm_hold (and not a snoop WB),
						// intentionally stall bus_c_ack until dm_hold clears via bus_snoop_ack!
						bool stalled_by_dma = (bus_c_stall_mode && dm_hold && !cpu_req_is_wb);
						if (!stalled_by_dma) {
							if (bus_c_delay > 0) {
								bus_c_delay--;
							} else {
								dut->bus_c_ack = 1;
								bus_c_working  = false;
								bus_c_seen++;
							}
						}
					}
				} else {
					bus_c_working = false;
				}

				// Enter drain mode once both CPU and DMA targets are met
				if (!drain_mode && cpu_tx_count >= TARGET_CPU_TX && dm_tx_count >= TARGET_DM_TX &&
				    !cpu_req_active && !dm_hold && did_pause_test) {
					drain_mode = true;
				}
			}
		}

		if (drain_mode && drain_bus_cycs >= 80) break;
	}

	if (!drain_mode || cpu_tx_count < TARGET_CPU_TX || dm_tx_count < TARGET_DM_TX) {
		fail("Bus CDC stress test did not complete target transactions");
	}
	if (collision_count == 0) {
		fail("Zero simultaneous CPU+DMA collisions exercised");
	}
	if (cpu_tb_ticks != bus_tb_ticks) {
		std::fprintf(stderr, "tb_tick loss! cpu=%llu bus=%llu (%s)\n",
			(unsigned long long)cpu_tb_ticks, (unsigned long long)bus_tb_ticks, ratio.name);
		fail("Lost or duplicated tb_tick across bus CDC");
	}

	// Also verify internal NCO tick rate is accurate (~16.666667 / 60.0 * bus_cycles)
	double exp_nco = double(bus_cycles) * (16666667.0 / 60000000.0);
	double err_nco = std::fabs(double(cpu_nco_ticks) - exp_nco);
	if (err_nco > 16.0) {
		std::fprintf(stderr, "Internal NCO rate error: got %llu, expected ~%.1f (%s)\n",
			(unsigned long long)cpu_nco_ticks, exp_nco, ratio.name);
		fail("Internal tb_tick NCO rate out of tolerance");
	}

	std::printf("  %-48s: PASS (cpu=%d wb=%d dm=%d coll=%d tb=%llu/%llu)\n",
		ratio.name, cpu_tx_count, cpu_wb_count, dm_tx_count, collision_count,
		(unsigned long long)cpu_tb_ticks, (unsigned long long)bus_tb_ticks);
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	auto *dut = new Vpll_cdc_tb;

	test_pll_ctrl(dut);

	std::printf("=== Test 2: IBMRS6K7248_bus_cdc Dual-Clock & Deadlock Stress ===\n");
	uint32_t seed = 0x72481200U;
	for (const auto &r : kRatios) {
		test_bus_cdc_ratio(dut, r, seed++);
	}

	delete dut;
	std::printf("ALL PLL_CDC TESTS PASSED\n");
	return 0;
}
