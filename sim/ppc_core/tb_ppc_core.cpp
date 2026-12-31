// Standalone Verilator verification bench for the 8-stage ppc604_core.
// Runs:
//   1. ppc604_base_isa.rom in MPC604 (mode_604e=0) and MPC604e (mode_604e=1)
//   2. ppc604_sup_full.rom in MPC604 (mode_604e=0) and MPC604e (mode_604e=1)
//   3. Randomized DMA-snoop torture + variable memory latency on both ROMs
//   4. Directed tests for HID1 live PLL ratio, fetch_pause -> cpu_quiescent,
//      ext_irq (0x0500), DEC/tb_tick (0x0900), bus_mchk_err (0x0200 + checkstop),
//      active DMA write-snoop coherency, and DMA snoop lwarx/stwcx. invalidation.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "Vppc604_core.h"
#include "verilated.h"

namespace {

static inline uint32_t bswap32(uint32_t v) {
	return ((v & 0x000000FFu) << 24) |
	       ((v & 0x0000FF00u) << 8)  |
	       ((v & 0x00FF0000u) >> 8)  |
	       ((v & 0xFF000000u) >> 24);
}

static inline uint8_t bitrev4(uint8_t b) {
	return uint8_t(((b & 1u) << 3) | ((b & 2u) << 1) | ((b & 4u) >> 1) | ((b & 8u) >> 3));
}

struct XorShift32 {
	uint32_t s = 0x2468ACE1u;
	uint32_t next() {
		uint32_t x = s;
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		s = x;
		return x;
	}
};

struct RunResult {
	bool        passed      = false;
	bool        saw_fail    = false;
	uint64_t    cycles      = 0;
	uint64_t    retired     = 0;
	uint64_t    snoops_done = 0;
	uint8_t     last_post   = 0;
	std::string com1_all;
};

class CoreHarness {
public:
	static constexpr uint32_t RAM_SIZE = 8u * 1024u * 1024u;
	static constexpr uint32_t ROM_BASE = 0xFFF00000u;
	static constexpr uint32_t ROM_SIZE = 512u * 1024u;

	std::unique_ptr<Vppc604_core> dut;
	std::vector<uint8_t> ram;
	std::vector<uint8_t> rom;
	XorShift32 rng;

	// Memory model state
	bool     mem_pend   = false;
	int      mem_timer  = 0;
	int      lat_min    = 1;
	int      lat_max    = 1;
	uint8_t  port92     = 0;
	uint8_t  last_post  = 0;

	// COM1 capture
	std::string com1_cur;
	std::string com1_all;
	bool        verbose_com1 = true;

	// External snoop driver
	bool     snoop_active     = false;
	bool     snoop_we_cur     = false;
	uint32_t snoop_line_cur   = 0;
	int      snoop_wait_cyc   = 0;
	uint64_t snoops_done      = 0;
	uint32_t snoop_rate       = 0;      // 0 = off, N = ~1/N cycles
	bool     snoop_allow_we   = false;
	uint32_t snoop_skip_line  = 0xFFFFFFFFu;

	// Counters
	uint64_t cycles  = 0;
	uint64_t retired = 0;

	CoreHarness() : dut(std::make_unique<Vppc604_core>()), ram(RAM_SIZE, 0), rom(ROM_SIZE, 0xFF) {}

	bool load_rom(const std::string &path) {
		std::ifstream f(path, std::ios::binary);
		if (!f) {
			std::fprintf(stderr, "ERROR: cannot open ROM '%s'\n", path.c_str());
			return false;
		}
		std::fill(rom.begin(), rom.end(), 0xFF);
		f.read(reinterpret_cast<char *>(rom.data()), ROM_SIZE);
		return f.gcount() > 0;
	}

	void clear_ram() {
		std::fill(ram.begin(), ram.end(), 0);
	}

	void put_rom_word(uint32_t off, uint32_t word) {
		if (off + 3 >= ROM_SIZE) return;
		rom[off + 0] = uint8_t(word >> 24);
		rom[off + 1] = uint8_t(word >> 16);
		rom[off + 2] = uint8_t(word >> 8);
		rom[off + 3] = uint8_t(word);
	}

	uint32_t rd_ram32(uint32_t addr) const {
		addr &= ~3u;
		if (addr + 3 >= RAM_SIZE) return 0xFFFFFFFFu;
		return (uint32_t(ram[addr + 0]) << 24) |
		       (uint32_t(ram[addr + 1]) << 16) |
		       (uint32_t(ram[addr + 2]) << 8)  |
		       uint32_t(ram[addr + 3]);
	}

	void wr_ram32(uint32_t addr, uint32_t val, uint8_t be = 0xF) {
		addr &= ~3u;
		if (addr + 3 >= RAM_SIZE) return;
		if (be & 8u) ram[addr + 0] = uint8_t(val >> 24);
		if (be & 4u) ram[addr + 1] = uint8_t(val >> 16);
		if (be & 2u) ram[addr + 2] = uint8_t(val >> 8);
		if (be & 1u) ram[addr + 3] = uint8_t(val);
	}

	uint32_t rd_rom32(uint32_t addr) const {
		uint32_t off = (addr - ROM_BASE) & ~3u;
		if (off + 3 >= ROM_SIZE) return 0xFFFFFFFFu;
		return (uint32_t(rom[off + 0]) << 24) |
		       (uint32_t(rom[off + 1]) << 16) |
		       (uint32_t(rom[off + 2]) << 8)  |
		       uint32_t(rom[off + 3]);
	}

	void reset_cpu(bool mode_604e, uint8_t hid1_cfg = 0x6, uint32_t reset_pc = 0xFFF00100u) {
		mem_pend       = false;
		mem_timer      = 0;
		port92         = 0;
		last_post      = 0;
		com1_cur.clear();
		com1_all.clear();
		snoop_active   = false;
		snoop_we_cur   = false;
		snoop_wait_cyc = 0;
		snoops_done    = 0;
		cycles         = 0;
		retired        = 0;

		dut->clk          = 0;
		dut->reset        = 1;
		dut->reset_pc     = reset_pc;
		dut->mode_604e    = mode_604e ? 1 : 0;
		dut->hid1_pll_cfg = hid1_cfg & 0xFu;
		dut->ext_irq      = 0;
		dut->tb_tick      = 0;
		dut->bus_mchk_err = 0;
		dut->fetch_pause  = 0;
		dut->pmu_l2_hit   = 0;
		dut->pmu_l2_miss  = 0;
		dut->mem_ack      = 0;
		for (int i = 0; i < 8; i++) dut->mem_rdata[i] = 0;
		dut->snoop_req    = 0;
		dut->snoop_we     = 0;
		dut->snoop_addr   = 0;

		for (int i = 0; i < 6; i++) {
			dut->clk = 0; dut->eval();
			dut->clk = 1; dut->eval();
		}
		dut->reset = 0;
		dut->eval();
	}

	void handle_io_write(uint32_t addr, uint32_t wdata, uint8_t be) {
		// Mirror IBMRS6K7248_machine.sv le_dev swap when port92[1] == 1
		bool le_dev = ((port92 & 0x02u) != 0) && ((addr & 0x80000000u) != 0) && ((addr >> 24) != 0xFFu);
		uint32_t x_addr = le_dev ? (addr ^ 4u) : addr;
		uint8_t  x_be   = le_dev ? bitrev4(be) : be;
		uint32_t x_wd   = le_dev ? bswap32(wdata) : wdata;

		if (x_addr == 0x800003F8u && (x_be & 0x8u)) {
			char ch = static_cast<char>((x_wd >> 24) & 0xFFu);
			com1_all.push_back(ch);
			if (ch == '\n') {
				if (verbose_com1) std::printf("COM1| %s\n", com1_cur.c_str());
				com1_cur.clear();
			} else if (ch != '\r') {
				com1_cur.push_back(ch);
			}
		} else if (x_addr == 0x80000090u && (x_be & 0x2u)) {
			port92 = uint8_t((x_wd >> 8) & 0xFFu);
		} else if (x_addr == 0x80000680u) {
			uint32_t le_val = bswap32(x_wd);
			last_post = uint8_t(le_val & 0xFFu);
		}
	}

	uint32_t handle_io_read(uint32_t addr) {
		bool le_dev = ((port92 & 0x02u) != 0) && ((addr & 0x80000000u) != 0) && ((addr >> 24) != 0xFFu);
		uint32_t x_addr = le_dev ? (addr ^ 4u) : addr;
		uint32_t rv = 0;
		if (x_addr == 0x80000090u) {
			rv = uint32_t(port92) << 8;
		}
		return le_dev ? bswap32(rv) : rv;
	}

	void service_memory_and_snoop() {
		// Default outputs
		dut->mem_ack = 0;
		for (int i = 0; i < 8; i++) dut->mem_rdata[i] = 0;

		if (dut->mem_req) {
			if (!mem_pend) {
				mem_pend  = true;
				int span  = (lat_max > lat_min) ? (lat_max - lat_min + 1) : 1;
				mem_timer = lat_min + int(rng.next() % uint32_t(span));
			}
			if (mem_timer <= 1) {
				uint32_t byte_addr = uint32_t(dut->mem_addr) << 2;
				bool is_rom = (byte_addr >= ROM_BASE) && (byte_addr < ROM_BASE + ROM_SIZE);
				bool is_ram = (byte_addr < RAM_SIZE);
				if (dut->mem_line) {
					uint32_t line_base = byte_addr & ~31u;
					if (dut->mem_we) {
						if (is_ram) {
							for (int w = 0; w < 8; w++) {
								uint32_t wv = dut->mem_dcbz ? 0u : dut->mem_wdata[7 - w];
								wr_ram32(line_base + uint32_t(w * 4), wv, 0xF);
							}
						}
					} else {
						for (int w = 0; w < 8; w++) {
							uint32_t wa = line_base + uint32_t(w * 4);
							uint32_t rv = is_rom ? rd_rom32(wa) : (is_ram ? rd_ram32(wa) : 0xFFFFFFFFu);
							dut->mem_rdata[7 - w] = rv;
						}
					}
				} else {
					if (dut->mem_we) {
						if (is_ram) {
							wr_ram32(byte_addr, dut->mem_wdata[0], dut->mem_be & 0xFu);
						} else if (byte_addr >= 0x80000000u && byte_addr < 0xFF000000u) {
							handle_io_write(byte_addr, dut->mem_wdata[0], dut->mem_be & 0xFu);
						}
					} else {
						uint32_t rv = 0xFFFFFFFFu;
						if (is_rom) rv = rd_rom32(byte_addr);
						else if (is_ram) rv = rd_ram32(byte_addr);
						else if (byte_addr >= 0x80000000u && byte_addr < 0xFF000000u) rv = handle_io_read(byte_addr);
						dut->mem_rdata[0] = rv;
					}
				}
				dut->mem_ack = 1;
				mem_pend     = false;
			} else {
				mem_timer--;
			}
		} else {
			mem_pend = false;
		}

		// Random DMA-snoop torture injector
		if (snoop_active) {
			snoop_wait_cyc++;
			if (snoop_wait_cyc > 400) {
				std::fprintf(stderr, "ERROR: snoop deadlock at cycle %llu addr=0x%08x we=%d\n",
				             static_cast<unsigned long long>(cycles), snoop_line_cur << 5, int(snoop_we_cur));
				std::exit(2);
			}
		} else if (snoop_rate > 0 && cycles > 300 && (rng.next() % snoop_rate) == 0) {
			// Target active RAM range (0x00000000..0x0008FFFF: EXC_VEC, SCRATCH, code, HTAB)
			static const uint32_t hot_lines[] = {
				0x00000F00u >> 5,
				0x00010000u >> 5, 0x00010040u >> 5, 0x00010100u >> 5, 0x00010140u >> 5,
				0x00010200u >> 5, 0x00010300u >> 5, 0x00010400u >> 5,
				0x00011000u >> 5, 0x00012000u >> 5, 0x00012020u >> 5,
				0x00020000u >> 5, 0x00030000u >> 5, 0x00040000u >> 5,
				0x00080000u >> 5
			};
			uint32_t line = (rng.next() & 1u)
				? hot_lines[rng.next() % (sizeof(hot_lines) / sizeof(hot_lines[0]))]
				: ((rng.next() % (0x00090000u >> 5)));
			bool we = snoop_allow_we && ((rng.next() & 1u) != 0) && (line != snoop_skip_line);
			snoop_active   = true;
			snoop_we_cur   = we;
			snoop_line_cur = line;
			snoop_wait_cyc = 0;
		}
		dut->snoop_req  = snoop_active ? 1 : 0;
		dut->snoop_we   = snoop_we_cur ? 1 : 0;
		dut->snoop_addr = snoop_line_cur;
	}

	void tick() {
		service_memory_and_snoop();
		dut->clk = 0;
		dut->eval();

		bool ack_snoop = (dut->snoop_req && dut->snoop_ack);
		if (dut->trace_valid && dut->trace_last) {
			retired += dut->trace_fold ? 2u : 1u;
		}

		dut->clk = 1;
		dut->eval();
		cycles++;

		if (ack_snoop) {
			snoop_active = false;
			snoops_done++;
		}
	}

	RunResult run_rom_test(const std::string &label, const std::string &rom_path,
	                       const std::string &expect_str, bool mode_604e,
	                       int lmin, int lmax, uint32_t snp_rate, bool snp_we,
	                       uint64_t max_cycles = 2500000) {
		RunResult res;
		if (!load_rom(rom_path)) return res;
		clear_ram();
		lat_min         = lmin;
		lat_max         = lmax;
		snoop_rate      = snp_rate;
		snoop_allow_we  = snp_we;
		snoop_skip_line = 0x00010080u >> 5; // protect lwarx/stwcx. directed test granule
		reset_cpu(mode_604e, mode_604e ? 0x6 : 0x0);

		std::printf("\n=== [%s] mode=%s lat=%d..%d snoop=%u(we=%d) ===\n",
		            label.c_str(), mode_604e ? "604e(32KB)" : "604(16KB)",
		            lmin, lmax, snp_rate, int(snp_we));

		uint64_t last_ret   = 0;
		uint64_t stall_cycs = 0;
		uint32_t last_pc    = 0;

		for (uint64_t c = 0; c < max_cycles; c++) {
			dut->tb_tick = ((c & 7u) == 7u) ? 1 : 0;
			tick();

			if (retired != last_ret) {
				last_ret   = retired;
				last_pc    = dut->trace_pc;
				stall_cycs = 0;
			} else {
				stall_cycs++;
				if (stall_cycs > 100000) {
					std::fprintf(stderr, "ERROR [%s]: pipeline stalled >100k cycles at pc=0x%08x last_post=0x%02x\n",
					             label.c_str(), last_pc, last_post);
					break;
				}
			}

			if (com1_all.find("FAIL ") != std::string::npos) {
				res.saw_fail = true;
				break;
			}
			if (com1_all.find(expect_str) != std::string::npos) {
				res.passed = true;
				break;
			}
		}
		dut->tb_tick = 0;

		res.cycles      = cycles;
		res.retired     = retired;
		res.snoops_done = snoops_done;
		res.last_post   = last_post;
		res.com1_all    = com1_all;

		double cpi = res.retired ? double(res.cycles) / double(res.retired) : 0.0;
		std::printf("RESULT [%s]: %s | cycles=%llu retired=%llu CPI=%.2f snoops=%llu last_post=0x%02x last_pc=0x%08x msr=0x%08x\n",
		            label.c_str(), res.passed ? "PASS" : "FAIL",
		            static_cast<unsigned long long>(res.cycles),
		            static_cast<unsigned long long>(res.retired),
		            cpi, static_cast<unsigned long long>(res.snoops_done), res.last_post,
		            last_pc, uint32_t(dut->trace_msr));
		return res;
	}

	// Execute a single directed snoop handshake cleanly (waits for snoop_ack while servicing dirty WB)
	bool issue_directed_snoop(uint32_t line_addr, bool we) {
		snoop_rate   = 0;
		snoop_active = true;
		snoop_we_cur = we;
		snoop_line_cur = line_addr >> 5;
		snoop_wait_cyc = 0;
		for (int i = 0; i < 400; i++) {
			tick();
			if (!snoop_active) return true;
		}
		return false;
	}

	// Directed Carolina-120 hardware hooks & coherency tests
	bool run_directed_hook_tests() {
		std::printf("\n=== [DIRECTED HOOKS] HID1, fetch_pause/quiescent, IRQ/DEC, MCHK/checkstop, DMA snoop & lwarx ===\n");
		std::fill(rom.begin(), rom.end(), 0xFF);
		clear_ram();
		lat_min    = 1;
		lat_max    = 2;
		snoop_rate = 0;

		// Helper to emit instructions into ROM starting at offset
		auto emit = [&](uint32_t &off, uint32_t insn) {
			put_rom_word(off, insn);
			off += 4;
		};
		// Minimal PPC encoders
		auto op_addi  = [](uint32_t d, uint32_t a, int16_t imm)  { return (14u << 26) | (d << 21) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_addis = [](uint32_t d, uint32_t a, int16_t imm)  { return (15u << 26) | (d << 21) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_ori   = [](uint32_t a, uint32_t s, uint16_t imm) { return (24u << 26) | (s << 21) | (a << 16) | imm; };
		auto op_stw   = [](uint32_t s, uint32_t a, int16_t d)    { return (36u << 26) | (s << 21) | (a << 16) | (uint32_t(d) & 0xFFFFu); };
		auto op_lwz   = [](uint32_t d, uint32_t a, int16_t disp) { return (32u << 26) | (d << 21) | (a << 16) | (uint32_t(disp) & 0xFFFFu); };
		auto op_mfspr = [](uint32_t d, uint32_t spr) {
			uint32_t sp = ((spr & 0x1Fu) << 5) | ((spr >> 5) & 0x1Fu);
			return (31u << 26) | (d << 21) | (sp << 11) | (339u << 1);
		};
		auto op_mtspr = [](uint32_t spr, uint32_t s) {
			uint32_t sp = ((spr & 0x1Fu) << 5) | ((spr >> 5) & 0x1Fu);
			return (31u << 26) | (s << 21) | (sp << 11) | (467u << 1);
		};
		auto op_mtmsr = [](uint32_t s) { return (31u << 26) | (s << 21) | (146u << 1); };
		auto op_mfcr  = [](uint32_t d) { return (31u << 26) | (d << 21) | (19u << 1); };
		auto op_lwarx = [](uint32_t d, uint32_t a, uint32_t b) { return (31u << 26) | (d << 21) | (a << 16) | (b << 11) | (20u << 1); };
		auto op_stwcx = [](uint32_t s, uint32_t a, uint32_t b) { return (31u << 26) | (s << 21) | (a << 16) | (b << 11) | (150u << 1) | 1u; };
		auto op_isync = []() { return (19u << 26) | (150u << 1); };
		auto op_sync  = []() { return (31u << 26) | (598u << 1); };
		auto op_rfi   = []() { return (19u << 26) | (50u << 1); };
		auto op_b     = [](int32_t rel) { return (18u << 26) | (uint32_t(rel) & 0x03FFFFFCu); };
		auto op_nop   = []() { return 0x60000000u; };

		// Exception handlers: record vector & SRR1 at 0x00000100 + vec_slot, then rfi
		auto emit_exc_handler = [&](uint32_t vec, uint32_t slot_off, bool clr_ee) {
			uint32_t o = vec;
			emit(o, op_addi(20, 0, int16_t(slot_off)));
			emit(o, op_addi(21, 0, int16_t(vec)));
			emit(o, op_stw(21, 20, 0));
			emit(o, op_mfspr(21, 27)); // SRR1
			emit(o, op_stw(21, 20, 4));
			if (clr_ee) {
				// Clear MSR_EE (0x8000) from SRR1 so level ext_irq does not re-enter
				emit(o, op_addi(21, 0, 0x1040)); // ME | IP
				emit(o, op_mtspr(27, 21));
			}
			emit(o, op_rfi());
		};
		emit_exc_handler(0x200, 0x200, false); // MCHK -> RAM[0x200]=0x200, RAM[0x204]=SRR1
		emit_exc_handler(0x300, 0x230, false); // DSI  -> RAM[0x230]=0x300, RAM[0x234]=SRR1 (advances SRR0+4 below)
		emit_exc_handler(0x500, 0x210, true);  // EXT  -> RAM[0x210]=0x500, RAM[0x214]=SRR1
		emit_exc_handler(0x700, 0x240, false); // PROG -> RAM[0x240]=0x700, RAM[0x244]=SRR1
		emit_exc_handler(0x800, 0x250, false); // FPU  -> RAM[0x250]=0x800, RAM[0x254]=SRR1
		emit_exc_handler(0x900, 0x220, true);  // DEC  -> RAM[0x220]=0x900, RAM[0x224]=SRR1
		emit_exc_handler(0xD00, 0x260, false); // TRC  -> RAM[0x260]=0xD00, RAM[0x264]=SRR1

		// Custom skipping handlers for 0x300, 0x700, 0x800, 0xD00 (record vec/SRR0/SRR1/DSISR & advance SRR0+4 or clear SE)
		auto emit_skip_handler = [&](uint32_t vec, uint32_t slot_off, bool adv_srr0, bool clr_se, bool clr_fe) {
			uint32_t o = vec;
			emit(o, op_addi(20, 0, int16_t(slot_off)));
			emit(o, op_addi(21, 0, int16_t(vec)));
			emit(o, op_stw(21, 20, 0));
			emit(o, op_mfspr(21, 27)); // SRR1
			emit(o, op_stw(21, 20, 4));
			emit(o, op_mfspr(21, 26)); // SRR0
			emit(o, op_stw(21, 20, 8));
			emit(o, op_mfspr(21, 18)); // DSISR
			emit(o, op_stw(21, 20, 12));
			if (adv_srr0) {
				emit(o, op_mfspr(21, 26));
				emit(o, op_addi(21, 21, 4));
				emit(o, op_mtspr(26, 21));
			}
			if (clr_se || clr_fe) {
				emit(o, op_addi(21, 0, 0x1040)); // ME | IP (clears PR, SE, FE0, FE1)
				emit(o, op_mtspr(27, 21));
			}
			emit(o, op_rfi());
		};
		emit_skip_handler(0x300, 0x230, true,  false, false);
		emit_skip_handler(0x700, 0x240, true,  true,  true);
		emit_skip_handler(0x800, 0x250, true,  false, false);
		emit_skip_handler(0xD00, 0x260, false, true,  false);

		// Main test program at 0x100 -> branches to 0x1000
		uint32_t o = 0x100;
		emit(o, op_b(0x1000 - 0x100));

		o = 0x1000;
		// Enable ICE + DCE + ICFI + DCFI (0xCC00), then clear ICFI/DCFI (0xC000)
		emit(o, op_ori(3, 0, 0xCC00));
		emit(o, op_mtspr(1008, 3));
		emit(o, op_isync());
		emit(o, op_ori(3, 0, 0xC000));
		emit(o, op_mtspr(1008, 3));
		emit(o, op_isync());

		// (A) Read live HID1 (SPR 1009) -> RAM[0x300]
		emit(o, op_mfspr(4, 1009));
		emit(o, op_stw(4, 0, 0x300));

		// (A2) Same-parity dual-GPR lwzu r4, 8(r10) under MSR[SE]=1 (0x0D00 trace)!
		// Both r4 (even) and r10 (even) MUST commit before 0x0D00 enters handler!
		emit(o, op_addi(10, 0, 0x0400));
		emit(o, op_addis(11, 0, int16_t(0xAB12)));
		emit(o, op_ori(11, 11, 0xCD34));
		emit(o, op_stw(11, 10, 8));
		emit(o, op_addi(4, 0, 0));
		// Enter MSR[SE]=1 via rfi directly to lwzu r4, 8(r10)
		uint32_t lwzu_pc = ROM_BASE + o + 24;
		emit(o, op_addis(14, 0, int16_t(lwzu_pc >> 16)));
		emit(o, op_ori(14, 14, uint16_t(lwzu_pc & 0xFFFFu)));
		emit(o, op_mtspr(26, 14));
		emit(o, op_ori(14, 0, 0x1440)); // ME | SE | IP
		emit(o, op_mtspr(27, 14));
		emit(o, op_rfi());
		// lwzu r4, 8(r10): opcode 33, rD=4, rA=10, imm=8
		emit(o, (33u << 26) | (4u << 21) | (10u << 16) | 8u);
		// Store r4 -> RAM[0x320], r10 -> RAM[0x324] (immediately after 0x0D00 returns!)
		emit(o, op_stw(4, 0, 0x320));
		emit(o, op_stw(10, 0, 0x324));

		// (A3) User-mode (MSR[PR]=1) unimplemented SPR (999) MUST raise 0x0700 Illegal (0x00080000), NOT Priv (0x00040000)!
		uint32_t uspr_pc = ROM_BASE + o + 24;
		emit(o, op_addis(14, 0, int16_t(uspr_pc >> 16)));
		emit(o, op_ori(14, 14, uint16_t(uspr_pc & 0xFFFFu)));
		emit(o, op_mtspr(26, 14));
		emit(o, op_ori(14, 0, 0x5040)); // PR | ME | IP
		emit(o, op_mtspr(27, 14));
		emit(o, op_rfi());
		emit(o, op_mfspr(15, 999)); // SPR 999 has spr[4]=1 (priv bit set), unimplemented -> Illegal!
		// Handler returns in supervisor mode (PR cleared) to next instruction:
		// (A4) eciwx (EAR[E]=0) -> 0x0300 DSI with DSISR=0x00100000
		emit(o, (31u << 26) | (15u << 21) | (0u << 16) | (10u << 11) | (310u << 1)); // eciwx r15, 0, r10
		// (A5) FP unavailable (MSR[FP]=0) -> 0x0800
		emit(o, (63u << 26) | (1u << 21) | (1u << 16) | (1u << 11) | (21u << 1)); // fadd f1, f1, f1
		// (A6) lswx / stswx with XER=0 (no-op) and XER=13 (4 words)
		emit(o, op_addi(14, 0, 0));
		emit(o, op_mtspr(1, 14)); // XER = 0
		emit(o, op_addi(16, 0, 0x777));
		emit(o, (31u << 26) | (16u << 21) | (0u << 16) | (10u << 11) | (533u << 1)); // lswx r16, 0, r10 (XER=0 -> r16 untouched!)
		emit(o, op_stw(16, 0, 0x328));
		emit(o, op_addi(14, 0, 7));
		emit(o, op_mtspr(1, 14)); // XER = 7
		emit(o, op_addis(16, 0, int16_t(0x1122)));
		emit(o, op_ori(16, 16, 0x3344));
		emit(o, op_addis(17, 0, int16_t(0x5566)));
		emit(o, op_ori(17, 17, 0x7788));
		emit(o, op_addi(18, 0, 0x0440));
		emit(o, (31u << 26) | (16u << 21) | (0u << 16) | (18u << 11) | (661u << 1)); // stswx r16, 0, r18 (7 bytes)
		emit(o, op_addi(19, 0, 0));
		emit(o, op_addi(22, 0, 0));
		emit(o, (31u << 26) | (19u << 21) | (0u << 16) | (18u << 11) | (533u << 1)); // lswx r19, 0, r18 (7 bytes -> r19=11223344, r20=55667700)
		emit(o, op_stw(19, 0, 0x32C));
		emit(o, op_stw(20, 0, 0x330));

		// (B) Dirty L1D write to RAM[0x4000] = 0xCAFEBABE, then signal stage 1 at RAM[0x304]
		emit(o, op_addis(5, 0, 0x4000 >> 16));
		emit(o, op_ori(5, 5, 0x4000));
		emit(o, op_addis(6, 0, int16_t(0xCAFE)));
		emit(o, op_ori(6, 6, 0xBABE));
		emit(o, op_stw(6, 5, 0));
		emit(o, op_addi(7, 0, 1));
		emit(o, op_stw(7, 0, 0x304));
		emit(o, op_sync());

		// Wait loop: spin until RAM[0x308] == 1 (set by DMA/harness after snoop)
		uint32_t wait1 = o;
		emit(o, op_lwz(8, 0, 0x308));
		emit(o, (11u << 26) | (8u << 16) | 1u); // cmpwi r8, 1
		emit(o, (16u << 26) | (4u << 21) | (2u << 16) | (uint32_t(int32_t(wait1) - int32_t(o)) & 0xFFFCu)); // bne wait1

		// Read back RAM[0x4000] -> should see DMA-overwritten 0x13579BDF; store at RAM[0x30C]
		emit(o, op_lwz(9, 5, 0));
		emit(o, op_stw(9, 0, 0x30C));
		emit(o, op_sync());

		// (C) lwarx at 0x4100, wait for DMA write snoop at 0x4100, then stwcx. -> must fail (CR0[EQ]=0)!
		emit(o, op_ori(10, 0, 0x4100));
		emit(o, op_lwarx(11, 0, 10));
		emit(o, op_addi(7, 0, 2));
		emit(o, op_stw(7, 0, 0x304));
		emit(o, op_sync());
		uint32_t wait2 = o;
		emit(o, op_lwz(8, 0, 0x310));
		emit(o, (11u << 26) | (8u << 16) | 1u);
		emit(o, (16u << 26) | (4u << 21) | (2u << 16) | (uint32_t(int32_t(wait2) - int32_t(o)) & 0xFFFCu));
		emit(o, op_addis(12, 0, int16_t(0xDEAD)));
		emit(o, op_ori(12, 12, 0xBEEF));
		emit(o, op_stwcx(12, 0, 10));
		emit(o, op_mfcr(13));
		emit(o, op_stw(13, 0, 0x314));
		emit(o, op_sync());

		// (D) Enable MSR[ME|IP|EE] and trigger DEC (load DEC=2), then wait for ext_irq & mchk
		emit(o, op_addi(3, 0, 2));
		emit(o, op_mtspr(22, 3));      // DEC = 2
		emit(o, op_ori(3, 0, 0x9040)); // EE | ME | IP
		emit(o, op_mtmsr(3));
		emit(o, op_isync());
		for (int k = 0; k < 20; k++) emit(o, op_nop());
		// Re-enable EE for ext_irq test, signal stage 3
		emit(o, op_addi(7, 0, 3));
		emit(o, op_stw(7, 0, 0x304));
		emit(o, op_sync());
		emit(o, op_ori(3, 0, 0x9040)); // EE | ME | IP
		emit(o, op_mtmsr(3));
		emit(o, op_isync());
		for (int k = 0; k < 30; k++) emit(o, op_nop());
		// Signal stage 4 (ready for MCHK with ME=1) and wait until RAM[0x318] == 1
		emit(o, op_addi(7, 0, 4));
		emit(o, op_stw(7, 0, 0x304));
		emit(o, op_sync());
		uint32_t wait4 = o;
		emit(o, op_lwz(8, 0, 0x318));
		emit(o, (11u << 26) | (8u << 16) | 1u);
		emit(o, (16u << 26) | (4u << 21) | (2u << 16) | (uint32_t(int32_t(wait4) - int32_t(o)) & 0xFFFCu));
		// Disable ME=0 (only IP=1) and signal stage 5 (ready for checkstop)
		emit(o, op_ori(3, 0, 0x0040));
		emit(o, op_mtmsr(3));
		emit(o, op_isync());
		emit(o, op_addi(7, 0, 5));
		emit(o, op_stw(7, 0, 0x304));
		emit(o, op_sync());
		// Infinite spin loop
		emit(o, op_b(0));

		wr_ram32(0x4100, 0x55AA1234u);
		reset_cpu(true, 0xA); // mode_604e=1, hid1_pll_cfg=0xA

		// Wait for stage 1 (HID1 written + dirty 0xCAFEBABE at 0x4000)
		// Note: 0x304 is written into dirty L1D, so snoop-read 0x300 to observe RAM!
		bool ok_s1 = false;
		for (int i = 0; i < 4000; i++) {
			tick();
			if ((i % 40) == 39) {
				if (!issue_directed_snoop(0x300, false)) { std::fprintf(stderr, "FAIL: snoop timeout 1\n"); return false; }
				if (rd_ram32(0x304) == 1u) { ok_s1 = true; break; }
			}
		}
		if (!ok_s1) { std::fprintf(stderr, "FAIL: did not reach stage 1 (0x304=%08x)\n", rd_ram32(0x304)); return false; }

		// Check HID1 readout == 0xA0000000
		if (rd_ram32(0x300) != 0xA0000000u) {
			std::fprintf(stderr, "FAIL: HID1 got 0x%08x expected 0xA0000000\n", rd_ram32(0x300));
			return false;
		}
		// Check (A2) same-parity lwzu under MSR[SE]=1 trace
		if (!issue_directed_snoop(0x320, false) || !issue_directed_snoop(0x260, false) ||
		    !issue_directed_snoop(0x240, false) || !issue_directed_snoop(0x230, false) ||
		    !issue_directed_snoop(0x250, false)) return false;
		if (rd_ram32(0x260) != 0xD00u || rd_ram32(0x320) != 0xAB12CD34u || rd_ram32(0x324) != 0x0408u) {
			std::fprintf(stderr, "FAIL: same-parity lwzu+SE vec=0x%x r4=0x%08x r10=0x%08x\n",
			             rd_ram32(0x260), rd_ram32(0x320), rd_ram32(0x324));
			return false;
		}
		// Check (A3) user-mode unimplemented SPR 999 -> 0x0700 Illegal (SRR1[12]=0x00080000, NOT Priv 0x00040000)
		if (rd_ram32(0x240) != 0x700u || (rd_ram32(0x244) & 0x000C0000u) != 0x00080000u) {
			std::fprintf(stderr, "FAIL: user-mode illegal SPR 999 vec=0x%x srr1=0x%08x\n",
			             rd_ram32(0x240), rd_ram32(0x244));
			return false;
		}
		// Check (A4) eciwx (EAR[E]=0) -> 0x0300 DSI DSISR=0x00100000
		if (rd_ram32(0x230) != 0x300u || rd_ram32(0x23C) != 0x00100000u) {
			std::fprintf(stderr, "FAIL: eciwx DSI vec=0x%x dsisr=0x%08x\n",
			             rd_ram32(0x230), rd_ram32(0x23C));
			return false;
		}
		// Check (A5) FP unavailable -> 0x0800
		if (rd_ram32(0x250) != 0x800u) {
			std::fprintf(stderr, "FAIL: FP unavail vec=0x%x\n", rd_ram32(0x250));
			return false;
		}
		// Check (A6) lswx/stswx XER=0 and XER=7
		if (rd_ram32(0x328) != 0x777u || rd_ram32(0x32C) != 0x11223344u || rd_ram32(0x330) != 0x55667700u) {
			std::fprintf(stderr, "FAIL: lswx/stswx r16=0x%08x r19=0x%08x r20=0x%08x\n",
			             rd_ram32(0x328), rd_ram32(0x32C), rd_ram32(0x330));
			return false;
		}
		std::printf("  [PASS] Same-parity lwzu+SE, user-mode illegal SPR, eciwx DSI, FP-unavail 0x0800, lswx/stswx\n");

		// Test fetch_pause -> cpu_quiescent handshake!
		dut->fetch_pause = 1;
		bool got_quiet = false;
		for (int i = 0; i < 300; i++) {
			tick();
			if (dut->cpu_quiescent) { got_quiet = true; break; }
		}
		dut->fetch_pause = 0;
		if (!got_quiet) {
			std::fprintf(stderr, "FAIL: fetch_pause did not assert cpu_quiescent\n");
			return false;
		}
		std::printf("  [PASS] HID1=0xA0000000 & fetch_pause -> cpu_quiescent\n");

		// Test active DMA write snoop on 0x4000:
		// 1) L1D MUST write back dirty 0xCAFEBABE to RAM before snoop_ack!
		if (!issue_directed_snoop(0x4000, true)) { std::fprintf(stderr, "FAIL: DMA snoop 0x4000 timeout\n"); return false; }
		if (rd_ram32(0x4000) != 0xCAFEBABEu) {
			std::fprintf(stderr, "FAIL: dirty L1D writeback on snoop_we=1 got 0x%08x expected 0xCAFEBABE\n", rd_ram32(0x4000));
			return false;
		}
		// 2) DMA overwrites RAM[0x4000] = 0x13579BDF and wakes CPU via RAM[0x308]=1 (snoop_we=1)
		wr_ram32(0x4000, 0x13579BDFu);
		if (!issue_directed_snoop(0x300, true)) return false;
		wr_ram32(0x308, 1u);

		// Wait for stage 2 (CPU read 0x13579BDF and executed lwarx at 0x4100)
		bool ok_s2 = false;
		for (int i = 0; i < 4000; i++) {
			tick();
			if ((i % 40) == 39) {
				if (!issue_directed_snoop(0x300, false)) return false;
				if (rd_ram32(0x304) == 2u) { ok_s2 = true; break; }
			}
		}
		if (!ok_s2) { std::fprintf(stderr, "FAIL: did not reach stage 2\n"); return false; }
		if (rd_ram32(0x30C) != 0x13579BDFu) {
			std::fprintf(stderr, "FAIL: post-DMA-snoop CPU read got 0x%08x expected 0x13579BDF\n", rd_ram32(0x30C));
			return false;
		}
		std::printf("  [PASS] Active DMA write-snoop dirty WB (0xCAFEBABE) & invalidation (0x13579BDF)\n");

		// Invalidate CPU's lwarx granule at 0x4100 via DMA snoop_we=1, then release wait2!
		if (!issue_directed_snoop(0x4100, true)) return false;
		if (!issue_directed_snoop(0x300, true)) return false;
		wr_ram32(0x310, 1u);

		// Tick tb_tick to fire DEC (0x0900) and wait for stage 3
		bool ok_s3 = false;
		for (int i = 0; i < 4000; i++) {
			dut->tb_tick = (i & 1) ? 1 : 0;
			tick();
			if ((i % 40) == 39) {
				if (!issue_directed_snoop(0x300, false)) return false;
				if (rd_ram32(0x304) == 3u) { ok_s3 = true; break; }
			}
		}
		dut->tb_tick = 0;
		if (!ok_s3) { std::fprintf(stderr, "FAIL: did not reach stage 3\n"); return false; }
		if (!issue_directed_snoop(0x220, false)) return false;
		if (!issue_directed_snoop(0x4100, false)) return false;
		if ((rd_ram32(0x314) & 0x20000000u) != 0 || rd_ram32(0x4100) != 0x55AA1234u) {
			std::fprintf(stderr, "FAIL: DMA snoop did not cancel lwarx/stwcx. (CR=%08x mem=%08x)\n",
			             rd_ram32(0x314), rd_ram32(0x4100));
			return false;
		}
		if (rd_ram32(0x220) != 0x900u) {
			std::fprintf(stderr, "FAIL: DEC 0x0900 did not fire (vec=%08x)\n", rd_ram32(0x220));
			return false;
		}
		std::printf("  [PASS] DMA snoop lwarx/stwcx. invalidation & DEC 0x0900 interrupt\n");

		// Pulse ext_irq and wait for stage 4
		dut->ext_irq = 1;
		bool ok_s4 = false;
		for (int i = 0; i < 4000; i++) {
			tick();
			if (i == 30) dut->ext_irq = 0;
			if ((i % 40) == 39) {
				if (!issue_directed_snoop(0x300, false)) return false;
				if (rd_ram32(0x304) == 4u) { ok_s4 = true; break; }
			}
		}
		dut->ext_irq = 0;
		if (!ok_s4) { std::fprintf(stderr, "FAIL: did not reach stage 4\n"); return false; }
		if (!issue_directed_snoop(0x200, false)) return false;
		if (rd_ram32(0x210) != 0x500u) {
			std::fprintf(stderr, "FAIL: ext_irq 0x0500 did not fire (vec=%08x)\n", rd_ram32(0x210));
			return false;
		}
		std::printf("  [PASS] External IRQ 0x0500 interrupt\n");

		// Pulse bus_mchk_err for 1 cycle with MSR[ME]=1 -> must take 0x0200 with SRR1[13]=1 (TEA 0x00040000)!
		dut->bus_mchk_err = 1;
		tick();
		dut->bus_mchk_err = 0;
		for (int i = 0; i < 60; i++) tick();
		if (!issue_directed_snoop(0x200, false)) return false;
		if (rd_ram32(0x200) != 0x200u || (rd_ram32(0x204) & 0x00040000u) == 0) {
			std::fprintf(stderr, "FAIL: MCHK 0x0200 wrong vec=0x%08x srr1=0x%08x\n",
			             rd_ram32(0x200), rd_ram32(0x204));
			return false;
		}
		std::printf("  [PASS] Machine Check 0x0200 (MSR[ME]=1, SRR1 TEA bit=1)\n");

		// Release stage 4 wait loop so CPU disables ME=0 and reaches stage 5
		if (!issue_directed_snoop(0x300, true)) return false;
		wr_ram32(0x318, 1u);

		bool ok_s5 = false;
		for (int i = 0; i < 4000; i++) {
			tick();
			if ((i % 40) == 39) {
				if (!issue_directed_snoop(0x300, false)) return false;
				if (rd_ram32(0x304) == 5u) { ok_s5 = true; break; }
			}
		}
		if (!ok_s5) { std::fprintf(stderr, "FAIL: did not reach stage 5 after 0x0200 MCHK\n"); return false; }

		// Now MSR[ME]=0: pulse bus_mchk_err for 1 cycle -> checkstop MUST halt retirement!
		dut->bus_mchk_err = 1;
		tick();
		dut->bus_mchk_err = 0;
		for (int i = 0; i < 16; i++) tick();
		uint64_t ret_before = retired;
		for (int i = 0; i < 100; i++) tick();
		if (retired != ret_before) {
			std::fprintf(stderr, "FAIL: checkstop did not halt retirement (%llu -> %llu)\n",
			             static_cast<unsigned long long>(ret_before),
			             static_cast<unsigned long long>(retired));
			return false;
		}
		std::printf("  [PASS] Checkstop halt when bus_mchk_err asserted with MSR[ME]=0\n");
		return true;
	}

	// =========================================================================
	// Suite 6: 32 KB 604e L1I-Miss -> L1D Clean-Push Snoop & Concurrent DMA Torture
	// Verifies that dirty code written to L1D without dcbst/dcbf (as left behind
	// by 16 KB load-displacement flush loops) is pushed clean to L2 before L1I
	// fetches it, both after HID0[ICFI] and after icbi, under concurrent snoops.
	// =========================================================================
	bool run_604e_id_coherency_test() {
		std::printf("\n=== [ID_COHERENCY] 604/604e L1I-Miss -> L1D Clean-Push Snoop & Mid-Snoop Redirect ===\n");
		clear_ram();
		std::fill(rom.begin(), rom.end(), 0xFF);

		auto emit = [&](uint32_t &off, uint32_t insn) {
			put_rom_word(off, insn);
			off += 4;
		};
		auto op_addi  = [](uint32_t d, uint32_t a, int16_t imm)  { return (14u << 26) | (d << 21) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_addis = [](uint32_t d, uint32_t a, int16_t imm)  { return (15u << 26) | (d << 21) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_ori   = [](uint32_t a, uint32_t s, uint16_t imm) { return (24u << 26) | (s << 21) | (a << 16) | imm; };
		auto op_stw   = [](uint32_t s, uint32_t a, int16_t d)    { return (36u << 26) | (s << 21) | (a << 16) | (uint32_t(d) & 0xFFFFu); };
		auto op_divwd = [](uint32_t d, uint32_t a, uint32_t b)   { return (31u << 26) | (d << 21) | (a << 16) | (b << 11) | (491u << 1) | 1u; };
		auto op_bc    = [](uint32_t bo, uint32_t bi, int16_t rel){ return (16u << 26) | (bo << 21) | (bi << 16) | (uint32_t(rel) & 0xFFFCu); };
		auto op_mtspr = [](uint32_t spr, uint32_t s) {
			uint32_t sp = ((spr & 0x1Fu) << 5) | ((spr >> 5) & 0x1Fu);
			return (31u << 26) | (s << 21) | (sp << 11) | (467u << 1);
		};
		auto op_icbi  = [](uint32_t a, uint32_t b) { return (31u << 26) | (a << 16) | (b << 11) | (982u << 1); };
		auto op_isync = []() { return (19u << 26) | (150u << 1); };
		auto op_sync  = []() { return (31u << 26) | (598u << 1); };
		auto op_mtlr  = [](uint32_t s) { return (31u << 26) | (s << 21) | (8u << 16) | (467u << 1); };
		auto op_blrl  = []() { return (19u << 26) | (20u << 21) | (16u << 1) | 1u; };
		auto op_blr   = []() { return (19u << 26) | (20u << 21) | (16u << 1); };
		auto op_b     = [](int32_t rel) { return (18u << 26) | (uint32_t(rel) & 0x03FFFFFCu); };
		auto emit_li32 = [&](uint32_t &off, uint32_t reg, uint32_t val) {
			emit(off, op_addis(reg, 0, int16_t(val >> 16)));
			emit(off, op_ori(reg, reg, uint16_t(val & 0xFFFFu)));
		};

		// Program at 0xFFF00100:
		// 1. Enable L1I + L1D (HID0 = 0xCC00 -> ICE|DCE|ICFI|DCFI), sync, isync
		// 2. Write function v1 at RAM 0x6000 (spanning 2 cache lines: 0x6000..0x6024)
		//    WITHOUT dcbst/dcbf: returns r3 = 0x13572468!
		// 3. Invalidate L1I via HID0[ICFI], sync, isync, call 0x6000 via blrl, store r3 -> RAM[0x400]
		// 4. Overwrite function v2 at RAM 0x6000 (WITHOUT dcbst/dcbf): returns r3 = 0xCAFE55AA!
		// 5. Issue icbi on 0x6000 & 0x6020, sync, isync, call 0x6000 via blrl, store r3 -> RAM[0x404]
		// 6. Write mid-snoop branch-redirect test v3 at RAM 0x6100/0x6120/0x6180 (ALL dirty in L1D,
		//    NO dcbst/dcbf!): divw. + bgt +0x64 at line end 0x611C lets IF1 speculatively miss &
		//    snoop dirty line 0x6120 before redirecting mid-snoop to dirty line 0x6180 -> r3 = 0x5A5A9696!
		// 7. Store r3 -> RAM[0x40C], write completion marker RAM[0x408] = 0x12345678, sync, spin
		uint32_t o = 0x100;
		emit(o, op_ori(3, 0, 0xCC00));
		emit(o, op_mtspr(1008, 3)); // HID0 = ICE|DCE|ICFI|DCFI
		emit(o, op_sync());
		emit(o, op_isync());

		emit(o, op_addi(10, 0, 0x6000));
		// v1 @ 0x6000: lis r3, 0x1357; ori r3, r3, 0x2468; nop x6; blr (crosses into 0x6020!)
		emit_li32(o, 11, op_addis(3, 0, 0x1357));
		emit(o, op_stw(11, 10, 0x00));
		emit_li32(o, 11, op_ori(3, 3, 0x2468));
		emit(o, op_stw(11, 10, 0x04));
		emit_li32(o, 11, 0x60000000u); // nop
		for (int k = 2; k < 8; k++)
			emit(o, op_stw(11, 10, int16_t(k * 4)));
		emit_li32(o, 11, op_blr());
		emit(o, op_stw(11, 10, 0x20));
		// NO dcbst/dcbf! Only HID0[ICFI] + sync + isync!
		emit(o, op_ori(3, 0, 0xC800)); // ICE|DCE|ICFI
		emit(o, op_mtspr(1008, 3));
		emit(o, op_sync());
		emit(o, op_isync());
		emit(o, op_mtlr(10));
		emit(o, op_blrl());
		emit(o, op_stw(3, 0, 0x400));

		// v2 @ 0x6000: lis r3, 0xCAFE; ori r3, r3, 0x55AA (still dirty in L1D, NO dcbst/dcbf!)
		emit_li32(o, 11, op_addis(3, 0, int16_t(0xCAFE)));
		emit(o, op_stw(11, 10, 0x00));
		emit_li32(o, 11, op_ori(3, 3, 0x55AA));
		emit(o, op_stw(11, 10, 0x04));
		emit(o, op_addi(12, 0, 0x20));
		emit(o, op_icbi(0, 10));
		emit(o, op_icbi(10, 12));
		emit(o, op_sync());
		emit(o, op_isync());
		emit(o, op_mtlr(10));
		emit(o, op_blrl());
		emit(o, op_stw(3, 0, 0x404));

		// v3 @ 0x6100..0x618C: mid-snoop branch redirect from dirty 0x6120 to dirty 0x6180
		emit(o, op_addi(13, 0, 0x6100));
		emit_li32(o, 11, 0x60000000u); // nop x4 at 0x6100..0x610C
		for (int k = 0; k < 4; k++)
			emit(o, op_stw(11, 13, int16_t(k * 4)));
		emit_li32(o, 11, op_addi(4, 0, 100));
		emit(o, op_stw(11, 13, 0x10));
		emit_li32(o, 11, op_addi(5, 0, 10));
		emit(o, op_stw(11, 13, 0x14));
		emit_li32(o, 11, op_divwd(6, 4, 5)); // 17-cyc slow divide -> CR0[GT]=1
		emit(o, op_stw(11, 13, 0x18));
		emit_li32(o, 11, op_bc(12, 1, 0x64)); // bgt 0x6180 (from 0x611C; cold BTB falls through to 0x6120!)
		emit(o, op_stw(11, 13, 0x1C));
		// Wrong-path speculative dirty line @ 0x6120
		emit_li32(o, 11, op_addis(3, 0, int16_t(0xDEAD)));
		emit(o, op_stw(11, 13, 0x20));
		emit_li32(o, 11, op_ori(3, 3, 0xBEEF));
		emit(o, op_stw(11, 13, 0x24));
		emit_li32(o, 11, op_blr());
		emit(o, op_stw(11, 13, 0x28));
		// Taken redirect target dirty line @ 0x6180 (NO dcbst/dcbf!)
		emit_li32(o, 11, op_addis(3, 0, 0x5A5A));
		emit(o, op_stw(11, 13, 0x80));
		emit_li32(o, 11, op_ori(3, 3, 0x9696));
		emit(o, op_stw(11, 13, 0x84));
		emit_li32(o, 11, op_blr());
		emit(o, op_stw(11, 13, 0x88));
		// Only icbi + sync + isync (no dcbst/dcbf!)
		emit(o, op_icbi(0, 13));
		emit(o, op_addi(12, 0, 0x20));
		emit(o, op_icbi(13, 12));
		emit(o, op_addi(12, 0, 0x80));
		emit(o, op_icbi(13, 12));
		emit(o, op_sync());
		emit(o, op_isync());
		emit(o, op_mtlr(13));
		emit(o, op_blrl());
		emit(o, op_stw(3, 0, 0x40C));

		emit_li32(o, 11, 0x12345678u);
		emit(o, op_stw(11, 0, 0x408));
		emit(o, op_sync());
		emit(o, op_b(0));

		// Run 4 passes: both 604 (16 KB) and 604e (32 KB), with external snoops OFF
		// (proves internal L1I->L1D clean-push alone did it) and ON(1/11) with writes
		// (proves zero deadlock/arbitration hazard with concurrent DMA snoops).
		for (int pass = 0; pass < 4; pass++) {
			const bool m604e   = (pass >= 2);
			const bool ext_snp = ((pass & 1) != 0);
			clear_ram();
			lat_min        = 1;
			lat_max        = ext_snp ? 4 : 2;
			snoop_rate     = ext_snp ? 11 : 0;
			snoop_allow_we = ext_snp;
			reset_cpu(m604e, 0x4);

			bool done = false;
			for (int i = 0; i < 16000; i++) {
				tick();
				if ((i % 60) == 59) {
					uint32_t saved_rate = snoop_rate;
					snoop_rate = 0;
					if (!issue_directed_snoop(0x400, false)) {
						std::fprintf(stderr, "FAIL: ID_COHERENCY pass %d snoop timeout\n", pass);
						return false;
					}
					if (rd_ram32(0x408) == 0x12345678u) { done = true; break; }
					snoop_rate = saved_rate;
				}
			}
			snoop_rate = 0;
			if (!done) {
				std::fprintf(stderr, "FAIL: ID_COHERENCY pass %d (%s) timed out (r400=%08x r404=%08x r40c=%08x r408=%08x)\n",
				             pass, m604e ? "604e" : "604", rd_ram32(0x400), rd_ram32(0x404), rd_ram32(0x40C), rd_ram32(0x408));
				return false;
			}
			uint32_t v1 = rd_ram32(0x400);
			uint32_t v2 = rd_ram32(0x404);
			uint32_t v3 = rd_ram32(0x40C);
			uint32_t ram_code0 = rd_ram32(0x6000);
			uint32_t ram_code8 = rd_ram32(0x6020);
			uint32_t ram_tgt0  = rd_ram32(0x6180);
			if (v1 != 0x13572468u || v2 != 0xCAFE55AAu || v3 != 0x5A5A9696u ||
			    ram_code0 != op_addis(3, 0, int16_t(0xCAFE)) || ram_code8 != op_blr() ||
			    ram_tgt0 != op_addis(3, 0, 0x5A5A)) {
				std::fprintf(stderr, "FAIL: ID_COHERENCY pass %d (%s) v1=%08x v2=%08x v3=%08x ram[6000]=%08x ram[6180]=%08x\n",
				             pass, m604e ? "604e" : "604", v1, v2, v3, ram_code0, ram_tgt0);
				return false;
			}
			std::printf("  [PASS] pass %d (%s ext_snoop=%s): v1=0x%08x v2=0x%08x v3=0x%08x ram[6000]=0x%08x ram[6180]=0x%08x\n",
			            pass, m604e ? "604e" : "604", ext_snp ? "ON(1/11)" : "OFF", v1, v2, v3, ram_code0, ram_tgt0);
		}
		return true;
	}

	// =========================================================================
	// Suite 7: BTB cf Target-Grafting, Uncached-Fold & Fold-Wrap Regression
	// Exercises:
	//   (1) Same-set BTB eviction during in-flight not-taken cf (was_cf=1,
	//       BR_IMM) in LE=1+W=1 (604) and BE=0+W=0 (604e): verifies btb_target
	//       is atomically restored with btb_meta and never grafted from an
	//       intervening branch.
	//   (2) Self-modifying code under HID0[ICE]=0 without icbi/isync (verifies
	//       uncached fetches never execute stale fold/cf entries).
	//   (3) 18 back-to-back isync/icbi epoch increments forcing fold_wrap +
	//       btb_sweep mid-execution without corrupting folded targets.
	// =========================================================================
	bool run_btb_cf_graft_test() {
		std::printf("\n=== [BTB_CF_GRAFT] BTB cf Target-Grafting, Uncached Fold & Epoch-Wrap Regression ===\n");

		auto op_addi  = [](uint32_t d, uint32_t a, int16_t imm)  { return (14u << 26) | (d << 21) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_addis = [](uint32_t d, uint32_t a, int16_t imm)  { return (15u << 26) | (d << 21) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_ori   = [](uint32_t a, uint32_t s, uint16_t imm) { return (24u << 26) | (s << 21) | (a << 16) | imm; };
		auto op_cmpi  = [](uint32_t bf, uint32_t a, int16_t imm) { return (11u << 26) | (bf << 23) | (a << 16) | (uint32_t(imm) & 0xFFFFu); };
		auto op_stw   = [](uint32_t s, uint32_t a, int16_t d)    { return (36u << 26) | (s << 21) | (a << 16) | (uint32_t(d) & 0xFFFFu); };
		auto op_mtspr = [](uint32_t spr, uint32_t s) {
			uint32_t sp = ((spr & 0x1Fu) << 5) | ((spr >> 5) & 0x1Fu);
			return (31u << 26) | (s << 21) | (sp << 11) | (467u << 1);
		};
		auto op_icbi  = [](uint32_t a, uint32_t b) { return (31u << 26) | (a << 16) | (b << 11) | (982u << 1); };
		auto op_isync = []() { return (19u << 26) | (150u << 1); };
		auto op_sync  = []() { return (31u << 26) | (598u << 1); };
		auto op_rfi   = []() { return (19u << 26) | (50u << 1); };
		auto op_blr   = []() { return (19u << 26) | (20u << 21) | (16u << 1); };
		auto op_b     = [](int32_t rel, bool lk = false) { return (18u << 26) | (uint32_t(rel) & 0x03FFFFFCu) | (lk ? 1u : 0u); };
		auto op_bc    = [](uint32_t bo, uint32_t bi, int16_t rel) { return (16u << 26) | (bo << 21) | (bi << 16) | (uint32_t(rel) & 0xFFFCu); };

		for (int pass = 0; pass < 2; pass++) {
			const bool le_mode = (pass == 0);
			const bool m604e   = (pass == 1);
			clear_ram();
			std::fill(rom.begin(), rom.end(), 0xFF);

			auto emit_rom = [&](uint32_t &off, uint32_t insn) {
				put_rom_word(off, insn);
				off += 4;
			};
			auto emit_code = [&](uint32_t va, uint32_t insn) {
				wr_ram32(le_mode ? (va ^ 4u) : va, insn);
			};

			// Boot stub at 0xFFF00100: setup BAT0 (W=1 in LE pass, W=0 in BE pass), enable L1I/L1D, rfi -> 0x3F00
			uint32_t o = 0x100;
			emit_rom(o, op_ori(4, 0, 0x1FFF)); // BAT0U: 256MB at 0x00000000, Vs=1, Vp=1
			emit_rom(o, op_ori(5, 0, le_mode ? 0x0052 : 0x0012)); // BAT0L: W=1/0, I=0, M=1, PP=2
			emit_rom(o, op_mtspr(528, 4)); emit_rom(o, op_mtspr(529, 5));
			emit_rom(o, op_mtspr(536, 4)); emit_rom(o, op_mtspr(537, 5));
			emit_rom(o, op_ori(6, 0, 0xCC00)); // HID0: ICE|DCE|ICFI|DCFI
			emit_rom(o, op_mtspr(1008, 6));
			emit_rom(o, op_sync());
			emit_rom(o, op_isync());
			emit_rom(o, op_ori(16, 0, 0x3F00));
			emit_rom(o, op_ori(17, 0, le_mode ? 0x3031 : 0x3030)); // FP|ME|IR|DR|(LE)
			emit_rom(o, op_mtspr(26, 16));
			emit_rom(o, op_mtspr(27, 17));
			emit_rom(o, op_rfi());

			// Warmup loop past 1024-cycle cold BTB sweep
			emit_code(0x3F00, op_addi(15, 0, 220));
			emit_code(0x3F04, op_addi(15, 15, -1));
			emit_code(0x3F08, op_cmpi(0, 15, 0));
			emit_code(0x3F0C, op_bc(4, 2, -8));
			emit_code(0x3F10, op_b(0x4000 - 0x3F10));

			// (1) Direct BTB cf target-grafting test:
			// btb_index(0x4104) = 0x041 ^ 0x004 = 0x045 (A: addi r10,r10,1; beq 0x4120)
			// btb_index(0x5100) = 0x040 ^ 0x005 = 0x045 (C: fills way 1 -> sets LRU=way 0)
			// btb_index(0x610C) = 0x043 ^ 0x006 = 0x045 (B: b +4 -> evicts way 0 target=0x6110 while A is in flight!)
			// btb_index(0x6110) = 0x044 ^ 0x006 = 0x042 (trampoline -> predicted jump straight to A=0x4104!)
			emit_code(0x4000, op_addi(10, 0, 0));
			emit_code(0x4004, op_addi(11, 0, 0));
			emit_code(0x4008, op_addi(12, 0, 0));
			// Step 1: warm 0x6110 -> 0x4104 (r3=0 -> beq taken -> learns cf at 0x4104 in way 0, target=0x4120)
			emit_code(0x400C, op_addi(3, 0, 0));
			emit_code(0x4010, op_cmpi(0, 3, 0));
			emit_code(0x4014, op_b(0x6110 - 0x4014, true));
			// Step 2: C (0x5100) fills way 1 of set 0x045 -> LRU = way 0
			emit_code(0x4018, op_b(0x5100 - 0x4018, true));
			// Step 3: r3=1 (not taken!), call B (0x610C) -> 0x6110 -> 0x4104 (in-flight eviction of way 0!)
			emit_code(0x401C, op_addi(3, 0, 1));
			emit_code(0x4020, op_cmpi(0, 3, 0));
			emit_code(0x4024, op_b(0x610C - 0x4024, true));
			// Step 4: r3=0 (taken!), call 0x4104 -> MUST jump to 0x4120 (r11++), NEVER grafted 0x6110!
			emit_code(0x4028, op_addi(3, 0, 0));
			emit_code(0x402C, op_cmpi(0, 3, 0));
			emit_code(0x4030, op_b(0x4104 - 0x4030, true));

			// (2) Uncached HID0[ICE]=0 SMC without icbi/isync:
			// First warm 0x4200 (addi r12, r12, 1; b 0x4210) while ICE=1 -> learns fold at 0x4200!
			emit_code(0x4034, op_b(0x4200 - 0x4034, true));
			// Disable L1I (ICE=0, DCE=1) so fetches become uncached; overwrite 0x4204 (b 0x4210 -> addi r12, r12, 10)
			// WITHOUT icbi or isync, then call 0x4200: must execute 0x4204 (+10), NOT stale folded b 0x4210!
			emit_code(0x4038, op_ori(6, 0, 0x4000)); // HID0 = DCE only (ICE=0!)
			emit_code(0x403C, op_mtspr(1008, 6));
			emit_code(0x4040, op_sync());
			emit_code(0x4044, op_isync());
			// Also warm 0x4200 once while ICE=0, then overwrite 0x4204 without any icbi/isync!
			emit_code(0x4048, op_b(0x4200 - 0x4048, true));
			emit_code(0x404C, op_ori(7, 0, 0x4204));
			emit_code(0x4050, op_addis(8, 0, int16_t(op_addi(12, 12, 10) >> 16)));
			emit_code(0x4054, op_ori(8, 8, uint16_t(op_addi(12, 12, 10) & 0xFFFFu)));
			emit_code(0x4058, op_stw(8, 7, 0));
			emit_code(0x405C, op_sync());
			emit_code(0x4060, op_b(0x4200 - 0x4060, true));

			// (3) Re-enable ICE=1 and run 18 back-to-back icbi + isync epoch steps (triggers fold_wrap + btb_sweep!)
			emit_code(0x4064, op_ori(6, 0, 0xCC00));
			emit_code(0x4068, op_mtspr(1008, 6));
			emit_code(0x406C, op_sync());
			emit_code(0x4070, op_isync());
			emit_code(0x4074, op_addi(14, 0, 18));
			emit_code(0x4078, op_icbi(0, 7));
			emit_code(0x407C, op_isync());
			emit_code(0x4080, op_addi(14, 14, -1));
			emit_code(0x4084, op_cmpi(0, 14, 0));
			emit_code(0x4088, op_bc(4, 2, -16)); // bne 0x4078

			// Call 0x4104 one more time (r3=0 -> r11++) and store results at 0x500..0x50C
			emit_code(0x408C, op_b(0x4104 - 0x408C, true));
			emit_code(0x4090, op_stw(10, 0, 0x500)); // r10 == 4
			emit_code(0x4094, op_stw(11, 0, 0x504)); // r11 == 3
			emit_code(0x4098, op_stw(12, 0, 0x508)); // r12 == 1 + 1 + 1 + 10 = 13
			emit_code(0x409C, op_addis(9, 0, 0x55AA));
			emit_code(0x40A0, op_ori(9, 9, 0xF00D));
			emit_code(0x40A4, op_stw(9, 0, 0x50C));
			emit_code(0x40A8, op_sync());
			emit_code(0x40AC, op_b(0));

			// Subroutines
			emit_code(0x4104, op_addi(10, 10, 1));
			emit_code(0x4108, op_bc(12, 2, 0x4120 - 0x4108)); // beq 0x4120
			emit_code(0x410C, op_blr());
			emit_code(0x4120, op_addi(11, 11, 1));
			emit_code(0x4124, op_blr());
			emit_code(0x4200, op_addi(12, 12, 1));
			emit_code(0x4204, op_b(0x4210 - 0x4204));
			emit_code(0x4208, op_blr());
			emit_code(0x4210, op_blr());
			emit_code(0x5100, op_b(0x5110 - 0x5100));
			emit_code(0x5110, op_blr());
			emit_code(0x610C, op_b(4));
			emit_code(0x6110, op_b(0x4104 - 0x6110));

			lat_min        = 1;
			lat_max        = 2;
			snoop_rate     = 0;
			snoop_allow_we = false;
			reset_cpu(m604e, 0x4);

			auto rd_res = [&](uint32_t va) { return rd_ram32(le_mode ? (va ^ 4u) : va); };
			bool done = false;
			for (int i = 0; i < 20000; i++) {
				tick();
				if ((i % 100) == 99) {
					if (!issue_directed_snoop(0x500, false)) {
						std::fprintf(stderr, "FAIL: BTB_CF_GRAFT pass %d snoop timeout\n", pass);
						return false;
					}
					if (rd_res(0x50C) == 0x55AAF00Du) { done = true; break; }
				}
			}
			if (!done) {
				std::fprintf(stderr, "FAIL: BTB_CF_GRAFT pass %d (%s) timed out (graft loop or hang! r10=%u r11=%u r12=%u)\n",
				             pass, le_mode ? "LE1/604" : "BE0/604e", rd_res(0x500), rd_res(0x504), rd_res(0x508));
				return false;
			}
			uint32_t r10 = rd_res(0x500), r11 = rd_res(0x504), r12 = rd_res(0x508);
			if (r10 != 4u || r11 != 3u || r12 != 13u) {
				std::fprintf(stderr, "FAIL: BTB_CF_GRAFT pass %d (%s) mismatch: r10=%u(exp 4) r11=%u(exp 3) r12=%u(exp 13)\n",
				             pass, le_mode ? "LE1/604" : "BE0/604e", r10, r11, r12);
				return false;
			}
			std::printf("  [PASS] pass %d (%s): cf-graft clean (r10=%u r11=%u), ICE=0 SMC clean (r12=%u), 18x epoch-wrap clean\n",
			            pass, le_mode ? "LE1/604" : "BE0/604e", r10, r11, r12);
		}
		return true;
	}
};

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	std::string base_rom = "../ppc_isa_suite/ppc604_base_isa.rom";
	std::string sup_rom  = "../ppc_isa_suite/ppc604_sup_full.rom";
	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--base-rom") == 0 && i + 1 < argc) base_rom = argv[++i];
		else if (std::strcmp(argv[i], "--sup-rom") == 0 && i + 1 < argc) sup_rom = argv[++i];
	}

	CoreHarness h;
	bool all_ok = true;

	// 1. ppc604_base_isa.rom (604 16KB, clean)
	all_ok &= h.run_rom_test("BASE_ISA_604", base_rom, "BASE_ISA PASS (10/10)",
	                         false, 1, 1, 0, false).passed;
	// 2. ppc604_base_isa.rom (604e 32KB + random latency 1..5 + DMA snoop torture!)
	all_ok &= h.run_rom_test("BASE_ISA_604E_SNOOP", base_rom, "BASE_ISA PASS (10/10)",
	                         true, 1, 5, 29, true).passed;
	// 3. ppc604_sup_full.rom (604 16KB, PVR=0x00040303)
	all_ok &= h.run_rom_test("SUP_FULL_604", sup_rom, "SUP_FULL PASS",
	                         false, 1, 2, 0, false).passed;
	// 4. ppc604_sup_full.rom (604e 32KB, PVR=0x00090204 + random latency + DMA snoop torture!)
	all_ok &= h.run_rom_test("SUP_FULL_604E_SNOOP", sup_rom, "SUP_FULL PASS",
	                         true, 1, 5, 37, true).passed;
	// 5. Directed hardware hooks & coherency tests
	all_ok &= h.run_directed_hook_tests();
	// 6. 32 KB 604e L1I-miss -> L1D clean-push snoop & concurrent DMA torture
	all_ok &= h.run_604e_id_coherency_test();
	// 7. BTB cf target-grafting, uncached-fold & epoch-wrap regression
	all_ok &= h.run_btb_cf_graft_test();

	if (!all_ok) {
		std::fprintf(stderr, "\n=== PPC604_CORE VERIFICATION: FAILED ===\n");
		return 1;
	}
	std::printf("\n=== PPC604_CORE VERIFICATION: ALL 7 SUITES PASSED ===\n");
	return 0;
}
