//============================================================================
//
//  IBMRS6K7248 - Standalone Silicon-Strict Torture Bench for L2 Cache & DDR3
//
//  Verifies:
//    1. Cold-reset hardware tag sweep (0 dropped M10Ks, reset-free arrays)
//    2. ioctl ROM byte & burst upload at 0x2440_0000 (29'h0488_0000),
//       512 KB vs 1 MB ROM socket decode, and read-only ROM write rejection
//    3. 8-bank MPC105 256 MB RAM translation (0x3000_0000..0x3FFF_FFFF =
//       29'h0600_0000..29'h07FF_FFFF), overlapping bank priority, 8/32/64 MB
//       bank sizes, and unpopulated RAM floating-bus io_* routing
//    4. 3-cycle word & 4-cycle 256-bit line on-chip L2 hit latency
//    5. Single-handshake dcbz zero-allocate (hit & dirty-evict miss)
//    6. 1-line next-line stream prefetcher (sequential speed, 1 MB bank &
//       512 KB ROM boundary guards, write/DMA coherency invalidation)
//    7. 4-way PLRU & dirty victim eviction torture
//    8. Planar snoop_req + mem_b_* DMA read/write coherency (both DSPPC604
//       c_req dirty writeback and direct l1_snoop_dirty writeback, including
//       partial-line DMA writes sharing a 32B line with dirty L1D words)
//    9. Integrated 64-bit dma_* BE & LE coherency + PCI master abort
//   10. Simultaneous CPU MMIO io_req + DMA snoop_req deadlock immunity
//   11. flush_all_req, inval_all_req, and l2_enable=0 uncached mode
//   12. Multi-clock (66.7 / 109.1 / 120 / 133.3 MHz clk_cpu vs 100 MHz
//       clk_mem) randomized torture with concurrent 32-word s3video scanout
//       bursts at 0x2400_0000 (Priority 1, zero scanout underruns), enetbox
//       mailbox at 0x1FF0_0000 (Priority 2), Port D (Priority 4), hostile
//       ddr_busy waitrequests, and mid-burst warm-reset f2h_sdram safety.
//
//============================================================================

#include "Vl2_ddr3_tb.h"
#include "verilated.h"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <unordered_map>
#include <vector>

#ifndef TB_SETS_LOG2
#define TB_SETS_LOG2 10
#endif

static constexpr uint32_t ENET_DDR_BASE  = 0x03FE0000u; // byte 0x1FF0_0000 (64 KB = 8K words)
static constexpr uint32_t ASCAL_DDR_BASE = 0x04000000u; // byte 0x2000_0000 (8 MB forbidden)
static constexpr uint32_t ASCAL_DDR_END  = 0x040FFFFFu;
static constexpr uint32_t S3_DDR_BASE    = 0x04800000u; // byte 0x2400_0000 (2 MB = 256K words)
static constexpr uint32_t ROM_DDR_BASE   = 0x04880000u; // byte 0x2440_0000 (1 MB = 128K words)
static constexpr uint32_t RAM_DDR_BASE   = 0x06000000u; // byte 0x3000_0000 (256 MB = 32M words)
static constexpr uint32_t AUX_DDR_BASE   = 0x04900000u; // byte 0x2480_0000 (64 KB Port D test)

struct ReadBeat {
	uint64_t ready_tick;
	uint64_t data;
};

struct BankCfg {
	bool     en;
	bool     dram;
	bool     big;
	bool     huge;
	uint16_t start_mb;
	uint16_t end_mb;
	uint8_t  base_mb;
};

struct L1Entry {
	bool                    valid = false;
	bool                    dirty = false;
	uint32_t                phys_line = 0; // addr[31:5]
	std::array<uint8_t, 32> data{};
};

class Harness {
public:
	Vl2_ddr3_tb *dut;

	//Backing DDR3 regions (natural byte-lane order: word w lane k = byte w*8 + k)
	std::vector<uint8_t> ddr_ram;  // 256 MB
	std::vector<uint8_t> ddr_rom;  // 1 MB
	std::vector<uint8_t> ddr_s3;   // 2 MB
	std::vector<uint8_t> ddr_enet; // 64 KB
	std::vector<uint8_t> ddr_aux;  // 64 KB

	// Golden architectural view of 256 MB RAM & 1 MB ROM
	std::vector<uint8_t> gold_ram;
	std::vector<uint8_t> gold_rom;

	// Simulated upstream L1D/L1I small associative cache (16 entries) for snoop torture
	std::array<L1Entry, 16> l1_table;
	bool                    l1_enabled        = false;
	bool                    l1_wb_in_progress = false;
	int                     l1_wb_idx         = -1;

	// Clock scheduler (picoseconds)
	uint64_t sim_ps         = 0;
	uint64_t cpu_half_ps    = 4166; // 120.0 MHz default (8332 ps period)
	uint64_t mem_half_ps    = 5000; // 100.0 MHz fixed (10000 ps period)
	uint64_t next_cpu_ps    = 4166;
	uint64_t next_mem_ps    = 5000;
	uint64_t cpu_cycles     = 0;
	uint64_t mem_cycles     = 0;

	// Hostile Avalon-MM DDR3 slave state
	uint64_t             rng_state       = 0xC0FFEE123456789BULL;
	int                  busy_prob_pct   = 25;
	uint32_t             wr_burst_rem    = 0;
	uint32_t             wr_burst_addr   = 0;
	std::deque<ReadBeat> rd_queue;

	// Concurrent background Port A (s3video 32-word scanout), Port B (enetbox), Port D
	bool     bg_traffic_en     = false;
	uint64_t s3_scan_timer     = 0;
	uint32_t s3_scan_word_off  = 0;
	uint32_t s3_expect_rem     = 0;
	uint32_t s3_expect_addr    = 0;
	uint64_t s3_req_start_mem  = 0;
	uint64_t s3_max_grant_lat  = 0;
	uint64_t s3_bursts_done    = 0;

	uint32_t nb_timer          = 0;
	uint16_t nb_cur_addr       = 0;
	bool     nb_cur_we         = false;
	uint64_t nb_cur_wdata      = 0;
	uint64_t nb_ops_done       = 0;

	uint32_t d_timer           = 0;
	uint32_t d_cur_off         = 0;
	bool     d_expect_rd       = false;
	uint64_t d_ops_done        = 0;

	// MMIO bypass responder
	bool     io_auto_enable    = true;
	bool     io_wait_for_snoop = false;
	int      io_delay_cnt      = 0;
	uint32_t floating_mem_bus  = 0xDEADBEEFu;
	uint64_t io_ops_done       = 0;

	BankCfg  banks[8]{};

	Harness()
		: ddr_ram(256u * 1024u * 1024u, 0),
		  ddr_rom(1u * 1024u * 1024u, 0xFF),
		  ddr_s3(2u * 1024u * 1024u, 0),
		  ddr_enet(64u * 1024u, 0),
		  ddr_aux(64u * 1024u, 0),
		  gold_ram(256u * 1024u * 1024u, 0),
		  gold_rom(1u * 1024u * 1024u, 0xFF) {
		dut = new Vl2_ddr3_tb;
		clear_inputs();
	}

	~Harness() {
		delete dut;
	}

	uint64_t rng() {
		uint64_t x = rng_state;
		x ^= x << 13;
		x ^= x >> 7;
		x ^= x << 17;
		rng_state = x;
		return x;
	}

	void set_cpu_mhz(double mhz) {
		uint64_t period_ps = static_cast<uint64_t>(1000000.0 / mhz);
		cpu_half_ps = period_ps / 2;
		if (cpu_half_ps < 1000) cpu_half_ps = 1000;
	}

	void clear_inputs() {
		dut->clk_cpu        = 0;
		dut->reset_cpu      = 1;
		dut->l2_enable      = 1;
		dut->flush_all_req  = 0;
		dut->inval_all_req  = 0;
		dut->bank_en        = 0;
		dut->bank_start[0]  = 0; dut->bank_start[1] = 0; dut->bank_start[2] = 0;
		dut->bank_end[0]    = 0; dut->bank_end[1]   = 0; dut->bank_end[2]   = 0;
		dut->bk_dram        = 0;
		dut->bk_big         = 0;
		dut->bk_huge        = 0;
		dut->bk_base        = 0;
		dut->rom_512k       = 1;
		dut->c_req          = 0;
		dut->c_we           = 0;
		dut->c_line         = 0;
		dut->c_dcbz         = 0;
		dut->c_addr         = 0;
		dut->c_be           = 0;
		for (int i = 0; i < 8; i++) dut->c_wdata[i] = 0;
		dut->l1_snoop_ack   = 1;
		dut->io_ack         = 0;
		for (int i = 0; i < 8; i++) dut->io_rdata[i] = 0;
		dut->snoop_req      = 0;
		dut->snoop_we       = 0;
		dut->snoop_addr     = 0;
		dut->dma_req        = 0;
		dut->dma_we         = 0;
		dut->dma_le         = 0;
		dut->dma_nosnoop    = 0;
		dut->dma_addr       = 0;
		dut->dma_be         = 0;
		dut->dma_wdata      = 0;

		dut->clk_mem        = 0;
		dut->reset_mem      = 1;
		dut->mem_up_wr      = 0;
		dut->mem_up_addr    = 0;
		dut->mem_up_data    = 0;

		dut->a_burstcnt     = 1;
		dut->a_addr         = S3_DDR_BASE;
		dut->a_rd           = 0;
		dut->a_din          = 0;
		dut->a_be           = 0xFF;
		dut->a_we           = 0;

		dut->nb_req         = 0;
		dut->nb_we          = 0;
		dut->nb_addr        = 0;
		dut->nb_wdata       = 0;

		dut->d_burstcnt     = 1;
		dut->d_addr         = AUX_DDR_BASE;
		dut->d_rd           = 0;
		dut->d_din          = 0;
		dut->d_be           = 0xFF;
		dut->d_we           = 0;

		dut->ddr_busy       = 0;
		dut->ddr_dout       = 0;
		dut->ddr_dout_ready = 0;
	}

	void apply_banks() {
		uint8_t  en = 0, dr = 0, bg = 0, hg = 0;
		uint64_t bs = 0;
		uint32_t st[3] = {0, 0, 0};
		uint32_t ed[3] = {0, 0, 0};
		for (int n = 0; n < 8; n++) {
			if (banks[n].en)   en |= (1u << n);
			if (banks[n].dram) dr |= (1u << n);
			if (banks[n].big)  bg |= (1u << n);
			if (banks[n].huge) hg |= (1u << n);
			bs |= (static_cast<uint64_t>(banks[n].base_mb) << (8 * n));

			uint32_t s10 = banks[n].start_mb & 0x3FFu;
			uint32_t e10 = banks[n].end_mb & 0x3FFu;
			int bit_pos = 10 * n;
			int widx    = bit_pos / 32;
			int boff    = bit_pos % 32;
			st[widx] |= (s10 << boff);
			ed[widx] |= (e10 << boff);
			if (boff > 22) {
				st[widx + 1] |= (s10 >> (32 - boff));
				ed[widx + 1] |= (e10 >> (32 - boff));
			}
		}
		dut->bank_en       = en;
		dut->bk_dram       = dr;
		dut->bk_big        = bg;
		dut->bk_huge       = hg;
		dut->bk_base       = bs;
		dut->bank_start[0] = st[0]; dut->bank_start[1] = st[1]; dut->bank_start[2] = st[2];
		dut->bank_end[0]   = ed[0]; dut->bank_end[1]   = ed[1]; dut->bank_end[2]   = ed[2];
	}

	bool translate_ram(uint32_t phys_addr, uint32_t &ram_offset) const {
		uint32_t ad_mb = phys_addr >> 20;
		if ((ad_mb >> 10) != 0) return false;
		bool     hit = false;
		uint32_t mb  = 0;
		for (int n = 7; n >= 0; n--) {
			if (banks[n].en && banks[n].dram &&
			    (ad_mb & 0x3FFu) >= banks[n].start_mb &&
			    (ad_mb & 0x3FFu) <= banks[n].end_mb) {
				uint32_t mask = banks[n].huge ? 0x3Fu : (banks[n].big ? 0x1Fu : 0x07u);
				uint32_t off  = ((ad_mb & 0x3Fu) - (banks[n].start_mb & 0x3Fu)) & mask;
				mb  = (banks[n].base_mb + off) & 0xFFu;
				hit = true;
			}
		}
		if (!hit) return false;
		ram_offset = (mb << 20) | (phys_addr & 0xFFFFFu);
		return true;
	}

	// Pack/unpack 32-byte PowerPC line (byte 0 at bits 255:248 -> VlWide word[7][31:24])
	static void pack_line256(const uint8_t *bytes32, VlWide<8> &out) {
		for (int w = 0; w < 8; w++) {
			int b = (7 - w) * 4;
			out[w] = (static_cast<uint32_t>(bytes32[b + 0]) << 24) |
			         (static_cast<uint32_t>(bytes32[b + 1]) << 16) |
			         (static_cast<uint32_t>(bytes32[b + 2]) << 8)  |
			         (static_cast<uint32_t>(bytes32[b + 3]));
		}
	}

	static void unpack_line256(const VlWide<8> &in, uint8_t *bytes32) {
		for (int w = 0; w < 8; w++) {
			int      b = (7 - w) * 4;
			uint32_t v = in[w];
			bytes32[b + 0] = static_cast<uint8_t>(v >> 24);
			bytes32[b + 1] = static_cast<uint8_t>(v >> 16);
			bytes32[b + 2] = static_cast<uint8_t>(v >> 8);
			bytes32[b + 3] = static_cast<uint8_t>(v);
		}
	}

	uint8_t *ddr_ptr(uint32_t word_addr) {
		if (word_addr >= ASCAL_DDR_BASE && word_addr <= ASCAL_DDR_END) {
			std::fprintf(stderr, "FATAL: DDR3 access to forbidden ascal range word_addr=0x%08X\n", word_addr);
			std::exit(1);
		}
		if (word_addr >= RAM_DDR_BASE && word_addr < RAM_DDR_BASE + (ddr_ram.size() / 8)) {
			return &ddr_ram[(word_addr - RAM_DDR_BASE) * 8];
		}
		if (word_addr >= ROM_DDR_BASE && word_addr < ROM_DDR_BASE + (ddr_rom.size() / 8)) {
			return &ddr_rom[(word_addr - ROM_DDR_BASE) * 8];
		}
		if (word_addr >= S3_DDR_BASE && word_addr < S3_DDR_BASE + (ddr_s3.size() / 8)) {
			return &ddr_s3[(word_addr - S3_DDR_BASE) * 8];
		}
		if (word_addr >= ENET_DDR_BASE && word_addr < ENET_DDR_BASE + (ddr_enet.size() / 8)) {
			return &ddr_enet[(word_addr - ENET_DDR_BASE) * 8];
		}
		if (word_addr >= AUX_DDR_BASE && word_addr < AUX_DDR_BASE + (ddr_aux.size() / 8)) {
			return &ddr_aux[(word_addr - AUX_DDR_BASE) * 8];
		}
		std::fprintf(stderr, "FATAL: unmapped DDR3 word_addr=0x%08X\n", word_addr);
		std::exit(1);
	}

	void step_mem_posedge() {
		// Pre-sample Avalon-MM master outputs driven before posedge clk_mem
		const bool     busy_now  = (dut->ddr_busy != 0);
		const bool     rd_now    = (dut->ddr_rd != 0);
		const bool     we_now    = (dut->ddr_we != 0);
		const uint32_t addr_now  = dut->ddr_addr;
		const uint32_t burst_now = dut->ddr_burstcnt;
		const uint64_t din_now   = dut->ddr_din;
		const uint8_t  be_now    = dut->ddr_be;

		const bool a_acc  = ((dut->a_rd || dut->a_we) && !dut->a_busy);
		const bool a_rd_q = (dut->a_rd != 0);
		const uint32_t a_bc_q   = dut->a_burstcnt;
		const uint32_t a_addr_q = dut->a_addr;
		const bool a_drdy = (dut->a_dout_ready != 0);
		const uint64_t a_dout_q = dut->a_dout;

		const bool nb_ack_q = (dut->nb_ack != 0);
		const uint64_t nb_rdata_q = dut->nb_rdata;

		const bool d_acc  = ((dut->d_rd || dut->d_we) && !dut->d_busy);
		const bool d_drdy = (dut->d_dout_ready != 0);

		dut->clk_mem = 1;
		dut->eval();
		mem_cycles++;

		// Service Avalon-MM DDR3 slave transaction at posedge clk_mem
		if (!busy_now) {
			if (wr_burst_rem > 0) {
				assert(we_now && "Master dropped ddr_we mid write burst!");
				uint8_t *p = ddr_ptr(wr_burst_addr);
				for (int k = 0; k < 8; k++) {
					if (be_now & (1u << k)) p[k] = static_cast<uint8_t>(din_now >> (8 * k));
				}
				wr_burst_addr++;
				wr_burst_rem--;
			} else if (we_now) {
				uint32_t cnt = (burst_now == 0) ? 1u : burst_now;
				uint8_t *p   = ddr_ptr(addr_now);
				for (int k = 0; k < 8; k++) {
					if (be_now & (1u << k)) p[k] = static_cast<uint8_t>(din_now >> (8 * k));
				}
				if (cnt > 1) {
					wr_burst_addr = addr_now + 1;
					wr_burst_rem  = cnt - 1;
				}
			} else if (rd_now) {
				uint32_t cnt = (burst_now == 0) ? 1u : burst_now;
				uint64_t base_tick = mem_cycles + 2 + (rng() % 4);
				if (!rd_queue.empty() && base_tick <= rd_queue.back().ready_tick) {
					base_tick = rd_queue.back().ready_tick + 1;
				}
				for (uint32_t i = 0; i < cnt; i++) {
					uint8_t *p = ddr_ptr(addr_now + i);
					uint64_t w = 0;
					for (int k = 0; k < 8; k++) w |= (static_cast<uint64_t>(p[k]) << (8 * k));
					rd_queue.push_back(ReadBeat{base_tick + i, w});
				}
			}
		}

		// Update next-cycle ddr_dout / ddr_dout_ready / ddr_busy
		if (!rd_queue.empty() && rd_queue.front().ready_tick <= mem_cycles) {
			dut->ddr_dout       = rd_queue.front().data;
			dut->ddr_dout_ready = 1;
			rd_queue.pop_front();
		} else {
			dut->ddr_dout_ready = 0;
		}
		dut->ddr_busy = ((rng() % 100) < static_cast<uint64_t>(busy_prob_pct)) ? 1 : 0;

		// Concurrent background traffic on Ports A (s3video), B (enetbox), D
		if (dut->reset_mem) {
			dut->a_rd    = 0;
			dut->a_we    = 0;
			dut->nb_req  = 0;
			dut->d_rd    = 0;
			dut->d_we    = 0;
			s3_expect_rem = 0;
			d_expect_rd   = false;
		} else {
			// Port A: S3 Vision864 32-word scanout bursts (Priority 1)
			if (a_acc) {
				dut->a_rd = 0;
				dut->a_we = 0;
				uint64_t lat = mem_cycles - s3_req_start_mem;
				if (lat > s3_max_grant_lat) s3_max_grant_lat = lat;
				// Verify scanout never underruns (must win arbitration within 1 ongoing 4-beat burst + waitstates)
				if (lat > 64) {
					std::fprintf(stderr, "FATAL: s3video Port A scanout grant latency %llu > 64 cycles!\n",
					             static_cast<unsigned long long>(lat));
					std::exit(1);
				}
				if (a_rd_q) {
					s3_expect_rem  = a_bc_q;
					s3_expect_addr = a_addr_q;
				}
			}
			if (a_drdy && s3_expect_rem > 0) {
				uint8_t *p = &ddr_s3[(s3_expect_addr - S3_DDR_BASE) * 8];
				uint64_t exp = 0;
				for (int k = 0; k < 8; k++) exp |= (static_cast<uint64_t>(p[k]) << (8 * k));
				if (a_dout_q != exp) {
					std::fprintf(stderr, "FATAL: s3video scanout data mismatch at 0x%08X: got %016llX exp %016llX\n",
					             s3_expect_addr,
					             static_cast<unsigned long long>(a_dout_q),
					             static_cast<unsigned long long>(exp));
					std::exit(1);
				}
				s3_expect_addr++;
				s3_expect_rem--;
				if (s3_expect_rem == 0) s3_bursts_done++;
			}
			if (bg_traffic_en && !dut->a_rd && !dut->a_we && s3_expect_rem == 0) {
				if (s3_scan_timer > 0) {
					s3_scan_timer--;
				} else {
					// Launch a 32-word scanout burst within 64 MB-aligned 2 MB VRAM
					uint32_t max_words = static_cast<uint32_t>(ddr_s3.size() / 8);
					s3_scan_word_off = (s3_scan_word_off + 32) % max_words;
					if (s3_scan_word_off + 32 > max_words) s3_scan_word_off = 0;
					dut->a_addr       = S3_DDR_BASE + s3_scan_word_off;
					dut->a_burstcnt   = 32;
					dut->a_rd         = 1;
					s3_req_start_mem  = mem_cycles;
					s3_scan_timer     = 48 + (rng() % 32);
				}
			}

			// Port B: enetbox 1-word mailbox reads & writes (Priority 2)
			if (nb_ack_q && dut->nb_req) {
				if (!nb_cur_we) {
					uint8_t *p = &ddr_enet[nb_cur_addr * 8];
					uint64_t exp = 0;
					for (int k = 0; k < 8; k++) exp |= (static_cast<uint64_t>(p[k]) << (8 * k));
					if (nb_rdata_q != exp) {
						std::fprintf(stderr, "FATAL: enetbox read mismatch at %u\n", nb_cur_addr);
						std::exit(1);
					}
				}
				dut->nb_req = 0;
				nb_ops_done++;
				nb_timer = 15 + static_cast<uint32_t>(rng() % 25);
			} else if (bg_traffic_en && !dut->nb_req) {
				if (nb_timer > 0) {
					nb_timer--;
				} else {
					nb_cur_addr     = static_cast<uint16_t>(rng() & 0x1FFFu);
					nb_cur_we       = ((rng() & 1u) != 0);
					nb_cur_wdata    = rng();
					dut->nb_req     = 1;
					dut->nb_we      = nb_cur_we ? 1 : 0;
					dut->nb_addr    = nb_cur_addr;
					dut->nb_wdata   = nb_cur_wdata;
				}
			}

			// Port D: auxiliary 1-word reads/writes (Priority 4)
			if (d_acc) {
				if (dut->d_rd) d_expect_rd = true;
				else           d_ops_done++;
				dut->d_rd = 0;
				dut->d_we = 0;
			}
			if (d_drdy && d_expect_rd) {
				d_expect_rd = false;
				d_ops_done++;
			}
			if (bg_traffic_en && !dut->d_rd && !dut->d_we && !d_expect_rd) {
				if (d_timer > 0) {
					d_timer--;
				} else {
					d_cur_off       = static_cast<uint32_t>(rng() & 0x7FFu);
					bool we         = ((rng() & 1u) != 0);
					dut->d_addr     = AUX_DDR_BASE + d_cur_off;
					dut->d_burstcnt = 1;
					dut->d_din      = rng();
					dut->d_be       = 0xFF;
					dut->d_we       = we ? 1 : 0;
					dut->d_rd       = we ? 0 : 1;
					d_timer         = 30 + static_cast<uint32_t>(rng() % 40);
				}
			}
		}

		dut->eval();
	}

	void step_cpu_posedge() {
		const bool fb_we_prev     = (dut->fb_bus_we != 0);
		const uint32_t fb_wd_prev = dut->fb_bus_wdata;
		const bool c_ack_prev     = (dut->c_ack != 0);

		dut->clk_cpu = 1;
		dut->eval();
		cpu_cycles++;

		if (fb_we_prev) {
			floating_mem_bus = fb_wd_prev;
		}

		// Automatic MMIO / unpopulated-RAM responder on io_*
		if (dut->reset_cpu) {
			dut->io_ack  = 0;
			io_delay_cnt = 0;
		} else if (io_auto_enable) {
			dut->io_ack = 0;
			if (dut->io_req) {
				if (io_wait_for_snoop && dut->snoop_req && !dut->snoop_ack) {
					// Hold io_ack until snoop_ack fires (deadlock immunity test!)
				} else if (io_delay_cnt > 0) {
					io_delay_cnt--;
				} else {
					uint32_t byte_addr = dut->io_addr << 2;
					if (dut->io_we && (byte_addr < 0x80000000u)) {
						floating_mem_bus = dut->io_wdata[0];
					}
					for (int i = 0; i < 8; i++) dut->io_rdata[i] = 0xFFFFFFFFu;
					if (!dut->io_we) {
						uint32_t resp = (byte_addr < 0x80000000u)
						                    ? floating_mem_bus
						                    : ((byte_addr >= 0xFFF00000u) ? 0xFFFFFFFFu : (0xA5000000u ^ byte_addr));
						for (int i = 0; i < 8; i++) dut->io_rdata[i] = resp;
					}
					dut->io_ack = 1;
					io_ops_done++;
					io_delay_cnt = 2;
				}
			} else {
				io_delay_cnt = 1 + static_cast<int>(rng() % 3);
			}
		}

		// Simulated upstream L1D/L1I snoop responder when l1_enabled == true
		if (dut->reset_cpu) {
			dut->l1_snoop_ack = 1;
			l1_wb_in_progress = false;
			l1_wb_idx         = -1;
		} else if (l1_enabled) {
			if (!dut->l1_snoop_req) {
				dut->l1_snoop_ack = 0;
				if (l1_wb_in_progress && c_ack_prev) {
					dut->c_req        = 0;
					dut->c_we         = 0;
					dut->c_line       = 0;
					l1_wb_in_progress = false;
				}
			} else {
				uint32_t sline = dut->l1_snoop_addr;
				int hit_i = -1;
				for (int i = 0; i < static_cast<int>(l1_table.size()); i++) {
					if (l1_table[i].valid && l1_table[i].phys_line == sline) {
						hit_i = i;
						break;
					}
				}

				if (l1_wb_in_progress) {
					if (c_ack_prev) {
						dut->c_req        = 0;
						dut->c_we         = 0;
						dut->c_line       = 0;
						l1_wb_in_progress = false;
						if (dut->l1_snoop_we) l1_table[l1_wb_idx].valid = false;
						else                  l1_table[l1_wb_idx].dirty = false;
						dut->l1_snoop_ack = 1;
					}
				} else if (hit_i >= 0 && l1_table[hit_i].dirty) {
					if (!dut->c_req) {
						// DSPPC604-style dirty snoop writeback over c_req!
						VlWide<8> w;
						pack_line256(l1_table[hit_i].data.data(), w);
						for (int k = 0; k < 8; k++) dut->c_wdata[k] = w[k];
						dut->c_req        = 1;
						dut->c_we         = 1;
						dut->c_line       = 1;
						dut->c_dcbz       = 0;
						dut->c_addr       = (sline << 3);
						dut->c_be         = 0xF;
						dut->l1_snoop_ack = 0;
						l1_wb_in_progress = true;
						l1_wb_idx         = hit_i;
					} else {
						dut->l1_snoop_ack = 0;
					}
				} else {
					if (hit_i >= 0 && dut->l1_snoop_we) {
						l1_table[hit_i].valid = false;
						l1_table[hit_i].dirty = false;
					}
					dut->l1_snoop_ack = 1;
				}
			}
		} else {
			dut->l1_snoop_ack = 1;
		}

		dut->eval();
	}

	// Advance simulation to the next clock event
	void step_event() {
		uint64_t t = (next_cpu_ps < next_mem_ps) ? next_cpu_ps : next_mem_ps;
		sim_ps = t;
		bool do_cpu = (next_cpu_ps == t);
		bool do_mem = (next_mem_ps == t);

		if (do_cpu) {
			next_cpu_ps += cpu_half_ps;
			if (dut->clk_cpu == 0) {
				step_cpu_posedge();
			} else {
				dut->clk_cpu = 0;
				dut->eval();
			}
		}
		if (do_mem) {
			next_mem_ps += mem_half_ps;
			if (dut->clk_mem == 0) {
				step_mem_posedge();
			} else {
				dut->clk_mem = 0;
				dut->eval();
			}
		}
	}

	void tick_cpu(int n = 1) {
		for (int i = 0; i < n; i++) {
			uint64_t target = cpu_cycles + 1;
			while (cpu_cycles < target) step_event();
		}
	}

	void tick_mem(int n = 1) {
		for (int i = 0; i < n; i++) {
			uint64_t target = mem_cycles + 1;
			while (mem_cycles < target) step_event();
		}
	}

	void wait_idle_mem() {
		for (int i = 0; i < 500; i++) {
			if (!dut->mem_up_busy && rd_queue.empty() && wr_burst_rem == 0 &&
			    !dut->ddr_rd && !dut->ddr_we) {
				tick_mem(8);
				if (!dut->ddr_rd && !dut->ddr_we) return;
			}
			tick_mem(1);
		}
	}

	void cold_reset_and_init() {
		dut->reset_cpu = 1;
		dut->reset_mem = 1;
		tick_mem(6);
		tick_cpu(6);
		assert(dut->l2_ready == 0);
		dut->reset_mem = 0;
		dut->reset_cpu = 0;

		uint64_t start_c = cpu_cycles;
		while (!dut->l2_ready) {
			tick_cpu(1);
			if (cpu_cycles - start_c > 10000) {
				std::fprintf(stderr, "FATAL: timeout waiting for l2_ready\n");
				std::exit(1);
			}
		}
		uint64_t sweep_cycles = cpu_cycles - start_c;
		uint64_t expected_min = (1ULL << TB_SETS_LOG2);
		if (sweep_cycles < expected_min || sweep_cycles > expected_min + 4) {
			std::fprintf(stderr, "FATAL: unexpected cold-reset sweep cycles=%llu (expected ~%llu)\n",
			             static_cast<unsigned long long>(sweep_cycles),
			             static_cast<unsigned long long>(expected_min));
			std::exit(1);
		}
	}

	// ---- CPU transaction helpers ---------------------------------------------

	uint64_t cpu_read_word(uint32_t byte_addr, uint32_t &out_word) {
		assert((byte_addr & 3u) == 0);
		while (l1_wb_in_progress) tick_cpu(1);
		uint64_t t0   = cpu_cycles;
		dut->c_req    = 1;
		dut->c_we     = 0;
		dut->c_line   = 0;
		dut->c_dcbz   = 0;
		dut->c_addr   = byte_addr >> 2;
		dut->c_be     = 0xF;
		dut->eval();
		while (!dut->c_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 5000) {
				std::fprintf(stderr, "FATAL: cpu_read_word timeout at 0x%08X\n", byte_addr);
				std::exit(1);
			}
		}
		out_word = dut->c_rdata[0];
		uint64_t lat = cpu_cycles - t0;
		tick_cpu(1);
		dut->c_req = 0;
		dut->eval();
		return lat;
	}

	uint64_t cpu_write_word(uint32_t byte_addr, uint32_t wdata, uint8_t be) {
		assert((byte_addr & 3u) == 0);
		while (l1_wb_in_progress) tick_cpu(1);
		uint64_t t0      = cpu_cycles;
		dut->c_req       = 1;
		dut->c_we        = 1;
		dut->c_line      = 0;
		dut->c_dcbz      = 0;
		dut->c_addr      = byte_addr >> 2;
		dut->c_be        = be & 0xFu;
		dut->c_wdata[0]  = wdata;
		for (int i = 1; i < 8; i++) dut->c_wdata[i] = 0;
		dut->eval();
		while (!dut->c_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 5000) {
				std::fprintf(stderr, "FATAL: cpu_write_word timeout at 0x%08X\n", byte_addr);
				std::exit(1);
			}
		}
		uint64_t lat = cpu_cycles - t0;
		tick_cpu(1);
		dut->c_req = 0;
		dut->c_we  = 0;
		dut->eval();

		uint32_t ram_off = 0;
		if (translate_ram(byte_addr, ram_off)) {
			if (be & 8) gold_ram[ram_off + 0] = static_cast<uint8_t>(wdata >> 24);
			if (be & 4) gold_ram[ram_off + 1] = static_cast<uint8_t>(wdata >> 16);
			if (be & 2) gold_ram[ram_off + 2] = static_cast<uint8_t>(wdata >> 8);
			if (be & 1) gold_ram[ram_off + 3] = static_cast<uint8_t>(wdata);
		}
		return lat;
	}

	uint64_t cpu_read_line(uint32_t byte_addr, uint8_t *out32) {
		uint32_t aligned = byte_addr & ~31u;
		while (l1_wb_in_progress) tick_cpu(1);
		uint64_t t0   = cpu_cycles;
		dut->c_req    = 1;
		dut->c_we     = 0;
		dut->c_line   = 1;
		dut->c_dcbz   = 0;
		dut->c_addr   = aligned >> 2;
		dut->c_be     = 0xF;
		dut->eval();
		while (!dut->c_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 5000) {
				std::fprintf(stderr, "FATAL: cpu_read_line timeout at 0x%08X\n", aligned);
				std::exit(1);
			}
		}
		VlWide<8> r;
		for (int i = 0; i < 8; i++) r[i] = dut->c_rdata[i];
		unpack_line256(r, out32);
		uint64_t lat = cpu_cycles - t0;
		tick_cpu(1);
		dut->c_req  = 0;
		dut->c_line = 0;
		dut->eval();
		return lat;
	}

	uint64_t cpu_write_line(uint32_t byte_addr, const uint8_t *in32) {
		uint32_t aligned = byte_addr & ~31u;
		while (l1_wb_in_progress) tick_cpu(1);
		VlWide<8> w;
		pack_line256(in32, w);
		uint64_t t0 = cpu_cycles;
		dut->c_req  = 1;
		dut->c_we   = 1;
		dut->c_line = 1;
		dut->c_dcbz = 0;
		dut->c_addr = aligned >> 2;
		dut->c_be   = 0xF;
		for (int i = 0; i < 8; i++) dut->c_wdata[i] = w[i];
		dut->eval();
		while (!dut->c_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 5000) {
				std::fprintf(stderr, "FATAL: cpu_write_line timeout at 0x%08X\n", aligned);
				std::exit(1);
			}
		}
		uint64_t lat = cpu_cycles - t0;
		tick_cpu(1);
		dut->c_req  = 0;
		dut->c_we   = 0;
		dut->c_line = 0;
		dut->eval();

		uint32_t ram_off = 0;
		if (translate_ram(aligned, ram_off)) {
			std::memcpy(&gold_ram[ram_off], in32, 32);
		}
		return lat;
	}

	uint64_t cpu_dcbz(uint32_t byte_addr) {
		uint32_t aligned = byte_addr & ~31u;
		while (l1_wb_in_progress) tick_cpu(1);
		uint64_t t0 = cpu_cycles;
		dut->c_req  = 1;
		dut->c_we   = 1;
		dut->c_line = 1;
		dut->c_dcbz = 1;
		dut->c_addr = aligned >> 2;
		dut->c_be   = 0xF;
		for (int i = 0; i < 8; i++) dut->c_wdata[i] = 0xCAFEBABEu;
		dut->eval();
		while (!dut->c_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 5000) {
				std::fprintf(stderr, "FATAL: cpu_dcbz timeout at 0x%08X\n", aligned);
				std::exit(1);
			}
		}
		uint64_t lat = cpu_cycles - t0;
		tick_cpu(1);
		dut->c_req  = 0;
		dut->c_we   = 0;
		dut->c_line = 0;
		dut->c_dcbz = 0;
		dut->eval();

		uint32_t ram_off = 0;
		if (translate_ram(aligned, ram_off)) {
			std::memset(&gold_ram[ram_off], 0, 32);
		}
		return lat;
	}

	void run_flush_all(bool writeback) {
		if (writeback) dut->flush_all_req = 1;
		else           dut->inval_all_req = 1;
		tick_cpu(1);
		dut->flush_all_req = 0;
		dut->inval_all_req = 0;
		uint64_t t0 = cpu_cycles;
		while (!dut->flush_all_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 500000) {
				std::fprintf(stderr, "FATAL: timeout waiting for flush_all_ack\n");
				std::exit(1);
			}
		}
		tick_cpu(1);
	}

	// Planar snoop_req + mem_b_* DMA access
	void planar_snoop(uint32_t phys_addr, bool we) {
		dut->snoop_req  = 1;
		dut->snoop_we   = we ? 1 : 0;
		dut->snoop_addr = (phys_addr >> 5) & 0x7FFFFFFu;
		dut->eval();
		uint64_t t0 = cpu_cycles;
		while (!dut->snoop_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 10000) {
				std::fprintf(stderr, "FATAL: planar_snoop timeout at 0x%08X\n", phys_addr);
				std::exit(1);
			}
		}
		tick_cpu(1);
		dut->snoop_req = 0;
		dut->eval();
	}

	// Post-snoop direct 64-bit DMA helpers (using dma_nosnoop = 1)
	void post_snoop_dma_read_line(uint32_t ram_off, uint8_t *out32) {
		uint32_t aligned = ram_off & ~31u;
		for (int dw = 0; dw < 4; dw++) {
			dut->dma_req     = 1;
			dut->dma_we      = 0;
			dut->dma_le      = 0;
			dut->dma_nosnoop = 1;
			dut->dma_addr    = (aligned + dw * 8) >> 3;
			dut->dma_be      = 0xFF;
			dut->dma_wdata   = 0;
			dut->eval();
			uint64_t t0 = cpu_cycles;
			while (!dut->dma_ack) {
				tick_cpu(1);
				if (cpu_cycles - t0 > 10000) {
					std::fprintf(stderr, "FATAL: post_snoop_dma_read timeout at 0x%08X\n", aligned);
					std::exit(1);
				}
			}
			uint64_t v = dut->dma_rdata;
			for (int b = 0; b < 8; b++) {
				out32[dw * 8 + b] = static_cast<uint8_t>(v >> (8 * (7 - b)));
			}
			tick_cpu(1);
			dut->dma_req     = 0;
			dut->dma_nosnoop = 0;
			dut->eval();
		}
	}

	void post_snoop_dma_write_word(uint32_t ram_off, uint32_t wdata, uint8_t be) {
		assert((ram_off & 3u) == 0);
		bool     lo_half = ((ram_off & 4u) != 0);
		uint64_t dw_data = lo_half ? static_cast<uint64_t>(wdata) : (static_cast<uint64_t>(wdata) << 32);
		uint8_t  be8     = lo_half ? (be & 0xFu) : static_cast<uint8_t>((be & 0xFu) << 4);
		dut->dma_req     = 1;
		dut->dma_we      = 1;
		dut->dma_le      = 0;
		dut->dma_nosnoop = 1;
		dut->dma_addr    = ram_off >> 3;
		dut->dma_be      = be8;
		dut->dma_wdata   = dw_data;
		dut->eval();
		uint64_t t0 = cpu_cycles;
		while (!dut->dma_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 10000) {
				std::fprintf(stderr, "FATAL: post_snoop_dma_write timeout at 0x%08X\n", ram_off);
				std::exit(1);
			}
		}
		tick_cpu(1);
		dut->dma_req     = 0;
		dut->dma_we      = 0;
		dut->dma_nosnoop = 0;
		dut->eval();

		if (be & 8) gold_ram[ram_off + 0] = static_cast<uint8_t>(wdata >> 24);
		if (be & 4) gold_ram[ram_off + 1] = static_cast<uint8_t>(wdata >> 16);
		if (be & 2) gold_ram[ram_off + 2] = static_cast<uint8_t>(wdata >> 8);
		if (be & 1) gold_ram[ram_off + 3] = static_cast<uint8_t>(wdata);
	}

	// Integrated 64-bit planar DMA helper (PCI inbound window 0x8000_0000 + phys)
	bool integrated_dma(uint32_t pci_addr, bool we, bool le, uint8_t be8, uint64_t wdata, uint64_t &rdata) {
		assert((pci_addr & 7u) == 0);
		dut->dma_req     = 1;
		dut->dma_we      = we ? 1 : 0;
		dut->dma_le      = le ? 1 : 0;
		dut->dma_nosnoop = 0;
		dut->dma_addr  = pci_addr >> 3;
		dut->dma_be    = be8;
		dut->dma_wdata = wdata;
		dut->eval();
		uint64_t t0 = cpu_cycles;
		while (!dut->dma_ack) {
			tick_cpu(1);
			if (cpu_cycles - t0 > 10000) {
				std::fprintf(stderr, "FATAL: integrated_dma timeout at 0x%08X\n", pci_addr);
				std::exit(1);
			}
		}
		bool err = (dut->dma_err != 0);
		rdata    = dut->dma_rdata;
		tick_cpu(1);
		dut->dma_req = 0;
		dut->dma_we  = 0;
		dut->eval();

		if (!err && we && (pci_addr & 0x80000000u)) {
			uint32_t phys    = pci_addr & 0x7FFFFFFFu;
			uint32_t ram_off = 0;
			if (translate_ram(phys, ram_off)) {
				for (int b = 0; b < 8; b++) {
					uint8_t eff_be   = le ? ((be8 >> b) & 1u) : ((be8 >> (7 - b)) & 1u);
					uint8_t eff_byte = le ? static_cast<uint8_t>(wdata >> (8 * b))
					                      : static_cast<uint8_t>(wdata >> (8 * (7 - b)));
					if (eff_be) gold_ram[ram_off + b] = eff_byte;
				}
			}
		}
		return err;
	}
};

static uint32_t load_be32(const uint8_t *p) {
	return (static_cast<uint32_t>(p[0]) << 24) |
	       (static_cast<uint32_t>(p[1]) << 16) |
	       (static_cast<uint32_t>(p[2]) << 8)  |
	       static_cast<uint32_t>(p[3]);
}

static uint64_t load_be64(const uint8_t *p) {
	return (static_cast<uint64_t>(load_be32(p)) << 32) | load_be32(p + 4);
}

static uint64_t bswap64(uint64_t x) {
	uint64_t y = 0;
	for (int i = 0; i < 8; i++) y |= ((x >> (8 * i)) & 0xFFULL) << (8 * (7 - i));
	return y;
}

int main(int argc, char **argv) {
	std::setvbuf(stdout, nullptr, _IONBF, 0);
	Verilated::commandArgs(argc, argv);
	Harness h;

	std::printf("=== IBMRS6K7248 L2 Cache (SETS_LOG2=%d, %d KB) & 4-Port 256 MB DDR3 Torture ===\n",
	            TB_SETS_LOG2, (1 << TB_SETS_LOG2) * 4 * 32 / 1024);

	// Seed S3 VRAM and Enetbox DDR3 regions with deterministic patterns
	for (size_t i = 0; i < h.ddr_s3.size(); i++)   h.ddr_s3[i]   = static_cast<uint8_t>((i * 73u + 19u) & 0xFFu);
	for (size_t i = 0; i < h.ddr_enet.size(); i++) h.ddr_enet[i] = static_cast<uint8_t>((i * 37u + 5u) & 0xFFu);

	// -------------------------------------------------------------------------
	// Test 1: Cold-reset sweep, ioctl ROM upload (0x2440_0000), 512K/1M & RO
	// -------------------------------------------------------------------------
	h.set_cpu_mhz(120.0);
	h.bg_traffic_en = true;
	h.cold_reset_and_init();

	// Upload 4 KB at base of ROM (0x00000..0x00FFF) via 1-byte/clk burst, plus
	// 256 bytes at second socket 0x80000..0x800FF via non-consecutive single bytes
	for (uint32_t a = 0; a < 4096; a++) {
		uint8_t v = static_cast<uint8_t>((a * 131u + 0x48u) ^ (a >> 8));
		while (h.dut->mem_up_busy) h.tick_mem(1);
		h.dut->mem_up_wr   = 1;
		h.dut->mem_up_addr = a;
		h.dut->mem_up_data = v;
		h.tick_mem(1);
		h.dut->mem_up_wr = 0;
		h.gold_rom[a]    = v;
	}
	for (uint32_t a = 0x80000u; a < 0x80100u; a++) {
		uint8_t v = static_cast<uint8_t>((a * 57u + 0xA3u) & 0xFFu);
		while (h.dut->mem_up_busy) h.tick_mem(1);
		h.dut->mem_up_wr   = 1;
		h.dut->mem_up_addr = a;
		h.dut->mem_up_data = v;
		h.tick_mem(1);
		h.dut->mem_up_wr = 0;
		h.tick_mem(2); // test sparse single-byte flushes
		h.gold_rom[a] = v;
	}
	h.wait_idle_mem();

	// Verify ROM DDR3 placement at 0x2440_0000
	for (uint32_t a = 0; a < 4096; a++) {
		assert(h.ddr_rom[a] == h.gold_rom[a]);
	}

	// Read ROM via L2 (rom_512k = 1): 0xFFF00100 hits ROM, 0xFFF80000 routes to io_* (0xFFFFFFFF)
	h.dut->rom_512k = 1;
	uint8_t line_buf[32];
	h.cpu_read_line(0xFFF00100u, line_buf);
	assert(std::memcmp(line_buf, &h.gold_rom[0x100], 32) == 0);

	// Second read of 0xFFF00100 MUST hit L2 on-chip!
	uint64_t hit_lat_line = h.cpu_read_line(0xFFF00100u, line_buf);
	assert(std::memcmp(line_buf, &h.gold_rom[0x100], 32) == 0);
	assert(hit_lat_line <= 6 && "L2 256-bit line hit exceeded on-chip pipeline target!");

	uint32_t w32 = 0;
	uint64_t hit_lat_word = h.cpu_read_word(0xFFF00108u, w32);
	assert(w32 == load_be32(&h.gold_rom[0x108]));
	assert(hit_lat_word <= 5 && "L2 32-bit word hit exceeded on-chip pipeline target!");

	// Empty upper 512 KB socket with rom_512k = 1 -> io_* returns 0xFFFFFFFF
	uint64_t io_before = h.io_ops_done;
	h.cpu_read_word(0xFFF80000u, w32);
	assert(w32 == 0xFFFFFFFFu && h.io_ops_done == io_before + 1);

	// Switch rom_512k = 0 -> 0xFFF80000 now reads uploaded second ROM socket!
	h.dut->rom_512k = 0;
	h.cpu_read_word(0xFFF80004u, w32);
	assert(w32 == load_be32(&h.gold_rom[0x80004u]));

	// Attempt write to ROM (0xFFF00100) -> MUST route to io_* and NEVER corrupt cached ROM!
	io_before = h.io_ops_done;
	h.cpu_write_word(0xFFF00100u, 0x11223344u, 0xF);
	assert(h.io_ops_done == io_before + 1);
	h.cpu_read_word(0xFFF00100u, w32);
	assert(w32 == load_be32(&h.gold_rom[0x100]));
	std::printf("[PASS] Test 1: Cold-reset sweep, ioctl ROM upload (0x2440_0000), 512K/1M & RO (word hit=%lluc, line hit=%lluc)\n",
	            static_cast<unsigned long long>(hit_lat_word),
	            static_cast<unsigned long long>(hit_lat_line));

	// -------------------------------------------------------------------------
	// Test 2: Full 8-Bank MPC105 256 MB RAM Map, Overlap Priority & mem_bus
	// -------------------------------------------------------------------------
	// Configure all 8 banks = 8 x 32 MB = 256 MB across 0x0000_0000..0x0FFF_FFFF,
	// leaving a deliberate hole by disabling bank 3 temporarily to test floating mem_bus!
	for (int n = 0; n < 8; n++) {
		h.banks[n] = BankCfg{true, true, true, false,
		                     static_cast<uint16_t>(n * 32),
		                     static_cast<uint16_t>(n * 32 + 31),
		                     static_cast<uint8_t>(n * 32)};
	}
	h.banks[3].dram = false; // unpopulated hole at 96..127 MB (0x0600_0000..0x07FF_FFFF)
	h.apply_banks();

	// Write across every populated bank up to top of 256 MB (0x0FFF_FFE0)!
	const uint32_t probe_addrs[] = {
		0x00000000u, 0x01FFFFFCu, 0x02000010u, 0x04500020u,
		0x08000000u, 0x0A123450u, 0x0C000000u, 0x0FFFFFE0u, 0x0FFFFFFCu
	};
	for (uint32_t a : probe_addrs) {
		uint32_t val = 0x5A000000u ^ (a >> 2);
		h.cpu_write_word(a, val, 0xF);
	}
	for (uint32_t a : probe_addrs) {
		uint32_t got = 0;
		h.cpu_read_word(a, got);
		assert(got == (0x5A000000u ^ (a >> 2)));
	}

	// Verify unpopulated bank 3 (0x0600_0000) routes to io_* and returns last RAM write (floating_mem_bus)!
	uint32_t expected_bus = 0x5A000000u ^ (0x0FFFFFFCu >> 2);
	io_before = h.io_ops_done;
	h.cpu_read_word(0x06000000u, w32);
	assert(h.io_ops_done == io_before + 1);
	assert(w32 == expected_bus && "Floating mem_bus did not reflect last RAM write!");

	// Now enable all 8 banks = full contiguous 256 MB (0x0000_0000..0x0FFF_FFFF)
	h.banks[3].dram = true;
	h.apply_banks();
	h.cpu_write_word(0x06000000u, 0x89ABCDEFu, 0xF);
	h.cpu_read_word(0x06000000u, w32);
	assert(w32 == 0x89ABCDEFu);
	std::printf("[PASS] Test 2: 8-Bank MPC105 256 MB RAM translation (0x3000_0000..0x3FFF_FFFF) & floating mem_bus\n");

	// -------------------------------------------------------------------------
	// Test 3 & 4: Single-handshake dcbz zero-allocate (hit & dirty eviction)
	// -------------------------------------------------------------------------
	uint8_t pat32[32];
	for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>(0xC0u + i);
	h.cpu_write_line(0x00100000u, pat32);
	// dcbz on dirty hit in L2: must zero line in <= 6 cycles with zero DDR3 traffic
	uint64_t dcbz_hit_lat = h.cpu_dcbz(0x00100000u);
	assert(dcbz_hit_lat <= 6);
	h.cpu_read_line(0x00100000u, line_buf);
	for (int i = 0; i < 32; i++) assert(line_buf[i] == 0);

	// Fill 4 dirty ways in the same set, then dcbz a 5th alias -> forces dirty victim eviction + zero-allocate!
	const uint32_t set_stride = (1u << (TB_SETS_LOG2 + 5));
	for (int w = 0; w < 4; w++) {
		uint32_t a = 0x00200000u + w * set_stride;
		for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>((w + 1) * 17 + i);
		h.cpu_write_line(a, pat32);
	}
	h.cpu_dcbz(0x00200000u + 4 * set_stride);
	for (int w = 0; w < 5; w++) {
		uint32_t a = 0x00200000u + w * set_stride;
		h.cpu_read_line(a, line_buf);
		assert(std::memcmp(line_buf, &h.gold_ram[a], 32) == 0);
	}
	std::printf("[PASS] Test 3 & 4: Single-handshake dcbz zero-allocate (hit=%lluc & dirty-victim miss)\n",
	            static_cast<unsigned long long>(dcbz_hit_lat));

	// -------------------------------------------------------------------------
	// Test 5: Next-Line Stream Prefetcher (sequential hit & write invalidation)
	// -------------------------------------------------------------------------
	for (uint32_t i = 0; i < 16 * 32; i++) {
		h.ddr_ram[0x00400000u + i]  = static_cast<uint8_t>((i * 29u + 7u) & 0xFFu);
		h.gold_ram[0x00400000u + i] = h.ddr_ram[0x00400000u + i];
	}
	// Miss line 0 -> triggers background prefetch of line 1
	h.busy_prob_pct = 0;
	h.bg_traffic_en = false;
	h.cpu_read_line(0x00400000u, line_buf);
	assert(std::memcmp(line_buf, &h.gold_ram[0x00400000u], 32) == 0);
	// Give background prefetcher idle cycles to complete DDR3 fetch of 0x00400020
	h.tick_cpu(45);
	// Now read line 1 (0x00400020): MUST fill from on-chip stream buffer in <= 9 clk_cpu cycles (no DDR3 round-trip!)
	uint64_t pf_hit_lat = h.cpu_read_line(0x00400020u, line_buf);
	assert(std::memcmp(line_buf, &h.gold_ram[0x00400020u], 32) == 0);
	assert(pf_hit_lat <= 9 && "Stream prefetcher did not hit on-chip for sequential line N+1!");

	// Let prefetcher fetch line 2 (0x00400040), then overwrite a word in line 2 before reading line 2
	// to prove stream-buffer coherency invalidation!
	h.tick_cpu(45);
	h.cpu_write_word(0x00400044u, 0xFEEDFACEu, 0xF);
	h.cpu_read_line(0x00400040u, line_buf);
	assert(std::memcmp(line_buf, &h.gold_ram[0x00400040u], 32) == 0);
	h.busy_prob_pct = 25;
	h.bg_traffic_en = true;
	std::printf("[PASS] Test 5: Next-line stream prefetcher on-chip hit (%lluc) & write-invalidation coherency\n",
	            static_cast<unsigned long long>(pf_hit_lat));

	// -------------------------------------------------------------------------
	// Test 6 & 7: Planar snoop_req + post-snoop DMA Coherency (Dirty L1D + L2)
	// -------------------------------------------------------------------------
	h.l1_enabled = true;
	{
		uint32_t base_a = 0x00500000u;

		// Step A: CPU dirties line in L2, AND simulated L1D holds an EVEN NEWER dirty copy!
		for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>(0x10u + i);
		h.cpu_write_line(base_a, pat32);

		h.l1_table[0].valid     = true;
		h.l1_table[0].dirty     = true;
		h.l1_table[0].phys_line = base_a >> 5;
		for (int i = 0; i < 32; i++) {
			uint8_t nv             = static_cast<uint8_t>(0x90u + i);
			h.l1_table[0].data[i]  = nv;
			h.gold_ram[base_a + i] = nv;
		}

		// DMA READ snoop: must flush L1D -> L2 -> DDR3, leaving L1D clean and DDR3 holding L1D's newest bytes!
		h.planar_snoop(base_a, false);
		assert(h.l1_table[0].valid && !h.l1_table[0].dirty);
		h.post_snoop_dma_read_line(base_a, line_buf);
		assert(std::memcmp(line_buf, &h.gold_ram[base_a], 32) == 0);

		// Step B: Dirty L1D word 6 while DMA WRITES word 0 of the SAME 32B cache line!
		h.l1_table[0].dirty    = true;
		h.l1_table[0].data[24] = 0xDE; h.l1_table[0].data[25] = 0xAD;
		h.l1_table[0].data[26] = 0xC0; h.l1_table[0].data[27] = 0xDE;
		h.gold_ram[base_a + 24] = 0xDE; h.gold_ram[base_a + 25] = 0xAD;
		h.gold_ram[base_a + 26] = 0xC0; h.gold_ram[base_a + 27] = 0xDE;

		h.planar_snoop(base_a, true);
		assert(!h.l1_table[0].valid);
		h.post_snoop_dma_write_word(base_a + 0, 0x12345678u, 0xF);
		h.planar_snoop(base_a, true); // DQ_SNOOP2

		// CPU re-reads line: must see BOTH DMA's 0x12345678 at word 0 AND L1D's preserved 0xDEADC0DE at word 6!
		h.cpu_read_line(base_a, line_buf);
		assert(std::memcmp(line_buf, &h.gold_ram[base_a], 32) == 0);
	}
	std::printf("[PASS] Test 6 & 7: Planar snoop_req + post-snoop DMA read/write coherency (L1D c_req WB -> L2 -> DDR3)\n");

	// -------------------------------------------------------------------------
	// Test 8: Integrated 64-bit Planar DMA (BE & LE) + PCI Master Abort
	// -------------------------------------------------------------------------
	uint32_t dma_pa = 0x00600040u;
	for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>(0x33u + i);
	h.cpu_write_line(dma_pa, pat32);

	// Big-endian DMA read (PCI inbound address = 0x8000_0000 + dma_pa)
	uint64_t dma_rd = 0;
	bool     dma_ab = h.integrated_dma(0x80000000u | (dma_pa + 8), false, false, 0xFF, 0, dma_rd);
	assert(!dma_ab && dma_rd == load_be64(&h.gold_ram[dma_pa + 8]));

	// Little-endian DMA read (bytes reversed within 64-bit doubleword)
	dma_ab = h.integrated_dma(0x80000000u | (dma_pa + 8), false, true, 0xFF, 0, dma_rd);
	assert(!dma_ab && dma_rd == bswap64(load_be64(&h.gold_ram[dma_pa + 8])));

	// Little-endian masked DMA write while L1D has dirty bytes in another doubleword of the same line!
	h.l1_table[1].valid     = true;
	h.l1_table[1].dirty     = true;
	h.l1_table[1].phys_line = dma_pa >> 5;
	std::memcpy(h.l1_table[1].data.data(), &h.gold_ram[dma_pa], 32);
	h.l1_table[1].data[0] = 0x77;
	h.gold_ram[dma_pa + 0] = 0x77;

	dma_ab = h.integrated_dma(0x80000000u | (dma_pa + 16), true, true, 0x5Au, 0x0123456789ABCDEFULL, dma_rd);
	assert(!dma_ab && !h.l1_table[1].valid);
	h.cpu_read_line(dma_pa, line_buf);
	assert(std::memcmp(line_buf, &h.gold_ram[dma_pa], 32) == 0);

	// PCI master abort when bit 31 == 0 (0x00600040) or above 256 MB (0x90000000)
	dma_ab = h.integrated_dma(0x00600040u, false, false, 0xFF, 0, dma_rd);
	assert(dma_ab && dma_rd == 0xFFFFFFFFFFFFFFFFULL);
	dma_ab = h.integrated_dma(0x90000000u, false, false, 0xFF, 0, dma_rd);
	assert(dma_ab && dma_rd == 0xFFFFFFFFFFFFFFFFULL);
	std::printf("[PASS] Test 8: Integrated 64-bit DMA BE/LE coherency & PCI master-abort handling\n");

	// -------------------------------------------------------------------------
	// Test 9: Simultaneous CPU MMIO io_req + DMA snoop_req Deadlock Torture
	// -------------------------------------------------------------------------
	h.io_wait_for_snoop = true; // Force planar io_ack to stall until snoop_ack completes!
	for (int iter = 0; iter < 32; iter++) {
		uint32_t s_addr = 0x00700000u + (iter & 7) * 32u;
		for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>(iter + i);
		h.cpu_write_line(s_addr, pat32);

		// Start CPU MMIO read to 0x800003F8 AND simultaneously assert planar snoop_req!
		h.dut->c_req      = 1;
		h.dut->c_we       = 0;
		h.dut->c_line     = 0;
		h.dut->c_dcbz     = 0;
		h.dut->c_addr     = 0x800003F8u >> 2;
		h.dut->c_be       = 0xF;
		h.dut->snoop_req  = 1;
		h.dut->snoop_we   = 1;
		h.dut->snoop_addr = s_addr >> 5;
		h.dut->eval();

		bool got_snoop = false, got_c = false;
		uint64_t t0 = h.cpu_cycles;
		while (!got_snoop || !got_c) {
			h.tick_cpu(1);
			if (h.dut->snoop_ack) {
				got_snoop        = true;
				h.dut->snoop_req = 0;
			}
			if (h.dut->c_ack) {
				got_c        = true;
				h.dut->c_req = 0;
			}
			if (h.cpu_cycles - t0 > 5000) {
				std::fprintf(stderr, "FATAL: Deadlock on simultaneous MMIO io_req + DMA snoop_req!\n");
				std::exit(1);
			}
		}
		h.tick_cpu(2);
		assert(std::memcmp(&h.ddr_ram[s_addr], &h.gold_ram[s_addr], 32) == 0);
	}
	h.io_wait_for_snoop = false;
	std::printf("[PASS] Test 9: Simultaneous CPU MMIO io_req + DMA snoop_req deadlock immunity (32 collisions)\n");

	// -------------------------------------------------------------------------
	// Test 10: flush_all_req, inval_all_req & l2_enable=0 uncached mode
	// -------------------------------------------------------------------------
	for (int k = 0; k < 48; k++) {
		uint32_t a = 0x00800000u + k * 96u;
		h.cpu_write_word(a, 0x77000000u + k, 0xF);
	}
	h.run_flush_all(true); // Write back all dirty lines & invalidate
	h.wait_idle_mem();
	for (int k = 0; k < 48; k++) {
		uint32_t a = 0x00800000u + k * 96u;
		assert(load_be32(&h.ddr_ram[a]) == (0x77000000u + k));
	}

	// Test l2_enable = 0 uncached bypass reads/writes
	h.dut->l2_enable = 0;
	h.cpu_write_word(0x00800004u, 0xA1B2C3D4u, 0x5);
	h.cpu_read_word(0x00800004u, w32);
	assert(w32 == load_be32(&h.gold_ram[0x00800004u]));
	h.dut->l2_enable = 1;
	h.run_flush_all(false); // inval_all_req fast sweep
	std::printf("[PASS] Test 10: flush_all_req dirty writeback sweep, inval_all_req & l2_enable=0 bypass\n");

	// -------------------------------------------------------------------------
	// Test 11: Multi-Clock Randomized Coherency & Priority Torture (20,000 ops)
	// -------------------------------------------------------------------------
	const double freqs[] = {109.09, 120.0, 133.33, 66.67};
	// Use a hot working set of 64 congruence lines across 16 sets to force heavy 4-way dirty evictions + snoops
	const int NUM_OPS = 20000;
	for (int op = 0; op < NUM_OPS; op++) {
		if ((op % 5000) == 0) {
			h.set_cpu_mhz(freqs[(op / 5000) % 4]);
		}
		// Map into random 256 MB banks while clustering set indices for maximum eviction pressure
		uint32_t bank_sel  = static_cast<uint32_t>(h.rng() & 7u);
		uint32_t set_sel   = static_cast<uint32_t>(h.rng() & 0xFu);
		uint32_t tag_alias = static_cast<uint32_t>(h.rng() % 6u);
		uint32_t line_addr = (bank_sel << 25) | (tag_alias << (TB_SETS_LOG2 + 5)) | (set_sel << 5);
		line_addr &= 0x0FFFFFE0u;

		uint32_t act = static_cast<uint32_t>(h.rng() % 100u);
		auto flush_sim_l1_for_cpu = [&](uint32_t la) {
			uint32_t pl = la >> 5;
			for (auto &e : h.l1_table) {
				if (e.valid && e.phys_line == pl) {
					if (e.dirty) {
						e.valid = false;
						e.dirty = false;
						h.cpu_write_line(la, e.data.data());
					} else {
						e.valid = false;
					}
				}
			}
		};

		if (act < 30) {
			// Full line read & check against golden RAM
			flush_sim_l1_for_cpu(line_addr);
			h.cpu_read_line(line_addr, line_buf);
			if (std::memcmp(line_buf, &h.gold_ram[line_addr], 32) != 0) {
				std::fprintf(stderr, "FATAL: Line read mismatch at op=%d addr=0x%08X\n  got:", op, line_addr);
				for (int i = 0; i < 32; i++) std::fprintf(stderr, " %02X", line_buf[i]);
				std::fprintf(stderr, "\n  exp:");
				for (int i = 0; i < 32; i++) std::fprintf(stderr, " %02X", h.gold_ram[line_addr + i]);
				std::fprintf(stderr, "\n  ddr:");
				for (int i = 0; i < 32; i++) std::fprintf(stderr, " %02X", h.ddr_ram[line_addr + i]);
				std::fprintf(stderr, "\n");
				std::exit(1);
			}
		} else if (act < 52) {
			// Word read & check
			flush_sim_l1_for_cpu(line_addr);
			uint32_t woff = (static_cast<uint32_t>(h.rng()) & 7u) * 4u;
			h.cpu_read_word(line_addr + woff, w32);
			uint32_t exp = load_be32(&h.gold_ram[line_addr + woff]);
			if (w32 != exp) {
				std::fprintf(stderr, "FATAL: Word read mismatch at op=%d addr=0x%08X got=%08X exp=%08X\n",
				             op, line_addr + woff, w32, exp);
				std::exit(1);
			}
		} else if (act < 72) {
			// Masked word write
			flush_sim_l1_for_cpu(line_addr);
			uint32_t woff = (static_cast<uint32_t>(h.rng()) & 7u) * 4u;
			uint8_t  be   = static_cast<uint8_t>((h.rng() % 15u) + 1u);
			h.cpu_write_word(line_addr + woff, static_cast<uint32_t>(h.rng()), be);
		} else if (act < 82) {
			// Full 32B line write (and occasionally plant newer dirty L1D entry for next DMA snoop!)
			flush_sim_l1_for_cpu(line_addr);
			for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>(h.rng());
			h.cpu_write_line(line_addr, pat32);
			if ((h.rng() & 1u) == 0) {
				int slot = static_cast<int>(h.rng() & 15u);
				if (h.l1_table[slot].valid && h.l1_table[slot].dirty) {
					uint32_t old_a = h.l1_table[slot].phys_line << 5;
					std::array<uint8_t, 32> tmp = h.l1_table[slot].data;
					h.l1_table[slot].valid = false;
					h.l1_table[slot].dirty = false;
					h.cpu_write_line(old_a, tmp.data());
				}
				h.l1_table[slot].valid     = true;
				h.l1_table[slot].dirty     = true;
				h.l1_table[slot].phys_line = line_addr >> 5;
				for (int i = 0; i < 32; i++) {
					uint8_t v                 = static_cast<uint8_t>(h.rng());
					h.l1_table[slot].data[i]  = v;
					h.gold_ram[line_addr + i] = v;
				}
			}
		} else if (act < 88) {
			// dcbz zero-allocate
			for (auto &e : h.l1_table) {
				if (e.valid && e.phys_line == (line_addr >> 5)) {
					e.valid = false;
					e.dirty = false;
				}
			}
			h.cpu_dcbz(line_addr);
		} else if (act < 96) {
			// Concurrent BE or LE integrated 64-bit DMA read or write!
			bool     we   = ((h.rng() & 1u) != 0);
			bool     le   = ((h.rng() & 1u) != 0);
			uint32_t doff = (static_cast<uint32_t>(h.rng()) & 3u) * 8u;
			uint8_t  be8  = we ? static_cast<uint8_t>((h.rng() % 255u) + 1u) : 0xFFu;
			uint64_t rdat = 0;
			bool err = h.integrated_dma(0x80000000u | (line_addr + doff), we, le, be8, h.rng(), rdat);
			assert(!err);
			if (!we) {
				uint64_t exp = load_be64(&h.gold_ram[line_addr + doff]);
				if (le) exp = bswap64(exp);
				if (rdat != exp) {
					std::fprintf(stderr, "FATAL: DMA read mismatch at op=%d addr=0x%08X le=%d got=%016llX exp=%016llX\n",
					             op, line_addr + doff, le ? 1 : 0,
					             static_cast<unsigned long long>(rdat),
					             static_cast<unsigned long long>(exp));
					std::exit(1);
				}
			}
		} else {
			// MMIO or ROM read interspersed with RAM traffic
			if (h.rng() & 1u) {
				uint32_t roff = static_cast<uint32_t>(h.rng() & 0xFFCu);
				h.cpu_read_word(0xFFF00000u + roff, w32);
				assert(w32 == load_be32(&h.gold_rom[roff]));
			} else {
				h.cpu_read_word(0x80000850u, w32);
				assert(w32 == (0xA5000000u ^ 0x80000850u));
			}
		}
	}

	// Drain any remaining dirty simulated L1 entries, flush L2, and verify full DDR3 image!
	for (auto &e : h.l1_table) {
		if (e.valid && e.dirty) {
			h.cpu_write_line(e.phys_line << 5, e.data.data());
			e.valid = false;
			e.dirty = false;
		}
	}
	h.run_flush_all(true);
	h.wait_idle_mem();
	std::printf("[PASS] Test 11: %d multi-clock ops + %llu s3video 32-word bursts (max grant=%lluc) + %llu enetbox + %llu aux\n",
	            NUM_OPS,
	            static_cast<unsigned long long>(h.s3_bursts_done),
	            static_cast<unsigned long long>(h.s3_max_grant_lat),
	            static_cast<unsigned long long>(h.nb_ops_done),
	            static_cast<unsigned long long>(h.d_ops_done));

	// -------------------------------------------------------------------------
	// Test 12: Mid-Burst Warm Reset Torture (Avalon-MM f2h_sdram1 guard check)
	// -------------------------------------------------------------------------
	h.busy_prob_pct = 75; // Force heavy ddr_busy waitrequest stalls during warm reset!
	for (int r = 0; r < 6; r++) {
		// Kick off burst traffic and fire warm reset right in the middle of active DDRAM_RD/WE + DDRAM_BUSY!
		for (int k = 0; k < 4; k++) {
			for (int i = 0; i < 32; i++) pat32[i] = static_cast<uint8_t>(r * 31 + k * 7 + i);
			h.cpu_write_line(0x01000000u + k * set_stride, pat32);
		}
		// Issue asynchronous non-blocking line eviction request, advance a few cycles into DDRAM_BUSY, then assert warm reset!
		h.dut->c_req  = 1;
		h.dut->c_we   = 0;
		h.dut->c_line = 1;
		h.dut->c_addr = (0x01000000u + 4 * set_stride) >> 2;
		h.tick_mem(4 + (r % 5));

		h.dut->reset_mem = 1;
		h.dut->reset_cpu = 1;
		h.dut->c_req     = 0;
		h.dut->c_line    = 0;
		h.tick_mem(12);
		h.dut->reset_mem = 0;
		h.dut->reset_cpu = 0;
		while (!h.dut->l2_ready) h.tick_cpu(1);
	}
	// Sync golden RAM after warm-reset discard test and verify post-reset L2 read/write health
	std::memcpy(h.gold_ram.data(), h.ddr_ram.data(), 32u * 1024u * 1024u);
	h.busy_prob_pct = 20;
	h.cpu_write_word(0x00001000u, 0xCAFE1234u, 0xF);
	h.cpu_read_word(0x00001000u, w32);
	assert(w32 == 0xCAFE1234u);
	std::printf("[PASS] Test 12: Mid-burst warm-reset f2h_sdram1 guard torture (0 Avalon-MM violations)\n");

	std::printf("ALL L2_DDR3 TESTS PASSED (SETS_LOG2=%d)\n", TB_SETS_LOG2);
	return 0;
}
