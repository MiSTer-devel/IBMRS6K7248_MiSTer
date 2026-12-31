//
//  PowerPC 604 / 604e Front-End Self-Checking Verification Suite
//

#include <verilated.h>
#include "Vppc_fe_tb.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

struct TlbEntry {
	bool     mapped  = true;
	bool     fault   = false;
	uint32_t rpn     = 0;
	uint8_t  wimg    = 0;
	uint32_t srr1    = 0;
	int      latency = 0; // extra ITLB walk cycles (0 = 1-cycle synchronous hit)
};

class FeHarness {
public:
	Vppc_fe_tb* top;
	uint64_t    cyc = 0;

	// Backing physical memory (word-addressed PA[31:2] -> 32-bit word)
	std::map<uint32_t, uint32_t> phys_mem;
	// Virtual page table (VPN = EA[31:12] -> TlbEntry)
	std::map<uint32_t, TlbEntry> vmap;

	int      mem_latency   = 1;
	int      mem_wait_cnt  = 0;
	bool     mem_hold_ack  = false;
	uint32_t mem_req_count = 0;
	uint32_t ic_acc_count  = 0;
	uint32_t ic_miss_count = 0;

	// Synchronous 1-cycle ITLB pipeline model
	bool     tlb_q_req   = false;
	uint32_t tlb_q_vpn   = 0;
	int      tlb_walk_rem = 0;

	FeHarness() {
		top = new Vppc_fe_tb;
		clear_inputs();
	}

	~FeHarness() {
		delete top;
	}

	void clear_inputs() {
		top->clk             = 0;
		top->reset           = 1;
		top->reset_pc        = 0x00001000;
		top->mode_604e       = 0;
		top->msr_ir          = 1;
		top->msr_le          = 0;
		top->ic_enable       = 1;
		top->ic_lock         = 0;
		top->ic_inval_all    = 0;
		top->iabr            = 0;
		top->fetch_pause     = 0;
		top->redir_valid     = 0;
		top->redir_pc        = 0;
		clear_bupd();
		top->itlb_valid      = 0;
		top->itlb_fault      = 0;
		top->itlb_rpn        = 0;
		top->itlb_wimg       = 0;
		top->itlb_srr1       = 0;
		top->icbi_req        = 0;
		top->icbi_addr       = 0;
		top->snoop_req       = 0;
		top->snoop_we        = 0;
		top->snoop_addr      = 0;
		top->mem_ack         = 0;
		for (int i = 0; i < 8; i++) top->mem_rdata[i] = 0;
		top->use_ext_fq      = 0;
		top->ext_fq_valid    = 0;
		top->ext_fq_pc       = 0;
		top->ext_fq_insn     = 0;
		top->ext_fq_pred_pc  = 0;
		top->ext_fq_isi      = 0;
		top->ext_fq_srr1     = 0;
		top->ext_fq_iabr     = 0;
		top->xer_byte_cnt    = 0;
		top->ex_ready        = 1;
		clear_haz();
		clear_wb();
	}

	void clear_bupd() {
		top->bupd_valid      = 0;
		top->bupd_final_ok   = 0;
		top->bupd_first_uop  = 0;
		top->bupd_fault_kill = 0;
		top->bupd_epoch_step = 0;
		top->bupd_is_rfi     = 0;
		top->bupd_is_mtmsr   = 0;
		top->bupd_is_xlate   = 0;
		top->bupd_is_sc      = 0;
		top->bupd_pc         = 0;
		top->bupd_insn       = 0;
		top->bupd_br_kind    = 0;
		top->bupd_orig_br    = 0;
		top->bupd_br_aa      = 0;
		top->bupd_br_lk      = 0;
		top->bupd_bo         = 0;
		top->bupd_bi         = 0;
		top->bupd_br_taken   = 0;
		top->bupd_br_target  = 0;
		top->bupd_next_pc    = 0;
		top->bupd_pc_miss    = 0;
		top->bupd_btb_hit    = 0;
		top->bupd_btb_way    = 0;
		top->bupd_btb_cnt    = 0;
		top->bupd_itt_hit    = 0;
		top->bupd_itt_idx    = 0;
		top->bupd_was_fold   = 0;
		top->bupd_was_cf     = 0;
		top->bupd_cf_bo      = 0;
		top->bupd_cf_bi      = 0;
		top->bupd_cf_bh      = 0;
		top->bupd_cfok_class = 0;
		top->bupd_cr_wr      = 0;
		top->bupd_cr_fld     = 0;
	}

	void clear_haz() {
		top->haz_ex_ld_v     = 0;
		top->haz_ex_ld_fp    = 0;
		top->haz_ex_ld_rd    = 0;
		top->haz_d1_ld_v     = 0;
		top->haz_d1_ld_fp    = 0;
		top->haz_d1_ld_rd    = 0;
		top->haz_d2_ld_stall = 0;
		top->haz_d2_ld_fp    = 0;
		top->haz_d2_ld_rd    = 0;
		top->haz_gpr_busy    = 0;
		top->haz_fpr_busy    = 0;
		top->haz_xer_busy    = 0;
	}

	void clear_wb() {
		top->wb_valid      = 0;
		top->wb_gpr_we0    = 0;
		top->wb_gpr_rd0    = 0;
		top->wb_gpr_wdata0 = 0;
		top->wb_gpr_we1    = 0;
		top->wb_gpr_rd1    = 0;
		top->wb_gpr_wdata1 = 0;
		top->wb_fpr_we     = 0;
		top->wb_fpr_rd     = 0;
		top->wb_fpr_wdata  = 0;
	}

	void write_phys(uint32_t pa, uint32_t word) {
		phys_mem[pa >> 2] = word;
	}

	uint32_t read_phys(uint32_t pa) const {
		auto it = phys_mem.find(pa >> 2);
		return (it != phys_mem.end()) ? it->second : (0x60000000u | ((pa >> 2) & 0xFFFFu));
	}

	void map_page(uint32_t ea, uint32_t pa, uint8_t wimg = 0x2, int latency = 0, bool fault = false, uint32_t srr1 = 0) {
		TlbEntry e;
		e.mapped  = true;
		e.fault   = fault;
		e.rpn     = (pa >> 12) & 0xFFFFFu;
		e.wimg    = wimg;
		e.srr1    = srr1;
		e.latency = latency;
		vmap[ea >> 12] = e;
	}

	void tick() {
		top->eval();

		// Capture IF1 request & memory request right before posedge
		bool     req_if1  = top->if1_req && !top->reset && !top->if1_cancel;
		uint32_t ea_if1   = top->if1_ea;
		bool     mreq     = top->mem_req && !top->reset;
		bool     mline    = top->mem_line;
		uint32_t maddr_w  = top->mem_addr; // PA[31:2]

		if (top->pmu_ic_access && !top->reset) ic_acc_count++;
		if (top->pmu_ic_miss   && !top->reset) ic_miss_count++;

		// Rising clock edge
		top->clk = 1;
		top->eval();
		cyc++;

		// Update synchronous ITLB output for IF2
		if (top->reset || top->if1_cancel) {
			tlb_q_req      = false;
			tlb_walk_rem   = 0;
			top->itlb_valid = 0;
			top->itlb_fault = 0;
		} else if (req_if1) {
			uint32_t vpn = ea_if1 >> 12;
			TlbEntry e;
			auto it = vmap.find(vpn);
			if (it != vmap.end()) {
				e = it->second;
			} else {
				e.rpn = vpn & 0xFFFFFu;
			}
			if (!tlb_q_req || tlb_q_vpn != vpn) {
				tlb_q_req    = true;
				tlb_q_vpn    = vpn;
				tlb_walk_rem = e.latency;
			} else if (tlb_walk_rem > 0) {
				tlb_walk_rem--;
			}
			if (tlb_walk_rem > 0) {
				top->itlb_valid = 0;
				top->itlb_fault = 0;
			} else {
				top->itlb_valid = e.fault ? 0 : 1;
				top->itlb_fault = e.fault ? 1 : 0;
				top->itlb_rpn   = e.rpn;
				top->itlb_wimg  = e.wimg;
				top->itlb_srr1  = e.srr1;
				tlb_q_req       = false;
			}
		} else {
			tlb_q_req       = false;
			top->itlb_valid = 0;
			top->itlb_fault = 0;
		}

		// Update memory responder
		bool prev_ack = (top->mem_ack != 0);
		top->mem_ack = 0;
		if (!mreq || top->reset || prev_ack) {
			mem_wait_cnt = 0;
		} else if (!mem_hold_ack) {
			if (mem_wait_cnt == 0) mem_req_count++;
			mem_wait_cnt++;
			if (mem_wait_cnt >= mem_latency) {
				top->mem_ack = 1;
				mem_wait_cnt = 0;
				if (mline) {
					uint32_t base_pa = (maddr_w & ~7u) << 2;
					// Word 0 (lowest address) in bits 255:224 (mem_rdata[7]); word 7 in bits 31:0 (mem_rdata[0])
					for (int w = 0; w < 8; w++) {
						top->mem_rdata[7 - w] = read_phys(base_pa + 4 * w);
					}
				} else {
					for (int w = 1; w < 8; w++) top->mem_rdata[w] = 0;
					top->mem_rdata[0] = read_phys(maddr_w << 2);
				}
			}
		}

		// Falling clock edge
		top->clk = 0;
		top->eval();
	}

	void reset_dut(uint32_t start_pc, bool is_604e, bool wait_btb_itt = false) {
		clear_inputs();
		top->reset_pc  = start_pc;
		top->mode_604e = is_604e ? 1 : 0;
		top->reset     = 1;
		for (int i = 0; i < 4; i++) tick();
		top->reset     = 0;
		// Wait for 256-cycle L1I cold-reset sweep (or 4100 cycles for full BTB+ITT sweep)
		int wait_n = wait_btb_itt ? 4120 : 270;
		top->fetch_pause = 1;
		for (int i = 0; i < wait_n; i++) tick();
		top->fetch_pause = 0;
		mem_req_count = 0;
		ic_acc_count  = 0;
		ic_miss_count = 0;
	}

	void init_gprs() {
		uint8_t prev_pause = top->fetch_pause;
		top->fetch_pause = 1;
		for (int r = 0; r <= 32; r += 2) {
			top->wb_valid      = 1;
			top->wb_gpr_we0    = 1;
			top->wb_gpr_rd0    = r;
			top->wb_gpr_wdata0 = 0x10000000u + r;
			top->wb_gpr_we1    = (r + 1 <= 32) ? 1 : 0;
			top->wb_gpr_rd1    = r + 1;
			top->wb_gpr_wdata1 = 0x10000000u + (r + 1);
			top->wb_fpr_we     = (r < 32) ? 1 : 0;
			top->wb_fpr_rd     = r & 31;
			top->wb_fpr_wdata  = 0x3FF0000000000000ULL + uint64_t(r);
			tick();
			assert(top->wb_gpr_stall == 0);
		}
		for (int r = 1; r < 32; r += 2) {
			top->wb_valid     = 1;
			top->wb_gpr_we0   = 0;
			top->wb_gpr_we1   = 0;
			top->wb_fpr_we    = 1;
			top->wb_fpr_rd    = r;
			top->wb_fpr_wdata = 0x3FF0000000000000ULL + uint64_t(r);
			tick();
		}
		clear_wb();
		top->fetch_pause = prev_pause;
	}
};

// PowerPC instruction encoders
static uint32_t enc_addi(int rd, int ra, int16_t simm) {
	return (14u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | (uint16_t(simm));
}
static uint32_t enc_add(int rd, int ra, int rb) {
	return (31u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | ((rb & 31) << 11) | (266u << 1);
}
static uint32_t enc_rlwinm(int ra, int rs, int sh, int mb, int me) {
	return (21u << 26) | ((rs & 31) << 21) | ((ra & 31) << 16) |
	       ((sh & 31) << 11) | ((mb & 31) << 6) | ((me & 31) << 1);
}
static uint32_t enc_lwz(int rd, int ra, int16_t d) {
	return (32u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | uint16_t(d);
}
static uint32_t enc_lwzu(int rd, int ra, int16_t d) {
	return (33u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | uint16_t(d);
}
static uint32_t enc_lwzux(int rd, int ra, int rb) {
	return (31u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | ((rb & 31) << 11) | (55u << 1);
}
static uint32_t enc_lmw(int rd, int ra, int16_t d) {
	return (46u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | uint16_t(d);
}
static uint32_t enc_stmw(int rs, int ra, int16_t d) {
	return (47u << 26) | ((rs & 31) << 21) | ((ra & 31) << 16) | uint16_t(d);
}
static uint32_t enc_lswx(int rd, int ra, int rb) {
	return (31u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | ((rb & 31) << 11) | (533u << 1);
}
static uint32_t enc_mtspr(int spr, int rs) {
	uint32_t spr_sw = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
	return (31u << 26) | ((rs & 31) << 21) | (spr_sw << 11) | (467u << 1);
}
static uint32_t enc_divw(int rd, int ra, int rb) {
	return (31u << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | ((rb & 31) << 11) | (491u << 1);
}
static uint32_t enc_fmadd(int frd, int fra, int frc, int frb) {
	return (63u << 26) | ((frd & 31) << 21) | ((fra & 31) << 16) |
	       ((frb & 31) << 11) | ((frc & 31) << 6) | (29u << 1);
}
static uint32_t enc_stfd(int frs, int ra, int16_t d) {
	return (54u << 26) | ((frs & 31) << 21) | ((ra & 31) << 16) | uint16_t(d);
}
static uint32_t enc_b(int32_t disp, bool lk = false) {
	return (18u << 26) | (uint32_t(disp) & 0x03FFFFFCu) | (lk ? 1u : 0u);
}
static uint32_t enc_bc(int bo, int bi, int16_t disp, bool lk = false) {
	return (16u << 26) | ((bo & 31) << 21) | ((bi & 31) << 16) |
	       (uint32_t(uint16_t(disp)) & 0xFFFCu) | (lk ? 1u : 0u);
}
static uint32_t enc_bclr(int bo, int bi, bool lk = false) {
	return (19u << 26) | ((bo & 31) << 21) | ((bi & 31) << 16) | (16u << 1) | (lk ? 1u : 0u);
}
static uint32_t enc_bcctr(int bo, int bi, bool lk = false) {
	return (19u << 26) | ((bo & 31) << 21) | ((bi & 31) << 16) | (528u << 1) | (lk ? 1u : 0u);
}

static uint32_t ref_rot_mask(int mb, int me) {
	uint32_t m1 = 0xFFFFFFFFu >> mb;
	uint32_t m2 = 0xFFFFFFFFu << (31 - me);
	return (mb <= me) ? (m1 & m2) : (m1 | m2);
}

// Test 1: Exhaustive 1024-entry (mb, me) Rotate-Mask M10K ROM Verification
static void test_mask_rom_exhaustive(FeHarness& h) {
	std::printf("[TEST 1] Exhaustive 1024-entry (mb, me) Rotate-Mask M10K ROM...\n");
	h.reset_dut(0x00001000, false);
	h.top->use_ext_fq  = 1;
	h.top->redir_valid = 1;
	h.tick();
	h.top->redir_valid = 0;
	h.init_gprs();

	int issued   = 0;
	int received = 0;
	uint32_t rng = 0x12345678u;

	while (received < 1024) {
		rng = rng * 1664525u + 1013904223u;
		h.top->ex_ready = ((rng & 3u) != 0) ? 1 : 0; // random downstream stalls

		if (issued < 1024) {
			int mb = (issued >> 5) & 31;
			int me = issued & 31;
			h.top->ext_fq_valid   = 1;
			h.top->ext_fq_pc      = 0x10000u + 4 * issued;
			h.top->ext_fq_insn    = enc_rlwinm(3, 4, (mb ^ me) & 31, mb, me);
			h.top->ext_fq_pred_pc = 0x10004u + 4 * issued;
		} else {
			h.top->ext_fq_valid = 0;
		}

		h.top->eval();
		bool fq_fire = h.top->ext_fq_valid && h.top->ext_fq_ready;
		bool ex_fire = h.top->rf_ex_valid  && h.top->ex_ready;

		if (ex_fire) {
			int mb = (received >> 5) & 31;
			int me = received & 31;
			uint32_t exp_mask = ref_rot_mask(mb, me);
			if (h.top->rf_ex_rot_mask != exp_mask || h.top->rf_ex_pc != (0x10000u + 4u * received)) {
				std::fprintf(stderr, "FAIL mask_rom(mb=%d, me=%d): got 0x%08x exp 0x%08x (pc=0x%08x)\n",
				             mb, me, h.top->rf_ex_rot_mask, exp_mask, h.top->rf_ex_pc);
				std::exit(1);
			}
			received++;
		}
		if (fq_fire) issued++;
		h.tick();
	}
	h.top->use_ext_fq   = 0;
	h.top->ext_fq_valid = 0;
	h.top->ex_ready     = 1;
	std::printf("  PASS: All 1,024 (mb, me) entries (incl. mb > me wrap-around) matched bit-for-bit under stalls.\n");
}

// Test 2: 6-M10K Even/Odd Dual-Write GPR Banking, FPRs, Sequencer & Hazards
static void test_gpr_fpr_banking_and_hazards(FeHarness& h) {
	std::printf("[TEST 2] 6-M10K Even/Odd Dual-Write GPR Banking, FPRs, Sequencer & Scoreboard...\n");
	h.reset_dut(0x00002000, false);
	h.top->use_ext_fq  = 1;
	h.top->redir_valid = 1;
	h.tick();
	h.top->redir_valid = 0;
	h.init_gprs();
	h.top->ex_ready   = 1;

	// 2a. Opposite-parity dual WB write (r4 even, r5 odd): 0 stall cycles
	h.top->wb_valid      = 1;
	h.top->wb_gpr_we0    = 1;
	h.top->wb_gpr_rd0    = 4;
	h.top->wb_gpr_wdata0 = 0xCAFE0004u;
	h.top->wb_gpr_we1    = 1;
	h.top->wb_gpr_rd1    = 5;
	h.top->wb_gpr_wdata1 = 0xCAFE0005u;
	h.top->eval();
	assert(h.top->wb_gpr_stall == 0);
	h.tick();
	h.clear_wb();

	// 2b. Same-parity dual WB write (r6 even, r8 even): 1-cycle stall & clean serialization
	h.top->wb_valid      = 1;
	h.top->wb_gpr_we0    = 1;
	h.top->wb_gpr_rd0    = 6;
	h.top->wb_gpr_wdata0 = 0xBEEF0006u;
	h.top->wb_gpr_we1    = 1;
	h.top->wb_gpr_rd1    = 8;
	h.top->wb_gpr_wdata1 = 0xBEEF0008u;
	h.top->eval();
	assert(h.top->wb_gpr_stall == 1); // Cycle 0 stalls WB while committing r6
	h.tick();
	h.top->eval();
	assert(h.top->wb_gpr_stall == 0); // Cycle 1 releases WB while committing r8
	h.tick();

	// Same-parity odd dual WB write (r7 odd, r9 odd)
	h.top->wb_valid      = 1;
	h.top->wb_gpr_we0    = 1;
	h.top->wb_gpr_rd0    = 7;
	h.top->wb_gpr_wdata0 = 0xABCD0007u;
	h.top->wb_gpr_we1    = 1;
	h.top->wb_gpr_rd1    = 9;
	h.top->wb_gpr_wdata1 = 0xABCD0009u;
	h.top->eval();
	assert(h.top->wb_gpr_stall == 1);
	h.tick();
	h.top->eval();
	assert(h.top->wb_gpr_stall == 0);
	h.tick();
	h.clear_wb();

	// Verify all 6 written registers read cleanly across Ports A, B, C
	struct RegCheck { uint32_t insn; uint32_t exp_a; uint32_t exp_b; };
	std::vector<RegCheck> checks = {
		{ enc_add(10, 4, 5), 0xCAFE0004u, 0xCAFE0005u },
		{ enc_add(11, 6, 8), 0xBEEF0006u, 0xBEEF0008u },
		{ enc_add(12, 7, 9), 0xABCD0007u, 0xABCD0009u }
	};
	for (size_t i = 0; i < checks.size(); i++) {
		h.top->ext_fq_valid = 1;
		h.top->ext_fq_pc    = 0x20000u + 4 * i;
		h.top->ext_fq_insn  = checks[i].insn;
		h.tick();
		h.top->ext_fq_valid = 0;
		int guard = 0;
		while (!h.top->rf_ex_valid) { h.tick(); assert(++guard < 20); }
		assert(h.top->rf_ex_op_a == checks[i].exp_a);
		assert(h.top->rf_ex_op_b == checks[i].exp_b);
		h.tick();
	}

	// 2c. Test 64-bit FPR 3-operand FMA (frA, frB, frC) + FP store (frS on port B)
	h.top->wb_valid     = 1;
	h.top->wb_fpr_we    = 1;
	h.top->wb_fpr_rd    = 14;
	h.top->wb_fpr_wdata = 0x400921FB54442D18ULL;
	h.tick();
	h.clear_wb();

	h.top->ext_fq_valid = 1;
	h.top->ext_fq_pc    = 0x21000u;
	h.top->ext_fq_insn  = enc_fmadd(15, 14, 2, 3); // frA=14, frC=2, frB=3
	h.tick();
	h.top->ext_fq_insn  = enc_stfd(14, 4, 16);     // frS=14 on fop_b, rA=4 on op_a
	h.tick();
	h.top->ext_fq_valid = 0;

	int seen_fp = 0;
	for (int c = 0; c < 15 && seen_fp < 2; c++) {
		if (h.top->rf_ex_valid) {
			if (seen_fp == 0) {
				assert(h.top->rf_ex_fop_a == 0x400921FB54442D18ULL);
				assert(h.top->rf_ex_fop_b == 0x3FF0000000000003ULL);
				assert(h.top->rf_ex_fop_c == 0x3FF0000000000002ULL);
				// Retire fr15 so internal FP scoreboard releases
				h.top->wb_valid     = 1;
				h.top->wb_fpr_we    = 1;
				h.top->wb_fpr_rd    = 15;
				h.top->wb_fpr_wdata = 0x4010000000000000ULL;
			} else {
				assert(h.top->rf_ex_op_a  == 0xCAFE0004u);
				assert(h.top->rf_ex_op_b  == 16u);
				assert(h.top->rf_ex_fop_b == 0x400921FB54442D18ULL);
			}
			seen_fp++;
		}
		h.tick();
		h.clear_wb();
	}
	assert(seen_fp == 2);

	// 2d. 2-Cycle (D1/D2) Load-Use Hazard Scoreboard Test:
	// Issue lwz r20, 0(r4) at T0 immediately followed by add r21, r20, r5:
	// Verify exactly 2 stall bubbles between lwz leaving RF->EX and add leaving RF->EX
	h.top->ext_fq_valid = 1;
	h.top->ext_fq_pc    = 0x22000u;
	h.top->ext_fq_insn  = enc_lwz(20, 4, 0);
	h.tick();
	h.top->ext_fq_pc    = 0x22004u;
	h.top->ext_fq_insn  = enc_add(21, 20, 5);
	h.tick();
	h.top->ext_fq_valid = 0;

	uint64_t lwz_issue_cyc = 0;
	uint64_t add_issue_cyc = 0;
	for (int c = 0; c < 12; c++) {
		if (h.top->rf_ex_valid) {
			if (h.top->rf_ex_pc == 0x22000u) lwz_issue_cyc = h.cyc;
			if (h.top->rf_ex_pc == 0x22004u) add_issue_cyc = h.cyc;
		}
		h.tick();
	}
	assert(lwz_issue_cyc != 0 && add_issue_cyc != 0);
	// Normal back-to-back gap = 1 cycle; 2-cycle load-use gap = 1 + 2 bubbles = 3 cycles
	if ((add_issue_cyc - lwz_issue_cyc) != 3) {
		std::fprintf(stderr, "FAIL 2-cycle load-use gap: got %llu cycles, expected 3\n",
		             (unsigned long long)(add_issue_cyc - lwz_issue_cyc));
		std::exit(1);
	}

	// 2e. Multi-cycle Divider Scoreboard + WB->RF Same-Cycle Write-Through Unblock:
	h.top->ext_fq_valid = 1;
	h.top->ext_fq_pc    = 0x23000u;
	h.top->ext_fq_insn  = enc_divw(22, 4, 5);
	h.tick();
	h.top->ext_fq_pc    = 0x23004u;
	h.top->ext_fq_insn  = enc_add(23, 22, 4);
	h.tick();
	h.top->ext_fq_valid = 0;

	bool div_seen = false;
	for (int c = 0; c < 8; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x23000u) div_seen = true;
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x23004u) {
			std::fprintf(stderr, "FAIL: dependent add issued before divw WB retirement!\n");
			std::exit(1);
		}
		h.tick();
	}
	assert(div_seen);

	// Now retire divw r22 = 0x77772222 in WB: add must unblock immediately and capture 0x77772222 via WB->RF bypass
	h.top->wb_valid      = 1;
	h.top->wb_gpr_we0    = 1;
	h.top->wb_gpr_rd0    = 22;
	h.top->wb_gpr_wdata0 = 0x77772222u;
	h.tick();
	h.clear_wb();
	assert(h.top->rf_ex_valid && h.top->rf_ex_pc == 0x23004u);
	assert(h.top->rf_ex_op_a == 0x77772222u);
	h.tick();

	// 2f. Sequencer multi-uop tests: lwzu (single uop with upd=1), lwzux rD==rB (3 uops via REG_TEMP=32),
	//     stmw r29..r31 (3 uops), and mtspr XER -> lswx wait_xer hold
	struct QInsn { uint32_t pc; uint32_t insn; bool set_xer_busy; };
	std::vector<QInsn> q = {
		{ 0x24000u, enc_lwzu(10, 4, 8),  false }, // rA!=rD -> 1 uop with upd=1
		{ 0x24004u, enc_lwzux(5, 4, 5),  false }, // rD==rB -> 3 uops via REG_TEMP(32)
		{ 0x24008u, enc_stmw(29, 4, 0),  false }, // r29, r30, r31 -> 3 uops
		{ 0x2400Cu, enc_mtspr(1, 6),     true  }, // mtspr XER, r6
		{ 0x24010u, enc_lswx(12, 4, 7),  false }  // must wait until haz_xer_busy clears
	};
	h.top->xer_byte_cnt = 7; // 2 data uops for lswx (4 bytes + 3 bytes, after addr uop = 3 uops total)
	size_t qi = 0;
	int uops_lwzu = 0, uops_lwzux = 0, uops_stmw = 0, uops_lswx = 0;
	for (int c = 0; c < 40; c++) {
		if (c == 22) h.top->haz_xer_busy = 0; // release XER hazard at cycle 22
		if (qi < q.size()) {
			h.top->ext_fq_valid = 1;
			h.top->ext_fq_pc    = q[qi].pc;
			h.top->ext_fq_insn  = q[qi].insn;
		} else {
			h.top->ext_fq_valid = 0;
		}
		h.top->eval();
		bool fq_fire = h.top->ext_fq_valid && h.top->ext_fq_ready;

		if (h.top->rf_ex_valid) {
			if (h.top->rf_ex_pc == 0x24000u) {
				uops_lwzu++;
				assert(h.top->rf_ex_upd == 1 && h.top->rf_ex_first == 1 && h.top->rf_ex_last == 1);
			} else if (h.top->rf_ex_pc == 0x24004u) {
				uops_lwzux++;
				if (uops_lwzux == 1) assert(h.top->rf_ex_rd == 32); // REG_TEMP
				if (uops_lwzux == 2) assert(h.top->rf_ex_ra == 32 && h.top->rf_ex_mem_rd == 1);
				if (uops_lwzux == 3) assert(h.top->rf_ex_ra == 32 && h.top->rf_ex_rd == 4 && h.top->rf_ex_last == 1);
			} else if (h.top->rf_ex_pc == 0x24008u) {
				assert(h.top->rf_ex_op_c == (0x10000000u + 29u + uops_stmw));
				uops_stmw++;
			} else if (h.top->rf_ex_pc == 0x24010u) {
				assert(c > 22); // strictly after haz_xer_busy cleared
				uops_lswx++;
			}
		}
		h.tick();
		if (fq_fire) {
			if (q[qi].set_xer_busy) h.top->haz_xer_busy = 1;
			qi++;
		}
	}
	h.top->ext_fq_valid = 0;
	assert(uops_lwzu == 1 && uops_lwzux == 3 && uops_stmw == 3 && uops_lswx == 3);

	h.top->use_ext_fq = 0;
	std::printf("  PASS: 6-M10K even/odd dual-write GPRs, FPRs, sequencer & 2-cycle/multi-cycle hazards verified.\n");
}

// Test 3: VIPT L1I Hits/Misses, 32 KB 604e PA[12] Synonym Guard & 2-Set Snoops
static void test_vipt_l1i_synonyms_and_snoops(FeHarness& h) {
	std::printf("[TEST 3] VIPT L1I Hits/Misses, 32 KB 604e PA[12] Synonyms, 2-Set icbi & Mid-Fill DMA Snoop...\n");
	h.phys_mem.clear();
	h.vmap.clear();

	// Populate physical page PA = 0x00201000 (PA[12] = 1, RPN = 0x00201)
	for (int w = 0; w < 64; w++) {
		h.write_phys(0x00201000u + 4 * w, enc_addi(3, 3, 100 + w));
	}
	// Map TWO virtual synonyms to the SAME physical page PA = 0x00201000:
	//   EA_0 = 0x00010000 (EA[12] = 0 != PA[12])
	//   EA_1 = 0x00021000 (EA[12] = 1 == PA[12])
	h.map_page(0x00010000u, 0x00201000u, 0x2, 0);
	h.map_page(0x00021000u, 0x00201000u, 0x2, 0);

	// Boot in 32 KB 604e mode at EA_0 = 0x00010040 (line offset 0x040)
	h.reset_dut(0x00010040u, true);
	h.init_gprs();

	int got = 0;
	for (int c = 0; c < 60 && got < 8; c++) {
		if (h.top->rf_ex_valid) {
			assert(h.top->rf_ex_pc   == (0x00010040u + 4u * got));
			assert(h.top->rf_ex_insn == enc_addi(3, 3, 116 + got));
			got++;
		}
		h.tick();
	}
	assert(got == 8);
	// Line 0x040 filled once (7 subsequent words hit L1I), plus up to 2 speculative next-line fills in FQ/ID/RF
	uint32_t fills_after_ea0 = h.mem_req_count;
	assert(fills_after_ea0 >= 1 && fills_after_ea0 <= 3);

	// Poison backing RAM at 0x00201040 WITHOUT snoop/icbi, then redirect to synonym EA_1 = 0x00021040
	// Because PA=0x00201040 is ALREADY cached in set {0, idx7}, 604e PA[12] synonym guard MUST find
	// it in the opposite half-set {~EA_1[12], idx7} = {0, idx7} WITHOUT refilling from backing RAM
	h.write_phys(0x00201040u, enc_addi(3, 3, 999));

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00021040u;
	h.tick();
	h.top->redir_valid = 0;

	bool syn_hit_ok = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00021040u) {
			// Must return the CACHED instruction (116), proving synonym hit & 0 duplicate fill
			if (h.top->rf_ex_insn != enc_addi(3, 3, 116)) {
				std::fprintf(stderr, "FAIL 604e synonym: refilled duplicate line instead of hitting opposite set!\n");
				std::exit(1);
			}
			syn_hit_ok = true;
			break;
		}
		h.tick();
	}
	assert(syn_hit_ok);

	// Now issue icbi on physical line PA = 0x00201040 (note PA[12]=1 while line lives in set {0, idx7}).
	// 2-set icbi invalidation in 604e mode MUST clear BOTH {0, idx7} and {1, idx7}
	h.top->icbi_req  = 1;
	h.top->icbi_addr = 0x00201040u >> 5;
	int ack_guard = 0;
	while (!h.top->icbi_ack) { h.tick(); assert(++ack_guard < 20); }
	h.tick();
	h.top->icbi_req = 0;

	// Redirect back to EA_0 = 0x00010040: must now miss L1I and fetch updated word (999)
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00010040u;
	h.tick();
	h.top->redir_valid = 0;

	bool post_icbi_ok = false;
	for (int c = 0; c < 40; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00010040u) {
			assert(h.top->rf_ex_insn == enc_addi(3, 3, 999));
			post_icbi_ok = true;
			break;
		}
		h.tick();
	}
	assert(post_icbi_ok);

	// Test deadlock immunity: hold mem_ack during an L1I miss fill and inject concurrent DMA write snoop
	h.mem_hold_ack     = true;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00010100u; // cold line
	h.tick();
	h.top->redir_valid = 0;

	while (!h.top->mem_req) h.tick();
	// While mem_req is stalled waiting for mem_ack, send a DMA write snoop to 0x00201040
	h.top->snoop_req  = 1;
	h.top->snoop_we   = 1;
	h.top->snoop_addr = 0x00201040u >> 5;
	int snoop_guard = 0;
	while (!h.top->snoop_ack) {
		h.tick();
		if (++snoop_guard > 20) {
			std::fprintf(stderr, "FAIL: snoop deadlocked while L1I fill waited for mem_ack!\n");
			std::exit(1);
		}
	}
	h.tick();
	h.top->snoop_req = 0;
	h.mem_hold_ack   = false; // release mem_ack

	bool resumed_ok = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00010100u) { resumed_ok = true; break; }
		h.tick();
	}
	assert(resumed_ok);

	// Verify delayed ITLB walk + ISI fault propagation (0x40000000 NOPAGE)
	h.map_page(0x00050000u, 0x00050000u, 0x2, 4, true, 0x40000000u);
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00050000u;
	h.tick();
	h.top->redir_valid = 0;

	bool isi_ok = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00050000u) {
			assert(h.top->rf_ex_isi  == 1);
			assert(h.top->rf_ex_srr1 == 0x40000000u);
			assert(h.top->rf_ex_insn == 0);
			isi_ok = true;
			break;
		}
		h.tick();
	}
	assert(isi_ok);
	std::printf("  PASS: VIPT L1I, 32 KB 604e PA[12] synonyms, 2-set icbi, mid-fill DMA snoop & ISI verified.\n");
}

// Test 4: MSR[LE] XOR-4 Munging, 0-Cycle Branch Folding (fold & cf), ITT & IABR
static void test_le_branch_fold_itt_and_iabr(FeHarness& h) {
	std::printf("[TEST 4] MSR[LE] XOR-4 Fetch, 0-Cycle Branch Folding (fold/cf), Epoch, ITT & IABR...\n");
	h.phys_mem.clear();
	h.vmap.clear();

	// 4a. MSR[LE] XOR-4 fetch test (both cached & cache-inhibited pages)
	h.map_page(0x00004000u, 0x00004000u, 0x2, 0); // cacheable
	h.map_page(0x00005000u, 0x00005000u, 0x4, 0); // WIMG[I]=1 uncached
	h.write_phys(0x00004000u, enc_addi(3, 0, 0x10)); // BE word 0 -> LE PC 0x4004
	h.write_phys(0x00004004u, enc_addi(4, 0, 0x14)); // BE word 1 -> LE PC 0x4000
	h.write_phys(0x00005000u, enc_addi(5, 0, 0x20)); // BE word 0 -> LE PC 0x5004
	h.write_phys(0x00005004u, enc_addi(6, 0, 0x24)); // BE word 1 -> LE PC 0x5000

	h.reset_dut(0x00004000u, false, true); // wait for full BTB + ITT sweep
	h.init_gprs();
	h.top->msr_le = 1;

	int le_got = 0;
	for (int c = 0; c < 40 && le_got < 2; c++) {
		if (h.top->rf_ex_valid) {
			if (le_got == 0) {
				assert(h.top->rf_ex_pc   == 0x00004000u);
				assert(h.top->rf_ex_insn == enc_addi(4, 0, 0x14)); // XOR-4 fetched word 1
			} else {
				assert(h.top->rf_ex_pc   == 0x00004004u);
				assert(h.top->rf_ex_insn == enc_addi(3, 0, 0x10)); // XOR-4 fetched word 0
			}
			le_got++;
		}
		h.tick();
	}
	assert(le_got == 2);

	// Uncached LE fetch at 0x5000
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00005000u;
	h.tick();
	h.top->redir_valid = 0;
	bool le_unc_ok = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00005000u) {
			assert(h.top->rf_ex_insn == enc_addi(6, 0, 0x24));
			le_unc_ok = true;
			break;
		}
		h.tick();
	}
	assert(le_unc_ok);
	h.top->msr_le = 0;

	// 4b. 0-Cycle Unconditional Branch Folding (fold) + IABR Unfolding & Breakpoint Tagging
	// Loop:
	//   0x6000: addi r3, r3, 1
	//   0x6004: b    0x6020 (-/+ disp +0x1C)
	//   0x6020: addi r4, r4, 1
	//   0x6024: bc   12, 2, 0x6000 (disp -0x24) -> 0-cycle conditional fold (cf)
	h.map_page(0x00006000u, 0x00006000u, 0x2, 0);
	h.write_phys(0x00006000u, enc_addi(3, 3, 1));
	h.write_phys(0x00006004u, enc_b(0x1C, false));
	h.write_phys(0x00006020u, enc_addi(4, 4, 1));
	h.write_phys(0x00006024u, enc_bc(12, 2, -0x24, false));

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00006000u;
	h.tick();
	h.top->redir_valid = 0;

	bool saw_uncond_fold = false;
	bool saw_cond_fold   = false;
	for (int iter = 0; iter < 140; iter++) {
		h.clear_bupd();
		h.top->redir_valid = 0;
		if (h.top->rf_ex_valid) {
			uint32_t pc   = h.top->rf_ex_pc;
			uint32_t insn = h.top->rf_ex_insn;
			uint32_t pred = h.top->rf_ex_pred_pc;
			bool     fold = h.top->rf_ex_fold;
			bool     cf   = h.top->rf_ex_cf;

			if (pc == 0x00006000u && fold) {
				assert(pred == 0x00006020u);
				saw_uncond_fold = true;
			}
			if (pc == 0x00006020u && cf) {
				assert(h.top->rf_ex_cf_bo == 12 && h.top->rf_ex_cf_bi == 2);
				assert(h.top->rf_ex_cr_select == (0x80000000u >> 2));
				if (pred == 0x00006000u) saw_cond_fold = true;
			}

			// Feed EX resolution back to BTB / fold learner
			bool is_b  = (pc == 0x00006004u);
			bool is_bc = (pc == 0x00006024u) || cf;
			uint32_t next_pc = is_b  ? 0x00006020u :
			                   fold  ? 0x00006020u :
			                   is_bc ? 0x00006000u : (pc + 4u);
			bool miss = (pred != next_pc);

			h.top->bupd_valid      = 1;
			h.top->bupd_final_ok   = 1;
			h.top->bupd_first_uop  = 1;
			h.top->bupd_pc         = pc;
			h.top->bupd_insn       = insn;
			h.top->bupd_orig_br    = (pc == 0x6004u || pc == 0x6024u) ? 1 : 0; // BR_IMM : BR_NONE
			h.top->bupd_br_kind    = (is_b || is_bc) ? 1 : 0;
			h.top->bupd_bo         = (pc == 0x6004u) ? 20 : 12;
			h.top->bupd_bi         = 2;
			h.top->bupd_br_taken   = (is_b || is_bc) ? 1 : 0;
			h.top->bupd_br_target  = is_b ? 0x00006020u : 0x00006000u;
			h.top->bupd_next_pc    = next_pc;
			h.top->bupd_pc_miss    = miss ? 1 : 0;
			h.top->bupd_btb_hit    = h.top->rf_ex_btb_hit;
			h.top->bupd_btb_way    = h.top->rf_ex_btb_way;
			h.top->bupd_btb_cnt    = h.top->rf_ex_btb_cnt;
			h.top->bupd_was_fold   = fold ? 1 : 0;
			h.top->bupd_was_cf     = cf   ? 1 : 0;
			h.top->bupd_cf_bo      = h.top->rf_ex_cf_bo;
			h.top->bupd_cf_bi      = h.top->rf_ex_cf_bi;
			h.top->bupd_cf_bh      = h.top->rf_ex_cf_bh;
			h.top->bupd_cfok_class = (!is_b && !(pc == 0x6024u)) ? 1 : 0;

			if (miss) {
				h.top->redir_valid = 1;
				h.top->redir_pc    = next_pc;
			}
			if (saw_uncond_fold && saw_cond_fold) {
				h.tick();
				break;
			}
		}
		h.tick();
	}
	assert(saw_uncond_fold && saw_cond_fold);
	h.clear_bupd();

	// 4c. Arm IABR on the previously-folded branch PC = 0x00006004
	// Verify: (1) wrong TE (TE=0 when MSR[IR]=1) does NOT trigger iabr_match,
	//         (2) IABR[BE]=1 automatically suppresses folding of 0x6004 so 0x6004 IS fetched,
	//         (3) matching TE=1 (MSR[IR]=1) flags rf_ex_iabr == 1 on PC = 0x00006004
	h.top->iabr        = 0x00006004u | 0x2u | 0x0u; // BE=1, TE=0 (mismatch with msr_ir=1)
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00006000u;
	h.tick();
	h.top->redir_valid = 0;

	bool saw_unfolded_no_iabr = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00006004u) {
			assert(h.top->rf_ex_iabr == 0); // TE != MSR[IR] -> must NOT match
			saw_unfolded_no_iabr = true;
			break;
		}
		h.tick();
	}
	assert(saw_unfolded_no_iabr);

	// Set TE=1 (matching MSR[IR]=1): must flag rf_ex_iabr == 1 on PC = 0x00006004 and 0 on 0x00006000
	h.top->iabr        = 0x00006004u | 0x2u | 0x1u; // BE=1, TE=1
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00006000u;
	h.tick();
	h.top->redir_valid = 0;

	bool saw_iabr_hit = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid) {
			if (h.top->rf_ex_pc == 0x00006000u) assert(h.top->rf_ex_iabr == 0);
			if (h.top->rf_ex_pc == 0x00006004u) {
				assert(h.top->rf_ex_iabr == 1);
				saw_iabr_hit = true;
				break;
			}
		}
		h.tick();
	}
	assert(saw_iabr_hit);
	h.top->iabr = 0;

	// 4d. Verify fold_epoch step (e.g. icbi / isync) invalidates previously learned fold entries
	h.top->bupd_valid      = 1;
	h.top->bupd_epoch_step = 1;
	h.tick();
	h.clear_bupd();

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00006000u;
	h.tick();
	h.top->redir_valid = 0;

	bool epoch_cleared_fold = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00006000u) {
			assert(h.top->rf_ex_fold == 0); // stale fold epoch rejected
			epoch_cleared_fold = true;
			break;
		}
		h.tick();
	}
	assert(epoch_cleared_fold);

	// 4e. Indirect Target Table (ITT) alternating indirect bctr dispatch test
	//   0x7000: bcctr 20, 0 (alternating between 0x7100 and 0x7200, each returning via b 0x7000)
	h.map_page(0x00007000u, 0x00007000u, 0x2, 0);
	h.write_phys(0x00007000u, enc_bcctr(20, 0, false));
	h.write_phys(0x00007100u, enc_b(-0x100, false));
	h.write_phys(0x00007200u, enc_b(-0x200, false));

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00007000u;
	h.tick();
	h.top->redir_valid = 0;

	int disp_idx       = 0;
	int consecutive_ok = 0;
	for (int c = 0; c < 400 && consecutive_ok < 8; c++) {
		h.clear_bupd();
		h.top->redir_valid = 0;
		if (h.top->rf_ex_valid) {
			uint32_t pc   = h.top->rf_ex_pc;
			uint32_t pred = h.top->rf_ex_pred_pc;
			if (pc == 0x00007000u) {
				uint32_t tgt  = (disp_idx & 1) ? 0x00007200u : 0x00007100u;
				bool     miss = (pred != tgt);
				disp_idx++;
				if (!miss) consecutive_ok++;
				else       consecutive_ok = 0;

				h.top->bupd_valid     = 1;
				h.top->bupd_final_ok  = 1;
				h.top->bupd_first_uop = 1;
				h.top->bupd_pc        = pc;
				h.top->bupd_insn      = h.top->rf_ex_insn;
				h.top->bupd_orig_br   = 3; // BR_CTR
				h.top->bupd_br_kind   = 3; // BR_CTR
				h.top->bupd_bo        = 20;
				h.top->bupd_br_taken  = 1;
				h.top->bupd_br_target = tgt;
				h.top->bupd_next_pc   = tgt;
				h.top->bupd_pc_miss   = miss ? 1 : 0;
				h.top->bupd_btb_hit   = h.top->rf_ex_btb_hit;
				h.top->bupd_btb_way   = h.top->rf_ex_btb_way;
				h.top->bupd_btb_cnt   = h.top->rf_ex_btb_cnt;
				h.top->bupd_itt_hit   = h.top->rf_ex_itt_hit;
				h.top->bupd_itt_idx   = h.top->rf_ex_itt_idx;
				if (miss) {
					h.top->redir_valid = 1;
					h.top->redir_pc    = tgt;
				}
			} else if (pc == 0x00007100u || pc == 0x00007200u) {
				uint32_t tgt  = 0x00007000u;
				bool     miss = (pred != tgt);
				h.top->bupd_valid     = 1;
				h.top->bupd_final_ok  = 1;
				h.top->bupd_first_uop = 1;
				h.top->bupd_pc        = pc;
				h.top->bupd_insn      = h.top->rf_ex_insn;
				h.top->bupd_orig_br   = 1; // BR_IMM
				h.top->bupd_br_kind   = 1;
				h.top->bupd_bo        = 20;
				h.top->bupd_br_taken  = 1;
				h.top->bupd_br_target = tgt;
				h.top->bupd_next_pc   = tgt;
				h.top->bupd_pc_miss   = miss ? 1 : 0;
				h.top->bupd_btb_hit   = h.top->rf_ex_btb_hit;
				h.top->bupd_btb_way   = h.top->rf_ex_btb_way;
				h.top->bupd_btb_cnt   = h.top->rf_ex_btb_cnt;
				if (miss) {
					h.top->redir_valid = 1;
					h.top->redir_pc    = tgt;
				}
			}
		}
		h.tick();
	}
	assert(consecutive_ok >= 8);

	// 4f. Dual-stack RAS call/return & speculative mispredict recovery
	h.write_phys(0x00007300u, enc_b(0x40, true));  // bl 0x7340 (LR = 0x7304)
	h.write_phys(0x00007304u, enc_addi(9, 9, 1));
	h.write_phys(0x00007340u, enc_bclr(20, 0, false)); // blr -> 0x7304

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00007300u;
	h.tick();
	h.top->redir_valid = 0;

	bool ras_hit_ok = false;
	for (int round = 0; round < 3; round++) {
		for (int c = 0; c < 40; c++) {
			h.clear_bupd();
			h.top->redir_valid = 0;
			if (h.top->rf_ex_valid) {
				uint32_t pc   = h.top->rf_ex_pc;
				uint32_t pred = h.top->rf_ex_pred_pc;
				if (pc == 0x00007300u) {
					bool miss = (pred != 0x00007340u);
					h.top->bupd_valid     = 1;
					h.top->bupd_final_ok  = 1;
					h.top->bupd_first_uop = 1;
					h.top->bupd_pc        = pc;
					h.top->bupd_insn      = h.top->rf_ex_insn;
					h.top->bupd_orig_br   = 1;
					h.top->bupd_br_kind   = 1;
					h.top->bupd_br_lk     = 1;
					h.top->bupd_bo        = 20;
					h.top->bupd_br_taken  = 1;
					h.top->bupd_br_target = 0x00007340u;
					h.top->bupd_next_pc   = 0x00007340u;
					h.top->bupd_pc_miss   = miss ? 1 : 0;
					h.top->bupd_btb_hit   = h.top->rf_ex_btb_hit;
					h.top->bupd_btb_way   = h.top->rf_ex_btb_way;
					h.top->bupd_btb_cnt   = h.top->rf_ex_btb_cnt;
					if (miss) { h.top->redir_valid = 1; h.top->redir_pc = 0x00007340u; }
				} else if (pc == 0x00007340u) {
					bool miss = (pred != 0x00007304u);
					if (!miss && round >= 1) ras_hit_ok = true;
					h.top->bupd_valid     = 1;
					h.top->bupd_final_ok  = 1;
					h.top->bupd_first_uop = 1;
					h.top->bupd_pc        = pc;
					h.top->bupd_insn      = h.top->rf_ex_insn;
					h.top->bupd_orig_br   = 2; // BR_LR
					h.top->bupd_br_kind   = 2;
					h.top->bupd_bo        = 20;
					h.top->bupd_br_taken  = 1;
					h.top->bupd_br_target = 0x00007304u;
					h.top->bupd_next_pc   = 0x00007304u;
					h.top->bupd_pc_miss   = miss ? 1 : 0;
					h.top->bupd_btb_hit   = h.top->rf_ex_btb_hit;
					h.top->bupd_btb_way   = h.top->rf_ex_btb_way;
					h.top->bupd_btb_cnt   = h.top->rf_ex_btb_cnt;
					if (miss) { h.top->redir_valid = 1; h.top->redir_pc = 0x00007304u; }
				} else if (pc == 0x00007304u) {
					h.top->redir_valid = 1;
					h.top->redir_pc    = 0x00007300u;
					h.tick();
					break;
				}
			}
			h.tick();
		}
	}
	assert(ras_hit_ok);
	std::printf("  PASS: MSR[LE] XOR-4, 0-cycle fold/cf, epoch guard, ITT indirect & dual-stack RAS verified.\n");
}

static void test_directed_audit_regressions(FeHarness& h) {
	std::printf("[TEST 5] Directed Audit Regressions (dec.bo, mid-fill/same-cycle icbi/snoop, was_fold, d2_stall)...\n");

	// 5a. Verify dec.bo on forward/backward unconditional b (BO=10100) and bcctr 0,0 (forced BO[2]=1)
	h.reset_dut(0x00009000u, true, true);
	h.top->use_ext_fq = 1;

	struct BoCase { uint32_t pc; uint32_t insn; uint8_t exp_br; uint8_t exp_bo; };
	const BoCase bo_cases[] = {
		{ 0x9000u, enc_b(0x20, false),        1u, 0x14u }, // forward b +0x20 (insn[25:21]=0) -> BO=10100
		{ 0x9004u, enc_b(-0x20, true),        1u, 0x14u }, // backward bl -0x20 (insn[25:21]=31) -> BO=10100
		{ 0x9008u, enc_bcctr(0, 0, false),    3u, 0x04u }, // bcctr 0,0 -> forced BO[2]=1 (00100)
		{ 0x900Cu, enc_bcctr(0x10, 3, true),  3u, 0x14u }, // bcctrl 16,3 -> forced BO[2]=1 (10100)
		{ 0x9010u, enc_bclr(0, 0, false),     2u, 0x00u }  // bclr 0,0 -> BO[2] stays 0
	};
	size_t bi = 0, seen_bo = 0;
	for (int c = 0; c < 30 && seen_bo < 5; c++) {
		if (bi < 5) {
			h.top->ext_fq_valid = 1;
			h.top->ext_fq_pc    = bo_cases[bi].pc;
			h.top->ext_fq_insn  = bo_cases[bi].insn;
		} else {
			h.top->ext_fq_valid = 0;
		}
		h.top->eval();
		bool fire = h.top->ext_fq_valid && h.top->ext_fq_ready;
		if (h.top->rf_ex_valid) {
			assert(h.top->rf_ex_pc == bo_cases[seen_bo].pc);
			assert(h.top->rf_ex_br == bo_cases[seen_bo].exp_br);
			assert(h.top->rf_ex_bo == bo_cases[seen_bo].exp_bo);
			seen_bo++;
		}
		h.tick();
		if (fire) bi++;
	}
	h.top->ext_fq_valid = 0;
	assert(seen_bo == 5);

	// Sweep 2,048 randomized & structured PowerPC opcodes through ID to exercise the full 223-bit fq_dec_chk == fq_dec_raw assertion
	uint32_t lfsr = 0x1D604F01u;
	for (int k = 0; k < 2048; k++) {
		lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xD0000001u);
		uint32_t insn = lfsr;
		if ((k & 3) == 0) insn = (19u << 26) | (lfsr & 0x03FFF801u) | (((k & 1) ? 528u : 16u) << 1);
		if ((k & 3) == 1) insn = (31u << 26) | (lfsr & 0x03FFFFFFu);
		h.top->ext_fq_valid = 1;
		h.top->ext_fq_pc    = 0x9200u + 4 * (k & 0xFF);
		h.top->ext_fq_insn  = insn;
		h.tick();
	}
	h.top->ext_fq_valid = 0;
	for (int i = 0; i < 8; i++) h.tick();

	// 5b. AUTO_SCOREBOARD load-use when ex_valid_q == 0 (ex_slot_free == 1) while haz_d2_ld_stall == 1
	h.init_gprs();
	for (int i = 0; i < 4; i++) h.tick();
	assert(h.top->rf_ex_valid == 0); // ex_valid_q == 0

	h.top->haz_d2_ld_stall = 1;
	h.top->haz_d2_ld_rd    = 10; // older unrelated load stalled in D2
	h.top->ext_fq_valid    = 1;
	h.top->ext_fq_pc       = 0x9100u;
	h.top->ext_fq_insn     = enc_lwz(20, 4, 0);
	h.tick();
	h.top->ext_fq_pc       = 0x9104u;
	h.top->ext_fq_insn     = enc_add(21, 20, 5);
	h.tick();
	h.top->ext_fq_valid    = 0;

	uint64_t lwz_cyc = 0, add_cyc = 0, rel_cyc = 0;
	for (int c = 0; c < 20; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x9100u && lwz_cyc == 0) {
			lwz_cyc = h.cyc;
			// Hold EX behind stalled D2 once lwz has occupied EX
			h.top->ex_ready = 0;
		}
		if (lwz_cyc != 0 && (h.cyc - lwz_cyc) == 3) {
			// Release D2 stall and EX backpressure together
			h.top->haz_d2_ld_stall = 0;
			h.top->ex_ready        = 1;
			rel_cyc                = h.cyc;
		}
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x9104u && add_cyc == 0) {
			add_cyc = h.cyc;
		}
		h.tick();
	}
	assert(lwz_cyc != 0 && rel_cyc != 0 && add_cyc != 0);
	// After release at rel_cyc, lwz still needs 2 cycles (EX->D1->D2) before dependent add issues
	assert((add_cyc - rel_cyc) >= 2 && (add_cyc - lwz_cyc) >= 5);

	// Also verify when ex_ready stays 1 while d2_load_stall == 1 (lwz steps into empty D1 slot)
	for (int i = 0; i < 4; i++) h.tick();
	h.top->haz_d2_ld_stall = 1;
	h.top->haz_d2_ld_rd    = 10;
	h.top->ext_fq_valid    = 1;
	h.top->ext_fq_pc       = 0x9110u;
	h.top->ext_fq_insn     = enc_lwz(20, 4, 0);
	h.tick();
	h.top->ext_fq_pc       = 0x9114u;
	h.top->ext_fq_insn     = enc_add(21, 20, 5);
	h.tick();
	h.top->ext_fq_valid    = 0;

	lwz_cyc = 0; add_cyc = 0;
	for (int c = 0; c < 16; c++) {
		if (c == 5) h.top->haz_d2_ld_stall = 0;
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x9110u && lwz_cyc == 0) lwz_cyc = h.cyc;
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x9114u && add_cyc == 0) {
			assert(c > 5); // cannot issue while d2_load_stall holds D1
			add_cyc = h.cyc;
		}
		h.tick();
	}
	assert(lwz_cyc != 0 && add_cyc != 0 && (add_cyc - lwz_cyc) >= 3);
	h.clear_haz();
	h.top->use_ext_fq = 0;

	// 5c. Mid-fill icbi + exact same-cycle (IC_FILL & mem_ack) snoop_we / icbi coherency races
	h.map_page(0x00030000u, 0x00301000u, 0x2, 0);
	h.map_page(0x00032000u, 0x00302000u, 0x2, 0);
	for (int w = 0; w < 8; w++) {
		h.write_phys(0x00301000u + 4 * w, enc_addi(3, 0, 100 + w));
		h.write_phys(0x00301040u + 4 * w, enc_addi(3, 0, 300 + w));
		h.write_phys(0x00301080u + 4 * w, enc_addi(3, 0, 500 + w));
		h.write_phys(0x00302080u + 4 * w, enc_addi(3, 0, 700 + w));
	}

	// (i) Mid-fill icbi race: hold mem_ack during IC_FILL on 0x00301000, issue icbi, return stale 100 on ack
	h.mem_hold_ack = true;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00030000u;
	h.tick();
	h.top->redir_valid = 0;
	while (!h.top->mem_req) h.tick();

	// Modify backing RAM to 200 and issue icbi while IC_FILL is active
	h.write_phys(0x00301000u, enc_addi(3, 0, 200));
	h.top->icbi_req  = 1;
	h.top->icbi_addr = 0x00301000u >> 5;
	while (!h.top->icbi_ack) h.tick();
	h.tick();
	h.top->icbi_req = 0;

	// Complete the in-flight fill manually with STALE pre-icbi data (100)
	for (int w = 0; w < 8; w++) h.top->mem_rdata[7 - w] = enc_addi(3, 0, 100 + w);
	h.top->mem_ack = 1;
	h.tick();
	h.top->mem_ack = 0;
	h.mem_hold_ack = false;

	bool got_fresh_200 = false;
	for (int c = 0; c < 40; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00030000u) {
			// Stale pre-icbi 100 must NEVER be pushed to FQ; re-fetch must deliver 200
			assert(h.top->rf_ex_insn == enc_addi(3, 0, 200));
			got_fresh_200 = true;
			break;
		}
		h.tick();
	}
	assert(got_fresh_200);

	// (ii) Exact same-cycle (IC_FILL & mem_ack) + snoop_we collision on 0x00301040
	h.mem_hold_ack = true;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00030040u;
	h.tick();
	h.top->redir_valid = 0;
	while (!h.top->mem_req) h.tick();
	h.tick();

	// Modify backing RAM to 400, and assert snoop_we AND stale mem_ack (300) on the EXACT SAME posedge
	h.write_phys(0x00301040u, enc_addi(3, 0, 400));
	for (int w = 0; w < 8; w++) h.top->mem_rdata[7 - w] = enc_addi(3, 0, 300 + w);
	h.top->mem_ack    = 1;
	h.top->snoop_req  = 1;
	h.top->snoop_we   = 1;
	h.top->snoop_addr = 0x00301040u >> 5;
	h.tick();
	h.top->mem_ack = 0;
	while (!h.top->snoop_ack) h.tick();
	h.tick();
	h.top->snoop_req = 0;
	h.top->snoop_we  = 0;
	h.mem_hold_ack   = false;

	bool got_fresh_400 = false;
	for (int c = 0; c < 40; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00030040u) {
			assert(h.top->rf_ex_insn == enc_addi(3, 0, 400));
			got_fresh_400 = true;
			break;
		}
		h.tick();
	}
	assert(got_fresh_400);

	// (iii) Same-set different-line snoop_we on exact (IC_FILL & mem_ack) cycle:
	// First cache 0x00302080 (set 0x04), then miss on 0x00301080 (same set 0x04), and snoop 0x00302080 on mem_ack
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00032080u;
	h.tick();
	h.top->redir_valid = 0;
	bool cached_700 = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00032080u) {
			assert(h.top->rf_ex_insn == enc_addi(3, 0, 700));
			cached_700 = true;
			break;
		}
		h.tick();
	}
	assert(cached_700);

	h.mem_hold_ack = true;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00030080u;
	h.tick();
	h.top->redir_valid = 0;
	while (!h.top->mem_req) h.tick();

	h.write_phys(0x00302080u, enc_addi(3, 0, 888));
	for (int w = 0; w < 8; w++) h.top->mem_rdata[7 - w] = enc_addi(3, 0, 500 + w);
	h.top->mem_ack    = 1;
	h.top->snoop_req  = 1;
	h.top->snoop_we   = 1;
	h.top->snoop_addr = 0x00302080u >> 5;
	h.tick();
	h.top->mem_ack = 0;
	while (!h.top->snoop_ack) h.tick();
	h.tick();
	h.top->snoop_req = 0;
	h.top->snoop_we  = 0;
	h.mem_hold_ack   = false;

	// Redirect back to 0x00032080: must see invalidated tag -> refill 888 rather than stale 700
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00032080u;
	h.tick();
	h.top->redir_valid = 0;
	bool got_fresh_888 = false;
	for (int c = 0; c < 40; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x00032080u) {
			assert(h.top->rf_ex_insn == enc_addi(3, 0, 888));
			got_fresh_888 = true;
			break;
		}
		h.tick();
	}
	assert(got_fresh_888);

	// 5d. Verify retiring a folded host instruction with was_fold=1 AND br_taken=1 preserves .fold in BTB
	h.map_page(0x00008000u, 0x00008000u, 0x2, 0);
	h.write_phys(0x00008000u, enc_addi(3, 3, 1));
	h.write_phys(0x00008004u, enc_b(0x1C, false)); // b 0x8020
	h.write_phys(0x00008020u, enc_b(-0x20, false)); // b 0x8000

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x00008000u;
	h.tick();
	h.top->redir_valid = 0;

	int fold_hits = 0;
	for (int c = 0; c < 200 && fold_hits < 3; c++) {
		h.clear_bupd();
		h.top->redir_valid = 0;
		if (h.top->rf_ex_valid) {
			uint32_t pc   = h.top->rf_ex_pc;
			uint32_t pred = h.top->rf_ex_pred_pc;
			if (pc == 0x00008000u) {
				bool was_f = (h.top->rf_ex_fold != 0);
				uint32_t tgt = was_f ? 0x00008020u : 0x00008004u;
				if (was_f) {
					assert(pred == 0x00008020u);
					fold_hits++;
				}
				h.top->bupd_valid      = 1;
				h.top->bupd_final_ok   = 1;
				h.top->bupd_first_uop  = 1;
				h.top->bupd_pc         = pc;
				h.top->bupd_insn       = h.top->rf_ex_insn;
				h.top->bupd_orig_br    = 0;
				h.top->bupd_br_kind    = 0;
				// Drive br_taken = 1 while was_fold = 1 to verify BTB fold metadata is preserved
				h.top->bupd_br_taken   = was_f ? 1 : 0;
				h.top->bupd_was_fold   = was_f ? 1 : 0;
				h.top->bupd_br_target  = tgt;
				h.top->bupd_next_pc    = tgt;
				h.top->bupd_btb_hit    = h.top->rf_ex_btb_hit;
				h.top->bupd_btb_way    = h.top->rf_ex_btb_way;
				h.top->bupd_btb_cnt    = h.top->rf_ex_btb_cnt;
				h.top->bupd_cfok_class = 1;
			} else if (pc == 0x00008004u || pc == 0x00008020u) {
				uint32_t tgt  = (pc == 0x00008004u) ? 0x00008020u : 0x00008000u;
				bool     miss = (pred != tgt);
				h.top->bupd_valid     = 1;
				h.top->bupd_final_ok  = 1;
				h.top->bupd_first_uop = 1;
				h.top->bupd_pc        = pc;
				h.top->bupd_insn      = h.top->rf_ex_insn;
				h.top->bupd_orig_br   = 1;
				h.top->bupd_br_kind   = 1;
				h.top->bupd_bo        = 20;
				h.top->bupd_br_taken  = 1;
				h.top->bupd_br_target = tgt;
				h.top->bupd_next_pc   = tgt;
				h.top->bupd_pc_miss   = miss ? 1 : 0;
				h.top->bupd_btb_hit   = h.top->rf_ex_btb_hit;
				h.top->bupd_btb_way   = h.top->rf_ex_btb_way;
				h.top->bupd_btb_cnt   = h.top->rf_ex_btb_cnt;
				if (miss) { h.top->redir_valid = 1; h.top->redir_pc = tgt; }
			}
		}
		h.tick();
	}
	assert(fold_hits >= 3);
	std::printf("  PASS: dec.bo, mid-fill & same-cycle icbi/snoop coherency, was_fold+br_taken & d2_stall verified.\n");
}

// Test 6: Directed ITLB-Miss-on-L1I-Hit & 604e 32 KB Synonym-Hit Word-Parity / Endian Matrix
static void test_itlb_miss_l1i_hit_and_synonym_parity_matrix(FeHarness& h) {
	std::printf("[TEST 6] ITLB-Miss-on-L1I-Hit & 604e 32 KB Synonym-Hit Parity/Endian Matrix (pc[2]=0/1, BE/LE)...\n");

	for (int le = 0; le <= 1; le++) {
		// 6a. ITLB-miss on warm L1I line (604 & 604e, BE & LE, all 8 word offsets w=0..7 incl. pc[2]=0 & pc[2]=1)
		for (int m604e = 0; m604e <= 1; m604e++) {
			h.phys_mem.clear();
			h.vmap.clear();

			for (int w = 0; w < 16; w++) {
				h.write_phys(0x00400000u + 4 * w, enc_addi(3, 4, 0x100 + w));
				h.write_phys(0x00401000u + 4 * w, enc_addi(3, 4, 0x200 + w));
			}
			// Warm L1I for page EA=0x00040000 -> PA=0x00401000 with 0-cycle ITLB hit
			h.map_page(0x0003F000u, 0x00400000u, 0x2, 0);
			h.map_page(0x00040000u, 0x00401000u, 0x2, 0);
			h.write_phys(0x00400FF8u, enc_addi(5, 5, 0x71));
			h.write_phys(0x00400FFCu, enc_addi(5, 5, 0x72));

			h.reset_dut(0x00040000u, m604e != 0);
			h.top->msr_le = le;

			int warm_cnt = 0;
			for (int c = 0; c < 80 && warm_cnt < 12; c++) {
				if (h.top->rf_ex_valid) {
					uint32_t w = (h.top->rf_ex_pc - 0x00040000u) >> 2;
					uint32_t exp = enc_addi(3, 4, 0x200 + (w ^ uint32_t(le)));
					assert(h.top->rf_ex_insn == exp);
					warm_cnt++;
				}
				h.tick();
			}
			assert(warm_cnt == 12);

			// Poison backing RAM so any unexpected L1I refill is caught, and switch EA=0x00040000
			// to a 3-cycle ITLB miss walk (forcing IC_PIPE -> if2_stall -> IC_ITLB_WAIT -> ic_hit -> IC_ANS)
			for (int w = 0; w < 16; w++) {
				h.write_phys(0x00401000u + 4 * w, enc_addi(3, 4, 0x600 + w));
			}
			h.map_page(0x00040000u, 0x00401000u, 0x2, 3);
			uint32_t fills_before = h.mem_req_count;

			// Redirect directly to every word offset w=0..7 (both pc[2]=0 and pc[2]=1)
			for (int start_w = 0; start_w < 8; start_w++) {
				uint32_t target_pc = 0x00040000u + 4u * start_w;
				h.top->redir_valid = 1;
				h.top->redir_pc    = target_pc;
				h.tick();
				h.top->redir_valid = 0;

				int got = 0;
				for (int c = 0; c < 50 && got < 3; c++) {
					if (h.top->rf_ex_valid) {
						uint32_t exp_pc = target_pc + 4u * got;
						uint32_t w      = (exp_pc - 0x00040000u) >> 2;
						uint32_t exp_in = enc_addi(3, 4, 0x200 + (w ^ uint32_t(le)));
						if (h.top->rf_ex_pc != exp_pc || h.top->rf_ex_insn != exp_in) {
							std::fprintf(stderr,
							             "FAIL ITLB-miss-L1I-hit (le=%d 604e=%d start_w=%d got=%d): pc=0x%08x insn=0x%08x exp=0x%08x\n",
							             le, m604e, start_w, got, h.top->rf_ex_pc, h.top->rf_ex_insn, exp_in);
							std::exit(1);
						}
						got++;
					}
					h.tick();
				}
				assert(got == 3);
			}
			assert(h.mem_req_count == fills_before);

			// Also test sequential page-crossing 0x0003FFF8 -> 0x0003FFFC -> 0x00040000 -> 0x00040004
			// into the ITLB-missing warm L1I page
			h.top->redir_valid = 1;
			h.top->redir_pc    = 0x0003FFF8u;
			h.tick();
			h.top->redir_valid = 0;
			int seq_got = 0;
			for (int c = 0; c < 60 && seq_got < 4; c++) {
				if (h.top->rf_ex_valid) {
					uint32_t exp_pc = 0x0003FFF8u + 4u * seq_got;
					uint32_t exp_in = (seq_got < 2)
						? enc_addi(5, 5, ((seq_got ^ le) == 0) ? 0x71 : 0x72)
						: enc_addi(3, 4, 0x200 + ((uint32_t(seq_got - 2)) ^ uint32_t(le)));
					assert(h.top->rf_ex_pc == exp_pc && h.top->rf_ex_insn == exp_in);
					seq_got++;
				}
				h.tick();
			}
			assert(seq_got == 4);
		}

		// 6b. 604e 32 KB L1I synonym-hit across all 8 word offsets (pc[2]=0 & pc[2]=1, BE & LE),
		//     both on fast ITLB hit (latency=0) and after multi-cycle ITLB miss (latency=3)
		h.phys_mem.clear();
		h.vmap.clear();
		for (int w = 0; w < 16; w++) {
			h.write_phys(0x00501000u + 4 * w, enc_addi(6, 7, 0x300 + w));
		}
		h.map_page(0x00060000u, 0x00501000u, 0x2, 0); // EA[12] = 0
		h.map_page(0x00071000u, 0x00501000u, 0x2, 0); // EA[12] = 1 (fast ITLB synonym)
		h.map_page(0x00091000u, 0x00501000u, 0x2, 3); // EA[12] = 1 (ITLB-miss + synonym)

		h.reset_dut(0x00060000u, true);
		h.top->msr_le = le;

		int warm_syn = 0;
		for (int c = 0; c < 80 && warm_syn < 12; c++) {
			if (h.top->rf_ex_valid) {
				uint32_t w = (h.top->rf_ex_pc - 0x00060000u) >> 2;
				assert(h.top->rf_ex_insn == enc_addi(6, 7, 0x300 + (w ^ uint32_t(le))));
				warm_syn++;
			}
			h.tick();
		}
		assert(warm_syn == 12);

		// Poison backing RAM so synonym hit in opposite half-set is proven without refill
		for (int w = 0; w < 16; w++) {
			h.write_phys(0x00501000u + 4 * w, enc_addi(6, 7, 0x700 + w));
		}
		uint32_t syn_fills_before = h.mem_req_count;

		for (uint32_t base_ea : { 0x00071000u, 0x00091000u }) {
			for (int start_w = 0; start_w < 8; start_w++) {
				uint32_t target_pc = base_ea + 4u * start_w;
				h.top->redir_valid = 1;
				h.top->redir_pc    = target_pc;
				h.tick();
				h.top->redir_valid = 0;

				int got = 0;
				for (int c = 0; c < 60 && got < 2; c++) {
					if (h.top->rf_ex_valid) {
						uint32_t exp_pc = target_pc + 4u * got;
						uint32_t w      = (exp_pc - base_ea) >> 2;
						uint32_t exp_in = enc_addi(6, 7, 0x300 + (w ^ uint32_t(le)));
						if (h.top->rf_ex_pc != exp_pc || h.top->rf_ex_insn != exp_in) {
							std::fprintf(stderr,
							             "FAIL 604e synonym parity (le=%d base=0x%08x start_w=%d got=%d): pc=0x%08x insn=0x%08x exp=0x%08x\n",
							             le, base_ea, start_w, got, h.top->rf_ex_pc, h.top->rf_ex_insn, exp_in);
							std::exit(1);
						}
						got++;
					}
					h.tick();
				}
				assert(got == 2);
			}
		}
		assert(h.mem_req_count == syn_fills_before);
	}
	h.top->msr_le = 0;
	std::printf("  PASS: ITLB-miss-on-L1I-hit & 604e 32 KB synonym-hit matrix (pc[2]=0/1, BE/LE) verified.\n");
}

// Test 7: OS/2-Style MSR[ILE]=0, MSR[LE]=1 Exception/rfi BTB Fold & CF Mode-Isolation
static void test_ile0_le1_fold_mode_isolation(FeHarness& h) {
	std::printf("[TEST 7] MSR[ILE]=0, MSR[LE]=1 Exception/rfi BTB Fold/CF Mode-Isolation & Delayed-IR Stamp...\n");
	h.phys_mem.clear();
	h.vmap.clear();

	// 7a. Real-mode (MSR[IR]=0) endian flip: learn both unconditional fold (0xA040) and
	//     conditional cf (0xA060) under (IR=0, LE=1), then flip MSR[LE] 1->0 (same IR=0!)
	//     as an ILE=0 exception does and verify ZERO stale LE=1 fold/cf hits at 0xA040/0xA060.
	// Under LE=1, PC=0xA040 reads PA=0xA044 and PC=0xA044 reads PA=0xA040!
	h.map_page(0x0000A000u, 0x0000A000u, 0x2, 0);
	h.write_phys(0x0000A044u, enc_addi(3, 3, 1));          // LE PC=0xA040, BE PC=0xA044
	h.write_phys(0x0000A040u, enc_b(0x1C, false));         // LE PC=0xA044 (b 0xA060), BE PC=0xA040 (b 0xA05C)
	h.write_phys(0x0000A064u, enc_addi(4, 4, 1));          // LE PC=0xA060, BE PC=0xA064
	h.write_phys(0x0000A060u, enc_bc(12, 2, -0x24, false));// LE PC=0xA064 (bc 0xA040), BE PC=0xA060
	h.write_phys(0x0000A05Cu, enc_addi(8, 8, 0x77));

	h.reset_dut(0x0000A040u, false, true); // wait for BTB+ITT sweep
	h.top->msr_ir = 0;
	h.top->msr_le = 1;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000A040u;
	h.tick();
	h.top->redir_valid = 0;

	bool learned_le_fold = false;
	bool learned_le_cf   = false;
	for (int iter = 0; iter < 160; iter++) {
		h.clear_bupd();
		h.top->redir_valid = 0;
		if (h.top->rf_ex_valid) {
			uint32_t pc   = h.top->rf_ex_pc;
			uint32_t insn = h.top->rf_ex_insn;
			uint32_t pred = h.top->rf_ex_pred_pc;
			bool     fold = h.top->rf_ex_fold;
			bool     cf   = h.top->rf_ex_cf;

			if (pc == 0x0000A040u && fold) {
				assert(pred == 0x0000A060u);
				learned_le_fold = true;
			}
			if (pc == 0x0000A060u && cf && pred == 0x0000A040u) {
				learned_le_cf = true;
			}

			bool is_b  = (pc == 0x0000A044u);
			bool is_bc = (pc == 0x0000A064u) || cf;
			uint32_t next_pc = (is_b || fold) ? 0x0000A060u :
			                   is_bc          ? 0x0000A040u : (pc + 4u);
			bool miss = (pred != next_pc);

			h.top->bupd_valid      = 1;
			h.top->bupd_final_ok   = 1;
			h.top->bupd_first_uop  = 1;
			h.top->bupd_pc         = pc;
			h.top->bupd_insn       = insn;
			h.top->bupd_orig_br    = (pc == 0xA044u || pc == 0xA064u) ? 1 : 0;
			h.top->bupd_br_kind    = (is_b || is_bc) ? 1 : 0;
			h.top->bupd_bo         = (pc == 0xA044u) ? 20 : 12;
			h.top->bupd_bi         = 2;
			h.top->bupd_br_taken   = (is_b || is_bc) ? 1 : 0;
			h.top->bupd_br_target  = is_b ? 0x0000A060u : 0x0000A040u;
			h.top->bupd_next_pc    = next_pc;
			h.top->bupd_pc_miss    = miss ? 1 : 0;
			h.top->bupd_btb_hit    = h.top->rf_ex_btb_hit;
			h.top->bupd_btb_way    = h.top->rf_ex_btb_way;
			h.top->bupd_btb_cnt    = h.top->rf_ex_btb_cnt;
			h.top->bupd_was_fold   = fold ? 1 : 0;
			h.top->bupd_was_cf     = cf   ? 1 : 0;
			h.top->bupd_cf_bo      = h.top->rf_ex_cf_bo;
			h.top->bupd_cf_bi      = h.top->rf_ex_cf_bi;
			h.top->bupd_cf_bh      = h.top->rf_ex_cf_bh;
			h.top->bupd_cfok_class = (!is_b && !(pc == 0xA064u)) ? 1 : 0;

			if (miss) {
				h.top->redir_valid = 1;
				h.top->redir_pc    = next_pc;
			}
			if (learned_le_fold && learned_le_cf) {
				h.tick();
				break;
			}
		}
		h.tick();
	}
	assert(learned_le_fold && learned_le_cf);
	h.clear_bupd();

	// Now take an ILE=0 exception keeping IR=0 while flipping LE 1->0, redirecting to 0xA040
	h.top->msr_ir      = 0;
	h.top->msr_le      = 0;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000A040u;
	h.tick();
	h.top->redir_valid = 0;

	bool saw_be_a040 = false, saw_be_a044 = false;
	for (int c = 0; c < 40 && !(saw_be_a040 && saw_be_a044); c++) {
		if (h.top->rf_ex_valid) {
			if (h.top->rf_ex_pc == 0x0000A040u) {
				assert(h.top->rf_ex_fold == 0 && h.top->rf_ex_cf == 0);
				assert(h.top->rf_ex_insn == enc_b(0x1C, false)); // BE word at PA=0xA040
				saw_be_a040 = true;
			} else if (h.top->rf_ex_pc == 0x0000A044u) {
				assert(h.top->rf_ex_fold == 0 && h.top->rf_ex_cf == 0);
				assert(h.top->rf_ex_insn == enc_addi(3, 3, 1)); // BE word at PA=0xA044 (NOT skipped!)
				saw_be_a044 = true;
			}
		}
		h.tick();
	}
	assert(saw_be_a040 && saw_be_a044);

	// Also flip to (IR=0, LE=0) at 0xA060: must NOT hit the LE=1 conditional fold
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000A060u;
	h.tick();
	h.top->redir_valid = 0;
	bool saw_be_a060 = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000A060u) {
			assert(h.top->rf_ex_fold == 0 && h.top->rf_ex_cf == 0);
			assert(h.top->rf_ex_insn == enc_bc(12, 2, -0x24, false));
			saw_be_a060 = true;
			break;
		}
		h.tick();
	}
	assert(saw_be_a060);

	// 7b. Back-to-back branch commit (IR=1, LE=0) followed IMMEDIATELY on the next cycle
	//     (while upd_q is building btb_new_meta!) by an exception flipping IR 1->0 (LE stays 0).
	//     Verify btb_new_meta.fold_ir is stamped from upd_q.ir (1), NOT post-trap msr_ir (0)!
	h.map_page(0x0000B000u, 0x0000B000u, 0x2, 0);
	h.write_phys(0x0000B000u, enc_addi(5, 5, 1));
	h.write_phys(0x0000B004u, enc_b(0x1C, false)); // b 0xB020
	h.write_phys(0x0000B020u, enc_addi(6, 6, 2));

	h.top->msr_ir = 1;
	h.top->msr_le = 0;
	// Cycle T0: retire host instruction at 0xB000 under (IR=1, LE=0)
	h.top->bupd_valid      = 1;
	h.top->bupd_final_ok   = 1;
	h.top->bupd_first_uop  = 1;
	h.top->bupd_pc         = 0x0000B000u;
	h.top->bupd_insn       = enc_addi(5, 5, 1);
	h.top->bupd_next_pc    = 0x0000B004u;
	h.top->bupd_cfok_class = 1;
	h.tick();

	// Cycle T1: retire unconditional b at 0xB004 under (IR=1, LE=0)
	h.clear_bupd();
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000B004u;
	h.top->bupd_insn      = enc_b(0x1C, false);
	h.top->bupd_orig_br   = 1;
	h.top->bupd_br_kind   = 1;
	h.top->bupd_bo        = 20;
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x0000B020u;
	h.top->bupd_next_pc   = 0x0000B020u;
	h.tick();

	// Cycle T2: exception flips msr_ir 1->0 while 0xB004 is in upd_q!
	h.clear_bupd();
	h.top->msr_ir          = 0;
	h.top->bupd_valid      = 1;
	h.top->bupd_fault_kill = 1;
	h.top->redir_valid     = 1;
	h.top->redir_pc        = 0x0000B000u;
	h.tick();
	h.clear_bupd();
	h.top->redir_valid = 0;

	// Under real mode (IR=0, LE=0), 0xB000 MUST NOT fold (its fold_ir must be 1, not poisoned 0!)
	bool ir0_no_fold = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000B000u) {
			if (h.top->rf_ex_fold != 0) {
				std::fprintf(stderr, "FAIL: IR=1 fold entry was poisoned with post-exception fold_ir=0!\n");
				std::exit(1);
			}
			ir0_no_fold = true;
			break;
		}
		h.tick();
	}
	assert(ir0_no_fold);

	// Returning via rfi to (IR=1, LE=0) at 0xB000 MUST see the valid IR=1 fold!
	h.top->msr_ir      = 1;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000B000u;
	h.tick();
	h.top->redir_valid = 0;
	bool ir1_folded_ok = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000B000u) {
			assert(h.top->rf_ex_fold == 1 && h.top->rf_ex_pred_pc == 0x0000B020u);
			ir1_folded_ok = true;
			break;
		}
		h.tick();
	}
	assert(ir1_folded_ok);

	// 7c. 18 consecutive MSR[LE] flips wrap 4-bit fold_epoch -> triggers BTB sweep so pre-wrap fold never resurrects
	for (int k = 0; k < 18; k++) {
		h.top->msr_le = (k & 1) ? 0 : 1;
		h.tick();
	}
	h.top->msr_le = 0;
	for (int c = 0; c < 1040; c++) h.tick(); // allow 1024-cycle BTB wrap sweep to finish
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000B000u;
	h.tick();
	h.top->redir_valid = 0;
	bool post_wrap_clean = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000B000u) {
			assert(h.top->rf_ex_fold == 0);
			post_wrap_clean = true;
			break;
		}
		h.tick();
	}
	assert(post_wrap_clean);
	std::printf("  PASS: ILE=0/LE=1 fold/cf isolation, delayed-IR stamp immunity & 16-flip epoch wrap verified.\n");
}

// Test 8: BTB cf Target-Grafting Fix, Duplicate-Way Isolation, Uncached Fold Gate & DMA Snoop Epoch
static void test_btb_cf_target_graft_way_isolation_and_uncached_fold(FeHarness& h) {
	std::printf("[TEST 8] BTB cf Target-Grafting Fix, Duplicate-Way Isolation, Uncached Fold Gate & DMA Snoop Epoch...\n");
	h.phys_mem.clear();
	h.vmap.clear();

	h.map_page(0x0000C000u, 0x0000C000u, 0x2, 0);
	h.map_page(0x0040C000u, 0x0040C000u, 0x2, 0);

	// 8a. Not-taken cf target-grafting regression (exact OS/2 0x000CED9C bug):
	//   PC_A = 0x0000C100: addi r3, r3, 1
	//   PC_A+4 = 0x0000C104: bc 12, 2, 0x0000C140 (+0x3C) -> cf_tgt = 0x0000C140 >> 2
	//   PC_B = 0x0040C100: shares exact btb_index(0x0000C100), evicts Way 0 target to 0x000CED9C!
	h.write_phys(0x0000C100u, enc_addi(3, 3, 1));
	h.write_phys(0x0000C104u, enc_bc(12, 2, 0x3C, false));
	h.write_phys(0x0000C108u, enc_addi(4, 4, 2));
	h.write_phys(0x0000C140u, enc_addi(5, 5, 3));

	h.reset_dut(0x0000C100u, false, true);
	h.init_gprs();
	h.top->msr_ir    = 1;
	h.top->msr_le    = 0;
	h.top->ic_enable = 1;

	// Teach cf=1 at PC_A (0x0000C100) in Way 0 and strengthen count to 3 (strongly taken)
	h.top->bupd_valid      = 1;
	h.top->bupd_final_ok   = 1;
	h.top->bupd_first_uop  = 1;
	h.top->bupd_pc         = 0x0000C100u;
	h.top->bupd_insn       = enc_addi(3, 3, 1);
	h.top->bupd_next_pc    = 0x0000C104u;
	h.top->bupd_btb_way    = 0;
	h.top->bupd_cfok_class = 1;
	h.tick();

	h.clear_bupd();
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C104u;
	h.top->bupd_insn      = enc_bc(12, 2, 0x3C, false);
	h.top->bupd_orig_br   = 1; // BR_IMM
	h.top->bupd_br_kind   = 1; // BR_IMM
	h.top->bupd_bo        = 12;
	h.top->bupd_bi        = 2;
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x0000C140u;
	h.top->bupd_next_pc   = 0x0000C140u;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Strengthen PC_A cf entry from count=2 -> count=3
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C100u;
	h.top->bupd_insn      = enc_addi(3, 3, 1);
	h.top->bupd_br_kind   = 1; // BR_IMM
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x0000C140u;
	h.top->bupd_next_pc   = 0x0000C140u;
	h.top->bupd_btb_hit   = 1;
	h.top->bupd_btb_way   = 0;
	h.top->bupd_btb_cnt   = 2;
	h.top->bupd_was_cf    = 1;
	h.top->bupd_cf_bo     = 12;
	h.top->bupd_cf_bi     = 2;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Confirm PC_A (0x0000C100) exits IF2 with cf=1, btb_way=0, btb_cnt=3, cf_tgt=0x0000C140>>2
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C100u;
	h.tick();
	h.top->redir_valid = 0;

	bool saw_inflight_cf = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C100u) {
			assert(h.top->rf_ex_cf      == 1);
			assert(h.top->rf_ex_btb_hit == 1);
			assert(h.top->rf_ex_btb_way == 0);
			assert(h.top->rf_ex_btb_cnt == 3);
			assert(h.top->rf_ex_cf_tgt  == (0x0000C140u >> 2));
			assert(h.top->rf_ex_pred_pc == 0x0000C140u);
			saw_inflight_cf = true;
			break;
		}
		h.tick();
	}
	assert(saw_inflight_cf);

	// While PC_A is in flight, same-set branch PC_B = 0x0040C100 overwrites Way 0 target with 0x000CED9C!
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0040C100u;
	h.top->bupd_insn      = enc_b(0x20, true);
	h.top->bupd_orig_br   = 2; // BR_CTR (bctrl)
	h.top->bupd_br_kind   = 2;
	h.top->bupd_br_lk     = 1;
	h.top->bupd_bo        = 20;
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x000CED9Cu;
	h.top->bupd_next_pc   = 0x000CED9Cu;
	h.top->bupd_btb_way   = 0;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Now in-flight PC_A commits NOT TAKEN (br_taken=0, btb_cnt 3 -> 2, still predicted taken!):
	// Must restore btb_target0[idx] = 0x0000C140 >> 2 alongside btb_meta0[idx], NOT graft 0x000CED9C!
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C100u;
	h.top->bupd_insn      = enc_addi(3, 3, 1);
	h.top->bupd_br_kind   = 1; // BR_IMM
	h.top->bupd_br_taken  = 0;
	h.top->bupd_br_target = 0x0000C140u;
	h.top->bupd_next_pc   = 0x0000C108u;
	h.top->bupd_pc_miss   = 1;
	h.top->bupd_btb_hit   = 1;
	h.top->bupd_btb_way   = 0;
	h.top->bupd_btb_cnt   = 3;
	h.top->bupd_was_cf    = 1;
	h.top->bupd_cf_bo     = 12;
	h.top->bupd_cf_bi     = 2;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Re-fetch PC_A (0x0000C100): cf_tgt MUST still be 0x0000C140 >> 2 (NEVER grafted 0x000CED9C!)
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C100u;
	h.tick();
	h.top->redir_valid = 0;

	bool graft_prevented = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C100u) {
			if (h.top->rf_ex_cf != 1 || h.top->rf_ex_cf_tgt != (0x0000C140u >> 2) ||
			    h.top->rf_ex_pred_pc != 0x0000C140u) {
				std::fprintf(stderr,
				             "FAIL cf target-grafting: cf=%u cf_tgt=0x%08x pred_pc=0x%08x (expected 0x0000C140)!\n",
				             unsigned(h.top->rf_ex_cf), unsigned(h.top->rf_ex_cf_tgt) << 2,
				             unsigned(h.top->rf_ex_pred_pc));
				std::exit(1);
			}
			graft_prevented = true;
			break;
		}
		h.tick();
	}
	assert(graft_prevented);

	// 8b. Duplicate same-tag Way-0 + Way-1 BTB hit isolation & stale-epoch in-place overwrite:
	// Put PC_D = 0x0000C200 in Way 0 as non-cf branch (cf=0, cf_bo=0, tgt=0x0000C280)
	// AND in Way 1 as cf=1 (cf_bo=12, cf_bi=2, tgt=0x0000C240).
	h.write_phys(0x0000C200u, enc_addi(6, 6, 1));
	h.write_phys(0x0000C204u, enc_bc(12, 2, 0x3C, false));
	h.write_phys(0x0000C240u, enc_addi(7, 7, 1));
	h.write_phys(0x0000C280u, enc_addi(8, 8, 1));

	// Write Way 0 at 0x0000C200 (fold=0, cf=0, cf_bo=0, tgt=0x0000C280)
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C200u;
	h.top->bupd_insn      = enc_bc(12, 0, 0x80, false);
	h.top->bupd_orig_br   = 1;
	h.top->bupd_br_kind   = 1;
	h.top->bupd_bo        = 12;
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x0000C280u;
	h.top->bupd_next_pc   = 0x0000C280u;
	h.top->bupd_btb_way   = 0;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Write Way 1 at 0x0000C200 as cf=1 (cf_bo=12, cf_bi=2, tgt=0x0000C240)
	h.top->bupd_valid      = 1;
	h.top->bupd_final_ok   = 1;
	h.top->bupd_first_uop  = 1;
	h.top->bupd_pc         = 0x0000C200u;
	h.top->bupd_insn       = enc_addi(6, 6, 1);
	h.top->bupd_next_pc    = 0x0000C204u;
	h.top->bupd_btb_way    = 1;
	h.top->bupd_cfok_class = 1;
	h.tick();

	h.clear_bupd();
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C204u;
	h.top->bupd_insn      = enc_bc(12, 2, 0x3C, false);
	h.top->bupd_orig_br   = 1;
	h.top->bupd_br_kind   = 1;
	h.top->bupd_bo        = 12;
	h.top->bupd_bi        = 2;
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x0000C240u;
	h.top->bupd_next_pc   = 0x0000C240u;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Fetch 0x0000C200 with duplicate valid tags in Way 0 (cf=0) and Way 1 (cf=1):
	// Way 0 MUST win cleanly with cf=0 (zero Way-1 cf=1 mixing onto Way-0 cf_bo=0!)
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C200u;
	h.tick();
	h.top->redir_valid = 0;

	bool way0_isolated = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C200u) {
			if (h.top->rf_ex_cf != 0 || h.top->rf_ex_btb_way != 0 || h.top->rf_ex_pred_pc != 0x0000C280u) {
				std::fprintf(stderr, "FAIL duplicate-way mixing: cf=%u way=%u pred=0x%08x!\n",
				             unsigned(h.top->rf_ex_cf), unsigned(h.top->rf_ex_btb_way),
				             unsigned(h.top->rf_ex_pred_pc));
				std::exit(1);
			}
			way0_isolated = true;
			break;
		}
		h.tick();
	}
	assert(way0_isolated);

	// Retire 0x0000C200 as non-branch -> clears Way 0, exposing pure Way 1 cf=1 entry
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C200u;
	h.top->bupd_insn      = enc_addi(6, 6, 1);
	h.top->bupd_next_pc   = 0x0000C204u;
	h.top->bupd_pc_miss   = 1;
	h.top->bupd_btb_hit   = 1;
	h.top->bupd_btb_way   = 0;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C200u;
	h.tick();
	h.top->redir_valid = 0;

	bool way1_clean = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C200u) {
			assert(h.top->rf_ex_btb_hit == 1 && h.top->rf_ex_btb_way == 1);
			assert(h.top->rf_ex_cf == 1 && h.top->rf_ex_cf_bo == 12 && h.top->rf_ex_cf_bi == 2);
			assert(h.top->rf_ex_cf_tgt == (0x0000C240u >> 2));
			way1_clean = true;
			break;
		}
		h.tick();
	}
	assert(way1_clean);

	// Step fold_epoch: Way 1 now has fold_ok=0, but btb_way MUST select Way 1 (same-tag overwrite in place!)
	h.top->bupd_valid      = 1;
	h.top->bupd_epoch_step = 1;
	h.tick();
	h.clear_bupd();
	h.tick();

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C200u;
	h.tick();
	h.top->redir_valid = 0;

	bool same_tag_way_reused = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C200u) {
			assert(h.top->rf_ex_btb_hit == 0 && h.top->rf_ex_cf == 0);
			assert(h.top->rf_ex_btb_way == 1);
			same_tag_way_reused = true;
			break;
		}
		h.tick();
	}
	assert(same_tag_way_reused);

	// 8c. Uncached fold gate (HID0[ICE]=0 and WIMG[I]=1) + DMA write-snoop fold_epoch step
	h.write_phys(0x0000C300u, enc_addi(9, 9, 1));
	h.write_phys(0x0000C304u, enc_b(0x1C, false)); // b 0x0000C320
	h.write_phys(0x0000C320u, enc_addi(10, 10, 2));

	h.top->bupd_valid      = 1;
	h.top->bupd_final_ok   = 1;
	h.top->bupd_first_uop  = 1;
	h.top->bupd_pc         = 0x0000C300u;
	h.top->bupd_insn       = enc_addi(9, 9, 1);
	h.top->bupd_next_pc    = 0x0000C304u;
	h.top->bupd_cfok_class = 1;
	h.tick();

	h.clear_bupd();
	h.top->bupd_valid     = 1;
	h.top->bupd_final_ok  = 1;
	h.top->bupd_first_uop = 1;
	h.top->bupd_pc        = 0x0000C304u;
	h.top->bupd_insn      = enc_b(0x1C, false);
	h.top->bupd_orig_br   = 1;
	h.top->bupd_br_kind   = 1;
	h.top->bupd_bo        = 20;
	h.top->bupd_br_taken  = 1;
	h.top->bupd_br_target = 0x0000C320u;
	h.top->bupd_next_pc   = 0x0000C320u;
	h.tick();
	h.clear_bupd();
	h.tick();
	h.tick();

	// Disable L1I (ic_enable = 0): 0x0000C300 MUST NOT fold and 0x0000C304 MUST be fetched!
	h.top->ic_enable   = 0;
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C300u;
	h.tick();
	h.top->redir_valid = 0;

	bool ice0_saw_c300 = false, ice0_saw_c304 = false;
	for (int c = 0; c < 40 && !(ice0_saw_c300 && ice0_saw_c304); c++) {
		if (h.top->rf_ex_valid) {
			if (h.top->rf_ex_pc == 0x0000C300u) {
				assert(h.top->rf_ex_fold == 0);
				ice0_saw_c300 = true;
			} else if (h.top->rf_ex_pc == 0x0000C304u) {
				assert(h.top->rf_ex_insn == enc_b(0x1C, false));
				ice0_saw_c304 = true;
			}
		}
		h.tick();
	}
	assert(ice0_saw_c300 && ice0_saw_c304);

	// Re-enable L1I (ic_enable = 1), switch page WIMG to cache-inhibited (0x4): MUST NOT fold!
	h.top->ic_enable = 1;
	h.map_page(0x0000C000u, 0x0000C000u, 0x4, 0);
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C300u;
	h.tick();
	h.top->redir_valid = 0;

	bool wimg_i_unfolded = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C300u) {
			assert(h.top->rf_ex_fold == 0);
			wimg_i_unfolded = true;
			break;
		}
		h.tick();
	}
	assert(wimg_i_unfolded);

	// Restore cacheable WIMG=0x2: fold is active again until DMA write snoop steps fold_epoch!
	h.map_page(0x0000C000u, 0x0000C000u, 0x2, 0);
	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C300u;
	h.tick();
	h.top->redir_valid = 0;

	bool cached_folded = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C300u) {
			assert(h.top->rf_ex_fold == 1 && h.top->rf_ex_pred_pc == 0x0000C320u);
			cached_folded = true;
			break;
		}
		h.tick();
	}
	assert(cached_folded);

	// Inject DMA write snoop to an unrelated line (evicted-from-L1I scenario): MUST step fold_epoch!
	h.top->snoop_req  = 1;
	h.top->snoop_we   = 1;
	h.top->snoop_addr = 0x0000C800u >> 5;
	int sguard = 0;
	while (!h.top->snoop_ack) { h.tick(); assert(++sguard < 20); }
	h.tick();
	h.top->snoop_req = 0;
	h.tick();

	h.top->redir_valid = 1;
	h.top->redir_pc    = 0x0000C300u;
	h.tick();
	h.top->redir_valid = 0;

	bool post_dma_snoop_unfolded = false;
	for (int c = 0; c < 30; c++) {
		if (h.top->rf_ex_valid && h.top->rf_ex_pc == 0x0000C300u) {
			assert(h.top->rf_ex_fold == 0);
			post_dma_snoop_unfolded = true;
			break;
		}
		h.tick();
	}
	assert(post_dma_snoop_unfolded);
	std::printf("  PASS: cf target-grafting immunity, duplicate-way isolation, uncached fold gate & DMA snoop epoch verified.\n");
}

int main(int argc, char** argv) {
	Verilated::commandArgs(argc, argv);
	FeHarness h;

	test_mask_rom_exhaustive(h);
	test_gpr_fpr_banking_and_hazards(h);
	test_vipt_l1i_synonyms_and_snoops(h);
	test_le_branch_fold_itt_and_iabr(h);
	test_directed_audit_regressions(h);
	test_itlb_miss_l1i_hit_and_synonym_parity_matrix(h);
	test_ile0_le1_fold_mode_isolation(h);
	test_btb_cf_target_graft_way_isolation_and_uncached_fold(h);

	std::printf("\nALL PPC604 FRONT-END TESTS PASSED CLEANLY (%llu cycles).\n",
	            (unsigned long long)h.cyc);
	return 0;
}
