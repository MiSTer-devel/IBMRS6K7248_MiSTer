//============================================================================
//
//  PowerPC 604 / 604e 8-Stage Pipelined Core (IF1 -> IF2 -> [FQ] -> ID -> RF
//                                             -> EX -> D1 -> D2 -> WB)
//  References: PowerPC 604 RISC Microprocessor User's Manual (MPC604UM/AD),
//              PowerPC 604e RISC Microprocessor User's Manual (MPC604EUM/AD)
//
//  - Drop-in bus, snoop, and retirement-trace interface matching DSPPC604,
//    plus Carolina-120 hooks (mode_604e, hid1_pll_cfg, bus_mchk_err,
//    fetch_pause, cpu_quiescent, mem_dcbz, pmu_l2_hit, pmu_l2_miss).
//  - Front-end: ppc604_if_vipt (16/32 KB 4-way VIPT L1I, 2048-entry BTB,
//    4096-entry ITT, 8-entry dual RAS, 0-cycle fold/cf, 4-entry FQ) and
//    ppc604_id_rf (DSPPC604_decode + DSPPC604_seq, 1024x32 rotate-mask M10K
//    ROM, 6-M10K even/odd dual-write GPR + 64-bit FPR).
//  - Execute: 4:1 operand bypass (D1/D2/WB/RF), ppc604_alu_rot (fast ALU,
//    rotator, branch resolver, parallel 32-bit AGU), DSPPC604_mul (2-cycle
//    DSP multiplier), ppc604_div_r4 (17-cycle radix-4 divider), and
//    ppc604_fpu_wrap (pipelined 4-DSP IEEE-754 FPU, registered FPSCR, and
//    D2->WB lfs denormal converter).
//  - Memory: ppc604_mmu (128-entry 2-way ITLB/DTLB, 4 IBAT/4 DBAT, 16 SR,
//    hardware hashed PTEG walker) + ppc604_dcache_vipt (16/32 KB 4-way VIPT
//    write-back L1D, 4-entry coalescing store buffer, lwarx/stwcx., DABR).
//  - Writeback: ppc604_spr_pmu_wb (single precise commit point, all 13
//    MPC604/604e exception vectors, active PMU, 604/604e SPRs).
//  - Deadlock-free 2-master L1-to-L2 memory arbiter (D-cache priority 1,
//    I-cache priority 2) and dual-cache L1D+L1I snoop coordinator.
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//============================================================================

`default_nettype none

module ppc604_core
#(
	parameter int ITT_BITS = 12,
	parameter int BTB_BITS = 11,
	parameter int PERF     = 0,
	parameter int LE_MODE  = 1
)
(
	input  logic        clk,
	input  logic        reset,
	input  logic [31:0] reset_pc,

	// Carolina-120 processor identity, PLL & system control hooks
	input  logic        mode_604e,       // 0: MPC604 (16 KB/16 KB), 1: MPC604e (32 KB/32 KB)
	input  logic [3:0]  hid1_pll_cfg,    // live PLL ratio bits for MPC604e HID1[0:3]
	input  logic        ext_irq,         // external interrupt request, level
	input  logic        tb_tick,         // 1-clock timebase / decrementer tick
	input  logic        bus_mchk_err,    // bus TEA / Machine Check error (0x0200 / checkstop)
	input  logic        fetch_pause,     // pause new IF1 launches for live PLL reconfig
	output logic        cpu_quiescent,   // IF idle, store buffer drained, no bus/PTW activity
	input  logic        pmu_l2_hit,      // L2 cache hit event pulse (for PMU / PERF)
	input  logic        pmu_l2_miss,     // L2 cache miss event pulse (for PMU / PERF)

	// Unified L1 -> L2 / memory port (word 0 in [255:224], single word in [31:0])
	output logic        mem_req,
	output logic        mem_we,
	output logic        mem_line,
	output logic        mem_dcbz,
	output logic [31:2] mem_addr,
	output logic [3:0]  mem_be,
	output logic [255:0] mem_wdata,
	input  logic        mem_ack,
	input  logic [255:0] mem_rdata,

	// External L2 / DMA snoop port (forwarded to both L1D and L1I)
	input  logic        snoop_req,
	input  logic        snoop_we,
	input  logic [31:5] snoop_addr,
	output logic        snoop_ack,

	// Retirement trace (drop-in match to DSPPC604)
	output logic        trace_valid,
	output logic        trace_last,
	output logic [31:0] trace_pc,
	output logic [31:0] trace_insn,
	output logic        trace_reg2_we,
	output logic [5:0]  trace_reg2_idx,
	output logic [31:0] trace_reg2_val,
	output logic        trace_fold,
	output logic [31:0] trace_fold_insn,
	output logic        trace_reg_we,
	output logic [6:0]  trace_reg_idx,
	output logic [63:0] trace_reg_val,
	output logic [31:0] trace_cr,
	output logic [31:0] trace_xer,
	output logic [31:0] trace_lr,
	output logic [31:0] trace_ctr,
	output logic [31:0] trace_fpscr,
	output logic [31:0] trace_msr,

	// Data access trace
	output logic        trace_dreq,
	output logic        trace_dwe,
	output logic [2:0]  trace_dkind,
	output logic [31:2] trace_daddr,
	output logic [3:0]  trace_dbe,
	output logic [31:0] trace_dwdata,

	// Performance counters and debug record
	output logic [27:0][31:0] perf_cnt,
	output logic        dbg_ev,
	output logic [223:0] dbg_rec
);

import DSPPC604_pkg::*;
import ppc604_pkg::*;

// PowerPC MSR bit positions (Verilog LSB-0 indexing)
localparam int MSR_PR  = 14;
localparam int MSR_FP  = 13;
localparam int MSR_FE0 = 11;
localparam int MSR_SE  = 10;
localparam int MSR_BE  = 9;
localparam int MSR_FE1 = 8;
localparam int MSR_IR  = 5;
localparam int MSR_DR  = 4;
localparam int MSR_LE  = 0;

// =========================================================================
// Pipeline Stage Packet carried across EX -> D1 -> D2 -> WB
// =========================================================================
typedef struct packed {
	logic        valid;
	logic        first;
	logic        last;
	logic [31:0] pc;
	logic [31:0] insn;
	logic [31:0] next_pc;
	logic [31:0] ea;

	logic        is_mem;
	logic        is_mem_rd;
	logic        is_mem_wr;
	logic        is_fsgl;
	logic        is_lwarx;
	logic        is_stwcx;
	logic        is_icbi;
	logic        is_sys;
	logic [4:0]  sys_op;
	logic        is_sys_rd;
	logic        is_mffs;
	logic        is_sys_cr_wr;
	logic        is_xer_sys_wr;
	logic        is_fpu;
	logic        is_serial;
	logic        is_rfi;
	logic        is_mtmsr;
	logic        is_xlate;
	logic        is_sc;
	logic        cfok_class;

	logic [9:0]  spr;
	logic [7:0]  crm;
	logic [4:0]  crbt;
	logic [4:0]  crba;
	logic [4:0]  crbb;
	logic [3:0]  crtt;
	logic [3:0]  sr_idx;
	logic [31:0] op_a;
	logic [31:0] op_b;

	logic        rd_we;
	logic        rd_is_fp;
	logic [5:0]  rd;
	logic [63:0] rd_val;
	logic        upd_we;
	logic [5:0]  upd_ra;
	logic [31:0] upd_val;
	logic        cr_we;
	logic [2:0]  cr_fld;
	logic [3:0]  cr_val;
	logic        ca_we;
	logic        ca_val;
	logic        ov_we;
	logic        ov_val;
	logic        lr_we;
	logic [31:0] lr_val;
	logic        ctr_we;
	logic [31:0] ctr_val;
	logic        fpscr_we;
	logic [31:0] fpscr_val;

	logic [1:0]  br_kind;
	logic [1:0]  orig_br;
	logic        br_aa;
	logic        br_lk;
	logic [4:0]  bo;
	logic [4:0]  bi;
	logic        br_taken;
	logic [31:0] br_target;
	logic        pc_miss;
	logic        btb_hit;
	logic        btb_way;
	logic [1:0]  btb_cnt;
	logic        itt_hit;
	logic [11:0] itt_idx;
	logic        fold;
	logic        cf;
	logic [4:0]  cf_bo;
	logic [4:0]  cf_bi;
	logic [1:0]  cf_bh;
	logic [31:0] fold_insn;

	logic        iabr_hit;
	logic        isi;
	logic [31:0] isi_info;
	logic        priv;
	logic        ill;
	logic        fp_unavail;
	logic        trap;
	logic        fpen;

	logic        store_alloc;
	logic        mem_exc;
	logic        mem_exc_align;
	logic [31:0] mem_dar;
	logic [31:0] mem_dsisr;
	logic        same_parity_dual;
} pipe_op_t;

// =========================================================================
// Signal Declarations (declared strictly before first use)
// =========================================================================
pipe_op_t d1_q, d2_q, wb_q;

// Dedicated pre-muxed single-port forwarding registers for D1 & D2
logic        d1_fwd_v, d2_fwd_v;
logic [5:0]  d1_fwd_idx, d2_fwd_idx;
logic [31:0] d1_fwd_data, d2_fwd_data;
logic        d1_ffwd_v, d2_ffwd_v;
logic [4:0]  d1_ffwd_idx, d2_ffwd_idx;
logic [63:0] d1_ffwd_data, d2_ffwd_data;

// Same-parity dual-GPR WB phase-2 serialization state
logic        wb_phase2_q;
logic [5:0]  wb_phase2_rd_q;
logic [31:0] wb_phase2_data_q;

// Latched stwcx. store outcome for micro-op 2 (SYS_STWCX_CR)
logic        stwcx_ok_q;

// Front-end wires (IF1 -> IF2 -> FQ -> ID -> RF -> EX)
logic        if_idle;
logic        if1_req;
logic [31:0] if1_ea;
logic        if1_cancel;
tlb_xlate_t  itlb_in;
logic        fq_valid;
if2_to_id_t  fq_pkt;
logic        fq_ready;
logic        rf_ex_valid;
rf_to_ex_t   rf_ex_pkt;
logic        ex_ready_to_rf;
pipe_hazard_t haz_to_rf;
wb_commit_t  wb_to_rf;
logic        wb_gpr_stall;
logic        pmu_ic_access, pmu_ic_miss, pmu_hazard_stall;

// Branch predictor update & redirect
br_upd_t     br_upd_to_if;
logic        core_redir_valid;
logic [31:0] core_redir_pc;
logic        core_flush;

// MMU & L1D wires
logic        mmu_ready, mmu_ptw_busy, mmu_tlbsync_req, mmu_tlbsync_done;
logic        mmu_if2_valid, mmu_if2_hit, mmu_if2_miss, mmu_if2_fault;
logic [19:0] mmu_if2_rpn;
logic [3:0]  mmu_if2_wimg;
logic [31:0] mmu_if2_srr1;
logic        mmu_d_req, mmu_d_store, mmu_d_is_dcbz, mmu_d_is_hint, mmu_d_is_resv, mmu_d_is_ext;
logic [31:0] mmu_d_ea;
logic        mmu_d1_valid, mmu_d1_hit, mmu_d1_miss, mmu_d1_dsi_fault, mmu_d1_align_fault;
logic [19:0] mmu_d1_rpn;
logic [3:0]  mmu_d1_wimg;
logic [31:0] mmu_d1_dsisr;
logic        ptw_req, ptw_we, ptw_ack;
logic [31:2] ptw_addr;
logic [3:0]  ptw_be;
logic [31:0] ptw_wdata, ptw_rdata;
logic        pmu_itlb_miss, pmu_dtlb_miss;

logic        dc_ready, dc_sb_drain_empty;
logic        dc_ex_valid, dc_ex_ready;
logic [31:0] dc_ex_ea, dc_ex_insn;
logic        dc_ex_we, dc_ex_rd;
logic [2:0]  dc_ex_cop;
logic [3:0]  dc_ex_size;
logic        dc_ex_sext, dc_ex_brev, dc_ex_ljust;
logic [6:0]  dc_ex_str_bytes;
logic        dc_ex_is_fp, dc_ex_is_fsgl, dc_ex_is_multi, dc_ex_is_ext;
logic [1:0]  dc_ex_resv;
logic [63:0] dc_ex_wdata;
logic        dc_d2_resp_valid, dc_wb_ready, dc_wb_older_busy;
logic [63:0] dc_d2_rdata;
logic        dc_d2_rdata_denorm, dc_d2_stwcx_ok, dc_d2_store_alloc;
logic        dc_d2_exc_valid, dc_d2_exc_is_align;
logic [31:0] dc_d2_dsisr, dc_d2_dar;
logic        dc_icbi_req, dc_icbi_ack;
logic [31:5] dc_icbi_addr;
logic        pmu_l1d_hit, pmu_l1d_miss, pmu_dcache_stall;

// L1 <-> L2 2-master arbiter & snoop coordinator wires
logic        dc_mem_req, dc_mem_we, dc_mem_line, dc_mem_dcbz, dc_mem_ack;
logic [31:2] dc_mem_addr;
logic [3:0]  dc_mem_be;
logic [255:0] dc_mem_wdata;
logic        ic_mem_req, ic_mem_we, ic_mem_line, ic_mem_ack;
logic [31:2] ic_mem_addr;
logic [3:0]  ic_mem_be;
logic [255:0] ic_mem_wdata;
logic        mem_active_q, mem_owner_q;
logic        dc_snoop_req, dc_snoop_ack;
logic        ic_snoop_req, ic_snoop_ack;
logic        snp_dc_done_q, snp_ic_done_q;

// EX unit wires & FSMs
logic        ex_held;
logic [31:0] ex_hold_a, ex_hold_b, ex_hold_c;
logic [63:0] ex_hold_fa, ex_hold_fb, ex_hold_fc;
logic [1:0]  mul_st;
logic        div_st;
logic        fpu_st;
logic [1:0]  fsys_st;
logic [31:0] fsys_fpscr_hold_q;
logic [3:0]  fsys_cr_hold_q;
logic        fsys_fex_hold_q;
logic [1:0]  lfs_st;
logic [63:0] lfs_hold_q;

logic [31:0] alu_agu_ea, alu_agu_ea_raw;
logic        alu_trap_hit;
logic        alu_br_taken, alu_br_ctr_dec, alu_br_mispredict;
logic [31:0] alu_ctr_next, alu_br_target, alu_seq_pc, alu_next_pc;
logic [31:0] alu_result;
logic        alu_ca_out, alu_ov_out, alu_so_out;
logic [3:0]  alu_cr_out;

logic        mul_load;
logic [63:0] mul_product;

logic        div_start, div_ack, div_ready, div_done;
logic [31:0] div_quotient;
logic        div_overflow, div_so_out;
logic [3:0]  div_cr0_out;

logic        fpu_req_valid, fpu_req_ready, fpu_resp_valid, fpu_resp_ready;
logic [63:0] fpu_result;
logic        fpu_result_we, fpu_fex, fpu_fr_out, fpu_fi_out, fpu_fprf_we_out, fpu_cmp_out;
logic [31:0] fpu_fpscr_out, fpu_set_out;
logic [3:0]  fpu_cr_out;
logic [4:0]  fpu_fprf_out;
logic        fpu_cq_pop_valid, fpu_cq_pop_frd_we, fpu_cq_pop_fpscr_wr, fpu_cq_pop_cr_wr, fpu_cq_pop_fex;
logic [31:0] fpu_cq_pop_pc, fpu_cq_pop_insn, fpu_cq_pop_fpscr_out, fpu_cq_fpr_busy;
logic [4:0]  fpu_cq_pop_frd;
logic [2:0]  fpu_cq_pop_cr_fld;
logic [63:0] fpu_cq_pop_result;
logic [3:0]  fpu_cq_pop_cr_out, fpu_cq_count;
logic        fpu_cq_full, fpu_cq_empty;
logic        fsys_valid, fsys_resp_valid, fsys_fex_out;
logic [31:0] fsys_fpscr_out;
logic [3:0]  fsys_cr_out;
logic        lfs_valid_i, lfs_valid_o, lfs_is_den_o;
logic [31:0] lfs_word_i;
logic [63:0] lfs_double_o;
logic [6:0]  lfs_cls_o;
logic        stfs_valid_o;
logic [31:0] stfs_word_o;

// WB SPR/PMU unit wires
logic        wb_spr_commit_ok, wb_spr_abort, wb_spr_exc_taken;
logic [12:0] wb_spr_exc_vector;
logic        wb_spr_redir_valid;
logic [31:0] wb_spr_redir_pc;
logic        wb_spr_checkstop;
logic        wb_spr_gpr_we, wb_spr_gpr2_we, wb_spr_fpr_we, wb_spr_sb_commit;
logic [5:0]  wb_spr_gpr_widx, wb_spr_gpr2_widx;
logic [31:0] wb_spr_gpr_wdata, wb_spr_gpr2_wdata;
logic [4:0]  wb_spr_fpr_widx;
logic [63:0] wb_spr_fpr_wdata;
logic [31:0] wb_spr_sys_rdata;
logic        wb_spr_spr_illegal;
logic        wb_spr_bat_we, wb_spr_sr_we, wb_spr_tlbie_pulse;
logic [3:0]  wb_spr_bat_widx, wb_spr_sr_widx;
logic [31:0] wb_spr_bat_wdata, wb_spr_sr_wdata, wb_spr_tlbie_ea;
logic        wb_spr_ic_inval, wb_spr_dc_inval;
logic        wb_mode_604e;
logic [31:0] wb_pvr, wb_msr, wb_cr, wb_xer, wb_lr, wb_ctr, wb_fpscr;
logic [31:0] wb_srr0, wb_srr1, wb_dar, wb_dsisr, wb_sdr1;
logic [31:0] wb_hid0, wb_hid1, wb_iabr, wb_dabr, wb_ear, wb_pir;
logic [31:0] wb_tbl, wb_tbu, wb_dec;
logic        wb_dec_pending, wb_pmu_irq_pending;
logic [31:0] wb_mmcr0, wb_mmcr1, wb_pmc1, wb_pmc2, wb_pmc3, wb_pmc4, wb_sia, wb_sda;

// Local BAT / SR register copies synced to ppc604_spr_pmu_wb pulses
logic [15:0][31:0] mmu_bat_q;
logic [15:0][31:0] mmu_sr_q;
logic [15:0][31:0] mmu_bat_eff;
logic [15:0][31:0] mmu_sr_eff;

// Quiescence settle counter (ensures ID/RF empty after FQ drains)
logic [1:0]  pipe_quiet_cnt;

// Last committed/redirected PC for precise asynchronous MCHK SRR0 during WB bubbles
logic [31:0] last_next_pc_q;

// =========================================================================
// Helper: Non-Denormal Fast Single-to-Double Conversion for lfs
// =========================================================================
function automatic logic [63:0] lfs_fast_s2d(input logic [31:0] w);
	logic e_z_or_f;
	begin
		e_z_or_f     = (w[30:23] == 8'd0) | (w[30:23] == 8'hFF);
		lfs_fast_s2d = {w[31], w[30], {3{e_z_or_f ? w[30] : ~w[30]}}, w[29:0], 29'd0};
	end
endfunction

// =========================================================================
// MMU BAT / SR Mirror with 0-Cycle Write-Through Bypass
// =========================================================================
always_comb begin
	mmu_bat_eff = mmu_bat_q;
	mmu_sr_eff  = mmu_sr_q;
	if (wb_spr_bat_we) mmu_bat_eff[wb_spr_bat_widx] = wb_spr_bat_wdata;
	if (wb_spr_sr_we)  mmu_sr_eff[wb_spr_sr_widx]   = wb_spr_sr_wdata;
end

always_ff @(posedge clk) begin
	if (reset) begin
		for (int i = 0; i < 16; i++) begin
			mmu_bat_q[i] <= 32'd0;
			mmu_sr_q[i]  <= 32'd0;
		end
	end else begin
		if (wb_spr_bat_we) mmu_bat_q[wb_spr_bat_widx] <= wb_spr_bat_wdata;
		if (wb_spr_sr_we)  mmu_sr_q[wb_spr_sr_widx]   <= wb_spr_sr_wdata;
	end
end

// =========================================================================
// Architectural Mode & Redirect / Flush Controls
// =========================================================================
wire msr_le_eff = (LE_MODE != 0) ? wb_msr[MSR_LE] : 1'b0;
wire msr_trace  = wb_msr[MSR_SE] | wb_msr[MSR_BE];
wire fp_trap_on = wb_msr[MSR_FE0] | wb_msr[MSR_FE1];

// Pause IF1 during external PLL pause, cold-reset/DCFI sweeps, or 1-cycle MMU/cache sideband commits
wire internal_fetch_pause = fetch_pause | wb_spr_bat_we | wb_spr_sr_we |
                            wb_spr_tlbie_pulse | wb_spr_ic_inval | wb_spr_dc_inval |
                            ~mmu_ready | ~dc_ready | wb_spr_checkstop;

// Precise WB-only redirect & pipeline flush (breaks EX -> IF/ID/DC critical paths)
wire wb_br_redir   = wb_spr_commit_ok & wb_q.last & wb_q.pc_miss;
assign core_redir_valid = wb_spr_redir_valid | wb_br_redir;
assign core_redir_pc    = wb_spr_redir_valid ? wb_spr_redir_pc : wb_q.next_pc;
assign core_flush       = core_redir_valid;

// =========================================================================
// 2-Master L1 -> L2 Memory Arbiter (Priority 1: L1D, Priority 2: L1I)
// =========================================================================
wire mem_grant_d = mem_active_q ?  mem_owner_q : dc_mem_req;
wire mem_grant_i = mem_active_q ? ~mem_owner_q : (~dc_mem_req & ic_mem_req);

assign mem_req    = mem_grant_d ? dc_mem_req   : (mem_grant_i ? ic_mem_req   : 1'b0);
assign mem_we     = mem_grant_d ? dc_mem_we    : 1'b0;
assign mem_line   = mem_grant_d ? dc_mem_line  : (mem_grant_i ? ic_mem_line  : 1'b0);
assign mem_dcbz   = mem_grant_d ? dc_mem_dcbz  : 1'b0;
assign mem_addr   = mem_grant_d ? dc_mem_addr  : ic_mem_addr;
assign mem_be     = mem_grant_d ? dc_mem_be    : ic_mem_be;
assign mem_wdata  = mem_grant_d ? dc_mem_wdata : 256'd0;
assign dc_mem_ack = mem_grant_d & mem_ack;
assign ic_mem_ack = mem_grant_i & mem_ack;

always_ff @(posedge clk) begin
	if (reset) begin
		mem_active_q <= 1'b0;
		mem_owner_q  <= 1'b1;
	end else if (~mem_active_q) begin
		if ((dc_mem_req | ic_mem_req) & ~mem_ack) begin
			mem_active_q <= 1'b1;
			mem_owner_q  <= dc_mem_req;
		end
	end else if (mem_ack) begin
		mem_active_q <= 1'b0;
	end
end

// =========================================================================
// Dual-Cache L1D + L1I External Snoop Coordinator (Deadlock-Free with icbi)
// =========================================================================
assign dc_snoop_req   = snoop_req & ~snp_dc_done_q;
assign ic_snoop_req   = snoop_req & ~snp_ic_done_q;
wire dc_snp_done_now  = snp_dc_done_q | (dc_snoop_req & dc_snoop_ack);
wire ic_snp_done_now  = snp_ic_done_q | (ic_snoop_req & ic_snoop_ack);
wire snoop_all_done   = snoop_req & dc_snp_done_now & ic_snp_done_now;
assign snoop_ack      = snoop_all_done;

always_ff @(posedge clk) begin
	if (reset | ~snoop_req | snoop_all_done) begin
		snp_dc_done_q <= 1'b0;
		snp_ic_done_q <= 1'b0;
	end else begin
		if (dc_snoop_req & dc_snoop_ack) snp_dc_done_q <= 1'b1;
		if (ic_snoop_req & ic_snoop_ack) snp_ic_done_q <= 1'b1;
	end
end

// =========================================================================
// Front-End: ppc604_if_vipt (IF1 -> IF2 -> FQ) + ppc604_id_rf (ID -> RF)
// =========================================================================
assign itlb_in.valid      = mmu_if2_valid & mmu_if2_hit;
assign itlb_in.fault      = mmu_if2_valid & mmu_if2_fault;
assign itlb_in.align      = 1'b0;
assign itlb_in.rpn        = mmu_if2_rpn;
assign itlb_in.wimg       = mmu_if2_wimg;
assign itlb_in.srr1_dsisr = mmu_if2_srr1;

ppc604_if_vipt #(
	.BTB_BITS (BTB_BITS),
	.ITT_BITS (ITT_BITS)
) u_if_vipt (
	.clk          (clk),
	.reset        (reset),
	.reset_pc     (reset_pc),
	.mode_604e    (wb_mode_604e),
	.msr_ir       (wb_msr[MSR_IR]),
	.msr_le       (msr_le_eff),
	.ic_enable    (wb_hid0[15]),
	.ic_lock      (wb_hid0[13]),
	.ic_inval_all (wb_spr_ic_inval),
	.iabr         (wb_iabr),
	.fetch_pause  (internal_fetch_pause),
	.if_idle      (if_idle),
	.redir_valid  (core_redir_valid),
	.redir_pc     (core_redir_pc),
	.br_upd       (br_upd_to_if),
	.if1_req      (if1_req),
	.if1_ea       (if1_ea),
	.if1_cancel   (if1_cancel),
	.itlb_in      (itlb_in),
	.fq_valid     (fq_valid),
	.fq_pkt       (fq_pkt),
	.fq_ready     (fq_ready),
	.icbi_req     (dc_icbi_req),
	.icbi_addr    (dc_icbi_addr),
	.icbi_ack     (dc_icbi_ack),
	.snoop_req    (ic_snoop_req),
	.snoop_we     (snoop_we),
	.snoop_addr   (snoop_addr),
	.snoop_ack    (ic_snoop_ack),
	.mem_req      (ic_mem_req),
	.mem_we       (ic_mem_we),
	.mem_line     (ic_mem_line),
	.mem_addr     (ic_mem_addr),
	.mem_be       (ic_mem_be),
	.mem_wdata    (ic_mem_wdata),
	.mem_ack      (ic_mem_ack),
	.mem_rdata    (mem_rdata),
	.pmu_ic_access(pmu_ic_access),
	.pmu_ic_miss  (pmu_ic_miss)
);

ppc604_id_rf #(
	.AUTO_SCOREBOARD (1'b0)
) u_id_rf (
	.clk              (clk),
	.reset            (reset),
	.flush            (core_flush),
	.xer_byte_cnt     (wb_xer[6:0]),
	.fq_valid         (fq_valid),
	.fq_pkt           (fq_pkt),
	.fq_ready         (fq_ready),
	.rf_ex_valid      (rf_ex_valid),
	.rf_ex_pkt        (rf_ex_pkt),
	.ex_ready         (ex_ready_to_rf),
	.haz_in           (haz_to_rf),
	.wb_in            (wb_to_rf),
	.wb_gpr_stall     (wb_gpr_stall),
	.pmu_hazard_stall (pmu_hazard_stall)
);

// =========================================================================
// EX Stage: Instruction Decode Classification, 4:1 Bypass & Execution Units
// =========================================================================
dec_t ex_dec;
assign ex_dec = rf_ex_pkt.dec;

// Architecturally invariant BO bits for opcode 18 (b/bl/ba/bla) and bcctr
wire [4:0] ex_dec_bo_eff = (rf_ex_pkt.insn[31:26] == 6'd18) ? 5'b10100 :
                           (ex_dec.br == BR_CTR)            ? (ex_dec.bo | 5'b00100) :
                                                              ex_dec.bo;

wire ex_is_alu  = (ex_dec.unit == UNIT_ALU);
wire ex_is_mul  = (ex_dec.unit == UNIT_MUL);
wire ex_is_div  = (ex_dec.unit == UNIT_DIV);
wire ex_is_fpu  = (ex_dec.unit == UNIT_FPU);
wire ex_is_sys  = (ex_dec.unit == UNIT_SYS) | (ex_dec.unit == UNIT_NONE);
wire ex_is_mem  = ex_dec.mem_rd | ex_dec.mem_wr | ex_dec.mem_ext;
wire ex_is_fsys = ex_is_sys & ((ex_dec.sys == SYS_MTFSF)  | (ex_dec.sys == SYS_MTFSFI) |
                               (ex_dec.sys == SYS_MTFSB0) | (ex_dec.sys == SYS_MTFSB1) |
                               (ex_dec.sys == SYS_MCRFS));
wire ex_is_sys_rd = ex_is_sys & ((ex_dec.sys == SYS_MFCR)  | (ex_dec.sys == SYS_MFSPR) |
                                 (ex_dec.sys == SYS_MFMSR) | (ex_dec.sys == SYS_MFSR));
wire ex_is_mffs   = ex_is_sys & (ex_dec.sys == SYS_MFFS);
wire ex_is_sys_cr = ex_is_sys & ((ex_dec.sys == SYS_MTCRF) | (ex_dec.sys == SYS_MCRF) |
                                 (ex_dec.sys == SYS_CRLOG) | (ex_dec.sys == SYS_MCRXR) |
                                 (ex_dec.sys == SYS_STWCX_CR) | (ex_is_mffs & ex_dec.cr_wr));
wire ex_is_xer_sys = ex_is_sys & (((ex_dec.sys == SYS_MTSPR) & (ex_dec.spr == 10'd1)) |
                                  (ex_dec.sys == SYS_MCRXR));

wire ex_op31      = (rf_ex_pkt.insn[31:26] == 6'd31);
wire [9:0] ex_xo10 = rf_ex_pkt.insn[10:1];
wire ex_is_sync    = ex_is_sys & (ex_dec.sys == SYS_NOP) & ex_op31 & (ex_xo10 == 10'd598);
wire ex_is_eieio   = ex_is_sys & (ex_dec.sys == SYS_NOP) & ex_op31 & (ex_xo10 == 10'd854);
wire ex_is_tlbsync = ex_is_sys & (ex_dec.sys == SYS_NOP) & ex_op31 & (ex_xo10 == 10'd566);
wire ex_is_rfi     = ex_is_sys & (ex_dec.sys == SYS_RFI);
wire ex_is_mtmsr   = ex_is_sys & (ex_dec.sys == SYS_MTMSR);
wire ex_is_mtsr    = ex_is_sys & (ex_dec.sys == SYS_MTSR);
wire ex_is_tlbie   = ex_is_sys & (ex_dec.sys == SYS_TLBIE);
wire ex_is_isync   = ex_is_sys & (ex_dec.sys == SYS_ISYNC);
wire ex_is_sc      = ex_is_sys & (ex_dec.sys == SYS_SC);
wire ex_is_mtspr   = ex_is_sys & (ex_dec.sys == SYS_MTSPR);
wire ex_mtspr_xlate = ex_is_mtspr & ((ex_dec.spr == 10'd25) | (ex_dec.spr[9:4] == 6'b100001) |
                                     (ex_dec.spr == 10'd1008));
wire ex_mtspr_dbg   = ex_is_mtspr & ((ex_dec.spr == 10'd1010) | (ex_dec.spr == 10'd1013) |
                                     (ex_dec.spr == 10'd282)  | (ex_dec.spr[9:3] == 7'b1110111));
wire ex_is_xlate   = ex_is_tlbie | ex_is_mtsr | ex_is_isync | ex_mtspr_xlate;
wire ex_is_icbi    = ex_is_mem & (ex_dec.cop == CK_ICBI);

// Pre-execution faults: suppress functional unit & dcache launch (still retire to WB)
wire ex_fp_unavail = ex_dec.fp_use & ~wb_msr[MSR_FP];
wire ex_priv_exc   = ex_dec.priv & wb_msr[MSR_PR];
wire ex_fpe_pend   = rf_ex_pkt.first & wb_fpscr[30] & fp_trap_on;
wire ex_pre_exc    = rf_ex_pkt.iabr_match | rf_ex_pkt.isi_fault | rf_ex_pkt.illegal |
                     ex_priv_exc | ex_fp_unavail | ex_fpe_pend;

wire ex_is_serial  = ~ex_pre_exc & (ex_is_rfi | ex_is_mtmsr | ex_is_xlate | ex_is_sc |
                                    ex_mtspr_dbg | ex_is_sync | ex_is_eieio | ex_is_tlbsync |
                                    ex_is_icbi);
wire ex_needs_sb   = ~ex_pre_exc & (ex_is_sync | ex_is_eieio | ex_is_tlbsync | ex_is_rfi |
                                    ex_is_mtmsr | (ex_is_mtspr & (ex_dec.spr == 10'd1008)) |
                                    ex_is_icbi | ex_is_tlbie);

wire ex_is_mem_exec = rf_ex_valid & ~ex_pre_exc & ex_is_mem;

// Disable branch folding when MSR[SE] or MSR[BE] single-step/branch trace is active
wire ex_fold_eff = ~ex_pre_exc & rf_ex_pkt.fold & ~msr_trace;
wire ex_cf_eff   = ~ex_pre_exc & rf_ex_pkt.cf   & ~msr_trace;

// Branch kind & BO/BI (folded conditional branch overrides host's BR_NONE)
wire [1:0] ex_br_kind = ex_cf_eff ? ((rf_ex_pkt.cf_kind == 2'd1) ? 2'(BR_LR) :
                                     (rf_ex_pkt.cf_kind == 2'd2) ? 2'(BR_CTR) : 2'(BR_IMM))
                                  : 2'(ex_dec.br);
wire [4:0] ex_br_bo   = ex_cf_eff ? rf_ex_pkt.cf_bo : ex_dec_bo_eff;
wire [4:0] ex_br_bi   = ex_cf_eff ? rf_ex_pkt.cf_bi : ex_dec.bi;

// ---- 4:1 GPR Operand Bypass (D1 > D2 > WB > RF/Hold) ----
wire        wb_gpr_fwd_v = wb_q.valid & wb_q.rd_we & ~wb_q.rd_is_fp & ~wb_q.is_sys_rd;
wire        wb_upd_fwd_v = wb_q.valid & wb_q.upd_we;
wire        ex_use_b     = ex_dec.rb_rd & ~ex_dec.b_imm;

wire        d1_hit_a  = d1_fwd_v & ex_dec.ra_rd & (d1_fwd_idx == ex_dec.ra);
wire        d2_hit_a  = d2_fwd_v & ex_dec.ra_rd & (d2_fwd_idx == ex_dec.ra);
wire        wb_r_a    = wb_gpr_fwd_v & ex_dec.ra_rd & (wb_q.rd == ex_dec.ra);
wire        wb_u_a    = wb_upd_fwd_v & ex_dec.ra_rd & (wb_q.upd_ra == ex_dec.ra);
wire        wb_p_a    = wb_phase2_q  & ex_dec.ra_rd & (wb_phase2_rd_q == ex_dec.ra);
wire        wb_hit_a  = wb_r_a | wb_u_a | wb_p_a;
wire [31:0] wb_dat_a  = wb_r_a ? wb_q.rd_val[31:0] : (wb_u_a ? wb_q.upd_val : wb_phase2_data_q);
wire [31:0] base_a    = ex_held ? ex_hold_a : rf_ex_pkt.op_a;
wire [31:0] ex_op_a   = d1_hit_a ? d1_fwd_data : d2_hit_a ? d2_fwd_data : wb_hit_a ? wb_dat_a : base_a;

wire        d1_hit_b  = d1_fwd_v & ex_use_b & (d1_fwd_idx == ex_dec.rb);
wire        d2_hit_b  = d2_fwd_v & ex_use_b & (d2_fwd_idx == ex_dec.rb);
wire        wb_r_b    = wb_gpr_fwd_v & ex_use_b & (wb_q.rd == ex_dec.rb);
wire        wb_u_b    = wb_upd_fwd_v & ex_use_b & (wb_q.upd_ra == ex_dec.rb);
wire        wb_p_b    = wb_phase2_q  & ex_use_b & (wb_phase2_rd_q == ex_dec.rb);
wire        wb_hit_b  = wb_r_b | wb_u_b | wb_p_b;
wire [31:0] wb_dat_b  = wb_r_b ? wb_q.rd_val[31:0] : (wb_u_b ? wb_q.upd_val : wb_phase2_data_q);
wire [31:0] base_b    = ex_held ? ex_hold_b : rf_ex_pkt.op_b;
wire [31:0] ex_op_b   = d1_hit_b ? d1_fwd_data : d2_hit_b ? d2_fwd_data : wb_hit_b ? wb_dat_b : base_b;

wire        d1_hit_c  = d1_fwd_v & ex_dec.rc_rd & (d1_fwd_idx == ex_dec.rc);
wire        d2_hit_c  = d2_fwd_v & ex_dec.rc_rd & (d2_fwd_idx == ex_dec.rc);
wire        wb_r_c    = wb_gpr_fwd_v & ex_dec.rc_rd & (wb_q.rd == ex_dec.rc);
wire        wb_u_c    = wb_upd_fwd_v & ex_dec.rc_rd & (wb_q.upd_ra == ex_dec.rc);
wire        wb_p_c    = wb_phase2_q  & ex_dec.rc_rd & (wb_phase2_rd_q == ex_dec.rc);
wire        wb_hit_c  = wb_r_c | wb_u_c | wb_p_c;
wire [31:0] wb_dat_c  = wb_r_c ? wb_q.rd_val[31:0] : (wb_u_c ? wb_q.upd_val : wb_phase2_data_q);
wire [31:0] base_c    = ex_held ? ex_hold_c : rf_ex_pkt.op_c;
wire [31:0] ex_op_c   = d1_hit_c ? d1_fwd_data : d2_hit_c ? d2_fwd_data : wb_hit_c ? wb_dat_c : base_c;

// ---- 4:1 FPR Operand Bypass (D1 > D2 > WB > RF/Hold) ----
wire        wb_fpr_fwd_v = wb_q.valid & wb_q.rd_we & wb_q.rd_is_fp & ~wb_q.is_mffs;

wire        d1_fhit_a = d1_ffwd_v & ex_dec.fra_rd & (d1_ffwd_idx == ex_dec.fra);
wire        d2_fhit_a = d2_ffwd_v & ex_dec.fra_rd & (d2_ffwd_idx == ex_dec.fra);
wire        wb_fhit_a = wb_fpr_fwd_v & ex_dec.fra_rd & (wb_q.rd[4:0] == ex_dec.fra);
wire [63:0] base_fa   = ex_held ? ex_hold_fa : rf_ex_pkt.fop_a;
wire [63:0] ex_fop_a  = d1_fhit_a ? d1_ffwd_data : d2_fhit_a ? d2_ffwd_data : wb_fhit_a ? wb_q.rd_val : base_fa;

wire        d1_fhit_b = d1_ffwd_v & ex_dec.frb_rd & (d1_ffwd_idx == ex_dec.frb);
wire        d2_fhit_b = d2_ffwd_v & ex_dec.frb_rd & (d2_ffwd_idx == ex_dec.frb);
wire        wb_fhit_b = wb_fpr_fwd_v & ex_dec.frb_rd & (wb_q.rd[4:0] == ex_dec.frb);
wire [63:0] base_fb   = ex_held ? ex_hold_fb : rf_ex_pkt.fop_b;
wire [63:0] ex_fop_b  = d1_fhit_b ? d1_ffwd_data : d2_fhit_b ? d2_ffwd_data : wb_fhit_b ? wb_q.rd_val : base_fb;

wire        d1_fhit_c = d1_ffwd_v & ex_dec.frc_rd & (d1_ffwd_idx == ex_dec.frc);
wire        d2_fhit_c = d2_ffwd_v & ex_dec.frc_rd & (d2_ffwd_idx == ex_dec.frc);
wire        wb_fhit_c = wb_fpr_fwd_v & ex_dec.frc_rd & (wb_q.rd[4:0] == ex_dec.frc);
wire [63:0] base_fc   = ex_held ? ex_hold_fc : rf_ex_pkt.fop_c;
wire [63:0] ex_fop_c  = d1_fhit_c ? d1_ffwd_data : d2_fhit_c ? d2_ffwd_data : wb_fhit_c ? wb_q.rd_val : base_fc;

// ---- Special-Register Forwarding (CR, XER[CA/SO], LR, CTR) from D1 > D2 > WB > Arch ----
logic [31:0] ex_cr_fwd;
always_comb begin
	for (int f = 0; f < 8; f++) begin
		if (d1_q.valid & d1_q.cr_we & (d1_q.cr_fld == f[2:0]))
			ex_cr_fwd[31 - 4*f -: 4] = d1_q.cr_val;
		else if (d2_q.valid & d2_q.cr_we & (d2_q.cr_fld == f[2:0]))
			ex_cr_fwd[31 - 4*f -: 4] = d2_q.cr_val;
		else if (wb_q.valid & wb_q.cr_we & (wb_q.cr_fld == f[2:0]))
			ex_cr_fwd[31 - 4*f -: 4] = wb_q.cr_val;
		else
			ex_cr_fwd[31 - 4*f -: 4] = wb_cr[31 - 4*f -: 4];
	end
end

wire ex_ca_in = (d1_q.valid & d1_q.ca_we) ? d1_q.ca_val :
                (d2_q.valid & d2_q.ca_we) ? d2_q.ca_val :
                (wb_q.valid & wb_q.ca_we) ? wb_q.ca_val : wb_xer[29];

wire ex_so_in = wb_xer[31] |
                (wb_q.valid & wb_q.ov_we & wb_q.ov_val) |
                (d2_q.valid & d2_q.ov_we & d2_q.ov_val) |
                (d1_q.valid & d1_q.ov_we & d1_q.ov_val);

wire [31:0] ex_lr_in  = (d1_q.valid & d1_q.lr_we)  ? d1_q.lr_val  :
                        (d2_q.valid & d2_q.lr_we)  ? d2_q.lr_val  :
                        (wb_q.valid & wb_q.lr_we)  ? wb_q.lr_val  : wb_lr;

wire [31:0] ex_ctr_in = (d1_q.valid & d1_q.ctr_we) ? d1_q.ctr_val :
                        (d2_q.valid & d2_q.ctr_we) ? d2_q.ctr_val :
                        (wb_q.valid & wb_q.ctr_we) ? wb_q.ctr_val : wb_ctr;

// ---- Special-Register & Serializing Hazard Stalls in EX ----
wire pipe_has_sys_cr  = (d1_q.valid & d1_q.is_sys_cr_wr)  | (d2_q.valid & d2_q.is_sys_cr_wr)  | (wb_q.valid & wb_q.is_sys_cr_wr);
wire pipe_has_xer_sys = (d1_q.valid & d1_q.is_xer_sys_wr) | (d2_q.valid & d2_q.is_xer_sys_wr) | (wb_q.valid & wb_q.is_xer_sys_wr);
wire pipe_has_fpscr   = (d1_q.valid & d1_q.fpscr_we)      | (d2_q.valid & d2_q.fpscr_we)      | (wb_q.valid & wb_q.fpscr_we);
wire pipe_has_serial  = (d1_q.valid & d1_q.is_serial)     | (d2_q.valid & d2_q.is_serial)     | (wb_q.valid & wb_q.is_serial);
wire pipe_not_empty   = d1_q.valid | d2_q.valid | wb_q.valid | wb_phase2_q;

wire ex_reads_cr      = ((ex_br_kind != 2'(BR_NONE)) & ~ex_br_bo[4]);
wire ex_reads_xer     = (ex_is_alu & (ex_dec.ic.cin == CIN_CA)) |
                        ((ex_is_alu | ex_is_mul | ex_is_div) & (ex_dec.cr_wr | ex_dec.ov_wr));
wire ex_reads_fpscr   = ex_is_fpu | ex_is_fsys;

wire ex_wait_cr       = ~ex_pre_exc & ex_reads_cr    & pipe_has_sys_cr;
wire ex_wait_xer      = ~ex_pre_exc & ex_reads_xer   & pipe_has_xer_sys;
wire ex_wait_fpscr    = ~ex_pre_exc & ex_reads_fpscr & pipe_has_fpscr;
wire ex_wait_serial   = pipe_has_serial |
                        (ex_is_serial & (pipe_not_empty |
                                         (ex_needs_sb & (~dc_sb_drain_empty | mmu_ptw_busy)) |
                                         (ex_is_tlbsync & ~mmu_tlbsync_done)));
wire ex_wait_haz      = ex_wait_cr | ex_wait_xer | ex_wait_fpscr | ex_wait_serial;

// ---- Fast EX ALU / Rotator / Branch Resolver / Parallel AGU ----
ppc604_alu_rot u_alu_rot (
	.alu_op          (3'(ex_dec.ic.alu_op)),
	.inv_a           (ex_dec.ic.inv_a),
	.cin             (2'(ex_dec.ic.cin)),
	.log_op          (2'(ex_dec.ic.log_op)),
	.log_inv_b       (ex_dec.ic.log_inv_b),
	.log_inv_out     (ex_dec.ic.log_inv_out),
	.rot_op          (3'(ex_dec.ic.rot_op)),
	.sh_reg          (ex_dec.ic.sh_reg),
	.sh              (ex_dec.ic.sh),
	.prefetched_mask (rf_ex_pkt.rot_mask),
	.ext_byte        (ex_dec.ic.ext_byte),
	.is_signed       (ex_dec.ic.is_signed),
	.oe              (ex_dec.ic.oe),
	.a               (ex_op_a),
	.b               (ex_op_b),
	.ca_in           (ex_ca_in),
	.so_in           (ex_so_in),
	.agu_base        (ex_op_a),
	.agu_offset      (ex_op_b),
	.agu_dcbz        (ex_dec.cop == CK_ZERO),
	.agu_ea          (alu_agu_ea),
	.agu_ea_raw      (alu_agu_ea_raw),
	.trap_to         (ex_dec_bo_eff),
	.trap_hit        (alu_trap_hit),
	.br_kind         (ex_br_kind),
	.br_aa           (ex_dec.br_aa),
	.br_cf           (ex_cf_eff),
	.br_bo           (ex_br_bo),
	.br_bi           (ex_br_bi),
	.pc              (rf_ex_pkt.pc),
	.br_imm          (ex_dec.imm),
	.br_cf_tgt       (rf_ex_pkt.cf_tgt),
	.cr_in           (ex_cr_fwd),
	.lr_in           (ex_lr_in),
	.ctr_in          (ex_ctr_in),
	.pred_pc         (rf_ex_pkt.pred_pc),
	.br_taken        (alu_br_taken),
	.br_ctr_dec      (alu_br_ctr_dec),
	.ctr_next        (alu_ctr_next),
	.br_target       (alu_br_target),
	.seq_pc          (alu_seq_pc),
	.next_pc         (alu_next_pc),
	.br_mispredict   (alu_br_mispredict),
	.result          (alu_result),
	.ca_out          (alu_ca_out),
	.ov_out          (alu_ov_out),
	.so_out          (alu_so_out),
	.cr_out          (alu_cr_out)
);

// Folded unconditional branch (was_fold=1, br_taken=0) matches pred_pc by definition
wire [31:0] ex_next_pc = ex_fold_eff ? rf_ex_pkt.pred_pc : alu_next_pc;
wire        ex_pc_miss = alu_br_taken ? alu_br_mispredict : (~ex_fold_eff & alu_br_mispredict);

// Reconstructed folded branch word for retirement trace
wire [31:0] ex_pc4          = rf_ex_pkt.pc + 32'd4;
wire [31:0] ex_cf_bd        = {rf_ex_pkt.cf_tgt, 2'b00} - ex_pc4;
wire [31:0] ex_fold_bd      = rf_ex_pkt.pred_pc - ex_pc4;
wire [31:0] ex_fold_insn_w  = ex_cf_eff
	? ((rf_ex_pkt.cf_kind == 2'd0)
		? {6'd16, rf_ex_pkt.cf_bo, rf_ex_pkt.cf_bi, ex_cf_bd[15:2], 2'b00}
		: {6'd19, rf_ex_pkt.cf_bo, rf_ex_pkt.cf_bi, 3'b000, rf_ex_pkt.cf_bh,
		   (rf_ex_pkt.cf_kind == 2'd2) ? 10'd528 : 10'd16, 1'b0})
	: (ex_fold_eff ? {6'd18, ex_fold_bd[25:2], 2'b00} : 32'd0);

// ---- 2-Cycle Pipelined DSP Multiplier (DSPPC604_mul) ----
assign mul_load = rf_ex_valid & ~ex_pre_exc & ~ex_wait_haz & ~core_flush & ex_is_mul & (mul_st == 2'd0);

DSPPC604_mul u_mul (
	.clk       (clk),
	.load      (mul_load),
	.is_signed (ex_dec.ic.is_signed),
	.a         (ex_op_a),
	.b         (ex_op_b),
	.product   (mul_product)
);

wire [31:0] mul_res    = ex_dec.ic.mul_high ? mul_product[63:32] : mul_product[31:0];
wire        mul_ov     = (mul_product[63:32] != {32{mul_product[31]}});
wire        mul_zero   = (mul_res == 32'd0);
wire        mul_neg    = mul_res[31];
wire [3:0]  mul_cr0    = {mul_neg, ~mul_neg & ~mul_zero, mul_zero, ex_so_in | (ex_dec.ic.oe & mul_ov)};

// ---- 17-Cycle Radix-4 Integer Divider (ppc604_div_r4) ----
assign div_start = rf_ex_valid & ~ex_pre_exc & ~ex_wait_haz & ~core_flush &
                   ex_is_div & (div_st == 1'b0) & div_ready;

ppc604_div_r4 u_div_r4 (
	.clk       (clk),
	.reset     (reset),
	.start     (div_start),
	.flush     (core_flush),
	.ack       (div_ack),
	.is_signed (ex_dec.ic.is_signed),
	.oe        (ex_dec.ic.oe),
	.so_in     (ex_so_in),
	.a         (ex_op_a),
	.b         (ex_op_b),
	.ready     (div_ready),
	.done      (div_done),
	.quotient  (div_quotient),
	.overflow  (div_overflow),
	.so_out    (div_so_out),
	.cr0_out   (div_cr0_out)
);

// ---- Pipelined 4-DSP FPU, Registered FPSCR & lfs Denormal Converter ----
assign fpu_req_valid = rf_ex_valid & ~ex_pre_exc & ~ex_wait_haz & ~core_flush &
                       ex_is_fpu & (fpu_st == 1'b0) & fpu_req_ready;
assign fsys_valid    = rf_ex_valid & ~ex_pre_exc & ~ex_wait_haz & ~core_flush &
                       ex_is_fsys & (fsys_st == 2'd0);

ppc604_fpu_wrap u_fpu_wrap (
	.clk              (clk),
	.reset            (reset),
	.flush            (core_flush),
	.req_valid        (fpu_req_valid),
	.req_ready        (fpu_req_ready),
	.req_cq_push      (1'b0),
	.req_pc           (rf_ex_pkt.pc),
	.req_insn         (rf_ex_pkt.insn),
	.req_frd          (ex_dec.frd),
	.req_frd_wr       (ex_dec.frd_wr),
	.req_fpscr_wr     (ex_dec.fpscr_wr),
	.req_cr_wr        (ex_dec.cr_wr),
	.req_cr_fld       (ex_dec.cr_fld),
	.ctl_op           (5'(ex_dec.fc.op)),
	.ctl_single       (ex_dec.fc.single),
	.ctl_rc           (ex_dec.fc.rc),
	.a                (ex_fop_a),
	.b                (ex_fop_b),
	.c                (ex_fop_c),
	.fpscr_in         (wb_fpscr),
	.resp_valid       (fpu_resp_valid),
	.resp_ready       (fpu_resp_ready),
	.result           (fpu_result),
	.result_we        (fpu_result_we),
	.fpscr_out        (fpu_fpscr_out),
	.cr_out           (fpu_cr_out),
	.fex              (fpu_fex),
	.set_out          (fpu_set_out),
	.fr_out           (fpu_fr_out),
	.fi_out           (fpu_fi_out),
	.fprf_we_out      (fpu_fprf_we_out),
	.fprf_out         (fpu_fprf_out),
	.cmp_out          (fpu_cmp_out),
	.arch_fpscr_in    (wb_fpscr),
	.cq_pop_ready     (1'b1),
	.cq_pop_valid     (fpu_cq_pop_valid),
	.cq_pop_pc        (fpu_cq_pop_pc),
	.cq_pop_insn      (fpu_cq_pop_insn),
	.cq_pop_frd       (fpu_cq_pop_frd),
	.cq_pop_frd_we    (fpu_cq_pop_frd_we),
	.cq_pop_fpscr_wr  (fpu_cq_pop_fpscr_wr),
	.cq_pop_cr_wr     (fpu_cq_pop_cr_wr),
	.cq_pop_cr_fld    (fpu_cq_pop_cr_fld),
	.cq_pop_result    (fpu_cq_pop_result),
	.cq_pop_fpscr_out (fpu_cq_pop_fpscr_out),
	.cq_pop_cr_out    (fpu_cq_pop_cr_out),
	.cq_pop_fex       (fpu_cq_pop_fex),
	.cq_fpr_busy      (fpu_cq_fpr_busy),
	.cq_count         (fpu_cq_count),
	.cq_full          (fpu_cq_full),
	.cq_empty         (fpu_cq_empty),
	.fsys_valid       (fsys_valid),
	.fsys_op          (5'(ex_dec.sys)),
	.fsys_insn        (rf_ex_pkt.insn),
	.fsys_fpscr_in    (wb_fpscr),
	.fsys_frb_lo      (ex_fop_b[31:0]),
	.fsys_resp_valid  (fsys_resp_valid),
	.fsys_fpscr_out   (fsys_fpscr_out),
	.fsys_cr_out      (fsys_cr_out),
	.fsys_fex_out     (fsys_fex_out),
	.lfs_valid_i      (lfs_valid_i),
	.lfs_word_i       (lfs_word_i),
	.lfs_valid_o      (lfs_valid_o),
	.lfs_double_o     (lfs_double_o),
	.lfs_cls_o        (lfs_cls_o),
	.lfs_is_den_o     (lfs_is_den_o),
	.stfs_valid_i     (1'b0),
	.stfs_double_i    (64'd0),
	.stfs_valid_o     (stfs_valid_o),
	.stfs_word_o      (stfs_word_o)
);

wire [31:0] fsys_fpscr_fin = fsys_resp_valid ? fsys_fpscr_out : fsys_fpscr_hold_q;
wire [3:0]  fsys_cr_fin    = fsys_resp_valid ? fsys_cr_out    : fsys_cr_hold_q;
wire        fsys_fex_fin   = fsys_resp_valid ? fsys_fex_out   : fsys_fex_hold_q;

// =========================================================================
// Pipeline Flow Control (EX -> D1 -> D2 -> WB)
// =========================================================================
// Same-parity dual-GPR stall flag pre-latched in wb_q (1 FF, severs WB -> D2 -> EX timing)
wire wb_stall_fast = wb_q.valid & wb_q.same_parity_dual;

// lfs denormal conversion stall in D2 (2-cycle registered converter in u_fpu_wrap)
wire d2_lfs_denorm_hit = d2_q.valid & d2_q.is_mem & d2_q.is_mem_rd & d2_q.is_fsgl &
                         dc_d2_resp_valid & ~dc_d2_exc_valid & dc_d2_rdata_denorm;
wire d2_lfs_ready      = (lfs_st == 2'd3) | ((lfs_st == 2'd2) & lfs_valid_o);
wire d2_lfs_stall      = d2_lfs_denorm_hit & ~d2_lfs_ready;

assign lfs_valid_i = d2_lfs_denorm_hit & (lfs_st == 2'd0) & ~core_flush;
assign lfs_word_i  = dc_d2_rdata[31:0];

wire d2_slot_ready = ~d2_q.valid | (~wb_stall_fast & (~d2_q.is_mem | (dc_d2_resp_valid & ~d2_lfs_stall)));
wire d2_advance    = d2_q.valid & d2_slot_ready & ~core_flush;
wire d1_slot_ready = ~d1_q.valid | d2_slot_ready;
wire d1_advance    = d1_q.valid & d2_slot_ready & ~core_flush;

// EX functional unit completion
wire ex_unit_done = ex_pre_exc  ? 1'b1 :
                    ex_is_mul   ? (mul_st == 2'd2) :
                    ex_is_div   ? (div_st & div_done) :
                    ex_is_fpu   ? (fpu_st & fpu_resp_valid) :
                    ex_is_fsys  ? ((fsys_st == 2'd2) & fsys_resp_valid) | (fsys_st == 2'd3) :
                                  ~ex_wait_haz;

wire ex_can_leave = rf_ex_valid & ex_unit_done & d1_slot_ready & (~ex_is_mem_exec | dc_ex_ready) & ~core_flush;

assign ex_ready_to_rf = (~rf_ex_valid | ex_can_leave) & ~core_flush;
assign div_ack        = ex_can_leave & ~ex_pre_exc & ex_is_div;
assign fpu_resp_ready = ex_can_leave & ~ex_pre_exc & ex_is_fpu;

// D-cache EX launch and D2 retirement handshakes
assign dc_ex_valid     = ex_is_mem_exec & ex_unit_done & d1_slot_ready & ~core_flush;
assign dc_ex_ea        = alu_agu_ea;
assign dc_ex_insn      = rf_ex_pkt.insn;
assign dc_ex_we        = ex_dec.mem_wr;
assign dc_ex_rd        = ex_dec.mem_rd | (ex_dec.mem_ext & ~ex_dec.mem_wr);
assign dc_ex_cop       = 3'(ex_dec.cop);
assign dc_ex_size      = ex_dec.mem_n;
assign dc_ex_sext      = ex_dec.mem_sext;
assign dc_ex_brev      = ex_dec.mem_brev;
assign dc_ex_ljust     = ex_dec.mem_ljust;
assign dc_ex_str_bytes = ex_dec.str_bytes;
assign dc_ex_is_fp     = ex_dec.mem_fp;
assign dc_ex_is_fsgl   = ex_dec.mem_fsgl;
assign dc_ex_is_multi  = (ex_dec.seq == SEQ_MULTI);
assign dc_ex_is_ext    = ex_dec.mem_ext;
assign dc_ex_resv      = 2'(ex_dec.resv);
assign dc_ex_wdata     = ex_dec.mem_fp ? ex_fop_b : {32'd0, ex_op_c};

assign dc_wb_ready      = d2_q.valid & d2_q.is_mem & ~wb_stall_fast & ~d2_lfs_stall & ~core_flush;
assign dc_wb_older_busy = wb_q.valid | (d2_q.valid & ~d2_q.is_mem);

// =========================================================================
// Memory Subsystem: ppc604_mmu + ppc604_dcache_vipt
// =========================================================================
assign mmu_tlbsync_req = rf_ex_valid & ~ex_pre_exc & ex_is_tlbsync;

ppc604_mmu u_mmu (
	.clk            (clk),
	.reset          (reset),
	.mmu_ready      (mmu_ready),
	.ptw_busy       (mmu_ptw_busy),
	.msr_ir         (wb_msr[MSR_IR]),
	.msr_dr         (wb_msr[MSR_DR]),
	.msr_pr         (wb_msr[MSR_PR]),
	.bat            (mmu_bat_eff),
	.sr             (mmu_sr_eff),
	.sdr1           (wb_sdr1),
	.tlbie_req      (wb_spr_tlbie_pulse),
	.tlbie_ea       (wb_spr_tlbie_ea),
	.tlbsync_req    (mmu_tlbsync_req),
	.tlbsync_done   (mmu_tlbsync_done),
	.if1_req        (if1_req),
	.if1_ea         (if1_ea),
	.if_flush       (if1_cancel),
	.if2_valid      (mmu_if2_valid),
	.if2_hit        (mmu_if2_hit),
	.if2_miss       (mmu_if2_miss),
	.if2_rpn        (mmu_if2_rpn),
	.if2_wimg       (mmu_if2_wimg),
	.if2_fault      (mmu_if2_fault),
	.if2_srr1       (mmu_if2_srr1),
	.ex_d1_req      (mmu_d_req),
	.ex_d1_ea       (mmu_d_ea),
	.ex_d1_store    (mmu_d_store),
	.ex_d1_is_dcbz  (mmu_d_is_dcbz),
	.ex_d1_is_hint  (mmu_d_is_hint),
	.ex_d1_is_resv  (mmu_d_is_resv),
	.ex_d1_is_ext   (mmu_d_is_ext),
	.ear_enable     (wb_ear[31]),
	.d_flush        (core_flush),
	.d1_valid       (mmu_d1_valid),
	.d1_hit         (mmu_d1_hit),
	.d1_miss        (mmu_d1_miss),
	.d1_rpn         (mmu_d1_rpn),
	.d1_wimg        (mmu_d1_wimg),
	.d1_dsi_fault   (mmu_d1_dsi_fault),
	.d1_align_fault (mmu_d1_align_fault),
	.d1_dsisr       (mmu_d1_dsisr),
	.ptw_req        (ptw_req),
	.ptw_we         (ptw_we),
	.ptw_addr       (ptw_addr),
	.ptw_be         (ptw_be),
	.ptw_wdata      (ptw_wdata),
	.ptw_ack        (ptw_ack),
	.ptw_rdata      (ptw_rdata),
	.pmu_itlb_miss  (pmu_itlb_miss),
	.pmu_dtlb_miss  (pmu_dtlb_miss)
);

ppc604_dcache_vipt u_dcache (
	.clk                (clk),
	.reset              (reset),
	.mode_604e          (wb_mode_604e),
	.msr_le             (msr_le_eff),
	.msr_dr             (wb_msr[MSR_DR]),
	.hid0_dce           (wb_hid0[14]),
	.hid0_dlock         (wb_hid0[12]),
	.hid0_dcfi          (wb_spr_dc_inval),
	.dabr               (wb_dabr),
	.dcache_ready       (dc_ready),
	.sb_drain_empty     (dc_sb_drain_empty),
	.ex_valid           (dc_ex_valid),
	.ex_ready           (dc_ex_ready),
	.ex_ea              (dc_ex_ea),
	.ex_insn            (dc_ex_insn),
	.ex_we              (dc_ex_we),
	.ex_rd              (dc_ex_rd),
	.ex_cop             (dc_ex_cop),
	.ex_size            (dc_ex_size),
	.ex_sext            (dc_ex_sext),
	.ex_brev            (dc_ex_brev),
	.ex_ljust           (dc_ex_ljust),
	.ex_str_bytes       (dc_ex_str_bytes),
	.ex_is_fp           (dc_ex_is_fp),
	.ex_is_fsgl         (dc_ex_is_fsgl),
	.ex_wconv_pre       (1'b0),
	.ex_is_multi        (dc_ex_is_multi),
	.ex_is_ext          (dc_ex_is_ext),
	.ex_resv            (dc_ex_resv),
	.ex_wdata           (dc_ex_wdata),
	.mmu_d_req          (mmu_d_req),
	.mmu_d_ea           (mmu_d_ea),
	.mmu_d_store        (mmu_d_store),
	.mmu_d_is_dcbz      (mmu_d_is_dcbz),
	.mmu_d_is_hint      (mmu_d_is_hint),
	.mmu_d_is_resv      (mmu_d_is_resv),
	.mmu_d_is_ext       (mmu_d_is_ext),
	.mmu_d1_valid       (mmu_d1_valid),
	.mmu_d1_hit         (mmu_d1_hit),
	.mmu_d1_miss        (mmu_d1_miss),
	.mmu_d1_rpn         (mmu_d1_rpn),
	.mmu_d1_wimg        (mmu_d1_wimg),
	.mmu_d1_dsi_fault   (mmu_d1_dsi_fault),
	.mmu_d1_align_fault (mmu_d1_align_fault),
	.mmu_d1_dsisr       (mmu_d1_dsisr),
	.mmu_ptw_busy       (mmu_ptw_busy),
	.ptw_req            (ptw_req),
	.ptw_we             (ptw_we),
	.ptw_addr           (ptw_addr),
	.ptw_be             (ptw_be),
	.ptw_wdata          (ptw_wdata),
	.ptw_ack            (ptw_ack),
	.ptw_rdata          (ptw_rdata),
	.d2_resp_valid      (dc_d2_resp_valid),
	.wb_ready           (dc_wb_ready),
	.wb_older_busy      (dc_wb_older_busy),
	.d2_rdata           (dc_d2_rdata),
	.d2_rdata_denorm    (dc_d2_rdata_denorm),
	.d2_stwcx_ok        (dc_d2_stwcx_ok),
	.d2_store_alloc     (dc_d2_store_alloc),
	.d2_exc_valid       (dc_d2_exc_valid),
	.d2_exc_is_align    (dc_d2_exc_is_align),
	.d2_dsisr           (dc_d2_dsisr),
	.d2_dar             (dc_d2_dar),
	.wb_store_commit    (wb_spr_sb_commit),
	.wb_flush           (core_flush),
	.icbi_req           (dc_icbi_req),
	.icbi_addr          (dc_icbi_addr),
	.icbi_ack           (dc_icbi_ack),
	.snoop_req          (dc_snoop_req),
	.snoop_we           (snoop_we),
	.snoop_addr         (snoop_addr),
	.snoop_ack          (dc_snoop_ack),
	.mem_req            (dc_mem_req),
	.mem_we             (dc_mem_we),
	.mem_line           (dc_mem_line),
	.mem_dcbz           (dc_mem_dcbz),
	.mem_addr           (dc_mem_addr),
	.mem_be             (dc_mem_be),
	.mem_wdata          (dc_mem_wdata),
	.mem_ack            (dc_mem_ack),
	.mem_rdata          (mem_rdata),
	.pmu_l1d_hit        (pmu_l1d_hit),
	.pmu_l1d_miss       (pmu_l1d_miss),
	.pmu_dcache_stall   (pmu_dcache_stall)
);

// =========================================================================
// Scoreboard Hazard Signals (EX / D1 / D2 / WB -> ppc604_id_rf)
// =========================================================================
logic [32:0] gpr_busy_w;
logic [31:0] fpr_busy_w;
always_comb begin
	gpr_busy_w = 33'd0;
	fpr_busy_w = 32'd0;
	// Keep SYS_MF* (mfcr/mfspr/mfmsr/mfsr/mffs) readers in RF until WB writes RF
	if (rf_ex_valid & ~ex_pre_exc & ex_is_sys_rd & ex_dec.rd_wr) gpr_busy_w[ex_dec.rd] = 1'b1;
	if (d1_q.valid  & d1_q.is_sys_rd & d1_q.rd_we)               gpr_busy_w[d1_q.rd]   = 1'b1;
	if (d2_q.valid  & d2_q.is_sys_rd & d2_q.rd_we)               gpr_busy_w[d2_q.rd]   = 1'b1;
	if (wb_q.valid  & wb_q.is_sys_rd & wb_q.rd_we)               gpr_busy_w[wb_q.rd]   = 1'b1;

	if (rf_ex_valid & ~ex_pre_exc & ex_is_mffs & ex_dec.frd_wr)  fpr_busy_w[ex_dec.frd]   = 1'b1;
	if (d1_q.valid  & d1_q.is_mffs & d1_q.rd_we)                 fpr_busy_w[d1_q.rd[4:0]] = 1'b1;
	if (d2_q.valid  & d2_q.is_mffs & d2_q.rd_we)                 fpr_busy_w[d2_q.rd[4:0]] = 1'b1;
	if (wb_q.valid  & wb_q.is_mffs & wb_q.rd_we)                 fpr_busy_w[wb_q.rd[4:0]] = 1'b1;
end

assign haz_to_rf.ex_load_valid = rf_ex_valid & ~ex_pre_exc & ex_dec.mem_rd & (ex_dec.rd_wr | ex_dec.frd_wr);
assign haz_to_rf.ex_load_fp    = ex_dec.mem_fp;
assign haz_to_rf.ex_load_rd    = ex_dec.mem_fp ? {1'b0, ex_dec.frd} : ex_dec.rd;

assign haz_to_rf.d1_load_valid = d1_q.valid & d1_q.is_mem_rd & d1_q.rd_we;
assign haz_to_rf.d1_load_fp    = d1_q.rd_is_fp;
assign haz_to_rf.d1_load_rd    = d1_q.rd;

assign haz_to_rf.d2_load_stall = d2_q.valid & d2_q.is_mem_rd & d2_q.rd_we & ~d2_slot_ready;
assign haz_to_rf.d2_load_fp    = d2_q.rd_is_fp;
assign haz_to_rf.d2_load_rd    = d2_q.rd;

assign haz_to_rf.gpr_busy_mask = gpr_busy_w;
assign haz_to_rf.fpr_busy_mask = fpr_busy_w;
assign haz_to_rf.xer_busy      = pipe_has_xer_sys;

// =========================================================================
// WB Stage: Precise Commit, Exception Vector, SPR & Active PMU Unit
// =========================================================================
wire [63:0] wb_rd_val_eff = wb_q.is_mffs   ? {32'hFFF8_0000, wb_spr_sys_rdata} :
                            wb_q.is_sys_rd ? {32'd0, wb_spr_sys_rdata} :
                                             wb_q.rd_val;
wire [3:0]  wb_cr_val_eff = wb_q.is_mffs   ? wb_fpscr[31:28] : wb_q.cr_val;

// Folded instruction counts as 2 retired macro-instructions on commit
wire [1:0]  pmu_ev_retired_w = wb_spr_commit_ok & wb_q.last
                               ? ((wb_q.fold | wb_q.cf) ? 2'd2 : 2'd1) : 2'd0;
wire        pmu_ev_stall_w   = pmu_hazard_stall | pmu_dcache_stall | (rf_ex_valid & ~ex_can_leave);

wire [31:0] wb_pc_eff = wb_q.valid  ? wb_q.pc :
                        d2_q.valid  ? d2_q.pc :
                        d1_q.valid  ? d1_q.pc :
                        rf_ex_valid ? rf_ex_pkt.pc : last_next_pc_q;

ppc604_spr_pmu_wb u_spr_pmu_wb (
	.clk               (clk),
	.reset             (reset),
	.reset_pc          (reset_pc),
	.mode_604e         (mode_604e),
	.hid1_pll_cfg      (hid1_pll_cfg),
	.ext_irq           (ext_irq),
	.tb_tick           (tb_tick),
	.sreset_req        (1'b0),
	.mchk_req          (bus_mchk_err),
	.mchk_cause        (4'b0100),
	.wb_valid          (wb_q.valid),
	.wb_first          (wb_q.first),
	.wb_last           (wb_q.last),
	.wb_pc             (wb_pc_eff),
	.wb_next_pc        (wb_q.next_pc),
	.wb_ea_sample      (wb_q.ea),
	.wb_is_branch      (wb_q.orig_br != 2'(BR_NONE)),
	.wb_sys_op         (wb_q.sys_op),
	.wb_is_sys         (wb_q.is_sys),
	.wb_spr            (wb_q.spr),
	.wb_crm            (wb_q.crm),
	.wb_crbt           (wb_q.crbt),
	.wb_crba           (wb_q.crba),
	.wb_crbb           (wb_q.crbb),
	.wb_crtt           (wb_q.crtt),
	.wb_sr_idx         (wb_q.sr_idx),
	.wb_op_a           (wb_q.op_a),
	.wb_op_b           (wb_q.op_b),
	.wb_stwcx_ok       (stwcx_ok_q),
	.wb_cr_we          (wb_q.cr_we),
	.wb_cr_fld         (wb_q.cr_fld),
	.wb_cr_val         (wb_cr_val_eff),
	.wb_ca_we          (wb_q.ca_we),
	.wb_ca_val         (wb_q.ca_val),
	.wb_ov_we          (wb_q.ov_we),
	.wb_ov_val         (wb_q.ov_val),
	.wb_lr_we          (wb_q.lr_we),
	.wb_lr_val         (wb_q.lr_val),
	.wb_ctr_we         (wb_q.ctr_we),
	.wb_ctr_val        (wb_q.ctr_val),
	.wb_fpscr_we       (wb_q.fpscr_we),
	.wb_fpscr_val      (wb_q.fpscr_val),
	.wb_rd_we          (wb_q.rd_we),
	.wb_rd_idx         ({wb_q.rd_is_fp, wb_q.rd}),
	.wb_rd_val         (wb_rd_val_eff),
	.wb_upd_we         (wb_q.upd_we),
	.wb_upd_ra         (wb_q.upd_ra),
	.wb_upd_val        (wb_q.upd_val),
	.wb_store_req      (wb_q.store_alloc),
	.wb_iabr_hit       (wb_q.iabr_hit),
	.wb_isi            (wb_q.isi),
	.wb_isi_info       (wb_q.isi_info),
	.wb_priv           (wb_q.priv),
	.wb_ill            (wb_q.ill),
	.wb_fp_unavail     (wb_q.fp_unavail),
	.wb_trap           (wb_q.trap),
	.wb_align          (wb_q.mem_exc & wb_q.mem_exc_align),
	.wb_align_dar      (wb_q.mem_dar),
	.wb_align_dsisr    (wb_q.mem_dsisr),
	.wb_dsi            (wb_q.mem_exc & ~wb_q.mem_exc_align),
	.wb_dsi_dar        (wb_q.mem_dar),
	.wb_dsi_dsisr      (wb_q.mem_dsisr),
	.wb_fpen           (wb_q.fpen),
	.pmu_ev_retired    (pmu_ev_retired_w),
	.pmu_ev_dispatched (ex_can_leave),
	.pmu_ev_l1i_miss   (pmu_ic_miss),
	.pmu_ev_l1d_miss   (pmu_l1d_miss),
	.pmu_ev_l2_miss    (pmu_l2_miss),
	.pmu_ev_br_mispred (wb_br_redir),
	.pmu_ev_br_taken   (wb_spr_commit_ok & wb_q.last & wb_q.br_taken),
	.pmu_ev_itlb_miss  (pmu_itlb_miss),
	.pmu_ev_dtlb_miss  (pmu_dtlb_miss),
	.pmu_ev_stall      (pmu_ev_stall_w),
	.pmu_ev_fpu_comp   (wb_spr_commit_ok & wb_q.is_fpu),
	.pmu_ev_lwarx      (wb_spr_commit_ok & wb_q.is_lwarx),
	.wb_commit_ok      (wb_spr_commit_ok),
	.wb_abort          (wb_spr_abort),
	.exc_taken         (wb_spr_exc_taken),
	.exc_vector        (wb_spr_exc_vector),
	.redir_valid       (wb_spr_redir_valid),
	.redir_pc          (wb_spr_redir_pc),
	.checkstop         (wb_spr_checkstop),
	.gpr_we            (wb_spr_gpr_we),
	.gpr_widx          (wb_spr_gpr_widx),
	.gpr_wdata         (wb_spr_gpr_wdata),
	.gpr2_we           (wb_spr_gpr2_we),
	.gpr2_widx         (wb_spr_gpr2_widx),
	.gpr2_wdata        (wb_spr_gpr2_wdata),
	.fpr_we            (wb_spr_fpr_we),
	.fpr_widx          (wb_spr_fpr_widx),
	.fpr_wdata         (wb_spr_fpr_wdata),
	.sb_commit_pulse   (wb_spr_sb_commit),
	.sys_rdata         (wb_spr_sys_rdata),
	.spr_illegal       (wb_spr_spr_illegal),
	.bat_we            (wb_spr_bat_we),
	.bat_widx          (wb_spr_bat_widx),
	.bat_wdata         (wb_spr_bat_wdata),
	.sr_we             (wb_spr_sr_we),
	.sr_widx           (wb_spr_sr_widx),
	.sr_wdata          (wb_spr_sr_wdata),
	.tlbie_pulse       (wb_spr_tlbie_pulse),
	.tlbie_ea          (wb_spr_tlbie_ea),
	.ic_flash_inval    (wb_spr_ic_inval),
	.dc_flash_inval    (wb_spr_dc_inval),
	.mode_604e_o       (wb_mode_604e),
	.pvr_o             (wb_pvr),
	.msr_o             (wb_msr),
	.cr_o              (wb_cr),
	.xer_o             (wb_xer),
	.lr_o              (wb_lr),
	.ctr_o             (wb_ctr),
	.fpscr_o           (wb_fpscr),
	.srr0_o            (wb_srr0),
	.srr1_o            (wb_srr1),
	.dar_o             (wb_dar),
	.dsisr_o           (wb_dsisr),
	.sdr1_o            (wb_sdr1),
	.hid0_o            (wb_hid0),
	.hid1_o            (wb_hid1),
	.iabr_o            (wb_iabr),
	.dabr_o            (wb_dabr),
	.ear_o             (wb_ear),
	.pir_o             (wb_pir),
	.tbl_o             (wb_tbl),
	.tbu_o             (wb_tbu),
	.dec_o             (wb_dec),
	.dec_pending_o     (wb_dec_pending),
	.mmcr0_o           (wb_mmcr0),
	.mmcr1_o           (wb_mmcr1),
	.pmc1_o            (wb_pmc1),
	.pmc2_o            (wb_pmc2),
	.pmc3_o            (wb_pmc3),
	.pmc4_o            (wb_pmc4),
	.sia_o             (wb_sia),
	.sda_o             (wb_sda),
	.pmu_irq_pending   (wb_pmu_irq_pending)
);

// WB -> RF commit packet (handles phase-2 second write of same-parity dual GPR updates)
assign wb_to_rf.valid      = wb_phase2_q ? 1'b1 : wb_spr_commit_ok;
assign wb_to_rf.gpr_we0    = wb_phase2_q ? 1'b0 : wb_spr_gpr_we;
assign wb_to_rf.gpr_rd0    = wb_spr_gpr_widx;
assign wb_to_rf.gpr_wdata0 = wb_spr_gpr_wdata;
assign wb_to_rf.gpr_we1    = wb_phase2_q ? 1'b1 : wb_spr_gpr2_we;
assign wb_to_rf.gpr_rd1    = wb_phase2_q ? wb_phase2_rd_q   : wb_spr_gpr2_widx;
assign wb_to_rf.gpr_wdata1 = wb_phase2_q ? wb_phase2_data_q : wb_spr_gpr2_wdata;
assign wb_to_rf.fpr_we     = wb_phase2_q ? 1'b0 : wb_spr_fpr_we;
assign wb_to_rf.fpr_rd     = wb_spr_fpr_widx;
assign wb_to_rf.fpr_wdata  = wb_spr_fpr_wdata;

// Non-speculative WB -> IF1 Branch Predictor Update & Fold-Epoch Training
assign br_upd_to_if.valid      = wb_q.valid;
assign br_upd_to_if.final_ok   = wb_spr_commit_ok & ~wb_spr_exc_taken & wb_q.last;
assign br_upd_to_if.first_uop  = wb_q.first;
assign br_upd_to_if.fault_kill = wb_spr_abort | wb_spr_exc_taken;
assign br_upd_to_if.epoch_step = wb_spr_commit_ok & ((wb_q.last & wb_q.is_xlate) | wb_q.is_icbi);
assign br_upd_to_if.is_rfi     = wb_q.is_rfi;
assign br_upd_to_if.is_mtmsr   = wb_q.is_mtmsr;
assign br_upd_to_if.is_xlate   = wb_q.is_xlate;
assign br_upd_to_if.is_sc      = wb_q.is_sc;
assign br_upd_to_if.pc         = wb_q.pc;
assign br_upd_to_if.insn       = wb_q.insn;
assign br_upd_to_if.br_kind    = br_t'(wb_q.br_kind);
assign br_upd_to_if.orig_br    = br_t'(wb_q.orig_br);
assign br_upd_to_if.br_aa      = wb_q.br_aa;
assign br_upd_to_if.br_lk      = wb_q.br_lk;
assign br_upd_to_if.bo         = wb_q.bo;
assign br_upd_to_if.bi         = wb_q.bi;
assign br_upd_to_if.br_taken   = wb_q.br_taken;
assign br_upd_to_if.br_target  = wb_q.br_target;
assign br_upd_to_if.next_pc    = wb_q.next_pc;
assign br_upd_to_if.pc_miss    = wb_q.pc_miss;
assign br_upd_to_if.btb_hit    = wb_q.btb_hit;
assign br_upd_to_if.btb_way    = wb_q.btb_way;
assign br_upd_to_if.btb_cnt    = wb_q.btb_cnt;
assign br_upd_to_if.itt_hit    = wb_q.itt_hit;
assign br_upd_to_if.itt_idx    = wb_q.itt_idx;
assign br_upd_to_if.was_fold   = wb_q.fold;
assign br_upd_to_if.was_cf     = wb_q.cf;
assign br_upd_to_if.cf_bo      = wb_q.cf_bo;
assign br_upd_to_if.cf_bi      = wb_q.cf_bi;
assign br_upd_to_if.cf_bh      = wb_q.cf_bh;
assign br_upd_to_if.cfok_class = wb_q.cfok_class;
assign br_upd_to_if.cr_wr      = wb_q.cr_we;
assign br_upd_to_if.cr_fld     = wb_q.cr_fld;

// =========================================================================
// Next-Stage Packet Assembly (EX -> D1 and D2 -> WB)
// =========================================================================
pipe_op_t ex_out_pkt;
logic [63:0] d2_load_val;

always_comb begin
	// Assemble EX -> D1 packet
	ex_out_pkt = '0;
	ex_out_pkt.valid        = 1'b1;
	ex_out_pkt.first        = rf_ex_pkt.first;
	ex_out_pkt.last         = rf_ex_pkt.last;
	ex_out_pkt.pc           = rf_ex_pkt.pc;
	ex_out_pkt.insn         = rf_ex_pkt.insn;
	ex_out_pkt.next_pc      = ex_next_pc;
	ex_out_pkt.ea           = alu_agu_ea;

	ex_out_pkt.is_mem       = ~ex_pre_exc & ex_is_mem;
	ex_out_pkt.is_mem_rd    = ~ex_pre_exc & ex_dec.mem_rd;
	ex_out_pkt.is_mem_wr    = ~ex_pre_exc & ex_dec.mem_wr;
	ex_out_pkt.is_fsgl      = ex_dec.mem_fsgl;
	ex_out_pkt.is_lwarx     = ~ex_pre_exc & ex_dec.mem_rd & (ex_dec.resv == RESV_SET);
	ex_out_pkt.is_stwcx     = ~ex_pre_exc & ex_dec.mem_wr & (ex_dec.resv == RESV_STORE);
	ex_out_pkt.is_icbi      = ~ex_pre_exc & ex_is_icbi;
	ex_out_pkt.is_sys       = ~rf_ex_pkt.isi_fault & ~rf_ex_pkt.illegal & ex_is_sys;
	ex_out_pkt.sys_op       = 5'(ex_dec.sys);
	ex_out_pkt.is_sys_rd    = ~ex_pre_exc & ex_is_sys_rd;
	ex_out_pkt.is_mffs      = ~ex_pre_exc & ex_is_mffs;
	ex_out_pkt.is_sys_cr_wr = ~ex_pre_exc & ex_is_sys_cr;
	ex_out_pkt.is_xer_sys_wr = ~ex_pre_exc & ex_is_xer_sys;
	ex_out_pkt.is_fpu       = ~ex_pre_exc & ex_is_fpu;
	ex_out_pkt.is_serial    = ex_is_serial;
	ex_out_pkt.is_rfi       = ~ex_pre_exc & ex_is_rfi;
	ex_out_pkt.is_mtmsr     = ~ex_pre_exc & ex_is_mtmsr;
	ex_out_pkt.is_xlate     = ~ex_pre_exc & ex_is_xlate;
	ex_out_pkt.is_sc        = ~ex_pre_exc & ex_is_sc;
	ex_out_pkt.cfok_class   = ex_is_alu | ex_is_mul | ex_is_div | ex_is_fpu |
	                          ((ex_dec.mem_rd | ex_dec.mem_wr) & (ex_dec.cop == CK_WORD));

	ex_out_pkt.spr          = ex_dec.spr;
	ex_out_pkt.crm          = ex_dec.crm;
	ex_out_pkt.crbt         = ex_dec.crbt;
	ex_out_pkt.crba         = ex_dec.crba;
	ex_out_pkt.crbb         = ex_dec.crbb;
	ex_out_pkt.crtt         = ex_dec.crtt;
	ex_out_pkt.sr_idx       = ex_dec.rb_rd ? ex_op_b[31:28] : rf_ex_pkt.insn[19:16];
	ex_out_pkt.op_a         = ex_op_a;
	ex_out_pkt.op_b         = ex_op_b;

	// Register writeback & status flags by execution unit
	ex_out_pkt.rd_is_fp     = ex_dec.frd_wr;
	ex_out_pkt.rd           = ex_dec.frd_wr ? {1'b0, ex_dec.frd} : ex_dec.rd;
	ex_out_pkt.upd_we       = ~ex_pre_exc & ex_dec.upd;
	ex_out_pkt.upd_ra       = ex_dec.ra;
	ex_out_pkt.upd_val      = alu_agu_ea_raw;

	if (~ex_pre_exc) begin
		if (ex_is_fpu) begin
			ex_out_pkt.rd_we     = ex_dec.frd_wr & fpu_result_we;
			ex_out_pkt.rd_val    = fpu_result;
			ex_out_pkt.fpscr_we  = ex_dec.fpscr_wr;
			ex_out_pkt.fpscr_val = fpu_fpscr_out;
			ex_out_pkt.cr_we     = ex_dec.cr_wr;
			ex_out_pkt.cr_fld    = ex_dec.cr_fld;
			ex_out_pkt.cr_val    = fpu_cmp_out ? fpu_cr_out : fpu_fpscr_out[31:28];
			ex_out_pkt.fpen      = ex_dec.fpscr_wr & fpu_fex;
		end else if (ex_is_fsys) begin
			ex_out_pkt.fpscr_we  = ex_dec.fpscr_wr;
			ex_out_pkt.fpscr_val = fsys_fpscr_fin;
			ex_out_pkt.cr_we     = ex_dec.cr_wr;
			ex_out_pkt.cr_fld    = ex_dec.cr_fld;
			ex_out_pkt.cr_val    = (ex_dec.sys == SYS_MCRFS) ? fsys_cr_fin : fsys_fpscr_fin[31:28];
			ex_out_pkt.fpen      = ex_dec.fpscr_wr & fsys_fex_fin;
		end else if (ex_is_mul) begin
			ex_out_pkt.rd_we     = ex_dec.rd_wr;
			ex_out_pkt.rd_val    = {32'd0, mul_res};
			ex_out_pkt.ov_we     = ex_dec.ov_wr;
			ex_out_pkt.ov_val    = mul_ov;
			ex_out_pkt.cr_we     = ex_dec.cr_wr;
			ex_out_pkt.cr_fld    = ex_dec.cr_fld;
			ex_out_pkt.cr_val    = mul_cr0;
		end else if (ex_is_div) begin
			ex_out_pkt.rd_we     = ex_dec.rd_wr;
			ex_out_pkt.rd_val    = {32'd0, div_quotient};
			ex_out_pkt.ov_we     = ex_dec.ov_wr;
			ex_out_pkt.ov_val    = div_overflow;
			ex_out_pkt.cr_we     = ex_dec.cr_wr;
			ex_out_pkt.cr_fld    = ex_dec.cr_fld;
			ex_out_pkt.cr_val    = div_cr0_out;
		end else if (ex_is_alu) begin
			ex_out_pkt.rd_we     = ex_dec.rd_wr | ex_dec.frd_wr;
			ex_out_pkt.rd_val    = {32'd0, ex_is_mem ? alu_agu_ea_raw : alu_result};
			ex_out_pkt.ca_we     = ex_dec.ca_wr;
			ex_out_pkt.ca_val    = alu_ca_out;
			ex_out_pkt.ov_we     = ex_dec.ov_wr;
			ex_out_pkt.ov_val    = alu_ov_out;
			ex_out_pkt.cr_we     = ex_dec.cr_wr;
			ex_out_pkt.cr_fld    = ex_dec.cr_fld;
			ex_out_pkt.cr_val    = alu_cr_out;
			ex_out_pkt.trap      = ex_dec.trap & alu_trap_hit;
		end else begin
			// UNIT_SYS (including branches, mf*/mt*, cr ops, sc, rfi)
			ex_out_pkt.rd_we     = ex_dec.rd_wr | ex_dec.frd_wr;
			ex_out_pkt.cr_we     = ex_is_mffs & ex_dec.cr_wr;
			ex_out_pkt.cr_fld    = ex_dec.cr_fld;
			ex_out_pkt.lr_we     = ex_dec.br_lk | (ex_is_mtspr & (ex_dec.spr == 10'd8));
			ex_out_pkt.lr_val    = ex_dec.br_lk ? ex_pc4 : ex_op_a;
			ex_out_pkt.ctr_we    = alu_br_ctr_dec | (ex_is_mtspr & (ex_dec.spr == 10'd9));
			ex_out_pkt.ctr_val   = alu_br_ctr_dec ? alu_ctr_next : ex_op_a;
		end
	end

	// Branch & predictor payload
	ex_out_pkt.br_kind   = ex_br_kind;
	ex_out_pkt.orig_br   = 2'(ex_dec.br);
	ex_out_pkt.br_aa     = ex_dec.br_aa;
	ex_out_pkt.br_lk     = ex_dec.br_lk;
	ex_out_pkt.bo        = ex_dec_bo_eff;
	ex_out_pkt.bi        = ex_dec.bi;
	ex_out_pkt.br_taken  = ~ex_pre_exc & alu_br_taken;
	ex_out_pkt.br_target = alu_br_target;
	ex_out_pkt.pc_miss   = ~ex_pre_exc & ex_pc_miss;
	ex_out_pkt.btb_hit   = rf_ex_pkt.btb_hit;
	ex_out_pkt.btb_way   = rf_ex_pkt.btb_way;
	ex_out_pkt.btb_cnt   = rf_ex_pkt.btb_cnt;
	ex_out_pkt.itt_hit   = rf_ex_pkt.itt_hit;
	ex_out_pkt.itt_idx   = rf_ex_pkt.itt_idx;
	ex_out_pkt.fold      = ex_fold_eff;
	ex_out_pkt.cf        = ex_cf_eff;
	ex_out_pkt.cf_bo     = rf_ex_pkt.cf_bo;
	ex_out_pkt.cf_bi     = rf_ex_pkt.cf_bi;
	ex_out_pkt.cf_bh     = rf_ex_pkt.cf_bh;
	ex_out_pkt.fold_insn = ex_fold_insn_w;

	// Pre-execution exception flags
	ex_out_pkt.iabr_hit   = rf_ex_pkt.iabr_match;
	ex_out_pkt.isi        = rf_ex_pkt.isi_fault;
	ex_out_pkt.isi_info   = rf_ex_pkt.srr1_info;
	ex_out_pkt.priv       = ex_dec.priv;
	ex_out_pkt.ill        = rf_ex_pkt.illegal;
	ex_out_pkt.fp_unavail = ex_fp_unavail;

	// D2 load data formatting (normal lfs 0-cycle, denormal lfs from u_fpu_wrap)
	if (d2_q.is_fsgl) begin
		if (dc_d2_rdata_denorm)
			d2_load_val = (lfs_st == 2'd3) ? lfs_hold_q : lfs_double_o;
		else
			d2_load_val = lfs_fast_s2d(dc_d2_rdata[31:0]);
	end else begin
		d2_load_val = dc_d2_rdata;
	end
end

// =========================================================================
// Sequential Pipeline Registers & Multi-Cycle Unit State Machines
// =========================================================================
always_ff @(posedge clk) begin
	if (reset) begin
		d1_q              <= '0;
		d2_q              <= '0;
		wb_q              <= '0;
		d1_fwd_v          <= 1'b0;
		d1_fwd_idx        <= 6'd0;
		d1_fwd_data       <= 32'd0;
		d2_fwd_v          <= 1'b0;
		d2_fwd_idx        <= 6'd0;
		d2_fwd_data       <= 32'd0;
		d1_ffwd_v         <= 1'b0;
		d1_ffwd_idx       <= 5'd0;
		d1_ffwd_data      <= 64'd0;
		d2_ffwd_v         <= 1'b0;
		d2_ffwd_idx       <= 5'd0;
		d2_ffwd_data      <= 64'd0;
		wb_phase2_q       <= 1'b0;
		wb_phase2_rd_q    <= 6'd0;
		wb_phase2_data_q  <= 32'd0;
		stwcx_ok_q        <= 1'b0;
		ex_held           <= 1'b0;
		ex_hold_a         <= 32'd0;
		ex_hold_b         <= 32'd0;
		ex_hold_c         <= 32'd0;
		ex_hold_fa        <= 64'd0;
		ex_hold_fb        <= 64'd0;
		ex_hold_fc        <= 64'd0;
		mul_st            <= 2'd0;
		div_st            <= 1'b0;
		fpu_st            <= 1'b0;
		fsys_st           <= 2'd0;
		fsys_fpscr_hold_q <= 32'd0;
		fsys_cr_hold_q    <= 4'd0;
		fsys_fex_hold_q   <= 1'b0;
		lfs_st            <= 2'd0;
		lfs_hold_q        <= 64'd0;
		pipe_quiet_cnt    <= 2'd0;
		last_next_pc_q    <= reset_pc;
	end else begin
		if (core_redir_valid)
			last_next_pc_q <= core_redir_pc;
		else if (wb_spr_commit_ok & wb_q.last)
			last_next_pc_q <= wb_q.next_pc;

		// WB phase-2 same-parity dual-GPR serialization (survives core_flush for committed lwzu!)
		if (wb_gpr_stall) begin
			wb_phase2_q      <= 1'b1;
			wb_phase2_rd_q   <= wb_spr_gpr2_widx;
			wb_phase2_data_q <= wb_spr_gpr2_wdata;
		end else begin
			wb_phase2_q      <= 1'b0;
		end

		if (core_flush) begin
			d1_q        <= '0;
			d2_q        <= '0;
			wb_q        <= '0;
			d1_fwd_v    <= 1'b0;
			d2_fwd_v    <= 1'b0;
			d1_ffwd_v   <= 1'b0;
			d2_ffwd_v   <= 1'b0;
			ex_held     <= 1'b0;
			mul_st      <= 2'd0;
			div_st      <= 1'b0;
			fpu_st      <= 1'b0;
			fsys_st     <= 2'd0;
			lfs_st      <= 2'd0;
		end else begin
			// EX stall operand capture
			if (ex_can_leave | ~rf_ex_valid) begin
				ex_held <= 1'b0;
			end else begin
				ex_held    <= 1'b1;
				ex_hold_a  <= ex_op_a;
				ex_hold_b  <= ex_op_b;
				ex_hold_c  <= ex_op_c;
				ex_hold_fa <= ex_fop_a;
				ex_hold_fb <= ex_fop_b;
				ex_hold_fc <= ex_fop_c;
			end

			// EX multi-cycle unit FSMs
			if (ex_can_leave) begin
				mul_st  <= 2'd0;
				div_st  <= 1'b0;
				fpu_st  <= 1'b0;
				fsys_st <= 2'd0;
			end else begin
				if (mul_load)               mul_st <= 2'd1;
				else if (mul_st == 2'd1)    mul_st <= 2'd2;

				if (div_start)              div_st <= 1'b1;
				if (fpu_req_valid)          fpu_st <= 1'b1;

				if (fsys_valid)             fsys_st <= 2'd1;
				else if (fsys_st == 2'd1)   fsys_st <= 2'd2;
				else if ((fsys_st == 2'd2) & fsys_resp_valid) begin
					fsys_st           <= 2'd3;
					fsys_fpscr_hold_q <= fsys_fpscr_out;
					fsys_cr_hold_q    <= fsys_cr_out;
					fsys_fex_hold_q   <= fsys_fex_out;
				end
			end

			// D2 lfs denormal converter FSM
			if (d2_advance) begin
				lfs_st <= 2'd0;
			end else if (d2_lfs_denorm_hit) begin
				if (lfs_st == 2'd0) begin
					lfs_st <= 2'd1;
				end else if (lfs_st == 2'd1) begin
					lfs_st <= 2'd2;
				end else if ((lfs_st == 2'd2) & lfs_valid_o) begin
					lfs_st     <= 2'd3;
					lfs_hold_q <= lfs_double_o;
				end
			end

			// D2 -> WB advance
			if (d2_advance) begin
				wb_q <= d2_q;
				if (d2_q.is_mem) begin
					if (d2_q.is_mem_rd & ~dc_d2_exc_valid)
						wb_q.rd_val <= d2_load_val;
					if (d2_q.is_stwcx & ~dc_d2_exc_valid)
						stwcx_ok_q <= dc_d2_stwcx_ok;
					wb_q.store_alloc   <= dc_d2_store_alloc;
					wb_q.mem_exc       <= dc_d2_exc_valid;
					wb_q.mem_exc_align <= dc_d2_exc_is_align;
					wb_q.mem_dar       <= dc_d2_dar;
					wb_q.mem_dsisr     <= dc_d2_dsisr;
					wb_q.same_parity_dual <= ~dc_d2_exc_valid & d2_q.rd_we & ~d2_q.rd_is_fp &
					                         d2_q.upd_we & (d2_q.rd[0] == d2_q.upd_ra[0]) &
					                         (d2_q.rd[5:1] != d2_q.upd_ra[5:1]);
				end else begin
					wb_q.store_alloc      <= 1'b0;
					wb_q.mem_exc          <= 1'b0;
					wb_q.same_parity_dual <= 1'b0;
				end
			end else begin
				// WB always retires in 1 cycle (phase-2 dual write moves to wb_phase2_q)
				wb_q.valid <= 1'b0;
			end

			// D1 -> D2 advance
			if (d1_advance) begin
				d2_q         <= d1_q;
				d2_fwd_v     <= d1_fwd_v;
				d2_fwd_idx   <= d1_fwd_idx;
				d2_fwd_data  <= d1_fwd_data;
				d2_ffwd_v    <= d1_ffwd_v;
				d2_ffwd_idx  <= d1_ffwd_idx;
				d2_ffwd_data <= d1_ffwd_data;
			end else if (d2_advance) begin
				d2_q.valid <= 1'b0;
				d2_fwd_v   <= 1'b0;
				d2_ffwd_v  <= 1'b0;
			end

			// EX -> D1 advance
			if (ex_can_leave) begin
				d1_q <= ex_out_pkt;
				// Single-port pre-muxed GPR forwarding register for D1 (rd or upd_ra, never both)
				if (ex_out_pkt.rd_we & ~ex_out_pkt.rd_is_fp & ~ex_out_pkt.is_mem_rd & ~ex_out_pkt.is_sys_rd) begin
					d1_fwd_v    <= 1'b1;
					d1_fwd_idx  <= ex_out_pkt.rd;
					d1_fwd_data <= ex_out_pkt.rd_val[31:0];
				end else if (ex_out_pkt.upd_we) begin
					d1_fwd_v    <= 1'b1;
					d1_fwd_idx  <= ex_out_pkt.upd_ra;
					d1_fwd_data <= ex_out_pkt.upd_val;
				end else begin
					d1_fwd_v    <= 1'b0;
				end
				// Single-port pre-muxed FPR forwarding register for D1
				if (ex_out_pkt.rd_we & ex_out_pkt.rd_is_fp & ~ex_out_pkt.is_mem_rd & ~ex_out_pkt.is_mffs) begin
					d1_ffwd_v    <= 1'b1;
					d1_ffwd_idx  <= ex_out_pkt.rd[4:0];
					d1_ffwd_data <= ex_out_pkt.rd_val;
				end else begin
					d1_ffwd_v    <= 1'b0;
				end
			end else if (d1_advance) begin
				d1_q.valid <= 1'b0;
				d1_fwd_v   <= 1'b0;
				d1_ffwd_v  <= 1'b0;
			end
		end

		// Quiescence settle counter (verifies IF, FQ, ID/RF, EX, D1, D2, WB, SB, MMU, bus idle)
		if (if_idle & dc_ready & dc_sb_drain_empty & ~dc_mem_req & ~ic_mem_req &
		    ~mem_active_q & ~mmu_ptw_busy & ~fq_valid & ~rf_ex_valid &
		    ~d1_q.valid & ~d2_q.valid & ~wb_q.valid & ~wb_phase2_q) begin
			if (pipe_quiet_cnt != 2'd3)
				pipe_quiet_cnt <= pipe_quiet_cnt + 2'd1;
		end else begin
			pipe_quiet_cnt <= 2'd0;
		end
	end
end

assign cpu_quiescent = (pipe_quiet_cnt == 2'd3);

// =========================================================================
// Retirement & Data Access Trace + Optional Cycle Accounting (PERF)
// =========================================================================
assign trace_valid     = wb_spr_commit_ok;
assign trace_last      = wb_q.last;
assign trace_pc        = wb_q.pc;
assign trace_insn      = wb_q.insn;
assign trace_reg2_we   = wb_spr_gpr2_we;
assign trace_reg2_idx  = wb_spr_gpr2_widx;
assign trace_reg2_val  = wb_spr_gpr2_wdata;
assign trace_fold      = wb_q.fold | wb_q.cf;
assign trace_fold_insn = wb_q.fold_insn;
assign trace_reg_we    = wb_spr_gpr_we | wb_spr_fpr_we;
assign trace_reg_idx   = wb_spr_fpr_we ? {2'b10, wb_spr_fpr_widx} : {1'b0, wb_spr_gpr_widx};
assign trace_reg_val   = wb_spr_fpr_we ? wb_spr_fpr_wdata : {32'd0, wb_spr_gpr_wdata};
assign trace_cr        = wb_cr;
assign trace_xer       = wb_xer;
assign trace_lr        = wb_lr;
assign trace_ctr       = wb_ctr;
assign trace_fpscr     = wb_fpscr;
assign trace_msr       = wb_msr;

assign trace_dreq      = dc_ex_valid & dc_ex_ready;
assign trace_dwe       = dc_ex_we;
assign trace_dkind     = dc_ex_cop;
assign trace_daddr     = dc_ex_ea[31:2];
assign trace_dbe       = (dc_ex_size == 4'd1) ? 4'b0001 :
                         (dc_ex_size == 4'd2) ? 4'b0011 : 4'b1111;
assign trace_dwdata    = dc_ex_wdata[31:0];

generate
	if (PERF != 0) begin : g_perf
		logic [27:0] perf_ev;
		always_comb begin
			perf_ev     = 28'd0;
			perf_ev[0]  = 1'b1;                                   // cycles
			perf_ev[1]  = wb_spr_commit_ok & wb_q.last;           // retired instructions
			perf_ev[2]  = wb_spr_commit_ok & wb_q.last & (wb_q.fold | wb_q.cf); // folded branches
			perf_ev[3]  = pmu_ic_access;                          // L1I accesses
			perf_ev[4]  = pmu_ic_miss;                            // L1I misses
			perf_ev[5]  = pmu_l1d_hit;                            // L1D hits
			perf_ev[6]  = pmu_l1d_miss;                           // L1D misses
			perf_ev[7]  = pmu_itlb_miss;                          // ITLB misses
			perf_ev[8]  = pmu_dtlb_miss;                          // DTLB misses
			perf_ev[9]  = pmu_l2_hit;                             // L2 hits
			perf_ev[10] = pmu_l2_miss;                            // L2 misses
			perf_ev[11] = pmu_hazard_stall;                       // RF hazard stalls
			perf_ev[12] = pmu_dcache_stall;                       // D-cache EX stalls
			perf_ev[13] = wb_br_redir;                            // branch mispredicts
			perf_ev[14] = wb_spr_exc_taken;                       // exceptions taken
			perf_ev[15] = wb_spr_commit_ok & wb_q.is_fpu;         // FPU ops
			perf_ev[16] = wb_spr_commit_ok & wb_q.is_lwarx;       // lwarx ops
			perf_ev[17] = snoop_all_done;                         // snoops completed
		end
		DSPPC604_perf #(.N(28)) u_perf (
			.clk   (clk),
			.reset (reset),
			.ev    (perf_ev),
			.cnt   (perf_cnt)
		);
	end else begin : g_no_perf
		assign perf_cnt = '0;
	end
endgenerate

assign dbg_ev  = 1'b0;
assign dbg_rec = 224'd0;

// =========================================================================
// Simulation-Only Pipeline Lockstep & Invariant Assertions
// =========================================================================
/* synthesis translate_off */
logic [1:0] sim_dc_inflight;
always_ff @(posedge clk) begin
	if (reset | core_flush) begin
		sim_dc_inflight <= 2'd0;
	end else begin
		case ({dc_ex_valid & dc_ex_ready, dc_d2_resp_valid & dc_wb_ready})
			2'b10:   sim_dc_inflight <= sim_dc_inflight + 2'd1;
			2'b01:   sim_dc_inflight <= sim_dc_inflight - 2'd1;
			default: ;
		endcase
		if (sim_dc_inflight != ({1'b0, d1_q.valid & d1_q.is_mem} + {1'b0, d2_q.valid & d2_q.is_mem}))
			$fatal(1, "ppc604_core: D-cache lockstep mismatch: dc_inflight=%0d d1_mem=%0b d2_mem=%0b",
			       sim_dc_inflight, d1_q.valid & d1_q.is_mem, d2_q.valid & d2_q.is_mem);
		if (wb_q.valid & wb_phase2_q)
			$fatal(1, "ppc604_core: wb_q.valid overlapped with wb_phase2_q");
	end
end
/* synthesis translate_on */

wire _unused_core_ok = &{
	1'b0,
	pmu_l2_hit, pmu_ic_access, pmu_l1d_hit,
	wb_hid0, wb_ear, ex_dec.valid, ex_cf_bd, ex_fold_bd,
	alu_seq_pc, alu_so_out,
	div_so_out,
	mmu_if2_miss,
	ic_mem_we, ic_mem_wdata,
	fpu_set_out, fpu_fr_out, fpu_fi_out, fpu_fprf_we_out, fpu_fprf_out,
	fpu_cq_pop_valid, fpu_cq_pop_pc, fpu_cq_pop_insn, fpu_cq_pop_frd, fpu_cq_pop_frd_we,
	fpu_cq_pop_fpscr_wr, fpu_cq_pop_cr_wr, fpu_cq_pop_cr_fld, fpu_cq_pop_result,
	fpu_cq_pop_fpscr_out, fpu_cq_pop_cr_out, fpu_cq_pop_fex, fpu_cq_fpr_busy,
	fpu_cq_count, fpu_cq_full, fpu_cq_empty,
	lfs_cls_o, lfs_is_den_o, stfs_valid_o, stfs_word_o,
	wb_spr_exc_vector, wb_spr_spr_illegal,
	wb_pvr, wb_srr0, wb_srr1, wb_dar, wb_dsisr, wb_hid1, wb_pir,
	wb_tbl, wb_tbu, wb_dec, wb_dec_pending, wb_pmu_irq_pending,
	wb_mmcr0, wb_mmcr1, wb_pmc1, wb_pmc2, wb_pmc3, wb_pmc4, wb_sia, wb_sda,
	rf_ex_pkt.cr_select,
	d1_q.store_alloc, d1_q.mem_exc, d1_q.mem_exc_align, d1_q.mem_dar, d1_q.mem_dsisr, d1_q.same_parity_dual,
	d2_q.store_alloc, d2_q.mem_exc, d2_q.mem_exc_align, d2_q.mem_dar, d2_q.mem_dsisr, d2_q.same_parity_dual,
	wb_q.is_mem, wb_q.is_mem_rd, wb_q.is_mem_wr, wb_q.is_fsgl, wb_q.is_stwcx
};

endmodule

`default_nettype wire
