//
//  PowerPC 604 / 604e Front-End Unit & Integration Wrapper (IF1->IF2->FQ->ID->RF)
//  Connects ppc604_if_vipt directly to ppc604_id_rf with flat C++ harness ports.
//

`default_nettype none

module ppc_fe_tb
(
	input  logic         clk,
	input  logic         reset,
	input  logic [31:0]  reset_pc,

	// IF1 / IF2 controls
	input  logic         mode_604e,
	input  logic         msr_ir,
	input  logic         msr_le,
	input  logic         ic_enable,
	input  logic         ic_lock,
	input  logic         ic_inval_all,
	input  logic [31:0]  iabr,
	input  logic         fetch_pause,
	output logic         if_idle,

	// Redirect & Branch Predictor training
	input  logic         redir_valid,
	input  logic [31:0]  redir_pc,

	input  logic         bupd_valid,
	input  logic         bupd_final_ok,
	input  logic         bupd_first_uop,
	input  logic         bupd_fault_kill,
	input  logic         bupd_epoch_step,
	input  logic         bupd_is_rfi,
	input  logic         bupd_is_mtmsr,
	input  logic         bupd_is_xlate,
	input  logic         bupd_is_sc,
	input  logic [31:0]  bupd_pc,
	input  logic [31:0]  bupd_insn,
	input  logic [1:0]   bupd_br_kind,
	input  logic [1:0]   bupd_orig_br,
	input  logic         bupd_br_aa,
	input  logic         bupd_br_lk,
	input  logic [4:0]   bupd_bo,
	input  logic [4:0]   bupd_bi,
	input  logic         bupd_br_taken,
	input  logic [31:0]  bupd_br_target,
	input  logic [31:0]  bupd_next_pc,
	input  logic         bupd_pc_miss,
	input  logic         bupd_btb_hit,
	input  logic         bupd_btb_way,
	input  logic [1:0]   bupd_btb_cnt,
	input  logic         bupd_itt_hit,
	input  logic [11:0]  bupd_itt_idx,
	input  logic         bupd_was_fold,
	input  logic         bupd_was_cf,
	input  logic [4:0]   bupd_cf_bo,
	input  logic [4:0]   bupd_cf_bi,
	input  logic [1:0]   bupd_cf_bh,
	input  logic         bupd_cfok_class,
	input  logic         bupd_cr_wr,
	input  logic [2:0]   bupd_cr_fld,

	// ITLB port (synchronous BFM driven from C++)
	output logic         if1_req,
	output logic [31:0]  if1_ea,
	output logic         if1_cancel,
	input  logic         itlb_valid,
	input  logic         itlb_fault,
	input  logic [19:0]  itlb_rpn,
	input  logic [3:0]   itlb_wimg,
	input  logic [31:0]  itlb_srr1,

	// icbi & snoop ports
	input  logic         icbi_req,
	input  logic [31:5]  icbi_addr,
	output logic         icbi_ack,

	input  logic         snoop_req,
	input  logic         snoop_we,
	input  logic [31:5]  snoop_addr,
	output logic         snoop_ack,

	// Memory port
	output logic         mem_req,
	output logic         mem_we,
	output logic         mem_line,
	output logic [31:2]  mem_addr,
	output logic [3:0]   mem_be,
	output logic [255:0] mem_wdata,
	input  logic         mem_ack,
	input  logic [255:0] mem_rdata,

	// ID / RF controls & bypass mode
	input  logic         use_ext_fq, // 1: inject directly into ID/RF instead of IF2 FQ
	input  logic         ext_fq_valid,
	input  logic [31:0]  ext_fq_pc,
	input  logic [31:0]  ext_fq_insn,
	input  logic [31:0]  ext_fq_pred_pc,
	input  logic         ext_fq_isi,
	input  logic [31:0]  ext_fq_srr1,
	input  logic         ext_fq_iabr,
	output logic         ext_fq_ready,

	input  logic [6:0]   xer_byte_cnt,
	input  logic         ex_ready,

	// Hazard inputs
	input  logic         haz_ex_ld_v,
	input  logic         haz_ex_ld_fp,
	input  logic [5:0]   haz_ex_ld_rd,
	input  logic         haz_d1_ld_v,
	input  logic         haz_d1_ld_fp,
	input  logic [5:0]   haz_d1_ld_rd,
	input  logic         haz_d2_ld_stall,
	input  logic         haz_d2_ld_fp,
	input  logic [5:0]   haz_d2_ld_rd,
	input  logic [32:0]  haz_gpr_busy,
	input  logic [31:0]  haz_fpr_busy,
	input  logic         haz_xer_busy,

	// WB commit inputs
	input  logic         wb_valid,
	input  logic         wb_gpr_we0,
	input  logic [5:0]   wb_gpr_rd0,
	input  logic [31:0]  wb_gpr_wdata0,
	input  logic         wb_gpr_we1,
	input  logic [5:0]   wb_gpr_rd1,
	input  logic [31:0]  wb_gpr_wdata1,
	input  logic         wb_fpr_we,
	input  logic [4:0]   wb_fpr_rd,
	input  logic [63:0]  wb_fpr_wdata,
	output logic         wb_gpr_stall,

	// Observed IF2 Fetch Queue outputs
	output logic         obs_fq_valid,
	output logic [31:0]  obs_fq_pc,
	output logic [31:0]  obs_fq_insn,
	output logic [31:0]  obs_fq_pred_pc,
	output logic         obs_fq_isi,
	output logic [31:0]  obs_fq_srr1,
	output logic         obs_fq_iabr,
	output logic         obs_fq_fold,
	output logic         obs_fq_cf,
	output logic [1:0]   obs_fq_cf_kind,
	output logic [4:0]   obs_fq_cf_bo,
	output logic [4:0]   obs_fq_cf_bi,
	output logic [29:0]  obs_fq_cf_tgt,
	output logic         obs_fq_btb_hit,
	output logic         obs_fq_btb_way,
	output logic [1:0]   obs_fq_btb_cnt,
	output logic         obs_fq_itt_hit,
	output logic [11:0]  obs_fq_itt_idx,

	// Observed RF -> EX outputs
	output logic         rf_ex_valid,
	output logic [31:0]  rf_ex_pc,
	output logic [31:0]  rf_ex_insn,
	output logic [2:0]   rf_ex_unit,
	output logic         rf_ex_illegal,
	output logic         rf_ex_first,
	output logic         rf_ex_last,
	output logic         rf_ex_isi,
	output logic [31:0]  rf_ex_srr1,
	output logic         rf_ex_iabr,
	output logic [31:0]  rf_ex_pred_pc,
	output logic [31:0]  rf_ex_cr_select,
	output logic         rf_ex_fold,
	output logic         rf_ex_cf,
	output logic [1:0]   rf_ex_cf_kind,
	output logic [4:0]   rf_ex_cf_bo,
	output logic [4:0]   rf_ex_cf_bi,
	output logic [1:0]   rf_ex_cf_bh,
	output logic [29:0]  rf_ex_cf_tgt,
	output logic         rf_ex_btb_hit,
	output logic         rf_ex_btb_way,
	output logic [1:0]   rf_ex_btb_cnt,
	output logic         rf_ex_itt_hit,
	output logic [11:0]  rf_ex_itt_idx,
	output logic [5:0]   rf_ex_ra,
	output logic         rf_ex_ra_rd,
	output logic [5:0]   rf_ex_rb,
	output logic         rf_ex_rb_rd,
	output logic [5:0]   rf_ex_rc,
	output logic         rf_ex_rc_rd,
	output logic [5:0]   rf_ex_rd,
	output logic         rf_ex_rd_wr,
	output logic         rf_ex_upd,
	output logic         rf_ex_mem_rd,
	output logic         rf_ex_mem_wr,
	output logic [3:0]   rf_ex_mem_n,
	output logic [4:0]   rf_ex_frd,
	output logic         rf_ex_frd_wr,
	output logic [1:0]   rf_ex_br,
	output logic [4:0]   rf_ex_bo,
	output logic [31:0]  rf_ex_op_a,
	output logic [31:0]  rf_ex_op_b,
	output logic [31:0]  rf_ex_op_c,
	output logic [31:0]  rf_ex_rot_mask,
	output logic [63:0]  rf_ex_fop_a,
	output logic [63:0]  rf_ex_fop_b,
	output logic [63:0]  rf_ex_fop_c,

	// PMU counters
	output logic         pmu_ic_access,
	output logic         pmu_ic_miss,
	output logic         pmu_hazard_stall
);

	import DSPPC604_pkg::*;
	import ppc604_pkg::*;

	tlb_xlate_t   itlb_s;
	br_upd_t      bupd_s;
	if2_to_id_t   if_fq_pkt;
	logic         if_fq_valid;
	logic         id_fq_ready;

	if2_to_id_t   mux_fq_pkt;
	logic         mux_fq_valid;

	pipe_hazard_t haz_s;
	wb_commit_t   wb_s;
	rf_to_ex_t    rf_ex_s;

	always_comb begin
		itlb_s = '0;
		itlb_s.valid      = itlb_valid;
		itlb_s.fault      = itlb_fault;
		itlb_s.rpn        = itlb_rpn;
		itlb_s.wimg       = itlb_wimg;
		itlb_s.srr1_dsisr = itlb_srr1;

		bupd_s = '0;
		bupd_s.valid      = bupd_valid;
		bupd_s.final_ok   = bupd_final_ok;
		bupd_s.first_uop  = bupd_first_uop;
		bupd_s.fault_kill = bupd_fault_kill;
		bupd_s.epoch_step = bupd_epoch_step;
		bupd_s.is_rfi     = bupd_is_rfi;
		bupd_s.is_mtmsr   = bupd_is_mtmsr;
		bupd_s.is_xlate   = bupd_is_xlate;
		bupd_s.is_sc      = bupd_is_sc;
		bupd_s.pc         = bupd_pc;
		bupd_s.insn       = bupd_insn;
		bupd_s.br_kind    = br_t'(bupd_br_kind);
		bupd_s.orig_br    = br_t'(bupd_orig_br);
		bupd_s.br_aa      = bupd_br_aa;
		bupd_s.br_lk      = bupd_br_lk;
		bupd_s.bo         = bupd_bo;
		bupd_s.bi         = bupd_bi;
		bupd_s.br_taken   = bupd_br_taken;
		bupd_s.br_target  = bupd_br_target;
		bupd_s.next_pc    = bupd_next_pc;
		bupd_s.pc_miss    = bupd_pc_miss;
		bupd_s.btb_hit    = bupd_btb_hit;
		bupd_s.btb_way    = bupd_btb_way;
		bupd_s.btb_cnt    = bupd_btb_cnt;
		bupd_s.itt_hit    = bupd_itt_hit;
		bupd_s.itt_idx    = bupd_itt_idx;
		bupd_s.was_fold   = bupd_was_fold;
		bupd_s.was_cf     = bupd_was_cf;
		bupd_s.cf_bo      = bupd_cf_bo;
		bupd_s.cf_bi      = bupd_cf_bi;
		bupd_s.cf_bh      = bupd_cf_bh;
		bupd_s.cfok_class = bupd_cfok_class;
		bupd_s.cr_wr      = bupd_cr_wr;
		bupd_s.cr_fld     = bupd_cr_fld;

		haz_s = '0;
		haz_s.ex_load_valid = haz_ex_ld_v;
		haz_s.ex_load_fp    = haz_ex_ld_fp;
		haz_s.ex_load_rd    = haz_ex_ld_rd;
		haz_s.d1_load_valid = haz_d1_ld_v;
		haz_s.d1_load_fp    = haz_d1_ld_fp;
		haz_s.d1_load_rd    = haz_d1_ld_rd;
		haz_s.d2_load_stall = haz_d2_ld_stall;
		haz_s.d2_load_fp    = haz_d2_ld_fp;
		haz_s.d2_load_rd    = haz_d2_ld_rd;
		haz_s.gpr_busy_mask = haz_gpr_busy;
		haz_s.fpr_busy_mask = haz_fpr_busy;
		haz_s.xer_busy      = haz_xer_busy;

		wb_s = '0;
		wb_s.valid      = wb_valid;
		wb_s.gpr_we0    = wb_gpr_we0;
		wb_s.gpr_rd0    = wb_gpr_rd0;
		wb_s.gpr_wdata0 = wb_gpr_wdata0;
		wb_s.gpr_we1    = wb_gpr_we1;
		wb_s.gpr_rd1    = wb_gpr_rd1;
		wb_s.gpr_wdata1 = wb_gpr_wdata1;
		wb_s.fpr_we     = wb_fpr_we;
		wb_s.fpr_rd     = wb_fpr_rd;
		wb_s.fpr_wdata  = wb_fpr_wdata;

		if (use_ext_fq) begin
			mux_fq_valid          = ext_fq_valid;
			mux_fq_pkt            = '0;
			mux_fq_pkt.pc         = ext_fq_pc;
			mux_fq_pkt.insn       = ext_fq_insn;
			mux_fq_pkt.pred_pc    = ext_fq_pred_pc;
			mux_fq_pkt.isi_fault  = ext_fq_isi;
			mux_fq_pkt.srr1_info  = ext_fq_srr1;
			mux_fq_pkt.iabr_match = ext_fq_iabr;
		end else begin
			mux_fq_valid = if_fq_valid;
			mux_fq_pkt   = if_fq_pkt;
		end
	end

	assign ext_fq_ready = id_fq_ready;

	ppc604_if_vipt u_if (
		.clk           (clk),
		.reset         (reset),
		.reset_pc      (reset_pc),
		.mode_604e     (mode_604e),
		.msr_ir        (msr_ir),
		.msr_le        (msr_le),
		.ic_enable     (ic_enable),
		.ic_lock       (ic_lock),
		.ic_inval_all  (ic_inval_all),
		.iabr          (iabr),
		.fetch_pause   (fetch_pause),
		.if_idle       (if_idle),
		.redir_valid   (redir_valid),
		.redir_pc      (redir_pc),
		.br_upd        (bupd_s),
		.if1_req       (if1_req),
		.if1_ea        (if1_ea),
		.if1_cancel    (if1_cancel),
		.itlb_in       (itlb_s),
		.fq_valid      (if_fq_valid),
		.fq_pkt        (if_fq_pkt),
		.fq_ready      (use_ext_fq ? 1'b0 : id_fq_ready),
		.icbi_req      (icbi_req),
		.icbi_addr     (icbi_addr),
		.icbi_ack      (icbi_ack),
		.snoop_req     (snoop_req),
		.snoop_we      (snoop_we),
		.snoop_addr    (snoop_addr),
		.snoop_ack     (snoop_ack),
		.mem_req       (mem_req),
		.mem_we        (mem_we),
		.mem_line      (mem_line),
		.mem_addr      (mem_addr),
		.mem_be        (mem_be),
		.mem_wdata     (mem_wdata),
		.mem_ack       (mem_ack),
		.mem_rdata     (mem_rdata),
		.pmu_ic_access (pmu_ic_access),
		.pmu_ic_miss   (pmu_ic_miss)
	);

	ppc604_id_rf #(
		.AUTO_SCOREBOARD (1'b1)
	) u_id_rf (
		.clk              (clk),
		.reset            (reset),
		.flush            (redir_valid),
		.xer_byte_cnt     (xer_byte_cnt),
		.fq_valid         (mux_fq_valid),
		.fq_pkt           (mux_fq_pkt),
		.fq_ready         (id_fq_ready),
		.rf_ex_valid      (rf_ex_valid),
		.rf_ex_pkt        (rf_ex_s),
		.ex_ready         (ex_ready),
		.haz_in           (haz_s),
		.wb_in            (wb_s),
		.wb_gpr_stall     (wb_gpr_stall),
		.pmu_hazard_stall (pmu_hazard_stall)
	);

	assign obs_fq_valid   = if_fq_valid;
	assign obs_fq_pc      = if_fq_pkt.pc;
	assign obs_fq_insn    = if_fq_pkt.insn;
	assign obs_fq_pred_pc = if_fq_pkt.pred_pc;
	assign obs_fq_isi     = if_fq_pkt.isi_fault;
	assign obs_fq_srr1    = if_fq_pkt.srr1_info;
	assign obs_fq_iabr    = if_fq_pkt.iabr_match;
	assign obs_fq_fold    = if_fq_pkt.fold;
	assign obs_fq_cf      = if_fq_pkt.cf;
	assign obs_fq_cf_kind = if_fq_pkt.cf_kind;
	assign obs_fq_cf_bo   = if_fq_pkt.cf_bo;
	assign obs_fq_cf_bi   = if_fq_pkt.cf_bi;
	assign obs_fq_cf_tgt  = if_fq_pkt.cf_tgt;
	assign obs_fq_btb_hit = if_fq_pkt.btb_hit;
	assign obs_fq_btb_way = if_fq_pkt.btb_way;
	assign obs_fq_btb_cnt = if_fq_pkt.btb_cnt;
	assign obs_fq_itt_hit = if_fq_pkt.itt_hit;
	assign obs_fq_itt_idx = if_fq_pkt.itt_idx;

	assign rf_ex_pc        = rf_ex_s.pc;
	assign rf_ex_insn      = rf_ex_s.insn;
	assign rf_ex_unit      = rf_ex_s.dec.unit;
	assign rf_ex_illegal   = rf_ex_s.illegal;
	assign rf_ex_first     = rf_ex_s.first;
	assign rf_ex_last      = rf_ex_s.last;
	assign rf_ex_isi       = rf_ex_s.isi_fault;
	assign rf_ex_srr1      = rf_ex_s.srr1_info;
	assign rf_ex_iabr      = rf_ex_s.iabr_match;
	assign rf_ex_pred_pc   = rf_ex_s.pred_pc;
	assign rf_ex_cr_select = rf_ex_s.cr_select;
	assign rf_ex_fold      = rf_ex_s.fold;
	assign rf_ex_cf        = rf_ex_s.cf;
	assign rf_ex_cf_kind   = rf_ex_s.cf_kind;
	assign rf_ex_cf_bo     = rf_ex_s.cf_bo;
	assign rf_ex_cf_bi     = rf_ex_s.cf_bi;
	assign rf_ex_cf_bh     = rf_ex_s.cf_bh;
	assign rf_ex_cf_tgt    = rf_ex_s.cf_tgt;
	assign rf_ex_btb_hit   = rf_ex_s.btb_hit;
	assign rf_ex_btb_way   = rf_ex_s.btb_way;
	assign rf_ex_btb_cnt   = rf_ex_s.btb_cnt;
	assign rf_ex_itt_hit   = rf_ex_s.itt_hit;
	assign rf_ex_itt_idx   = rf_ex_s.itt_idx;
	assign rf_ex_ra        = rf_ex_s.dec.ra;
	assign rf_ex_ra_rd     = rf_ex_s.dec.ra_rd;
	assign rf_ex_rb        = rf_ex_s.dec.rb;
	assign rf_ex_rb_rd     = rf_ex_s.dec.rb_rd;
	assign rf_ex_rc        = rf_ex_s.dec.rc;
	assign rf_ex_rc_rd     = rf_ex_s.dec.rc_rd;
	assign rf_ex_rd        = rf_ex_s.dec.rd;
	assign rf_ex_rd_wr     = rf_ex_s.dec.rd_wr;
	assign rf_ex_upd       = rf_ex_s.dec.upd;
	assign rf_ex_mem_rd    = rf_ex_s.dec.mem_rd;
	assign rf_ex_mem_wr    = rf_ex_s.dec.mem_wr;
	assign rf_ex_mem_n     = rf_ex_s.dec.mem_n;
	assign rf_ex_frd       = rf_ex_s.dec.frd;
	assign rf_ex_frd_wr    = rf_ex_s.dec.frd_wr;
	assign rf_ex_br        = rf_ex_s.dec.br;
	assign rf_ex_bo        = rf_ex_s.dec.bo;
	assign rf_ex_op_a      = rf_ex_s.op_a;
	assign rf_ex_op_b      = rf_ex_s.op_b;
	assign rf_ex_op_c      = rf_ex_s.op_c;
	assign rf_ex_rot_mask  = rf_ex_s.rot_mask;
	assign rf_ex_fop_a     = rf_ex_s.fop_a;
	assign rf_ex_fop_b     = rf_ex_s.fop_b;
	assign rf_ex_fop_c     = rf_ex_s.fop_c;

endmodule

`default_nettype wire
