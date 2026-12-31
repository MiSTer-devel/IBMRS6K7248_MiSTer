`default_nettype none

// PowerPC 604/604e 120+ MHz IEEE-754 FPU wrapper.
// - Fully registered input and output boundaries (zero combinational paths from
//   EX bypass muxes into FPU logic or from FPU rounding into WB traps).
// - 4 dedicated Cyclone V 27x27 DSP blocks for 53x53 mantissa multiply, sharing
//   registered operand mantissa storage directly with a_q/b_q/c_q.
// - Unified radix-{16,4,1} 162-bit bidirectional step shifter with fanout-capped
//   registered shift controls, pure-FF 54-bit shift-in-place slice add/sub,
//   radix-4 restoring divider (2 bits/cycle), and pipelined round/pack back-end.
// - 2-stage pipelined FPSCR direct-manipulation unit (mtfsf/mtfsfi/mtfsb0/mtfsb1/mcrfs).
// - Elastic 4-op reset-free in-order FP Completion Queue (1 in-flight + 2-entry
//   completed FIFO + 1 registered commit stage).
// - 2-stage registered D2->WB lfs denormal converter and 2-stage stfs converter.
// Preserves bit-exact MPC604 semantics (IEEE-754, FPSCR[NI], stfs, fres, frsqrte).

module ppc604_fpu_pipe
(
	input  logic        clk,
	input  logic        reset,
	input  logic        flush,

	input  logic        req_valid,
	output logic        req_ready,
	input  logic [4:0]  ctl_op,
	input  logic        ctl_single,
	input  logic        ctl_rc,
	input  logic [63:0] a,
	input  logic [63:0] b,
	input  logic [63:0] c,
	input  logic [31:0] fpscr_in,

	output logic        resp_valid,
	input  logic        resp_ready,
	output logic [63:0] result,
	output logic        result_we,
	output logic [31:0] fpscr_out,
	output logic [3:0]  cr_out,
	output logic        fex,
	output logic [31:0] set_out,
	output logic        fr_out,
	output logic        fi_out,
	output logic        fprf_we_out,
	output logic [4:0]  fprf_out,
	output logic        cmp_out
);

import DSPPC604_pkg::*;

localparam int B_OX = 28, B_UX = 27, B_ZX = 26, B_XX = 25;
localparam int B_VXSNAN = 24, B_VXISI = 23, B_VXIDI = 22, B_VXZDZ = 21;
localparam int B_VXIMZ = 20, B_VXVC = 19, B_VXSQRT = 9, B_VXCVI = 8;
localparam int B_VE = 7, B_OE = 6, B_UE = 5, B_ZE = 4;

function automatic logic [11:0] p_pack_set12(input logic [31:0] s);
	p_pack_set12 = {s[28:19], s[9:8]};
endfunction

function automatic logic [31:0] p_unpack_set12(input logic [11:0] p);
	p_unpack_set12 = {3'd0, p[11:2], 9'd0, p[1:0], 8'd0};
endfunction

// 1-LUT6 pre-classification chunks latched on request capture (lv=1 from pure-FF inputs)
function automatic logic [12:0] pre_cls13(input logic [63:0] x);
	pre_cls13 = {
		&x[62:58], &x[57:52],
		|x[62:58], |x[57:52],
		|x[51:48], |x[47:42], |x[41:36],
		|x[35:30], |x[29:24], |x[23:18],
		|x[17:12], |x[11:6],  |x[5:0]
	};
endfunction

// 2-LUT6 final classifier from 13-bit pre-classification register
function automatic fp_cls_t finish_classify(input logic s, input logic qbit, input logic [12:0] p);
	logic ef, en, fz_lo, fz_hi, fn;
	begin
		ef    = p[12] & p[11];
		en    = p[10] | p[9];
		fz_lo = |p[4:0];
		fz_hi = |p[8:5];
		fn    = fz_lo | fz_hi;
		finish_classify.s    = s;
		finish_classify.ez   = ~en;
		finish_classify.zero = ~en & ~fn;
		finish_classify.den  = ~en & fn;
		finish_classify.inf  = ef & ~fn;
		finish_classify.nan  = ef & fn;
		finish_classify.snan = ef & ~qbit & fn;
	end
endfunction

typedef enum logic [2:0] {
	FCLS_NORM = 3'd0,
	FCLS_DEN  = 3'd1,
	FCLS_ZERO = 3'd2,
	FCLS_INF  = 3'd3,
	FCLS_NAN  = 3'd4
} fcls_t;

typedef struct packed {
	logic simple;
	logic cmp;
	logic sel;
	logic rsp;
	logic algn_only;
	logic mul_only;
	logic res_only;
	logic div;
	logic rsq;
	logic isint;
	logic sub;
	logic neg;
	logic use_a, use_b, use_c;
	logic sgl;
} opdec_t;

function automatic opdec_t decode_op(input logic [4:0] op, input logic single);
	begin
		decode_op = '0;
		case (fpu_op_t'(op))
			FPU_ADD:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.algn_only = 1'b1; end
			FPU_SUB:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.algn_only = 1'b1; decode_op.sub = 1'b1; end
			FPU_MUL:    begin decode_op.use_a = 1'b1; decode_op.use_c = 1'b1; decode_op.mul_only = 1'b1; end
			FPU_DIV:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.div = 1'b1; end
			FPU_MADD:   begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; end
			FPU_MSUB:   begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.sub = 1'b1; end
			FPU_NMADD:  begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.neg = 1'b1; end
			FPU_NMSUB:  begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.sub = 1'b1; decode_op.neg = 1'b1; end
			FPU_RSP:    begin decode_op.use_b = 1'b1; decode_op.rsp = 1'b1; decode_op.algn_only = 1'b1; end
			FPU_CTIW,
			FPU_CTIWZ:  begin decode_op.use_b = 1'b1; decode_op.isint = 1'b1; decode_op.algn_only = 1'b1; end
			FPU_RES:    begin decode_op.use_b = 1'b1; decode_op.div = 1'b1; decode_op.res_only = 1'b1; end
			FPU_RSQRTE: begin decode_op.use_b = 1'b1; decode_op.rsq = 1'b1; end
			default: begin
				decode_op.simple = 1'b1;
				decode_op.cmp    = (fpu_op_t'(op) == FPU_CMPU) | (fpu_op_t'(op) == FPU_CMPO);
				decode_op.sel    = (fpu_op_t'(op) == FPU_SEL);
			end
		endcase
		decode_op.sgl = single | (fpu_op_t'(op) == FPU_RSP);
	end
endfunction

function automatic logic [6:0] rsqrte_table(input logic [4:0] index);
	begin
		case (index)
			5'd0:  rsqrte_table = 7'h7C;  5'd1:  rsqrte_table = 7'h75;
			5'd2:  rsqrte_table = 7'h6E;  5'd3:  rsqrte_table = 7'h68;
			5'd4:  rsqrte_table = 7'h62;  5'd5:  rsqrte_table = 7'h5D;
			5'd6:  rsqrte_table = 7'h58;  5'd7:  rsqrte_table = 7'h53;
			5'd8:  rsqrte_table = 7'h4F;  5'd9:  rsqrte_table = 7'h4B;
			5'd10: rsqrte_table = 7'h47;  5'd11: rsqrte_table = 7'h43;
			5'd12: rsqrte_table = 7'h40;  5'd13: rsqrte_table = 7'h3D;
			5'd14: rsqrte_table = 7'h39;  5'd15: rsqrte_table = 7'h36;
			5'd16: rsqrte_table = 7'h32;  5'd17: rsqrte_table = 7'h2D;
			5'd18: rsqrte_table = 7'h28;  5'd19: rsqrte_table = 7'h24;
			5'd20: rsqrte_table = 7'h20;  5'd21: rsqrte_table = 7'h1C;
			5'd22: rsqrte_table = 7'h19;  5'd23: rsqrte_table = 7'h15;
			5'd24: rsqrte_table = 7'h12;  5'd25: rsqrte_table = 7'h0F;
			5'd26: rsqrte_table = 7'h0D;  5'd27: rsqrte_table = 7'h0A;
			5'd28: rsqrte_table = 7'h08;  5'd29: rsqrte_table = 7'h05;
			5'd30: rsqrte_table = 7'h03;  default: rsqrte_table = 7'h01;
		endcase
	end
endfunction

typedef enum logic [2:0] {
	SP_KEEP_K  = 3'd0,
	SP_QUIET_K = 3'd1,
	SP_QNAN    = 3'd2,
	SP_INF     = 3'd3,
	SP_ZERO    = 3'd4,
	SP_CTIW_80 = 3'd5,
	SP_CTIW_7F = 3'd6,
	SP_CTIW_Z  = 3'd7
} sp_kind_t;

typedef enum logic [1:0] {
	SH_NONE = 2'd0,
	SH_HI   = 2'd1,
	SH_ADD  = 2'd2,
	SH_STEP = 2'd3
} sh_mode_t;

typedef enum logic [1:0] {
	DQ_NONE = 2'd0,
	DQ_PRE  = 2'd1,
	DQ_MUL  = 2'd2,
	DQ_DIV  = 2'd3
} dq_mode_t;

typedef enum logic [4:0] {
	S_IDLE,
	S_CLASS,
	S_OPND,
	S_SPEC1,
	S_SPEC2,
	S_PRE_STG,
	S_PRE_LD,
	S_PRE,
	S_MUL1,
	S_MUL2,
	S_MUL3,
	S_ALGN1,
	S_ALGN2,
	S_ALGN_LOOP,
	S_DIV0,
	S_DIV1,
	S_DIV,
	S_DIV_END,
	S_RSQ,
	S_ADD1,
	S_ADD2,
	S_ADD3,
	S_NORM_INIT,
	S_NORM,
	S_NORM_E1,
	S_NORM_E2,
	S_SHIFT,
	S_RND1,
	S_RND2,
	S_RND3,
	S_PACK,
	S_DONE
} state_t;

state_t state;

// Registered request inputs (a_q[51:0], b_q[51:0], c_q[51:0] also serve as mx/mz/my mantissas!)
logic [63:0] a_q, b_q, c_q;
logic [12:0] a_pcls_q, b_pcls_q, c_pcls_q;
logic [4:0]  ctl_op_q;
logic        ctl_single_q;
logic [31:0] fpscr_q;
wire         _unused_ctl_rc = ctl_rc;

fp_cls_t ka_w, kb_w, kc_w;
opdec_t  od_w;
assign ka_w = finish_classify(a_q[63], a_q[51], a_pcls_q);
assign kb_w = finish_classify(b_q[63], b_q[51], b_pcls_q);
assign kc_w = finish_classify(c_q[63], c_q[51], c_pcls_q);
assign od_w = decode_op(ctl_op_q, ctl_single_q);

wire ka_ef_w = a_pcls_q[12] & a_pcls_q[11];
wire kb_ef_w = b_pcls_q[12] & b_pcls_q[11];
wire kc_ef_w = c_pcls_q[12] & c_pcls_q[11];

wire [31:0] cmp_hi_sub = {1'b0, a_q[62:32]} - {1'b0, b_q[62:32]};
wire [32:0] cmp_lo_sub = {1'b0, a_q[31:0]}  - {1'b0, b_q[31:0]};

fp_cls_t ka_q, kb_q, kc_q;
opdec_t  od_q;
logic    sp_early_q;
logic    cmp_mag_lt_w, cmp_mag_gt_w, cmp_eq_bits_w;
logic    cmp_hi_lt_q, cmp_hi_eq_q;
logic    cmp_lo_lt_q, cmp_lo_eq_q;

assign cmp_mag_lt_w  = cmp_hi_lt_q | (cmp_hi_eq_q & cmp_lo_lt_q);
assign cmp_mag_gt_w  = (~cmp_hi_lt_q & ~cmp_hi_eq_q) | (cmp_hi_eq_q & ~cmp_lo_lt_q & ~cmp_lo_eq_q);
assign cmp_eq_bits_w = (a_q[63] == b_q[63]) & cmp_hi_eq_q & cmp_lo_eq_q;

wire signed [13:0] a_e = $signed({3'b000, ka_q.ez ? 11'd1 : a_q[62:52]}) - 14'sd1075;
wire signed [13:0] b_e = $signed({3'b000, kb_q.ez ? 11'd1 : b_q[62:52]}) - 14'sd1075;
wire signed [13:0] c_e = $signed({3'b000, kc_q.ez ? 11'd1 : c_q[62:52]}) - 14'sd1075;

// Unified working state (mantissas share a_q[51:0], b_q[51:0], c_q[51:0] directly)
logic               sgl_q, int_q, div_q, rsq_q, neg_q, algn_only_q;
logic [1:0]         rn_q;
logic [2:0]         pre_mask_q;
logic [1:0]         pre_sel_q;
logic               mx_hi_q, my_hi_q, mz_hi_q;
wire  [52:0]        mx = {mx_hi_q, a_q[51:0]};
wire  [52:0]        mz = {mz_hi_q, b_q[51:0]};
wire  [52:0]        my = {my_hi_q, c_q[51:0]};
logic signed [13:0] ex, ey, ez;
logic               s_p, s_z;
logic               p_zero, z_zero;
logic signed [13:0] e_win;
logic [7:0]         sr;
logic               zst;

// 162-bit bidirectional radix-{16,4,1} step shifter with fanout-capped registered controls
logic [161:0]               sh_q;
(* maxfan = 42 *) sh_mode_t sh_mode_q;
(* maxfan = 42 *) logic     sh_dir_q;
logic                       sh_st_q;
logic [7:0]                 sh_cnt;
logic                       shr_done1_q;
logic [3:0]                 norm_cnt_q;
logic                       norm_last_q;
(* maxfan = 42 *) logic     shr_ge16_q;
(* maxfan = 42 *) logic     shr_ge4_q;
logic                       shr_nz_q;
(* maxfan = 42 *) logic     shl_z16_q;
(* maxfan = 42 *) logic     shl_z4_q;
logic                       shl_msb_q;

// Isolated d_quo mode control FFs
dq_mode_t     dq_mode_q;
logic         dq_div_init_q;

// Pre-decoded special result state (S_OPND -> S_SPEC1 -> S_SPEC2 -> S_PACK)
(* syn_encoding = "user", maxfan = 16 *) logic [1:0] ksel_q;
logic        bsgn_q;
sp_kind_t    sp_kind_q;
logic        sp_sign_q;
logic [63:0] fin_result;
fcls_t       fin_fcls_q;
logic [11:0] fin_set12;
logic        fin_fr;
logic        fin_fi;
logic        fin_fprf_we;
logic        fin_compare;
logic        fin_simple;
logic [3:0]  fin_cmp_cr;

// Simple ops, compare, and special-case classification (evaluated in S_OPND from FFs)
wire cmp_un = ka_q.nan | kb_q.nan;
wire cmp_bz = ka_q.zero & kb_q.zero;
wire cmp_lt = ~cmp_un & ~cmp_bz & ((ka_q.s & ~kb_q.s) |
              (~ka_q.s & ~kb_q.s & cmp_mag_lt_w) |
              (ka_q.s & kb_q.s & cmp_mag_gt_w));
wire cmp_eq = ~cmp_un & (cmp_bz | cmp_eq_bits_w);
wire cmp_gt = ~cmp_un & ~cmp_lt & ~cmp_eq;
wire [3:0] cmp_cc = {cmp_lt, cmp_gt, cmp_eq, cmp_un};

logic [31:0] cmp_set;
always_comb begin
	logic cmp_snan;
	cmp_set = 32'd0;
	cmp_snan = ka_q.snan | kb_q.snan;
	cmp_set[B_VXSNAN] = cmp_snan;
	if (fpu_op_t'(ctl_op_q) == FPU_CMPO)
		cmp_set[B_VXVC] = cmp_snan ? ~fpscr_q[B_VE] : cmp_un;
end

wire q_sb_eff   = kb_q.s ^ od_q.sub;
wire q_s_prod   = ka_q.s ^ kc_q.s;
wire q_rn_down  = (fpscr_q[1:0] == 2'b11);
wire q_imz      = (ka_q.inf & kc_q.zero) | (ka_q.zero & kc_q.inf);
wire q_nan_any  = (od_q.use_a & ka_q.nan)  | (od_q.use_b & kb_q.nan)  | (od_q.use_c & kc_q.nan);
wire q_snan_any = (od_q.use_a & ka_q.snan) | (od_q.use_b & kb_q.snan) | (od_q.use_c & kc_q.snan);

// Fast 2-LUT special-path trigger (pre-decoded Inf/NaN/simple in sp_early_q + zero terms)
wire sp_zero_hit_w =
	(od_q.algn_only ? (od_q.use_a ? (ka_q.zero & kb_q.zero) : kb_q.zero) : 1'b0) |
	(od_q.mul_only  ? (ka_q.zero | kc_q.zero) : 1'b0) |
	(od_q.div       ? ((od_q.use_a & ka_q.zero) | kb_q.zero) : 1'b0) |
	(od_q.rsq       ? kb_q.zero : 1'b0) |
	((od_q.use_c & od_q.use_b) ? ((ka_q.zero | kc_q.zero) & kb_q.zero) : 1'b0);

wire sp_valid_fast_w = sp_early_q | sp_zero_hit_w;

// Scalar 2-bit operand selector & sign override for S_SPEC1 (2-LUT decode from od_q/ka_q/kb_q!)
wire [1:0] ksel_w = od_q.simple ? ((od_q.sel & ~ka_q.nan & (ka_q.zero | ~ka_q.s)) ? 2'd2 : 2'd1)
                                : ((od_q.use_a & ka_q.nan) ? 2'd0 : (od_q.use_b & kb_q.nan) ? 2'd1 : 2'd2);

logic bsgn_w;
always_comb begin
	bsgn_w = b_q[63];
	if (od_q.simple) begin
		case (fpu_op_t'(ctl_op_q))
			FPU_NEG:  bsgn_w = ~b_q[63];
			FPU_ABS:  bsgn_w = 1'b0;
			FPU_NABS: bsgn_w = 1'b1;
			default: ;
		endcase
	end
end

sp_kind_t    sp_kind_w;
logic        sp_sign_w;
logic [31:0] sp_set_w;
logic        sp_fprf_we_w;

always_comb begin
	logic is_nan;
	sp_kind_w    = SP_KEEP_K;
	sp_sign_w    = 1'b0;
	sp_set_w     = 32'd0;
	sp_fprf_we_w = 1'b1;
	is_nan       = 1'b0;

	case (fpu_op_t'(ctl_op_q))
	FPU_ADD, FPU_SUB: begin
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (ka_q.inf & kb_q.inf) begin
			if (ka_q.s != q_sb_eff) begin sp_set_w[B_VXISI] = 1'b1; sp_kind_w = SP_QNAN; is_nan = 1'b1; end
			else begin sp_kind_w = SP_INF; sp_sign_w = ka_q.s; end
		end
		else if (ka_q.inf) begin sp_kind_w = SP_INF; sp_sign_w = ka_q.s; end
		else if (kb_q.inf) begin sp_kind_w = SP_INF; sp_sign_w = q_sb_eff; end
		else begin sp_kind_w = SP_ZERO; sp_sign_w = (ka_q.s == q_sb_eff) ? ka_q.s : q_rn_down; end
	end
	FPU_MUL: begin
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (q_imz) begin sp_set_w[B_VXIMZ] = 1'b1; sp_kind_w = SP_QNAN; is_nan = 1'b1; end
		else if (ka_q.inf | kc_q.inf) begin sp_kind_w = SP_INF; sp_sign_w = q_s_prod; end
		else begin sp_kind_w = SP_ZERO; sp_sign_w = q_s_prod; end
	end
	FPU_MADD, FPU_MSUB, FPU_NMADD, FPU_NMSUB: begin
		if (q_imz) sp_set_w[B_VXIMZ] = 1'b1;
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (q_imz) begin sp_kind_w = SP_QNAN; is_nan = 1'b1; end
		else if (ka_q.inf | kc_q.inf) begin
			if (kb_q.inf & (q_sb_eff != q_s_prod)) begin sp_set_w[B_VXISI] = 1'b1; sp_kind_w = SP_QNAN; is_nan = 1'b1; end
			else begin sp_kind_w = SP_INF; sp_sign_w = q_s_prod; end
		end
		else if (kb_q.inf) begin sp_kind_w = SP_INF; sp_sign_w = q_sb_eff; end
		else begin sp_kind_w = SP_ZERO; sp_sign_w = (q_s_prod == q_sb_eff) ? q_s_prod : q_rn_down; end
	end
	FPU_DIV: begin
		sp_sign_w = ka_q.s ^ kb_q.s;
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (ka_q.inf & kb_q.inf) begin sp_set_w[B_VXIDI] = 1'b1; sp_kind_w = SP_QNAN; sp_sign_w = 1'b0; is_nan = 1'b1; end
		else if (ka_q.zero & kb_q.zero) begin sp_set_w[B_VXZDZ] = 1'b1; sp_kind_w = SP_QNAN; sp_sign_w = 1'b0; is_nan = 1'b1; end
		else if (ka_q.inf) begin sp_kind_w = SP_INF; end
		else if (kb_q.inf) begin sp_kind_w = SP_ZERO; end
		else if (kb_q.zero) begin sp_set_w[B_ZX] = 1'b1; sp_kind_w = SP_INF; end
		else begin sp_kind_w = SP_ZERO; end
	end
	FPU_RES: begin
		sp_sign_w = kb_q.s;
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (kb_q.inf) begin sp_kind_w = SP_ZERO; end
		else begin sp_set_w[B_ZX] = 1'b1; sp_kind_w = SP_INF; end
	end
	FPU_RSP: begin
		sp_sign_w = kb_q.s;
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (kb_q.inf) begin sp_kind_w = SP_INF; end
		else begin sp_kind_w = SP_ZERO; end
	end
	FPU_CTIW, FPU_CTIWZ: begin
		sp_fprf_we_w = 1'b0;
		if (q_nan_any) begin sp_set_w[B_VXCVI] = 1'b1; sp_kind_w = SP_CTIW_80; end
		else if (kb_q.inf) begin
			sp_set_w[B_VXCVI] = 1'b1;
			sp_kind_w = kb_q.s ? SP_CTIW_80 : SP_CTIW_7F;
		end
		else begin sp_kind_w = SP_CTIW_Z; sp_sign_w = kb_q.s; end
	end
	FPU_RSQRTE: begin
		if (q_nan_any) begin sp_kind_w = SP_QUIET_K; is_nan = 1'b1; end
		else if (kb_q.zero) begin sp_set_w[B_ZX] = 1'b1; sp_kind_w = SP_INF; sp_sign_w = kb_q.s; end
		else if (kb_q.s) begin sp_set_w[B_VXSQRT] = 1'b1; sp_kind_w = SP_QNAN; is_nan = 1'b1; end
		else begin sp_kind_w = SP_ZERO; sp_sign_w = 1'b0; end
	end
	default: ;
	endcase

	if (~od_q.simple & q_snan_any) sp_set_w[B_VXSNAN] = 1'b1;
	if (~od_q.simple & od_q.neg & ~is_nan) sp_sign_w = ~sp_sign_w;
end

wire [2:0] pre_need_w    = {od_q.use_c & kc_q.den, od_q.use_b & kb_q.den, od_q.use_a & ka_q.den};
wire [1:0] pre_next_sel  = pre_mask_q[0] ? 2'd0 : pre_mask_q[1] ? 2'd1 : 2'd2;

// 4 dedicated Cyclone V 27x27 unsigned DSP blocks (reset-free, pure-FF mx/my inputs)
logic [53:0] pp_ll;
logic [52:0] pp_lh;
logic [52:0] pp_hl;
logic [51:0] pp_hh;
always_ff @(posedge clk) begin
	pp_ll <= mx[26:0]  * my[26:0];
	pp_lh <= mx[26:0]  * my[52:27];
	pp_hl <= mx[52:27] * my[26:0];
	pp_hh <= mx[52:27] * my[52:27];
end

logic [53:0]  pp_mid_q;
logic [105:0] p_sum_q;
wire [78:0]   p_sum_hi = p_sum_q[105:27] + {25'd0, pp_mid_q};

// Shared pipelined alignment distance ((ex-52) - (ez-108) == ex - ez + 56!)
logic signed [13:0] e_prod_q, ez_m108_q;
wire signed [13:0]  m_dist = e_prod_q - ez_m108_q;
wire                m_pin  = p_zero | (~z_zero & m_dist[13]);
wire                m_big  = ~m_dist[13] & (m_dist > 14'sd163);

// Single-step radix-4 restoring divider (2 quotient bits/cycle)
logic [52:0] d_rem;
logic [54:0] d_three;
logic [56:0] d_quo;
logic [4:0]  d_cnt;
logic        d_rem_hi_nz_q, d_rem_lo_nz_q;

wire [53:0] div0_sub_w = {1'b0, mx} - {1'b0, mz};
wire [55:0] d_r4 = {1'b0, d_rem, 2'b00};
wire [55:0] d_t1 = d_r4 - {3'd0, mz};
wire [55:0] d_t2 = {({1'b0, d_rem, 1'b0} - {2'd0, mz}), 1'b0};
wire [55:0] d_t3 = d_r4 - {1'b0, d_three};

wire [1:0]  d_digit = {~d_t2[55], ~d_t2[55] ? ~d_t3[55] : ~d_t1[55]};
wire [52:0] d_hi_w  = d_t3[55] ? d_t2[52:0] : d_t3[52:0];
wire [52:0] d_lo_w  = d_t1[55] ? d_r4[52:0] : d_t1[52:0];
wire [52:0] d_next  = d_t2[55] ? d_lo_w : d_hi_w;

always_ff @(posedge clk) begin
	if ((state == S_DIV1) | (state == S_DIV)) begin
		if (state == S_DIV1)
			d_rem <= pp_mid_q[52:0];
		else
			d_rem <= d_next;
	end
end

always_ff @(posedge clk) begin
	if (dq_mode_q != DQ_NONE) begin
		case (dq_mode_q)
			DQ_PRE: begin
				case (pre_next_sel)
					2'd0:    d_quo <= {mx, 4'd0};
					2'd1:    d_quo <= {mz, 4'd0};
					default: d_quo <= {my, 4'd0};
				endcase
			end
			DQ_MUL:  d_quo <= z_zero ? 57'd0 : {1'b0, mz, 3'd0};
			default: d_quo <= dq_div_init_q ? {56'd0, ~pp_mid_q[53]} : {d_quo[54:0], d_digit};
		endcase
	end
end

// Reciprocal square root estimate
wire signed [13:0] rsq_top  = ez + 14'sd52;
wire signed [13:0] rsq_half = rsq_top >>> 1;
wire signed [13:0] rsq_exp  = -rsq_half - 14'sd1;
wire [10:0]        rsq_bexp = rsq_exp[10:0] + 11'd1023;

// Pure-FF 54-bit shift-in-place carry-chain adder across S_ADD1..S_ADD3 (0 mux LUTs before carry chain!)
wire  eff_sub = s_p ^ s_z;
logic as_cb_q;
logic zp_pass_q;
(* dont_merge *) logic [1:0] inv_rhs_q;

wire [53:0] add_rhs_w = {sh_q[53:27] ^ {27{inv_rhs_q[1]}}, sh_q[26:0] ^ {27{inv_rhs_q[0]}}};
wire [54:0] add_sum_w = {1'b0, p_sum_q[53:0]} + {1'b0, add_rhs_w} + {54'd0, as_cb_q};

// Isolated radix-{16,4,1} bidirectional step shifter (pure-FF LAB ena & fanout-capped select FFs)
wire signed [13:0] shl_step_e   = shl_z16_q ? 14'sd16 : shl_z4_q ? 14'sd4 : 14'sd1;
wire [15:0]        shl_look16_w = shl_z16_q ? sh_q[145:130] : shl_z4_q ? sh_q[157:142] : sh_q[160:145];
wire [7:0]         shr_step_c   = shr_ge16_q ? 8'd16 : shr_ge4_q ? 8'd4 : 8'd1;
wire               shr_step_s   = shr_ge16_q ? (|sh_q[15:0]) : shr_ge4_q ? (|sh_q[3:0]) : sh_q[0];
wire [7:0]         sh_next_cnt  = sh_cnt - shr_step_c;
wire [7:0]         mul3_cnt_w   = z_zero ? 8'd0 : sr;

wire sh_we = (sh_mode_q == SH_HI) | (sh_mode_q == SH_ADD) |
             ((sh_mode_q == SH_STEP) & (sh_dir_q ? shr_nz_q : ~shl_msb_q));

logic [161:0] sh_next_w;
always_comb begin
	if (sh_mode_q == SH_HI) begin
		sh_next_w = {d_quo, 105'd0};
	end
	else if (sh_mode_q == SH_ADD) begin
		sh_next_w = {add_sum_w[53:0], sh_q[161:54]};
	end
	else if (sh_dir_q) begin
		sh_next_w = shr_ge16_q ? {16'd0, sh_q[161:16]} :
		            shr_ge4_q  ? { 4'd0, sh_q[161:4]}  :
		                         { 1'd0, sh_q[161:1]};
	end
	else begin
		sh_next_w = shl_z16_q  ? {sh_q[145:0], 16'd0} :
		            shl_z4_q   ? {sh_q[157:0],  4'd0} :
		                         {sh_q[160:0],  1'd0};
	end
end

always_ff @(posedge clk) begin
	if (sh_we)
		sh_q <= sh_next_w;
end

// Post-normalizer 2-stage exponent/sticky decode (S_NORM_E1 -> S_NORM_E2 -> S_SHIFT)
logic               r_sign;
logic               r_sticky;
logic               rzero_q;
logic signed [13:0] top0_q;
logic signed [13:0] top_q;
logic               tiny_q;
logic               den_q;
(* maxfan = 16 *) logic [4:0] tc_q;
logic [4:0]         n2_und5_q;
logic               n2_tcap_q;
logic [6:0]         n2_ip_q;
logic [6:0]         n2_ls_q;
logic               n2_lcap_q;
logic               n2_l0_z_q;
logic               n2_iltm2_q;

wire               r_sticky_w = div_q ? (d_rem_hi_nz_q | d_rem_lo_nz_q) : r_sticky;
wire signed [13:0] emin       = sgl_q ? -14'sd126 : -14'sd1022;
wire               ue         = fpscr_q[B_UE];
wire               oe         = fpscr_q[B_OE];
wire               n2_tiny0   = (top0_q < emin);
wire signed [13:0] n2_top0_u  = top0_q + (sgl_q ? 14'sd192 : 14'sd1536);
wire signed [13:0] n2_und0    = emin - top0_q;
wire [6:0]         n2_ip0     = 7'd63 - top0_q[6:0];
wire [6:0]         n2_ls0     = (sgl_q ? 7'd42 : 7'd13) - top0_q[6:0];
wire               n2_lcap0   = sgl_q ? (top0_q < -14'sd151) : (top0_q < -14'sd1076);
wire               n2_tcap0   = sgl_q ? (top0_q < -14'sd150) : (top0_q < -14'sd1046);

// Resolved in S_NORM_E2 when n2_l0_z_q == 0 (lv=2!)
wire [6:0] n2_l0_e2_w = int_q ? (n2_iltm2_q ? 7'd65 : n2_ip_q)
                      : den_q ? (n2_lcap_q  ? 7'd65 : n2_ls_q)
                      : (sgl_q ? 7'd40 : 7'd11);

wire st_lo48 = |sh_q[47:0];
wire st_hi49 = |sh_q[96:48];
wire st_w0   = st_lo48 | st_hi49 | sh_q[97];

// Split 3-stage round & pack (S_RND1 -> S_RND2 -> S_RND3 -> S_PACK -> S_DONE)
logic [63:0] k_q;
logic        kr_hi_q;
wire  [64:0] kr_q = {kr_hi_q, k_q};
logic        rb_q;
logic        sk_a_q;
logic        sk_b_q;
logic        up_q;
logic        inexact_q;

// Fast 6-LUT special result formatter (S_SPEC2: fin_result + sp_kind_q -> fin_result, fanout=1!)
logic [63:0] sp_pack_w;
fcls_t       sp_fcls_w;
always_comb begin
	case (sp_kind_q)
		SP_KEEP_K:  begin sp_pack_w = fin_result;                         sp_fcls_w = FCLS_NORM; end
		SP_QUIET_K: begin sp_pack_w = {fin_result[63:52], 1'b1, fin_result[50:29], sgl_q ? 29'd0 : fin_result[28:0]}; sp_fcls_w = FCLS_NAN; end
		SP_QNAN:    begin sp_pack_w = 64'h7FF8000000000000;               sp_fcls_w = FCLS_NAN;  end
		SP_INF:     begin sp_pack_w = {sp_sign_q, 11'h7FF, 52'd0};        sp_fcls_w = FCLS_INF;  end
		SP_ZERO:    begin sp_pack_w = {sp_sign_q, 63'd0};                 sp_fcls_w = FCLS_ZERO; end
		SP_CTIW_80: begin sp_pack_w = 64'hFFF8000080000000;               sp_fcls_w = FCLS_NAN;  end
		SP_CTIW_7F: begin sp_pack_w = 64'hFFF800007FFFFFFF;               sp_fcls_w = FCLS_NAN;  end
		default:    begin sp_pack_w = {31'h7FFC0000, sp_sign_q, 32'd0};   sp_fcls_w = FCLS_NAN;  end
	endcase
end

wire sk_w        = sk_a_q | sk_b_q;
wire rnd_inexact = rb_q | sk_w;
logic rnd_up;
always_comb begin
	case (rn_q)
		2'b00:   rnd_up = rb_q & (sk_w | k_q[0]);
		2'b01:   rnd_up = 1'b0;
		2'b10:   rnd_up = rnd_inexact & ~r_sign;
		default: rnd_up = rnd_inexact & r_sign;
	endcase
end

wire signed [13:0] rnd1_top_w = (sgl_q & den_q) ? (-14'sd126 - $signed({9'd0, tc_q})) : top_q;

// S_RND2 stage outputs -> registers for S_RND3 (e_prod_q holds precomputed top_q + 1!)
logic signed [13:0] r2_eres_q;
logic [51:0]        r2_frac_q;
logic               r2_is_zero_q;
logic               r2_carry_q;
logic               r2_iovf_q;

wire [24:0]        s2_snorm = kr_q[24:0] << tc_q;
wire               s2_carry = s2_snorm[24];
wire               r2_inc_w = sgl_q ? s2_carry : (~den_q & kr_q[53]);
wire               i2_iovf  = r_sign ? ((|kr_q[64:32]) | (kr_q[31] & (|kr_q[30:0]))) : (|kr_q[64:31]);
wire [31:0]        i2_ival  = i2_iovf ? (r_sign ? 32'h80000000 : 32'h7FFFFFFF) :
                              r_sign  ? (32'd0 - kr_q[31:0]) : kr_q[31:0];

// S_RND3 combinational (rnd_result has fanout=1 directly into fin_result!)
wire ni_flush  = den_q & fpscr_q[2] & ~rzero_q;
wire r3_to_inf = (rn_q == 2'b00) | ((rn_q == 2'b10) & ~r_sign) | ((rn_q == 2'b11) & r_sign);
wire r3_ovf    = ~den_q & (sgl_q ? (r2_eres_q > 14'sd127) : (r2_eres_q > 14'sd1023));
wire signed [13:0] r3_b14_n = r2_eres_q + 14'sd1023;
wire signed [13:0] r3_b14_o = r2_eres_q + (sgl_q ? 14'sd831 : -14'sd513);
wire signed [13:0] r3_b14   = (r3_ovf & oe) ? r3_b14_o : r3_b14_n;
wire [10:0]        r3_bexp  = (~sgl_q & den_q) ? {10'd0, r2_carry_q} : {r3_b14[11] ^ r3_b14[10], r3_b14[9:0]};
wire [51:0]        r3_frac  = r2_carry_q ? 52'd0 : r2_frac_q;
wire               r3_den   = sgl_q ? (den_q & (r2_eres_q < -14'sd126)) : (den_q & ~r2_carry_q);
wire               r3_emax  = (r3_bexp == 11'h7FF);
wire               r3_ezero = (r3_bexp == 11'd0);
wire               r3_fzero = r2_carry_q | (r2_frac_q == 52'd0);

logic [63:0] rnd_result;
logic [31:0] rnd_set;
logic        rnd_fr;
logic        rnd_fi;
fcls_t       rnd_fcls;

always_comb begin
	logic rnd_den;
	rnd_set  = 32'd0;
	rnd_fr   = up_q;
	rnd_fi   = inexact_q;
	rnd_den  = 1'b0;
	rnd_fcls = FCLS_NORM;

	if (int_q) begin
		rnd_result       = {31'h7FFC0000, r_sign & (r2_frac_q[31:0] == 32'd0), r2_frac_q[31:0]};
		rnd_set[B_VXCVI] = r2_iovf_q;
		rnd_fr           = up_q & ~r2_iovf_q;
		rnd_fi           = inexact_q & ~r2_iovf_q;
		rnd_set[B_XX]    = rnd_fi;
		rnd_fcls         = FCLS_NAN;
	end
	else begin
		if (rzero_q)
			rnd_result = {(fpscr_q[1:0] == 2'b11) ^ neg_q, 63'd0};
		else if (r2_is_zero_q | ni_flush)
			rnd_result = {r_sign ^ neg_q, 63'd0};
		else if (r3_ovf & ~oe) begin
			if (r3_to_inf)  rnd_result = {r_sign ^ neg_q, 11'h7FF, 52'd0};
			else if (sgl_q) rnd_result = {r_sign ^ neg_q, 63'h47EFFFFFE0000000};
			else            rnd_result = {r_sign ^ neg_q, 63'h7FEFFFFFFFFFFFFF};
		end
		else
			rnd_result = {r_sign ^ neg_q, r3_bexp, r3_frac};

		rnd_fi        = inexact_q | (r3_ovf & ~oe) | ni_flush;
		rnd_set[B_OX] = r3_ovf;
		rnd_set[B_XX] = rnd_fi;
		rnd_set[B_UX] = tiny_q & (ue | inexact_q | ni_flush);
		rnd_den       = r3_den;

		if (ni_flush) begin
			rnd_fr  = 1'b0;
			rnd_den = 1'b0;
		end
		if (rzero_q) begin
			rnd_set = 32'd0;
			rnd_fr  = 1'b0;
			rnd_fi  = 1'b0;
			rnd_den = 1'b0;
		end

		if (rzero_q | r2_is_zero_q | ni_flush)
			rnd_fcls = FCLS_ZERO;
		else if (r3_ovf & ~oe)
			rnd_fcls = r3_to_inf ? FCLS_INF : FCLS_NORM;
		else if (r3_emax & ~r3_fzero)
			rnd_fcls = FCLS_NAN;
		else if (r3_emax)
			rnd_fcls = FCLS_INF;
		else if (r3_ezero & r3_fzero)
			rnd_fcls = FCLS_ZERO;
		else if (r3_ezero | rnd_den)
			rnd_fcls = FCLS_DEN;
		else
			rnd_fcls = FCLS_NORM;
	end
end

logic [4:0] pack_fprf;
always_comb begin
	case (fin_fcls_q)
		FCLS_NAN:  pack_fprf = 5'b10001;
		FCLS_INF:  pack_fprf = fin_result[63] ? 5'b01001 : 5'b00101;
		FCLS_ZERO: pack_fprf = fin_result[63] ? 5'b10010 : 5'b00010;
		FCLS_DEN:  pack_fprf = fin_result[63] ? 5'b11000 : 5'b10100;
		default:   pack_fprf = fin_result[63] ? 5'b01000 : 5'b00100;
	endcase
end

wire [31:0] fin_set_w     = p_unpack_set12(fin_set12);
wire        pack_vx       = |fin_set12[7:0];
wire        pack_suppress = (pack_vx & fpscr_q[B_VE]) | (fin_set12[9] & fpscr_q[B_ZE]);
wire [31:0] pack_fpscr_a  = fpscr_update(fpscr_q, fin_set_w, 1'b1,
                                         fin_fr & ~pack_suppress, fin_fi & ~pack_suppress,
                                         fin_fprf_we & ~pack_suppress, pack_fprf);
wire [31:0] pack_fpscr_c  = fpscr_update(fpscr_q, fin_set_w, 1'b0, 1'b0, 1'b0,
                                         1'b1, {fpscr_q[16], fin_cmp_cr});

// Shared top0_q subtractor (driven purely by 3 registered FFs: shl_z16_q, shl_z4_q, norm_last_q!)
wire signed [13:0] top0_sub_step = (shl_z16_q & norm_last_q) ? 14'sd2 : shl_step_e;
wire signed [13:0] top0_sub_w    = top0_q - top0_sub_step;

// Registered output stage (S_DONE)
logic [63:0] out_result;
logic        out_result_we;
logic [31:0] out_fpscr;
logic [3:0]  out_cr;
logic        out_fex;
logic [11:0] out_set12;
logic        out_fr;
logic        out_fi;
logic        out_fprf_we;
logic [4:0]  out_fprf;
logic        out_cmp;

always_ff @(posedge clk) begin
	case (state)
	S_IDLE: begin
		sh_mode_q <= SH_NONE;
		dq_mode_q <= DQ_NONE;
		if (req_valid) begin
			a_q          <= a;
			b_q          <= b;
			c_q          <= c;
			a_pcls_q     <= pre_cls13(a);
			b_pcls_q     <= pre_cls13(b);
			c_pcls_q     <= pre_cls13(c);
			ctl_op_q     <= ctl_op;
			ctl_single_q <= ctl_single;
			fpscr_q      <= fpscr_in;
			state        <= S_CLASS;
		end
	end

	S_CLASS: begin
		ka_q        <= ka_w;
		kb_q        <= kb_w;
		kc_q        <= kc_w;
		od_q        <= od_w;
		sp_early_q  <= od_w.simple |
		               (od_w.use_a & ka_ef_w) |
		               (od_w.use_b & kb_ef_w) |
		               (od_w.use_c & kc_ef_w) |
		               (od_w.rsq   & b_q[63]);
		cmp_hi_lt_q <= cmp_hi_sub[31];
		cmp_hi_eq_q <= (a_q[62:32] == b_q[62:32]);
		cmp_lo_lt_q <= cmp_lo_sub[32];
		cmp_lo_eq_q <= (a_q[31:0]  == b_q[31:0]);
		state       <= S_OPND;
	end

	S_OPND: begin
		sgl_q       <= od_q.sgl;
		int_q       <= od_q.isint;
		div_q       <= od_q.div;
		rsq_q       <= od_q.rsq;
		neg_q       <= od_q.neg;
		algn_only_q <= od_q.algn_only;
		rn_q        <= (fpu_op_t'(ctl_op_q) == FPU_CTIWZ) ? 2'b01 : fpscr_q[1:0];

		ksel_q      <= ksel_w;
		bsgn_q      <= bsgn_w;
		sp_kind_q   <= sp_kind_w;
		sp_sign_q   <= sp_sign_w;
		fin_fr      <= 1'b0;
		fin_fi      <= 1'b0;
		if (od_q.simple) begin
			fin_set12   <= p_pack_set12(od_q.cmp ? cmp_set : 32'd0);
			fin_fprf_we <= od_q.cmp;
			fin_simple  <= ~od_q.cmp;
			fin_compare <= od_q.cmp;
			fin_cmp_cr  <= cmp_cc;
		end
		else begin
			fin_set12   <= p_pack_set12(sp_set_w);
			fin_fprf_we <= sp_fprf_we_w;
			fin_simple  <= 1'b0;
			fin_compare <= 1'b0;
			fin_cmp_cr  <= 4'd0;
		end

		mx_hi_q <= od_q.res_only | ~ka_q.ez;
		if (od_q.res_only)
			a_q[51:0] <= 52'd0;
		ex      <= od_q.res_only ? -14'sd52 : a_e;
		my_hi_q <= ~kc_q.ez;
		ey      <= c_e;
		mz_hi_q <= ~kb_q.ez;
		ez      <= b_e;
		s_p     <= (od_q.rsp | od_q.isint | od_q.res_only) ? kb_q.s :
		           od_q.algn_only ? ka_q.s :
		           od_q.div       ? (ka_q.s ^ kb_q.s) : q_s_prod;
		s_z     <= (od_q.rsp | od_q.isint) ? kb_q.s :
		           od_q.mul_only ? q_s_prod : q_sb_eff;
		p_zero  <= (od_q.rsp | od_q.isint) ? 1'b1 :
		           od_q.algn_only ? ka_q.zero : (ka_q.zero | kc_q.zero);
		z_zero  <= od_q.mul_only ? 1'b1 : kb_q.zero;

		pre_mask_q <= pre_need_w;
		dq_mode_q  <= (pre_need_w != 3'b000) ? DQ_PRE : DQ_NONE;

		if (sp_valid_fast_w) begin
			state <= S_SPEC1;
		end
		else if (pre_need_w != 3'b000) begin
			state <= S_PRE_STG;
		end
		else if (od_q.div) begin
			state <= S_DIV0;
		end
		else if (od_q.rsq) begin
			state <= S_RSQ;
		end
		else if (od_q.algn_only) begin
			state <= S_ALGN1;
		end
		else begin
			state <= S_MUL1;
		end
	end

	S_SPEC1: begin
		dq_mode_q <= DQ_NONE;
		case (ksel_q)
			2'd0:    fin_result <= a_q;
			2'd2:    fin_result <= c_q;
			default: fin_result <= {bsgn_q, b_q[62:0]};
		endcase
		state <= S_SPEC2;
	end

	S_SPEC2: begin
		fin_result <= sp_pack_w;
		fin_fcls_q <= sp_fcls_w;
		state      <= S_PACK;
	end

	S_PRE_STG: begin
		pre_sel_q <= pre_next_sel;
		case (pre_next_sel)
			2'd0: begin top0_q <= ex; pre_mask_q[0] <= 1'b0; end
			2'd1: begin top0_q <= ez; pre_mask_q[1] <= 1'b0; end
			default: begin top0_q <= ey; pre_mask_q[2] <= 1'b0; end
		endcase
		dq_mode_q <= DQ_NONE;
		sh_mode_q <= SH_HI;
		state     <= S_PRE_LD;
	end

	S_PRE_LD: begin
		shl_msb_q   <= d_quo[56];
		shl_z4_q    <= (d_quo[56:53] == 4'd0);
		shl_z16_q   <= (d_quo[56:41] == 16'd0);
		norm_last_q <= 1'b0;
		sh_mode_q   <= SH_STEP;
		sh_dir_q    <= 1'b0;
		state       <= S_PRE;
	end

	S_PRE: begin
		if (~shl_msb_q) begin
			top0_q    <= top0_sub_w;
			shl_msb_q <= shl_look16_w[15];
			shl_z4_q  <= (shl_look16_w[15:12] == 4'd0);
			shl_z16_q <= (shl_look16_w == 16'd0);
		end
		else begin
			sh_mode_q <= SH_NONE;
			case (pre_sel_q)
				2'd0: begin mx_hi_q <= sh_q[161]; a_q[51:0] <= sh_q[160:109]; ex <= top0_q; end
				2'd1: begin mz_hi_q <= sh_q[161]; b_q[51:0] <= sh_q[160:109]; ez <= top0_q; end
				default: begin my_hi_q <= sh_q[161]; c_q[51:0] <= sh_q[160:109]; ey <= top0_q; end
			endcase
			if (pre_mask_q != 3'b000) begin
				dq_mode_q <= DQ_PRE;
				state     <= S_PRE_STG;
			end
			else begin
				state <= div_q ? S_DIV0 : rsq_q ? S_RSQ : algn_only_q ? S_ALGN1 : S_MUL1;
			end
		end
	end

	S_MUL1: begin
		e_prod_q  <= ex + ey;
		ez_m108_q <= ez - 14'sd108;
		dq_mode_q <= DQ_MUL;
		state     <= S_MUL2;
	end

	S_MUL2: begin
		pp_mid_q  <= {1'b0, pp_lh} + {1'b0, pp_hl};
		p_sum_q   <= {pp_hh, pp_ll};
		e_win     <= m_pin ? ez_m108_q : e_prod_q;
		sr        <= m_pin ? 8'd0 : m_big ? 8'd163 : m_dist[7:0];
		dq_mode_q <= DQ_NONE;
		sh_mode_q <= SH_HI;
		state     <= S_MUL3;
	end

	S_ALGN1: begin
		e_prod_q  <= ex - 14'sd52;
		ez_m108_q <= ez - 14'sd108;
		p_sum_q   <= p_zero ? 106'd0 : {1'b0, mx, 52'd0};
		pp_mid_q  <= 54'd0;
		dq_mode_q <= DQ_MUL;
		state     <= S_ALGN2;
	end

	S_ALGN2: begin
		e_win     <= m_pin ? ez_m108_q : e_prod_q;
		sr        <= m_pin ? 8'd0 : m_big ? 8'd163 : m_dist[7:0];
		dq_mode_q <= DQ_NONE;
		sh_mode_q <= SH_HI;
		state     <= S_MUL3;
	end

	S_MUL3: begin
		p_sum_q[105:27] <= p_sum_hi;
		if (mul3_cnt_w == 8'd0) begin
			zst       <= 1'b0;
			zp_pass_q <= 1'b0;
			inv_rhs_q <= {2{eff_sub}};
			as_cb_q   <= eff_sub;
			sh_mode_q <= SH_ADD;
			state     <= S_ADD1;
		end
		else begin
			sh_st_q     <= 1'b0;
			sh_cnt      <= mul3_cnt_w;
			shr_ge16_q  <= (mul3_cnt_w >= 8'd16);
			shr_ge4_q   <= (mul3_cnt_w >= 8'd4);
			shr_done1_q <= (mul3_cnt_w == 8'd16) | (mul3_cnt_w == 8'd4) | (mul3_cnt_w == 8'd1);
			shr_nz_q    <= 1'b1;
			sh_mode_q   <= SH_STEP;
			sh_dir_q    <= 1'b1;
			state       <= S_ALGN_LOOP;
		end
	end

	S_ALGN_LOOP: begin
		logic nxt_st;
		nxt_st = sh_st_q | shr_step_s;
		if (shr_done1_q) begin
			zst       <= nxt_st;
			zp_pass_q <= 1'b0;
			inv_rhs_q <= {2{eff_sub}};
			as_cb_q   <= eff_sub & ~nxt_st;
			sh_mode_q <= SH_ADD;
			state     <= S_ADD1;
		end
		else begin
			sh_st_q     <= nxt_st;
			sh_cnt      <= sh_next_cnt;
			shr_ge16_q  <= (sh_next_cnt >= 8'd16);
			shr_ge4_q   <= (sh_next_cnt >= 8'd4);
			shr_done1_q <= (sh_next_cnt == 8'd16) | (sh_next_cnt == 8'd4) | (sh_next_cnt == 8'd1);
		end
	end

	S_DIV0: begin
		pp_mid_q      <= {div0_sub_w[53], ~div0_sub_w[53] ? div0_sub_w[52:0] : mx};
		d_three       <= {2'b00, mz} + {1'b0, mz, 1'b0};
		d_cnt         <= sgl_q ? 5'd13 : 5'd27;
		dq_div_init_q <= 1'b1;
		dq_mode_q     <= DQ_DIV;
		state         <= S_DIV1;
	end

	S_DIV1: begin
		dq_div_init_q <= 1'b0;
		e_prod_q      <= (ex - ez) + (sgl_q ? 14'sd28 : 14'sd0);
		state         <= S_DIV;
	end

	S_DIV: begin
		if (d_cnt == 5'd0) begin
			dq_mode_q <= DQ_NONE;
			sh_mode_q <= SH_HI;
			state     <= S_DIV_END;
		end
		else begin
			d_cnt <= d_cnt - 5'd1;
		end
	end

	S_DIV_END: begin
		r_sign        <= s_p;
		d_rem_hi_nz_q <= (|d_rem[52:26]);
		d_rem_lo_nz_q <= (|d_rem[25:0]);
		top0_q        <= e_prod_q;
		norm_cnt_q    <= 4'd0;
		norm_last_q   <= 1'b0;
		shl_msb_q     <= d_quo[56];
		shl_z4_q      <= (d_quo[56:53] == 4'd0);
		shl_z16_q     <= (d_quo[56:41] == 16'd0);
		sh_mode_q     <= SH_STEP;
		sh_dir_q      <= 1'b0;
		state         <= S_NORM;
	end

	S_RSQ: begin
		fin_result  <= {1'b0, rsq_bexp, rsqrte_table({rsq_top[0], mz[51:48]}), 45'd0};
		fin_fcls_q  <= FCLS_NORM;
		fin_set12   <= 12'd0;
		fin_fr      <= 1'b0;
		fin_fi      <= 1'b0;
		fin_fprf_we <= 1'b1;
		fin_compare <= 1'b0;
		fin_simple  <= 1'b0;
		state       <= S_PACK;
	end

	S_ADD1: begin
		as_cb_q <= add_sum_w[54];
		p_sum_q <= {54'd0, p_sum_q[105:54]};
		state   <= S_ADD2;
	end

	S_ADD2: begin
		as_cb_q  <= add_sum_w[54];
		p_sum_q  <= 106'd0;
		top0_q   <= e_win + 14'sd161;
		r_sticky <= zst;
		state    <= S_ADD3;
	end

	S_ADD3: begin
		if (~zp_pass_q & eff_sub & ~add_sum_w[54]) begin
			zp_pass_q <= 1'b1;
			inv_rhs_q <= 2'b11;
			as_cb_q   <= 1'b1;
			sh_mode_q <= SH_ADD;
			state     <= S_ADD1;
		end
		else begin
			r_sign    <= zp_pass_q ? s_z : s_p;
			sh_mode_q <= SH_NONE;
			state     <= S_NORM_INIT;
		end
	end

	S_NORM_INIT: begin
		shl_msb_q   <= sh_q[161];
		shl_z4_q    <= (sh_q[161:158] == 4'd0);
		shl_z16_q   <= (sh_q[161:146] == 16'd0);
		norm_cnt_q  <= 4'd0;
		norm_last_q <= 1'b0;
		sh_mode_q   <= SH_STEP;
		sh_dir_q    <= 1'b0;
		state       <= S_NORM;
	end

	S_NORM: begin
		if (shl_z16_q) begin
			top0_q    <= top0_sub_w;
			shl_msb_q <= shl_look16_w[15];
			shl_z4_q  <= (shl_look16_w[15:12] == 4'd0);
			shl_z16_q <= (shl_look16_w == 16'd0);
			if (norm_last_q) begin
				rzero_q   <= ~r_sticky_w;
				sh_mode_q <= SH_NONE;
				state     <= S_NORM_E1;
			end
			else begin
				norm_cnt_q  <= norm_cnt_q + 4'd1;
				norm_last_q <= (norm_cnt_q == 4'd9);
			end
		end
		else if (~shl_msb_q) begin
			top0_q    <= top0_sub_w;
			shl_msb_q <= shl_look16_w[15];
			shl_z4_q  <= (shl_look16_w[15:12] == 4'd0);
			shl_z16_q <= (shl_look16_w == 16'd0);
		end
		else begin
			rzero_q   <= 1'b0;
			sh_mode_q <= SH_NONE;
			state     <= S_NORM_E1;
		end
	end

	S_NORM_E1: begin
		r_sticky   <= r_sticky_w;
		tiny_q     <= ~int_q & n2_tiny0;
		den_q      <= ~int_q & n2_tiny0 & ~ue;
		top_q      <= (~int_q & n2_tiny0 & ue) ? n2_top0_u : top0_q;
		n2_und5_q  <= n2_und0[4:0];
		n2_tcap_q  <= n2_tcap0;
		n2_ip_q    <= n2_ip0;
		n2_ls_q    <= n2_ls0;
		n2_lcap_q  <= n2_lcap0;
		n2_l0_z_q  <= int_q & (top0_q >= 14'sd63);
		n2_iltm2_q <= (top0_q < -14'sd2);
		state      <= S_NORM_E2;
	end

	S_NORM_E2: begin
		tc_q <= den_q ? (n2_tcap_q ? 5'd24 : n2_und5_q) : 5'd0;
		if (n2_l0_z_q) begin
			k_q    <= sh_q[161:98];
			rb_q   <= 1'b0;
			sk_a_q <= r_sticky | st_lo48;
			sk_b_q <= st_hi49 | sh_q[97];
			state  <= S_RND1;
		end
		else begin
			sh_st_q    <= r_sticky | st_w0;
			sh_cnt     <= {1'b0, n2_l0_e2_w};
			shr_ge16_q <= (n2_l0_e2_w >= 7'd16);
			shr_ge4_q  <= (n2_l0_e2_w >= 7'd4);
			shr_nz_q   <= 1'b1;
			sh_mode_q  <= SH_STEP;
			sh_dir_q   <= 1'b1;
			state      <= S_SHIFT;
		end
	end

	S_SHIFT: begin
		if (shr_nz_q) begin
			sh_st_q    <= sh_st_q | shr_step_s;
			sh_cnt     <= sh_next_cnt;
			shr_ge16_q <= (sh_next_cnt >= 8'd16);
			shr_ge4_q  <= (sh_next_cnt >= 8'd4);
			shr_nz_q   <= (sh_next_cnt != 8'd0);
		end
		else begin
			k_q       <= sh_q[161:98];
			rb_q      <= sh_q[97];
			sk_a_q    <= sh_st_q | st_lo48;
			sk_b_q    <= st_hi49;
			sh_mode_q <= SH_NONE;
			state     <= S_RND1;
		end
	end

	S_RND1: begin
		{kr_hi_q, k_q} <= {1'b0, k_q} + {64'd0, rnd_up};
		up_q           <= rnd_up;
		inexact_q      <= rnd_inexact;
		top_q          <= rnd1_top_w;
		e_prod_q       <= rnd1_top_w + 14'sd1;
		state          <= S_RND2;
	end

	S_RND2: begin
		r2_iovf_q <= i2_iovf;
		r2_eres_q <= r2_inc_w ? e_prod_q : top_q;
		if (int_q) begin
			r2_frac_q[31:0] <= i2_ival;
		end
		else if (sgl_q) begin
			r2_frac_q    <= {s2_snorm[22:0], 29'd0};
			r2_is_zero_q <= (kr_q[24:0] == 25'd0);
			r2_carry_q   <= s2_carry;
		end
		else begin
			r2_frac_q    <= kr_q[51:0];
			r2_is_zero_q <= den_q & (kr_q[52:0] == 53'd0);
			r2_carry_q   <= den_q ? kr_q[52] : kr_q[53];
		end
		state <= S_RND3;
	end

	S_RND3: begin
		fin_result  <= rnd_result;
		fin_fcls_q  <= rnd_fcls;
		fin_set12   <= p_pack_set12(rnd_set);
		fin_fr      <= rnd_fr;
		fin_fi      <= rnd_fi;
		fin_fprf_we <= ~int_q;
		fin_compare <= 1'b0;
		fin_simple  <= 1'b0;
		state       <= S_PACK;
	end

	S_PACK: begin
		out_result <= fin_result;
		if (fin_simple) begin
			out_result_we <= 1'b1;
			out_fpscr     <= fpscr_q;
			out_cr        <= fpscr_q[31:28];
			out_fex       <= fpscr_q[30];
			out_set12     <= 12'd0;
			out_fr        <= 1'b0;
			out_fi        <= 1'b0;
			out_fprf_we   <= 1'b0;
			out_fprf      <= 5'd0;
			out_cmp       <= 1'b0;
		end
		else if (fin_compare) begin
			out_result_we <= 1'b1;
			out_fpscr     <= pack_fpscr_c;
			out_cr        <= fin_cmp_cr;
			out_fex       <= pack_fpscr_c[30];
			out_set12     <= fin_set12;
			out_fr        <= 1'b0;
			out_fi        <= 1'b0;
			out_fprf_we   <= 1'b1;
			out_fprf      <= {1'b0, fin_cmp_cr};
			out_cmp       <= 1'b1;
		end
		else begin
			out_result_we <= ~pack_suppress;
			out_fpscr     <= pack_fpscr_a;
			out_cr        <= pack_fpscr_a[31:28];
			out_fex       <= pack_fpscr_a[30];
			out_set12     <= fin_set12;
			out_fr        <= fin_fr & ~pack_suppress;
			out_fi        <= fin_fi & ~pack_suppress;
			out_fprf_we   <= fin_fprf_we & ~pack_suppress;
			out_fprf      <= pack_fprf;
			out_cmp       <= 1'b0;
		end
		state <= S_DONE;
	end

	S_DONE: begin
		if (resp_ready)
			state <= S_IDLE;
	end
	endcase

	if (reset | flush) begin
		state       <= S_IDLE;
		sh_mode_q   <= SH_NONE;
		dq_mode_q   <= DQ_NONE;
		fin_compare <= 1'b0;
		fin_simple  <= 1'b0;
	end
end

assign req_ready   = (state == S_IDLE);
assign resp_valid  = (state == S_DONE);
assign result      = out_result;
assign result_we   = out_result_we;
assign fpscr_out   = out_fpscr;
assign cr_out      = out_cr;
assign fex         = out_fex;
assign set_out     = p_unpack_set12(out_set12);
assign fr_out      = out_fr;
assign fi_out      = out_fi;
assign fprf_we_out = out_fprf_we;
assign fprf_out    = out_fprf;
assign cmp_out     = out_cmp;

endmodule


module ppc604_fpu_wrap
(
	input  logic        clk,
	input  logic        reset,
	input  logic        flush,

	// Direct / queued FPU arithmetic & compare request port (EX -> FPU)
	input  logic        req_valid,
	output logic        req_ready,
	input  logic        req_cq_push,
	input  logic [31:0] req_pc,
	input  logic [31:0] req_insn,
	input  logic [4:0]  req_frd,
	input  logic        req_frd_wr,
	input  logic        req_fpscr_wr,
	input  logic        req_cr_wr,
	input  logic [2:0]  req_cr_fld,
	input  logic [4:0]  ctl_op,
	input  logic        ctl_single,
	input  logic        ctl_rc,
	input  logic [63:0] a,
	input  logic [63:0] b,
	input  logic [63:0] c,
	input  logic [31:0] fpscr_in,

	// Direct (non-queued) registered response port
	output logic        resp_valid,
	input  logic        resp_ready,
	output logic [63:0] result,
	output logic        result_we,
	output logic [31:0] fpscr_out,
	output logic [3:0]  cr_out,
	output logic        fex,
	output logic [31:0] set_out,
	output logic        fr_out,
	output logic        fi_out,
	output logic        fprf_we_out,
	output logic [4:0]  fprf_out,
	output logic        cmp_out,

	// In-order FP Completion Queue commit port (CQ -> WB)
	input  logic [31:0] arch_fpscr_in,
	input  logic        cq_pop_ready,
	output logic        cq_pop_valid,
	output logic [31:0] cq_pop_pc,
	output logic [31:0] cq_pop_insn,
	output logic [4:0]  cq_pop_frd,
	output logic        cq_pop_frd_we,
	output logic        cq_pop_fpscr_wr,
	output logic        cq_pop_cr_wr,
	output logic [2:0]  cq_pop_cr_fld,
	output logic [63:0] cq_pop_result,
	output logic [31:0] cq_pop_fpscr_out,
	output logic [3:0]  cq_pop_cr_out,
	output logic        cq_pop_fex,
	output logic [31:0] cq_fpr_busy,
	output logic [3:0]  cq_count,
	output logic        cq_full,
	output logic        cq_empty,

	// Registered FPSCR direct-manipulation port (mtfsf/mtfsfi/mtfsb0/mtfsb1/mcrfs)
	input  logic        fsys_valid,
	input  logic [4:0]  fsys_op,
	input  logic [31:0] fsys_insn,
	input  logic [31:0] fsys_fpscr_in,
	input  logic [31:0] fsys_frb_lo,
	output logic        fsys_resp_valid,
	output logic [31:0] fsys_fpscr_out,
	output logic [3:0]  fsys_cr_out,
	output logic        fsys_fex_out,

	// Registered D2 -> WB lfs single-to-double denormal converter
	input  logic        lfs_valid_i,
	input  logic [31:0] lfs_word_i,
	output logic        lfs_valid_o,
	output logic [63:0] lfs_double_o,
	output logic [6:0]  lfs_cls_o,
	output logic        lfs_is_den_o,

	// Registered stfs double-to-single converter
	input  logic        stfs_valid_i,
	input  logic [63:0] stfs_double_i,
	output logic        stfs_valid_o,
	output logic [31:0] stfs_word_o
);

import DSPPC604_pkg::*;

// Pack/unpack the 12 sticky FPSCR exception bits (p[7:0] maps 1:1 to VX_ALL = 0x01F80700)
function automatic logic [11:0] pack_set12(input logic [31:0] s);
	pack_set12 = {s[28:19], s[9:8]};
endfunction

function automatic logic [31:0] unpack_set12(input logic [11:0] p);
	unpack_set12 = {3'd0, p[11:2], 9'd0, p[1:0], 8'd0};
endfunction

// ---- Sequential DSP FPU core ----
logic        pipe_req_ready;
logic        pipe_resp_valid;
logic        pipe_resp_ready;
logic [63:0] pipe_result;
logic        pipe_result_we;
logic [31:0] pipe_fpscr_out;
logic [3:0]  pipe_cr_out;
logic        pipe_fex;
logic [31:0] pipe_set_out;
logic        pipe_fr_out;
logic        pipe_fi_out;
logic        pipe_fprf_we_out;
logic [4:0]  pipe_fprf_out;
logic        pipe_cmp_out;
wire  [3:0]  _unused_pipe_cr = pipe_cr_out;

// 1-op in-flight tag + request metadata + 2-entry completed-result FIFO
// (+ 1 registered cq_pop_* stage = 4 buffered in-order CQ ops)
logic        inflight_v;
logic        inflight_cq;
logic [31:0] im_pc;
logic [31:0] im_insn;
logic [4:0]  im_frd;
logic        im_frd_wr;
logic        im_fpscr_wr;
logic        im_cr_wr;
logic [2:0]  im_cr_fld;

typedef struct packed {
	logic [31:0] pc;
	logic [31:0] insn;
	logic [4:0]  frd;
	logic        frd_wr;
	logic        fpscr_wr;
	logic        cr_wr;
	logic [2:0]  cr_fld;
	logic [63:0] value;
	logic        we;
	logic [11:0] set12;
	logic        has_vx;
	logic        fr;
	logic        fi;
	logic        fprf_we;
	logic [4:0]  fprf;
	logic        is_cmp;
} cq_entry_t;

(* ramstyle = "logic" *) cq_entry_t [1:0] cq;
logic [1:0]             cq_valid_v;
(* maxfan = 24 *) logic cq_head;
logic                   cq_tail;
logic [1:0]             cq_r_cnt;

wire inflight_is_cq = inflight_v & inflight_cq;
assign cq_count = {2'd0, cq_r_cnt} + {3'd0, inflight_is_cq};
assign cq_full  = (cq_r_cnt == 2'd2) & inflight_is_cq;
assign cq_empty = (cq_r_cnt == 2'd0) & ~inflight_is_cq;

wire req_can_accept = pipe_req_ready & ~inflight_v & (~req_cq_push | ~cq_full);
wire req_fire       = req_valid & req_can_accept;
assign req_ready    = req_can_accept;

wire cq_do_pop      = (cq_r_cnt != 2'd0) & (~cq_pop_valid | cq_pop_ready);
wire cq_r_space     = (cq_r_cnt < 2'd2) | cq_do_pop;
wire pipe_to_cq     = pipe_resp_valid & inflight_is_cq & cq_r_space;
wire pipe_to_direct = pipe_resp_valid & ~inflight_is_cq;
assign pipe_resp_ready = inflight_is_cq ? cq_r_space : resp_ready;

ppc604_fpu_pipe u_fpu_pipe (
	.clk         (clk),
	.reset       (reset),
	.flush       (flush),
	.req_valid   (req_fire),
	.req_ready   (pipe_req_ready),
	.ctl_op      (ctl_op),
	.ctl_single  (ctl_single),
	.ctl_rc      (ctl_rc),
	.a           (a),
	.b           (b),
	.c           (c),
	.fpscr_in    (fpscr_in),
	.resp_valid  (pipe_resp_valid),
	.resp_ready  (pipe_resp_ready),
	.result      (pipe_result),
	.result_we   (pipe_result_we),
	.fpscr_out   (pipe_fpscr_out),
	.cr_out      (pipe_cr_out),
	.fex         (pipe_fex),
	.set_out     (pipe_set_out),
	.fr_out      (pipe_fr_out),
	.fi_out      (pipe_fi_out),
	.fprf_we_out (pipe_fprf_we_out),
	.fprf_out    (pipe_fprf_out),
	.cmp_out     (pipe_cmp_out)
);

// Direct response outputs (100% registered inside u_fpu_pipe S_DONE)
assign resp_valid  = pipe_to_direct;
assign result      = pipe_result;
assign result_we   = pipe_result_we;
assign fpscr_out   = pipe_fpscr_out;
assign cr_out      = pipe_cr_out;
assign fex         = pipe_fex;
assign set_out     = pipe_set_out;
assign fr_out      = pipe_fr_out;
assign fi_out      = pipe_fi_out;
assign fprf_we_out = pipe_fprf_we_out;
assign fprf_out    = pipe_fprf_out;
assign cmp_out     = pipe_cmp_out;

// 2:1 CQ head read mux & registered commit output stage
cq_entry_t cq_h;
assign cq_h = cq_head ? cq[1] : cq[0];

// Parallel pre-muxed FPSCR FX/FEX/VX commit merge (late cq_fwd_fpscr 2:1 mux -> lv=3!)
function automatic logic [31:0] merge_cq_fpscr(
	input logic [31:0] base_f,
	input logic        base_vx_in,
	input cq_entry_t   h
);
	logic [11:0] b12;
	logic [3:0]  nexc;
	logic        vx, ox, ux, zx, xx, fex_b, fx_b;
	logic [31:0] m;
	begin
		b12   = pack_set12(base_f);
		nexc  = {
			|(h.set12[11:9] & ~b12[11:9]),
			|(h.set12[8:6]  & ~b12[8:6]),
			|(h.set12[5:3]  & ~b12[5:3]),
			|(h.set12[2:0]  & ~b12[2:0])
		};
		vx    = base_vx_in | h.has_vx;
		ox    = base_f[28] | h.set12[11];
		ux    = base_f[27] | h.set12[10];
		zx    = base_f[26] | h.set12[9];
		xx    = base_f[25] | h.set12[8];
		fex_b = (vx & base_f[7]) | (ox & base_f[6]) |
		        (ux & base_f[5]) | (zx & base_f[4]) |
		        (xx & base_f[3]);
		fx_b  = base_f[31] | (|nexc);
		if (h.fpscr_wr) begin
			m        = base_f | unpack_set12(h.set12);
			m[31]    = fx_b;
			m[30]    = fex_b;
			m[29]    = vx;
			if (~h.is_cmp) begin
				m[18] = h.fr;
				m[17] = h.fi;
			end
			if (h.fprf_we)
				m[16:12] = h.is_cmp ? {base_f[16], h.fprf[3:0]} : h.fprf;
		end
		else begin
			m = base_f;
		end
		merge_cq_fpscr = m;
	end
endfunction

wire        cq_fwd_fpscr      = cq_pop_valid & cq_pop_fpscr_wr;
wire        arch_vx           = |(arch_fpscr_in & 32'h01F80700);
wire [31:0] cq_merged_from_p  = merge_cq_fpscr(cq_pop_fpscr_out, cq_pop_fpscr_out[29], cq_h);
wire [31:0] cq_merged_from_a  = merge_cq_fpscr(arch_fpscr_in, arch_vx, cq_h);
wire [31:0] cq_h_fpscr_merged = cq_fwd_fpscr ? cq_merged_from_p : cq_merged_from_a;
wire [3:0]  cq_h_cr_merged    = cq_h.is_cmp ? cq_h.fprf[3:0] : cq_h_fpscr_merged[31:28];

always_comb begin
	cq_fpr_busy = 32'd0;
	for (int i = 0; i < 2; i++) begin
		if (cq_valid_v[i] & cq[i].frd_wr)
			cq_fpr_busy[cq[i].frd] = 1'b1;
	end
	if (inflight_is_cq & im_frd_wr)
		cq_fpr_busy[im_frd] = 1'b1;
	if (cq_pop_valid & cq_pop_frd_we)
		cq_fpr_busy[cq_pop_frd] = 1'b1;
end

wire pipe_done_fire = pipe_resp_valid & pipe_resp_ready & inflight_v;

always_ff @(posedge clk) begin
	if (req_fire) begin
		inflight_v  <= 1'b1;
		inflight_cq <= req_cq_push;
		if (req_cq_push) begin
			im_pc       <= req_pc;
			im_insn     <= req_insn;
			im_frd      <= req_frd;
			im_frd_wr   <= req_frd_wr;
			im_fpscr_wr <= req_fpscr_wr;
			im_cr_wr    <= req_cr_wr;
			im_cr_fld   <= req_cr_fld;
		end
	end
	else if (pipe_done_fire) begin
		inflight_v <= 1'b0;
	end

	if (cq_do_pop) begin
		cq_valid_v[cq_head] <= 1'b0;
		cq_head             <= ~cq_head;
		cq_pop_valid        <= 1'b1;
		cq_pop_pc           <= cq_h.pc;
		cq_pop_insn         <= cq_h.insn;
		cq_pop_frd          <= cq_h.frd;
		cq_pop_frd_we       <= cq_h.frd_wr & cq_h.we;
		cq_pop_fpscr_wr     <= cq_h.fpscr_wr;
		cq_pop_cr_wr        <= cq_h.cr_wr;
		cq_pop_cr_fld       <= cq_h.cr_fld;
		cq_pop_result       <= cq_h.value;
		cq_pop_fpscr_out    <= cq_h_fpscr_merged;
		cq_pop_cr_out       <= cq_h_cr_merged;
		cq_pop_fex          <= cq_h_fpscr_merged[30];
	end
	else if (cq_pop_ready) begin
		cq_pop_valid <= 1'b0;
	end

	if (pipe_to_cq) begin
		logic [11:0] p_s12;
		p_s12 = pack_set12(pipe_set_out);
		cq[cq_tail].pc       <= im_pc;
		cq[cq_tail].insn     <= im_insn;
		cq[cq_tail].frd      <= im_frd;
		cq[cq_tail].frd_wr   <= im_frd_wr;
		cq[cq_tail].fpscr_wr <= im_fpscr_wr;
		cq[cq_tail].cr_wr    <= im_cr_wr;
		cq[cq_tail].cr_fld   <= im_cr_fld;
		cq[cq_tail].value    <= pipe_result;
		cq[cq_tail].we       <= pipe_result_we;
		cq[cq_tail].set12    <= p_s12;
		cq[cq_tail].has_vx   <= |p_s12[7:0];
		cq[cq_tail].fr       <= pipe_fr_out;
		cq[cq_tail].fi       <= pipe_fi_out;
		cq[cq_tail].fprf_we  <= pipe_fprf_we_out;
		cq[cq_tail].fprf     <= pipe_fprf_out;
		cq[cq_tail].is_cmp   <= pipe_cmp_out;
		cq_valid_v[cq_tail]  <= 1'b1;
		cq_tail              <= ~cq_tail;
	end

	case ({pipe_to_cq, cq_do_pop})
		2'b10:   cq_r_cnt <= cq_r_cnt + 2'd1;
		2'b01:   cq_r_cnt <= cq_r_cnt - 2'd1;
		default: ;
	endcase

	if (reset | flush) begin
		inflight_v   <= 1'b0;
		inflight_cq  <= 1'b0;
		cq_head      <= 1'b0;
		cq_tail      <= 1'b0;
		cq_r_cnt     <= 2'd0;
		cq_valid_v   <= 2'd0;
		cq_pop_valid <= 1'b0;
	end
end

// ---- 2-stage pipelined FPSCR direct-manipulation unit (mtfsf/mtfsfi/mtfsb0/mtfsb1/mcrfs) ----
localparam logic [31:0] FSYS_EXC_BITS = 32'h9FF80700;
localparam logic [31:0] FSYS_VX_ALL   = 32'h01F80700;
localparam logic [31:0] FSYS_WRITABLE = 32'h9FFFF7FF;

wire _unused_fsys_insn = |{fsys_insn[31:26], fsys_insn[16], fsys_insn[11:0]};

logic [31:0] fsys_n_w;
logic [3:0]  fsys_cr_w;
always_comb begin
	logic [7:0]  fm;
	logic [2:0]  crfd, crfs;
	logic [3:0]  imm;
	logic [31:0] fm_mask, fld_mask, src_mask, bit_mask;

	fm   = fsys_insn[24:17];
	crfd = fsys_insn[25:23];
	crfs = fsys_insn[20:18];
	imm  = fsys_insn[15:12];

	for (int f = 0; f < 8; f++) begin
		fm_mask[31 - 4*f -: 4]  = {4{fm[7 - f]}};
		fld_mask[31 - 4*f -: 4] = {4{crfd == 3'(f)}};
		src_mask[31 - 4*f -: 4] = {4{crfs == 3'(f)}};
	end
	for (int bi = 0; bi < 32; bi++)
		bit_mask[31 - bi] = (fsys_insn[25:21] == 5'(bi));

	fsys_n_w = fsys_fpscr_in;
	case (sys_op_t'(fsys_op))
		SYS_MTFSF:  fsys_n_w = (fsys_fpscr_in & ~(fm_mask & FSYS_WRITABLE)) | (fsys_frb_lo & fm_mask & FSYS_WRITABLE);
		SYS_MTFSFI: fsys_n_w = (fsys_fpscr_in & ~(fld_mask & FSYS_WRITABLE)) | ({8{imm}} & fld_mask & FSYS_WRITABLE);
		SYS_MTFSB0: fsys_n_w = fsys_fpscr_in & ~(bit_mask & FSYS_WRITABLE);
		SYS_MTFSB1: begin
			fsys_n_w = fsys_fpscr_in | (bit_mask & FSYS_WRITABLE);
			if (|(bit_mask & FSYS_EXC_BITS & ~fsys_fpscr_in)) fsys_n_w[31] = 1'b1;
		end
		SYS_MCRFS:  fsys_n_w = fsys_fpscr_in & ~(src_mask & FSYS_EXC_BITS);
		default: ;
	endcase

	case (crfs)
		3'd0:    fsys_cr_w = fsys_fpscr_in[31:28];
		3'd1:    fsys_cr_w = fsys_fpscr_in[27:24];
		3'd2:    fsys_cr_w = fsys_fpscr_in[23:20];
		3'd3:    fsys_cr_w = fsys_fpscr_in[19:16];
		3'd4:    fsys_cr_w = fsys_fpscr_in[15:12];
		3'd5:    fsys_cr_w = fsys_fpscr_in[11:8];
		3'd6:    fsys_cr_w = fsys_fpscr_in[7:4];
		default: fsys_cr_w = fsys_fpscr_in[3:0];
	endcase
end

logic        fsys_v_q;
logic [31:0] fsys_n_q;
logic [3:0]  fsys_cr_q;

wire fsys_vx_w  = |(fsys_n_q & FSYS_VX_ALL);
wire fsys_fex_w = (fsys_vx_w & fsys_n_q[7])    | (fsys_n_q[28] & fsys_n_q[6]) |
                  (fsys_n_q[27] & fsys_n_q[5]) | (fsys_n_q[26] & fsys_n_q[4]) |
                  (fsys_n_q[25] & fsys_n_q[3]);

always_ff @(posedge clk) begin
	fsys_v_q  <= fsys_valid & ~reset & ~flush;
	fsys_n_q  <= fsys_n_w;
	fsys_cr_q <= fsys_cr_w;

	fsys_resp_valid <= fsys_v_q & ~reset & ~flush;
	fsys_fpscr_out  <= {fsys_n_q[31], fsys_fex_w, fsys_vx_w, fsys_n_q[28:0]};
	fsys_cr_out     <= fsys_cr_q;
end
assign fsys_fex_out = fsys_fpscr_out[30];

// ---- 2-stage registered D2 -> WB lfs single-to-double denormal converter ----
function automatic logic [4:0] lzc23_1based(input logic [22:0] f);
	begin
		lzc23_1based = 5'd23;
		for (int k = 0; k < 23; k++) begin
			if (f[k]) lzc23_1based = 5'(23 - k);
		end
	end
endfunction

logic        lfs_v_q;
logic [31:0] lfs_w_q;
logic [4:0]  lfs_lzc_q;
logic        lfs_ez_q, lfs_ef_q, lfs_fz_q;

wire         lfs_den_w = lfs_ez_q & ~lfs_fz_q;
wire [22:0]  lfs_sh_w  = lfs_w_q[22:0] << lfs_lzc_q;
wire [10:0]  lfs_exp_w = 11'd897 - {6'd0, lfs_lzc_q};

fp_cls_t lfs_cls_w;
always_comb begin
	lfs_cls_w.s    = lfs_w_q[31];
	lfs_cls_w.ez   = lfs_ez_q & lfs_fz_q;
	lfs_cls_w.zero = lfs_ez_q & lfs_fz_q;
	lfs_cls_w.den  = 1'b0;
	lfs_cls_w.inf  = lfs_ef_q & lfs_fz_q;
	lfs_cls_w.nan  = lfs_ef_q & ~lfs_fz_q;
	lfs_cls_w.snan = lfs_ef_q & ~lfs_fz_q & ~lfs_w_q[22];
end

logic [63:0] lfs_dbl_w;
always_comb begin
	if (lfs_den_w)
		lfs_dbl_w = {lfs_w_q[31], lfs_exp_w, lfs_sh_w, 29'd0};
	else if (lfs_ez_q | lfs_ef_q)
		lfs_dbl_w = {lfs_w_q[31], lfs_w_q[30], {3{lfs_w_q[30]}}, lfs_w_q[29:0], 29'd0};
	else
		lfs_dbl_w = {lfs_w_q[31], lfs_w_q[30], {3{~lfs_w_q[30]}}, lfs_w_q[29:0], 29'd0};
end

always_ff @(posedge clk) begin
	lfs_v_q   <= lfs_valid_i & ~reset & ~flush;
	lfs_w_q   <= lfs_word_i;
	lfs_lzc_q <= lzc23_1based(lfs_word_i[22:0]);
	lfs_ez_q  <= (lfs_word_i[30:23] == 8'd0);
	lfs_ef_q  <= (lfs_word_i[30:23] == 8'hFF);
	lfs_fz_q  <= (lfs_word_i[22:0]  == 23'd0);

	lfs_valid_o  <= lfs_v_q & ~reset & ~flush;
	lfs_double_o <= lfs_dbl_w;
	lfs_cls_o    <= lfs_cls_w;
	lfs_is_den_o <= lfs_den_w;
end

// ---- 2-stage registered stfs double-to-single converter ----
wire [10:0]  stfs_sh_w = 11'd897 - stfs_double_i[62:52];
wire         stfs_unused_lo = |stfs_double_i[28:0];
wire         _unused_stfs = stfs_unused_lo;

logic         stfs_v_q;
logic [63:29] stfs_hi_q;
logic         stfs_den_q;
logic         stfs_zero_q;
logic [4:0]   stfs_sh_q;

wire [23:0] stfs_m_w = stfs_zero_q ? 24'd0 : ({1'b1, stfs_hi_q[51:29]} >> stfs_sh_q);

always_ff @(posedge clk) begin
	stfs_v_q    <= stfs_valid_i & ~reset & ~flush;
	stfs_hi_q   <= stfs_double_i[63:29];
	stfs_den_q  <= (stfs_double_i[62:52] <= 11'd896);
	stfs_zero_q <= (stfs_double_i[62:52] <= 11'd873);
	stfs_sh_q   <= stfs_sh_w[4:0];

	stfs_valid_o <= stfs_v_q & ~reset & ~flush;
	stfs_word_o  <= stfs_den_q ? {stfs_hi_q[63], 8'd0, stfs_m_w[22:0]}
	                           : {stfs_hi_q[63:62], stfs_hi_q[58:29]};
end

endmodule

`default_nettype wire
