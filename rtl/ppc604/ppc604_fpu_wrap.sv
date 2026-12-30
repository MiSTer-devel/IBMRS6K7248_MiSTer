`default_nettype none

// PowerPC 604/604e 120+ MHz pipelined IEEE-754 FPU wrapper.
// - Fully registered input and output boundaries (zero combinational paths from
//   EX bypass muxes into FPU logic or from FPU rounding into WB traps).
// - 4 dedicated Cyclone V 27x27 DSP blocks for 53x53 mantissa multiply.
// - Single radix-4 step/cycle (2 bits/cycle) fdiv/fres, split 2-stage aligner,
//   split 2-stage 162-bit adder, split 3-stage normalizer with pre-pipelined
//   exponent/underflow calculation, and 3-stage round/pack/FPSCR back-end.
// - Registered DSPPC604_fpscr unit for mtfsf/mtfsfi/mtfsb0/mtfsb1/mcrfs.
// - 8-entry in-order FP Completion Queue in registers (0 M10Ks, 0 pass-through).
// - Registered D2->WB lfs single-to-double denormal converter and stfs converter.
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

localparam logic [31:0] VX_ALL = 32'h01F80700;
localparam logic [63:0] QNAN   = 64'h7FF8000000000000;

function automatic logic [4:0] fprf_of(input logic [63:0] x, input logic den_in);
	logic s, emax, ezero, fzero, den;
	begin
		s     = x[63];
		emax  = (x[62:52] == 11'h7FF);
		ezero = (x[62:52] == 11'd0);
		fzero = (x[51:0] == 52'd0);
		den   = ezero | den_in;
		if (emax & ~fzero)      fprf_of = 5'b10001;
		else if (emax)          fprf_of = s ? 5'b01001 : 5'b00101;
		else if (ezero & fzero) fprf_of = s ? 5'b10010 : 5'b00010;
		else if (den)           fprf_of = s ? 5'b11000 : 5'b10100;
		else                    fprf_of = s ? 5'b01000 : 5'b00100;
	end
endfunction

typedef struct packed {
	logic simple;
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
			FPU_ADD:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; end
			FPU_SUB:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.sub = 1'b1; end
			FPU_MUL:    begin decode_op.use_a = 1'b1; decode_op.use_c = 1'b1; end
			FPU_DIV:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.div = 1'b1; end
			FPU_MADD:   begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; end
			FPU_MSUB:   begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.sub = 1'b1; end
			FPU_NMADD:  begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.neg = 1'b1; end
			FPU_NMSUB:  begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.sub = 1'b1; decode_op.neg = 1'b1; end
			FPU_RSP:    begin decode_op.use_b = 1'b1; end
			FPU_CTIW,
			FPU_CTIWZ:  begin decode_op.use_b = 1'b1; decode_op.isint = 1'b1; end
			FPU_RES:    begin decode_op.use_b = 1'b1; decode_op.div = 1'b1; end
			FPU_RSQRTE: begin decode_op.use_b = 1'b1; decode_op.rsq = 1'b1; end
			default:    decode_op.simple = 1'b1;
		endcase
		decode_op.sgl = single | (fpu_op_t'(op) == FPU_RSP);
	end
endfunction

// 2-stage right aligner (coarse: sr[7:4], fine: sr[3:0])
function automatic logic [161:0] align_coarse(input logic [52:0] m, input logic [3:0] hi);
	logic [160:0] v;
	logic         s;
	begin
		v = {m, 108'd0};
		s = 1'b0;
		if (hi[3]) begin s = s | (|v[127:0]); v = {128'd0, v[160:128]}; end
		if (hi[2]) begin s = s | (|v[63:0]);  v = {64'd0,  v[160:64]};  end
		if (hi[1]) begin s = s | (|v[31:0]);  v = {32'd0,  v[160:32]};  end
		if (hi[0]) begin s = s | (|v[15:0]);  v = {16'd0,  v[160:16]};  end
		align_coarse = {v, s};
	end
endfunction

function automatic logic [161:0] align_fine(input logic [160:0] vin, input logic sin, input logic [3:0] lo);
	logic [160:0] v;
	logic         s;
	begin
		v = vin;
		s = sin;
		if (lo[3]) begin s = s | (|v[7:0]); v = {8'd0, v[160:8]}; end
		if (lo[2]) begin s = s | (|v[3:0]); v = {4'd0, v[160:4]}; end
		if (lo[1]) begin s = s | (|v[1:0]); v = {2'd0, v[160:2]}; end
		if (lo[0]) begin s = s | v[0];      v = {1'd0, v[160:1]}; end
		align_fine = {v, s};
	end
endfunction

// Explicit 4-stage left shifts for S_NORM1 / S_NORM2 (compact Cyclone V mapping)
function automatic logic [161:0] shl162_coarse(input logic [161:0] x, input logic [3:0] hi);
	logic [161:0] v;
	begin
		v = x;
		if (hi[3]) v = {v[33:0],  128'd0};
		if (hi[2]) v = {v[97:0],  64'd0};
		if (hi[1]) v = {v[129:0], 32'd0};
		if (hi[0]) v = {v[145:0], 16'd0};
		shl162_coarse = v;
	end
endfunction

function automatic logic [161:0] shl162_fine(input logic [161:0] x, input logic [3:0] lo);
	logic [161:0] v;
	begin
		v = x;
		if (lo[3]) v = {v[153:0], 8'd0};
		if (lo[2]) v = {v[157:0], 4'd0};
		if (lo[1]) v = {v[159:0], 2'd0};
		if (lo[0]) v = {v[160:0], 1'd0};
		shl162_fine = v;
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

// Explicit 2-stage 53-bit left shift for denormal pre-normalization
function automatic logic [52:0] shl53_coarse(input logic [52:0] x, input logic [2:0] hi);
	logic [52:0] v;
	begin
		v = x;
		if (hi[2]) v = {v[20:0], 32'd0};
		if (hi[1]) v = {v[36:0], 16'd0};
		if (hi[0]) v = {v[44:0], 8'd0};
		shl53_coarse = v;
	end
endfunction

function automatic logic [52:0] shl53_fine(input logic [52:0] x, input logic [2:0] lo);
	logic [52:0] v;
	begin
		v = x;
		if (lo[2]) v = {v[48:0], 4'd0};
		if (lo[1]) v = {v[50:0], 2'd0};
		if (lo[0]) v = {v[51:0], 1'd0};
		shl53_fine = v;
	end
endfunction

// Front-end and back-end FSM states
(* syn_encoding = "user" *) typedef enum logic [4:0] {
	F_IDLE,
	F_CLASS,
	F_OPND,
	F_SPEC1,
	F_PREA,
	F_PREB,
	F_PREC,
	F_MUL1,
	F_MUL2,
	F_ALGN1,
	F_ALGN2,
	F_MUL3,
	F_MUL4,
	F_DIV0,
	F_DIV1,
	F_DIV,
	F_DIV_END,
	F_RSQ,
	F_SPEC
} fstate_t;

(* syn_encoding = "user" *) typedef enum logic [4:0] {
	S_IDLE,
	S_ADD1,
	S_ADD2,
	S_ADD3,
	S_ADD4,
	S_LZC1,
	S_LZC2,
	S_NORM1,
	S_NORM2,
	S_NORM3,
	S_SHIFT1,
	S_SHIFT2,
	S_SHIFT3,
	S_RND1,
	S_RND2,
	S_RND3,
	S_PACK,
	S_DONE
} state_t;

fstate_t fstate;
state_t  state;

// Registered request inputs (always OPERAND_REG = 1)
logic [63:0] a_q, b_q, c_q;
logic [4:0]  ctl_op_q;
logic        ctl_single_q;
logic        ctl_rc_q;
logic [31:0] fpscr_i_q;

// Balanced 3-level LUT6 operand classifier (replaces 6-level 52-bit comparator in F_CLASS)
function automatic fp_cls_t fast_classify(input logic [63:0] x);
	logic [8:0] fnz;
	logic       fz_lo, fz_hi, ez_lo, ez_hi, ef_lo, ef_hi;
	begin
		fnz[0] = |x[5:0];
		fnz[1] = |x[11:6];
		fnz[2] = |x[17:12];
		fnz[3] = |x[23:18];
		fnz[4] = |x[29:24];
		fnz[5] = |x[35:30];
		fnz[6] = |x[41:36];
		fnz[7] = |x[47:42];
		fnz[8] = |x[51:48];
		fz_lo  = |fnz[4:0];
		fz_hi  = |fnz[8:5];
		ez_lo  = |x[57:52];
		ez_hi  = |x[62:58];
		ef_lo  = &x[57:52];
		ef_hi  = &x[62:58];
		fast_classify.s    = x[63];
		fast_classify.ez   = ~(ez_lo | ez_hi);
		fast_classify.zero = ~(ez_lo | ez_hi | fz_lo | fz_hi);
		fast_classify.den  = ~(ez_lo | ez_hi) & (fz_lo | fz_hi);
		fast_classify.inf  = (ef_lo & ef_hi) & ~(fz_lo | fz_hi);
		fast_classify.nan  = (ef_lo & ef_hi) & (fz_lo | fz_hi);
		fast_classify.snan = (ef_lo & ef_hi) & ~x[51] & (fz_lo | fz_hi);
	end
endfunction

// Stage 1 (F_CLASS): operand classification + 31/32-bit magnitude checks -> FFs
fp_cls_t ka_w, kb_w, kc_w;
opdec_t  od_w;
assign ka_w = fast_classify(a_q);
assign kb_w = fast_classify(b_q);
assign kc_w = fast_classify(c_q);
assign od_w = decode_op(ctl_op_q, ctl_single_q);

fp_cls_t ka_q, kb_q, kc_q;
opdec_t  od_q;
logic        cmp_hi_lt_q, cmp_hi_gt_q, cmp_hi_eq_q;
logic        cmp_lo_lt_q, cmp_lo_gt_q, cmp_lo_eq_q;
logic        cmp_mag_lt_q, cmp_mag_gt_q, cmp_eq_bits_q;
logic [4:0]  sp_op_q;
logic [63:0] nan_pick_q;

wire [52:0] a_m = {~ka_q.ez, a_q[51:0]};
wire [52:0] b_m = {~kb_q.ez, b_q[51:0]};
wire [52:0] c_m = {~kc_q.ez, c_q[51:0]};
wire signed [13:0] a_e = $signed({3'b000, ka_q.ez ? 11'd1 : a_q[62:52]}) - 14'sd1075;
wire signed [13:0] b_e = $signed({3'b000, kb_q.ez ? 11'd1 : b_q[62:52]}) - 14'sd1075;
wire signed [13:0] c_e = $signed({3'b000, kc_q.ez ? 11'd1 : c_q[62:52]}) - 14'sd1075;

// Front-end working state
logic        f_sgl, f_int, f_div, f_rsq, f_neg;
logic [1:0]  f_rn;
logic [31:0] f_fpscr;
logic [52:0] mx, my, mz;
logic signed [13:0] ex, ey, ez;
logic        s_p_f, s_z_f;
logic        p_zero, z_zero;

// Registered F_SPEC staging buffer (serves simple, compare, and special ops)
logic [63:0] sp_res_q;
logic [31:0] sp_set_q;
logic        sp_fprf_we_q;
logic        sp_is_simple_q;
logic        sp_is_cmp_q;
logic [3:0]  sp_cmp_cr_q;

// Back-end working state
logic        sgl_q, int_q, neg_q;
logic [1:0]  rn_q;
logic [31:0] fpscr_q;
logic        s_p, s_z;
logic [105:0] p_q;
logic signed [13:0] e_win_f, e_win;
logic [7:0]  sr_f, sr;
logic [160:0] zal1_q, zal;
logic        zst1_q, zst;

// Simple ops and compare (evaluated in F_SPEC1 from registered F_CLASS/F_OPND flags)
wire op_cmp = (fpu_op_t'(sp_op_q) == FPU_CMPU) | (fpu_op_t'(sp_op_q) == FPU_CMPO);

logic [63:0] simple_res;
always_comb begin
	simple_res = b_q;
	case (fpu_op_t'(sp_op_q))
		FPU_NEG:  simple_res = {~b_q[63], b_q[62:0]};
		FPU_ABS:  simple_res = {1'b0, b_q[62:0]};
		FPU_NABS: simple_res = {1'b1, b_q[62:0]};
		FPU_SEL:  simple_res = (~ka_q.nan & (ka_q.zero | ~ka_q.s)) ? c_q : b_q;
		default: ;
	endcase
end

wire cmp_un = ka_q.nan | kb_q.nan;
wire cmp_bz = ka_q.zero & kb_q.zero;
wire cmp_lt = ~cmp_un & ~cmp_bz & ((ka_q.s & ~kb_q.s) |
              (~ka_q.s & ~kb_q.s & cmp_mag_lt_q) |
              (ka_q.s & kb_q.s & cmp_mag_gt_q));
wire cmp_eq = ~cmp_un & (cmp_bz | cmp_eq_bits_q);
wire cmp_gt = ~cmp_un & ~cmp_lt & ~cmp_eq;
wire [3:0] cmp_cc = {cmp_lt, cmp_gt, cmp_eq, cmp_un};
logic [31:0] cmp_set;
always_comb begin
	logic cmp_snan;
	cmp_set = 32'd0;
	cmp_snan = ka_q.snan | kb_q.snan;
	cmp_set[B_VXSNAN] = cmp_snan;
	if (fpu_op_t'(sp_op_q) == FPU_CMPO)
		cmp_set[B_VXVC] = cmp_snan ? ~f_fpscr[B_VE] : cmp_un;
end

// Special-case detection (F_OPND) & result evaluation (F_SPEC1), all from FFs
wire        q_sb_eff   = kb_q.s ^ od_q.sub;
wire        q_s_prod   = ka_q.s ^ kc_q.s;
wire        q_rn_down  = (f_fpscr[1:0] == 2'b11);
wire        q_imz      = (ka_q.inf & kc_q.zero) | (ka_q.zero & kc_q.inf);
wire        q_nan_any  = (od_q.use_a & ka_q.nan)  | (od_q.use_b & kb_q.nan)  | (od_q.use_c & kc_q.nan);
wire        q_snan_any = (od_q.use_a & ka_q.snan) | (od_q.use_b & kb_q.snan) | (od_q.use_c & kc_q.snan);
wire [63:0] nan_pick_w = (od_q.use_a & ka_q.nan) ? a_q : (od_q.use_b & kb_q.nan) ? b_q : c_q;
wire [63:0] nan_res    = {nan_pick_q[63:52], 1'b1, nan_pick_q[50:29], od_q.sgl ? 29'd0 : nan_pick_q[28:0]};

logic        sp_valid_w;
always_comb begin
	sp_valid_w = od_q.simple;
	case (fpu_op_t'(ctl_op_q))
		FPU_ADD, FPU_SUB:
			sp_valid_w = q_nan_any | ka_q.inf | kb_q.inf | (ka_q.zero & kb_q.zero);
		FPU_MUL:
			sp_valid_w = q_nan_any | ka_q.inf | kc_q.inf | ka_q.zero | kc_q.zero;
		FPU_MADD, FPU_MSUB, FPU_NMADD, FPU_NMSUB:
			sp_valid_w = q_nan_any | ka_q.inf | kc_q.inf | kb_q.inf | ((ka_q.zero | kc_q.zero) & kb_q.zero);
		FPU_DIV:
			sp_valid_w = q_nan_any | ka_q.inf | kb_q.inf | ka_q.zero | kb_q.zero;
		FPU_RES, FPU_RSP, FPU_CTIW, FPU_CTIWZ:
			sp_valid_w = q_nan_any | kb_q.inf | kb_q.zero;
		FPU_RSQRTE:
			sp_valid_w = q_nan_any | kb_q.zero | kb_q.s | kb_q.inf;
		default: ;
	endcase
end

logic [63:0] sp_result;
logic [31:0] sp_set;
logic        sp_fprf_we;

always_comb begin
	logic is_nan;
	sp_result  = 64'd0;
	sp_set     = 32'd0;
	sp_fprf_we = 1'b1;
	is_nan     = 1'b0;

	case (fpu_op_t'(sp_op_q))
	FPU_ADD, FPU_SUB: begin
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else if (ka_q.inf & kb_q.inf) begin
			if (ka_q.s != q_sb_eff) begin sp_set[B_VXISI] = 1'b1; sp_result = QNAN; is_nan = 1'b1; end
			else sp_result = {ka_q.s, 11'h7FF, 52'd0};
		end
		else if (ka_q.inf) begin sp_result = {ka_q.s, 11'h7FF, 52'd0}; end
		else if (kb_q.inf) begin sp_result = {q_sb_eff, 11'h7FF, 52'd0}; end
		else begin sp_result = {(ka_q.s == q_sb_eff) ? ka_q.s : q_rn_down, 63'd0}; end
	end
	FPU_MUL: begin
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else if (q_imz) begin sp_set[B_VXIMZ] = 1'b1; sp_result = QNAN; is_nan = 1'b1; end
		else if (ka_q.inf | kc_q.inf) begin sp_result = {q_s_prod, 11'h7FF, 52'd0}; end
		else begin sp_result = {q_s_prod, 63'd0}; end
	end
	FPU_MADD, FPU_MSUB, FPU_NMADD, FPU_NMSUB: begin
		if (q_imz) sp_set[B_VXIMZ] = 1'b1;
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else if (q_imz) begin sp_result = QNAN; is_nan = 1'b1; end
		else if (ka_q.inf | kc_q.inf) begin
			if (kb_q.inf & (q_sb_eff != q_s_prod)) begin sp_set[B_VXISI] = 1'b1; sp_result = QNAN; is_nan = 1'b1; end
			else sp_result = {q_s_prod, 11'h7FF, 52'd0};
		end
		else if (kb_q.inf) begin sp_result = {q_sb_eff, 11'h7FF, 52'd0}; end
		else begin sp_result = {(q_s_prod == q_sb_eff) ? q_s_prod : q_rn_down, 63'd0}; end
	end
	FPU_DIV: begin
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else if (ka_q.inf & kb_q.inf) begin sp_set[B_VXIDI] = 1'b1; sp_result = QNAN; is_nan = 1'b1; end
		else if (ka_q.zero & kb_q.zero) begin sp_set[B_VXZDZ] = 1'b1; sp_result = QNAN; is_nan = 1'b1; end
		else if (ka_q.inf) begin sp_result = {ka_q.s ^ kb_q.s, 11'h7FF, 52'd0}; end
		else if (kb_q.inf) begin sp_result = {ka_q.s ^ kb_q.s, 63'd0}; end
		else if (kb_q.zero) begin sp_set[B_ZX] = 1'b1; sp_result = {ka_q.s ^ kb_q.s, 11'h7FF, 52'd0}; end
		else begin sp_result = {ka_q.s ^ kb_q.s, 63'd0}; end
	end
	FPU_RES: begin
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else if (kb_q.inf) begin sp_result = {kb_q.s, 63'd0}; end
		else begin sp_set[B_ZX] = 1'b1; sp_result = {kb_q.s, 11'h7FF, 52'd0}; end
	end
	FPU_RSP: begin
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else begin sp_result = b_q; end
	end
	FPU_CTIW, FPU_CTIWZ: begin
		sp_fprf_we = 1'b0;
		if (q_nan_any) begin sp_set[B_VXCVI] = 1'b1; sp_result = 64'hFFF8000080000000; end
		else if (kb_q.inf) begin
			sp_set[B_VXCVI] = 1'b1;
			sp_result = kb_q.s ? 64'hFFF8000080000000 : 64'hFFF800007FFFFFFF;
		end
		else begin sp_result = {31'h7FFC0000, kb_q.s, 32'd0}; end
	end
	FPU_RSQRTE: begin
		if (q_nan_any) begin sp_result = nan_res; is_nan = 1'b1; end
		else if (kb_q.zero) begin sp_set[B_ZX] = 1'b1; sp_result = {kb_q.s, 11'h7FF, 52'd0}; end
		else if (kb_q.s) begin sp_set[B_VXSQRT] = 1'b1; sp_result = QNAN; is_nan = 1'b1; end
		else begin sp_result = 64'd0; end
	end
	default: ;
	endcase

	if (q_snan_any) sp_set[B_VXSNAN] = 1'b1;
	if (od_q.neg & ~is_nan) sp_result[63] = ~sp_result[63];
end

// Operand denormal normalizer (5 phases/operand -> severs fine shifter from
// DSP input register hops on mx/my):
// 0: latch pre_in_q; 1: LZC -> pre_lz_q; 2: coarse shift -> pre_sh1_q;
// 3: fine shift -> pre_out_q; 4: pure FF->FF transfer into mx/mz/my.
logic [52:0] pre_in;
logic [52:0] pre_in_q;
logic [52:0] pre_sh1_q;
logic [52:0] pre_out_q;
logic [5:0]  pre_lz;
logic [2:0]  pre_phase;
logic [5:0]  pre_lz_q;

always_comb begin
	case (fstate)
		F_PREA:  pre_in = mx;
		F_PREB:  pre_in = mz;
		default: pre_in = my;
	endcase
end

DSPPC604_lzc #(.WIDTH(53)) pre_lzc (.in(pre_in_q), .count(pre_lz));
wire signed [13:0] pre_adj = $signed({8'd0, pre_lz_q});

// 4 dedicated Cyclone V 27x27 unsigned DSP blocks (reset-free, registered outputs)
logic [53:0]  pp_ll;
logic [52:0]  pp_lh;
logic [52:0]  pp_hl;
logic [51:0]  pp_hh;
always_ff @(posedge clk) begin
	pp_ll <= mx[26:0]  * my[26:0];
	pp_lh <= mx[26:0]  * my[52:27];
	pp_hl <= mx[52:27] * my[26:0];
	pp_hh <= mx[52:27] * my[52:27];
end

logic [53:0]  pp_mid_q;
logic [105:0] pp_hl_cat_q;
logic [105:0] p_sum_q;
wire [78:0]   p_sum_hi = pp_hl_cat_q[105:27] + {25'd0, pp_mid_q};
wire [105:0]  p_sum    = {p_sum_hi, pp_hl_cat_q[26:0]};

// Pipelined alignment distance (1 add/sub per cycle in F_MUL1->F_MUL2 / F_ALGN1->F_ALGN2)
logic signed [13:0] e_prod_q, ez_m108_q, a_dist_q;
wire signed [13:0]  m_dist = e_prod_q - ez_m108_q;
wire                m_pin  = p_zero | (~z_zero & m_dist[13]);
wire                m_big  = ~m_dist[13] & (m_dist > 14'sd163);
wire                a_pin  = p_zero | (~z_zero & a_dist_q[13]);
wire                a_big  = ~a_dist_q[13] & (a_dist_q > 14'sd163);

wire [161:0] algn_c = align_coarse(mz, sr_f[7:4]);
wire [161:0] algn_f = align_fine(zal1_q, zst1_q, sr_f[3:0]);

// Single-step radix-4 restoring divider (2 quotient bits/cycle) with local
// registered divisor d_div and pipelined F_DIV0 -> F_DIV1 initial subtract.
logic [52:0] d_div;
logic [52:0] d_init_mx;
logic [53:0] d_init_sub;
logic [52:0] d_rem;
logic [54:0] d_three;
logic [56:0] d_quo;
logic [4:0]  d_cnt;

wire [55:0] d_r4 = {1'b0, d_rem, 2'b00};
wire [55:0] d_t1 = d_r4 - {3'd0, d_div};
wire [55:0] d_t2 = {({1'b0, d_rem, 1'b0} - {2'd0, d_div}), 1'b0};
wire [55:0] d_t3 = d_r4 - {1'b0, d_three};

logic [1:0]  d_digit;
logic [52:0] d_next;
always_comb begin
	if (~d_t3[55])      begin d_digit = 2'd3; d_next = d_t3[52:0]; end
	else if (~d_t2[55]) begin d_digit = 2'd2; d_next = d_t2[52:0]; end
	else if (~d_t1[55]) begin d_digit = 2'd1; d_next = d_t1[52:0]; end
	else                begin d_digit = 2'd0; d_next = d_r4[52:0]; end
end
wire [56:0] d_quo_next = {d_quo[54:0], d_digit};

// Reciprocal square root estimate
wire signed [13:0] rsq_top  = ez + 14'sd52;
wire signed [13:0] rsq_half = rsq_top >>> 1;
wire signed [13:0] rsq_exp  = -rsq_half - 14'sd1;
wire [10:0]        rsq_bexp = rsq_exp[10:0] + 11'd1023;

// Split 3x54/55-bit add/sub + registered sign-select (S_ADD1 -> S_ADD2 -> S_ADD3 -> S_ADD4)
// Keeps carry chains <= 55 bits and breaks sign-to-162-bit-mux timing path.
wire [162:0] add_p   = {57'd0, p_q};
wire [162:0] add_z   = {2'd0, zal};
wire         eff_sub = s_p ^ s_z;

logic [53:0] as0_q, as1_q, as2_q;
logic [53:0] zp0_q, zp1_q, zp2_q;
logic        as_cb0_q, as_cb1_q, zp_b0_q, zp_b1_q;
logic        as_neg_q;

wire [54:0] as0_w = eff_sub
	? ({1'b0, add_p[53:0]} - {1'b0, add_z[53:0]} - {54'd0, zst})
	: ({1'b0, add_p[53:0]} + {1'b0, add_z[53:0]});
wire [54:0] zp0_w = {1'b0, add_z[53:0]} - {1'b0, add_p[53:0]};

wire [54:0] as1_w = eff_sub
	? ({1'b0, add_p[107:54]} - {1'b0, add_z[107:54]} - {54'd0, as_cb0_q})
	: ({1'b0, add_p[107:54]} + {1'b0, add_z[107:54]} + {54'd0, as_cb0_q});
wire [54:0] zp1_w = {1'b0, add_z[107:54]} - {1'b0, add_p[107:54]} - {54'd0, zp_b0_q};

wire [55:0] as2_w = eff_sub
	? ({1'b0, add_p[162:108]} - {1'b0, add_z[162:108]} - {55'd0, as_cb1_q})
	: ({1'b0, add_p[162:108]} + {1'b0, add_z[162:108]} + {55'd0, as_cb1_q});
wire [55:0] zp2_w = {1'b0, add_z[162:108]} - {1'b0, add_p[162:108]} - {55'd0, zp_b1_q};

wire [7:0] add_plz    = p_q[105] ? 8'd55 : 8'd56;
wire [7:0] add_lz_eff = (sr < add_plz) ? sr : add_plz;
wire       sub_z_big  = (sr <= (add_plz - 8'd2));
wire       sub_p_big  = (sr >= (add_plz + 8'd2));
wire [7:0] sub_lz     = sub_z_big ? (sr + 8'd1) : (add_plz + 8'd1);

// 2-stage 162-bit LZC (S_LZC1: 11x16-bit local groups -> S_LZC2: 11-way priority select)
// and split 3-stage normalizer with parallel pre-n_fix sticky OR trees.
logic [161:0] r_q;
logic         r_sign;
logic         r_sticky;
logic [7:0]   lz_q;
logic         rzero_q;
logic [161:0] norm1_q;
logic [161:0] norm_q;

logic [10:0]  lzc_nz_q;
logic [3:0]   lzc_grp_q [11];

function automatic logic [3:0] lzc16_fn(input logic [15:0] v);
	begin
		lzc16_fn = 4'd0;
		for (int i = 0; i < 16; i++)
			if (v[i]) lzc16_fn = 4'd15 - i[3:0];
	end
endfunction

logic [175:0] r_pad;
logic [10:0]  lzc_nz_w;
logic [3:0]   lzc_grp_w [11];
logic [7:0]   lzc_final_w;

always_comb begin
	r_pad = {r_q, 14'h3FFF};
	for (int g = 0; g < 11; g++) begin
		logic [15:0] chunk;
		chunk        = r_pad[175 - 16*g -: 16];
		lzc_nz_w[g]  = |chunk;
		lzc_grp_w[g] = lzc16_fn(chunk);
	end
	lzc_final_w = 8'd162;
	for (int g = 10; g >= 0; g--) begin
		if (lzc_nz_q[g])
			lzc_final_w = {g[3:0], lzc_grp_q[g]};
	end
end

// Pre-computed exponent, shift-amount, and underflow registers for n_fix=0/1
// (computed directly from top0_q in S_NORM2 so S_NORM3 is a pure 1-LUT 2:1 mux)
logic signed [13:0] top0_q;
logic signed [13:0] top_fin0_q, top_fin1_q;
logic               tiny0_q, tiny1_q;
logic [6:0]         l0_q, l1_q;
logic [4:0]         tc0_q, tc1_q;

wire signed [13:0] emin    = sgl_q ? -14'sd126 : -14'sd1022;
wire               n_fix   = ~norm_q[161] & ~rzero_q;
wire [161:0]       norm    = n_fix ? {norm_q[160:0], 1'b0} : norm_q;

// Combinational S_NORM2 precompute from registered top0_q
wire               ue        = fpscr_q[B_UE];
wire               oe        = fpscr_q[B_OE];
wire               n2_tiny0  = (top0_q < emin);
wire               n2_tiny1  = (top0_q <= emin);
wire signed [13:0] n2_top1   = top0_q - 14'sd1;
wire signed [13:0] n2_top0_u = top0_q + (sgl_q ? 14'sd192 : 14'sd1536);
wire signed [13:0] n2_top1_u = top0_q + (sgl_q ? 14'sd191 : 14'sd1535);
wire signed [13:0] n2_und0   = emin - top0_q;
wire signed [13:0] n2_und1   = (emin + 14'sd1) - top0_q;
wire [6:0]         n2_ip0    = 7'd63 - top0_q[6:0];
wire [6:0]         n2_ip1    = 7'd64 - top0_q[6:0];
wire [6:0]         n2_ls0    = (sgl_q ? 7'd42 : 7'd13) - top0_q[6:0];
wire [6:0]         n2_ls1    = (sgl_q ? 7'd43 : 7'd14) - top0_q[6:0];
wire               n2_lcap0  = sgl_q ? (top0_q < -14'sd151) : (top0_q < -14'sd1076);
wire               n2_lcap1  = sgl_q ? (top0_q < -14'sd150) : (top0_q < -14'sd1075);
wire               n2_tcap0  = sgl_q ? (top0_q < -14'sd150) : (top0_q < -14'sd1046);
wire               n2_tcap1  = sgl_q ? (top0_q < -14'sd149) : (top0_q < -14'sd1045);

wire [6:0] n2_l0_w  = int_q ? ((top0_q > 14'sd63) ? 7'd0 : (top0_q < -14'sd2) ? 7'd65 : n2_ip0)
                    : (n2_tiny0 & ~ue) ? (n2_lcap0 ? 7'd65 : n2_ls0)
                    : (sgl_q ? 7'd40 : 7'd11);
wire [6:0] n2_l1_w  = int_q ? ((top0_q > 14'sd64) ? 7'd0 : (top0_q < -14'sd1) ? 7'd65 : n2_ip1)
                    : (n2_tiny1 & ~ue) ? (n2_lcap1 ? 7'd65 : n2_ls1)
                    : (sgl_q ? 7'd40 : 7'd11);
wire [4:0] n2_tc0_w = (~int_q & n2_tiny0 & ~ue) ? (n2_tcap0 ? 5'd24 : n2_und0[4:0]) : 5'd0;
wire [4:0] n2_tc1_w = (~int_q & n2_tiny1 & ~ue) ? (n2_tcap1 ? 5'd24 : n2_und1[4:0]) : 5'd0;

// Parallel sticky OR trees evaluated directly from registered norm_q (n_fix selects at end)
wire st_w1 = |norm_q[96:0];
wire st_w0 = st_w1 | norm_q[97];
wire st_d1 = st_w0 | (|norm_q[106:98]);
wire st_d0 = st_d1 | norm_q[107];
wire st_s1 = st_d0 | (|norm_q[135:108]);
wire st_s0 = st_s1 | norm_q[136];
wire st_w  = n_fix ? st_w1 : st_w0;
wire st_d  = n_fix ? st_d1 : st_d0;
wire st_s  = n_fix ? st_s1 : st_s0;

wire tiny_sel = n_fix ? tiny1_q : tiny0_q;

logic [63:0]        w_q;
logic               w_sticky;
logic signed [13:0] top_q;
logic               tiny_q;
logic               den_q;
logic [6:0]         l_q;
logic [4:0]         tc_q;

// Split 3-stage right shift for integers/denormals (S_SHIFT1 -> S_SHIFT2 -> S_SHIFT3)
logic [128:0] sh1_q, sh2_q;
logic         sh1_st_q, sh2_st_q;
wire [128:0]  sh_c_in = {w_q, 65'd0};

logic [128:0] sh_c_v;
logic         sh_c_s;
always_comb begin
	sh_c_v = sh_c_in;
	sh_c_s = 1'b0;
	if (l_q[6]) begin sh_c_s = sh_c_s | (|sh_c_v[63:0]); sh_c_v = {64'd0, sh_c_v[128:64]}; end
	if (l_q[5]) begin sh_c_s = sh_c_s | (|sh_c_v[31:0]); sh_c_v = {32'd0, sh_c_v[128:32]}; end
	if (l_q[4]) begin sh_c_s = sh_c_s | (|sh_c_v[15:0]); sh_c_v = {16'd0, sh_c_v[128:16]}; end
end

logic [128:0] sh_f_v;
logic         sh_f_s;
always_comb begin
	sh_f_v = sh1_q;
	sh_f_s = sh1_st_q;
	if (l_q[3]) begin sh_f_s = sh_f_s | (|sh_f_v[7:0]); sh_f_v = {8'd0, sh_f_v[128:8]}; end
	if (l_q[2]) begin sh_f_s = sh_f_s | (|sh_f_v[3:0]); sh_f_v = {4'd0, sh_f_v[128:4]}; end
	if (l_q[1]) begin sh_f_s = sh_f_s | (|sh_f_v[1:0]); sh_f_v = {2'd0, sh_f_v[128:2]}; end
	if (l_q[0]) begin sh_f_s = sh_f_s | sh_f_v[0];      sh_f_v = {1'd0, sh_f_v[128:1]}; end
end

// Split 3-stage round & pack (S_RND1 -> S_RND2 -> S_RND3 -> S_PACK -> S_DONE)
logic [63:0] k_q;
logic        rb_q;
logic        sk_q;
logic [64:0] kr_q;
logic        up_q;
logic        inexact_q;

wire rnd_inexact = rb_q | sk_q;
logic rnd_up;
always_comb begin
	case (rn_q)
		2'b00:   rnd_up = rb_q & (sk_q | k_q[0]);
		2'b01:   rnd_up = 1'b0;
		2'b10:   rnd_up = rnd_inexact & ~r_sign;
		default: rnd_up = rnd_inexact & r_sign;
	endcase
end

// S_RND2 stage outputs -> registers for S_RND3
logic signed [13:0] r2_eres_q;
logic [51:0]        r2_frac_q;
logic               r2_is_zero_q;
logic               r2_carry_q;
logic               r2_iovf_q;
logic [31:0]        r2_ival_q;

// S_RND2 combinational (barrel shift + exponent + integer clamp)
wire [24:0]        s2_snorm = kr_q[24:0] << (den_q ? tc_q : 5'd0);
wire               s2_carry = s2_snorm[24];
wire signed [13:0] s2_ebase = den_q ? (-14'sd126 - $signed({9'd0, tc_q})) : top_q;
wire signed [13:0] s2_eres  = s2_ebase + $signed({13'd0, s2_carry});
wire signed [13:0] d2_eres  = top_q + $signed({13'd0, kr_q[53]});
wire               i2_iovf  = r_sign ? ((|kr_q[64:32]) | (kr_q[31] & (|kr_q[30:0]))) : (|kr_q[64:31]);
wire [31:0]        i2_ival  = i2_iovf ? (r_sign ? 32'h80000000 : 32'h7FFFFFFF) :
                              r_sign  ? (32'd0 - kr_q[31:0]) : kr_q[31:0];

// S_RND3 combinational (parallel biased exponent + overflow check + final pack)
wire ni_flush = den_q & fpscr_q[2] & ~rzero_q;
wire r3_to_inf = (rn_q == 2'b00) | ((rn_q == 2'b10) & ~r_sign) | ((rn_q == 2'b11) & r_sign);
wire r3_ovf    = ~den_q & (sgl_q ? (r2_eres_q > 14'sd127) : (r2_eres_q > 14'sd1023));
wire signed [13:0] r3_b14_n = r2_eres_q + 14'sd1023;
wire signed [13:0] r3_b14_o = r2_eres_q + (sgl_q ? 14'sd831 : -14'sd513);
wire signed [13:0] r3_b14   = (r3_ovf & oe) ? r3_b14_o : r3_b14_n;
wire [10:0]        r3_bexp  = (~sgl_q & den_q) ? {10'd0, r2_carry_q} : {r3_b14[11] ^ r3_b14[10], r3_b14[9:0]};
wire               r3_den   = sgl_q ? (den_q & (r2_eres_q < -14'sd126)) : (den_q & ~r2_carry_q);

logic [63:0] rnd_result;
logic [31:0] rnd_set;
logic        rnd_fr;
logic        rnd_fi;
logic        rnd_den;

always_comb begin
	rnd_set = 32'd0;
	rnd_fr  = up_q;
	rnd_fi  = inexact_q;
	rnd_den = 1'b0;

	if (int_q) begin
		rnd_result       = {31'h7FFC0000, r_sign & (r2_ival_q == 32'd0), r2_ival_q};
		rnd_set[B_VXCVI] = r2_iovf_q;
		rnd_fr           = up_q & ~r2_iovf_q;
		rnd_fi           = inexact_q & ~r2_iovf_q;
		rnd_set[B_XX]    = rnd_fi;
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
			rnd_result = {r_sign ^ neg_q, r3_bexp, r2_frac_q};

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
	end
end

// S_PACK -> S_DONE registers
logic [63:0] fin_result;
logic [31:0] fin_set;
logic        fin_fr;
logic        fin_fi;
logic        fin_fprf_we;
logic        fin_den;
logic        fin_compare;
logic        fin_simple;
logic [3:0]  fin_cmp_cr;

wire        pack_vx       = |(fin_set & VX_ALL);
wire        pack_suppress = (pack_vx & fpscr_q[B_VE]) | (fin_set[B_ZX] & fpscr_q[B_ZE]);
wire [4:0]  pack_fprf     = fprf_of(fin_result, fin_den);
wire [31:0] pack_fpscr_a  = fpscr_update(fpscr_q, fin_set, 1'b1,
                                         fin_fr & ~pack_suppress, fin_fi & ~pack_suppress,
                                         fin_fprf_we & ~pack_suppress, pack_fprf);
wire [31:0] pack_fpscr_c  = fpscr_update(fpscr_q, fin_set, 1'b0, 1'b0, 1'b0,
                                         1'b1, {fpscr_q[16], fin_cmp_cr});

// Front-to-back handoff (back_free strictly S_IDLE: severs external resp_ready
// from internal back-end datapath registers)
wire back_free   = (state == S_IDLE);
wire hand_spec   = (fstate == F_SPEC);
wire hand_data   = (fstate == F_MUL4) | (fstate == F_DIV_END) | (fstate == F_RSQ);
wire hand_now    = back_free & (hand_spec | hand_data);

wire need_pre    = (od_q.use_a & ka_q.den) | (od_q.use_b & kb_q.den) | (od_q.use_c & kc_q.den);
wire sb_eff      = kb_q.s ^ od_q.sub;
wire s_prod      = ka_q.s ^ kc_q.s;

// Registered output stage (S_DONE)
logic [63:0] out_result;
logic        out_result_we;
logic [31:0] out_fpscr;
logic [3:0]  out_cr;
logic        out_fex;
logic [31:0] out_set;
logic        out_fr;
logic        out_fi;
logic        out_fprf_we;
logic [4:0]  out_fprf;
logic        out_cmp;

always_ff @(posedge clk) begin
	// ---- Front-end ----
	case (fstate)
	F_IDLE: begin
		if (req_valid) begin
			a_q          <= a;
			b_q          <= b;
			c_q          <= c;
			ctl_op_q     <= ctl_op;
			ctl_single_q <= ctl_single;
			ctl_rc_q     <= ctl_rc;
			fpscr_i_q    <= fpscr_in;
			fstate       <= F_CLASS;
		end
	end

	F_CLASS: begin
		ka_q        <= ka_w;
		kb_q        <= kb_w;
		kc_q        <= kc_w;
		od_q        <= od_w;
		cmp_hi_lt_q <= (a_q[62:32] < b_q[62:32]);
		cmp_hi_gt_q <= (a_q[62:32] > b_q[62:32]);
		cmp_hi_eq_q <= (a_q[62:32] == b_q[62:32]);
		cmp_lo_lt_q <= (a_q[31:0]  < b_q[31:0]);
		cmp_lo_gt_q <= (a_q[31:0]  > b_q[31:0]);
		cmp_lo_eq_q <= (a_q[31:0]  == b_q[31:0]);
		fstate      <= F_OPND;
	end

	F_OPND: begin
		f_sgl         <= od_q.sgl;
		f_int         <= od_q.isint;
		f_div         <= od_q.div;
		f_rsq         <= od_q.rsq;
		f_neg         <= od_q.neg;
		f_rn          <= (fpu_op_t'(ctl_op_q) == FPU_CTIWZ) ? 2'b01 : fpscr_i_q[1:0];
		f_fpscr       <= fpscr_i_q;
		sp_op_q       <= ctl_op_q;
		nan_pick_q    <= nan_pick_w;
		cmp_mag_lt_q  <= cmp_hi_lt_q | (cmp_hi_eq_q & cmp_lo_lt_q);
		cmp_mag_gt_q  <= cmp_hi_gt_q | (cmp_hi_eq_q & cmp_lo_gt_q);
		cmp_eq_bits_q <= (a_q[63] == b_q[63]) & cmp_hi_eq_q & cmp_lo_eq_q;

		mx <= a_m; ex <= a_e;
		my <= c_m; ey <= c_e;
		mz <= b_m; ez <= b_e;
		s_p_f  <= s_prod;
		s_z_f  <= sb_eff;
		p_zero <= ka_q.zero | kc_q.zero;
		z_zero <= kb_q.zero;

		case (fpu_op_t'(ctl_op_q))
		FPU_ADD, FPU_SUB: begin
			my <= 53'h10000000000000; ey <= -14'sd52;
			s_p_f  <= ka_q.s;
			p_zero <= ka_q.zero;
		end
		FPU_MUL: begin
			mz     <= 53'd0;
			s_z_f  <= s_prod;
			z_zero <= 1'b1;
		end
		FPU_DIV: begin
			s_p_f <= ka_q.s ^ kb_q.s;
		end
		FPU_RES: begin
			mx    <= 53'h10000000000000; ex <= -14'sd52;
			s_p_f <= kb_q.s;
		end
		FPU_RSP, FPU_CTIW, FPU_CTIWZ: begin
			mx     <= 53'd0;
			s_p_f  <= kb_q.s;
			s_z_f  <= kb_q.s;
			p_zero <= 1'b1;
		end
		default: ;
		endcase

		if (sp_valid_w)     fstate <= F_SPEC1;
		else if (need_pre)  fstate <= F_PREA;
		else if (od_q.div)  fstate <= F_DIV0;
		else if (od_q.rsq)  fstate <= F_RSQ;
		else if ((fpu_op_t'(ctl_op_q) == FPU_ADD) | (fpu_op_t'(ctl_op_q) == FPU_SUB))
		                    fstate <= F_ALGN1;
		else                fstate <= F_MUL1;
	end

	F_SPEC1: begin
		if (od_q.simple) begin
			sp_res_q       <= op_cmp ? b_q : simple_res;
			sp_set_q       <= op_cmp ? cmp_set : 32'd0;
			sp_fprf_we_q   <= op_cmp;
			sp_is_simple_q <= ~op_cmp;
			sp_is_cmp_q    <= op_cmp;
			sp_cmp_cr_q    <= cmp_cc;
		end
		else begin
			sp_res_q       <= sp_result;
			sp_set_q       <= sp_set;
			sp_fprf_we_q   <= sp_fprf_we;
			sp_is_simple_q <= 1'b0;
			sp_is_cmp_q    <= 1'b0;
			sp_cmp_cr_q    <= 4'd0;
		end
		fstate <= F_SPEC;
	end

	F_PREA: begin
		case (pre_phase)
			3'd0: begin pre_in_q  <= pre_in;                                pre_phase <= 3'd1; end
			3'd1: begin pre_lz_q  <= pre_lz;                                pre_phase <= 3'd2; end
			3'd2: begin pre_sh1_q <= shl53_coarse(pre_in_q, pre_lz_q[5:3]); pre_phase <= 3'd3; end
			3'd3: begin pre_out_q <= shl53_fine(pre_sh1_q, pre_lz_q[2:0]);  pre_phase <= 3'd4; end
			default: begin
				mx        <= pre_out_q;
				ex        <= ex - pre_adj;
				pre_phase <= 3'd0;
				fstate    <= F_PREB;
			end
		endcase
	end

	F_PREB: begin
		case (pre_phase)
			3'd0: begin pre_in_q  <= pre_in;                                pre_phase <= 3'd1; end
			3'd1: begin pre_lz_q  <= pre_lz;                                pre_phase <= 3'd2; end
			3'd2: begin pre_sh1_q <= shl53_coarse(pre_in_q, pre_lz_q[5:3]); pre_phase <= 3'd3; end
			3'd3: begin pre_out_q <= shl53_fine(pre_sh1_q, pre_lz_q[2:0]);  pre_phase <= 3'd4; end
			default: begin
				mz        <= pre_out_q;
				ez        <= ez - pre_adj;
				pre_phase <= 3'd0;
				fstate    <= F_PREC;
			end
		endcase
	end

	F_PREC: begin
		case (pre_phase)
			3'd0: begin pre_in_q  <= pre_in;                                pre_phase <= 3'd1; end
			3'd1: begin pre_lz_q  <= pre_lz;                                pre_phase <= 3'd2; end
			3'd2: begin pre_sh1_q <= shl53_coarse(pre_in_q, pre_lz_q[5:3]); pre_phase <= 3'd3; end
			3'd3: begin pre_out_q <= shl53_fine(pre_sh1_q, pre_lz_q[2:0]);  pre_phase <= 3'd4; end
			default: begin
				my        <= pre_out_q;
				ey        <= ey - pre_adj;
				pre_phase <= 3'd0;
				fstate    <= f_div ? F_DIV0 : f_rsq ? F_RSQ : F_MUL1;
			end
		endcase
	end

	F_MUL1: begin
		e_prod_q  <= ex + ey;
		ez_m108_q <= ez - 14'sd108;
		fstate    <= F_MUL2;
	end

	F_MUL2: begin
		pp_mid_q    <= {1'b0, pp_lh} + {1'b0, pp_hl};
		pp_hl_cat_q <= {pp_hh, pp_ll};
		e_win_f     <= m_pin ? ez_m108_q : e_prod_q;
		sr_f        <= m_pin ? 8'd0 : m_big ? 8'd163 : m_dist[7:0];
		fstate      <= F_MUL3;
	end

	F_ALGN1: begin
		e_prod_q    <= ex + ey;
		ez_m108_q   <= ez - 14'sd108;
		a_dist_q    <= ex - ez + 14'sd56;
		pp_hl_cat_q <= {1'b0, mx, 52'd0};
		pp_mid_q    <= 54'd0;
		fstate      <= F_ALGN2;
	end

	F_ALGN2: begin
		e_win_f <= a_pin ? ez_m108_q : e_prod_q;
		sr_f    <= a_pin ? 8'd0 : a_big ? 8'd163 : a_dist_q[7:0];
		fstate  <= F_MUL3;
	end

	F_MUL3: begin
		p_sum_q          <= p_sum;
		{zal1_q, zst1_q} <= algn_c;
		fstate           <= F_MUL4;
	end

	F_MUL4: if (back_free) begin
		p_q   <= p_sum_q;
		{zal, zst} <= algn_f;
		e_win <= e_win_f;
		sr    <= sr_f;
		state <= S_ADD1;
		if (z_zero & ~p_zero) begin
			r_q      <= {56'd0, p_sum_q};
			r_sign   <= s_p_f;
			r_sticky <= 1'b0;
			lz_q     <= p_sum_q[105] ? 8'd56 : 8'd57;
			rzero_q  <= 1'b0;
			state    <= S_NORM1;
		end
	end

	F_DIV0: begin
		d_div      <= mz;
		d_init_mx  <= mx;
		d_init_sub <= {1'b0, mx} - {1'b0, mz};
		d_three    <= {2'b00, mz} + {1'b0, mz, 1'b0};
		d_cnt      <= f_sgl ? 5'd13 : 5'd27;
		fstate     <= F_DIV1;
	end

	F_DIV1: begin
		d_rem  <= ~d_init_sub[53] ? d_init_sub[52:0] : d_init_mx;
		d_quo  <= {56'd0, ~d_init_sub[53]};
		fstate <= F_DIV;
	end

	F_DIV: begin
		d_rem <= d_next;
		d_quo <= d_quo_next;
		if (d_cnt == 5'd0)
			fstate <= F_DIV_END;
		else
			d_cnt <= d_cnt - 5'd1;
	end

	F_DIV_END: if (back_free) begin
		r_q      <= f_sgl ? {d_quo[28:0], 133'd0} : {d_quo, 105'd0};
		r_sign   <= s_p_f;
		r_sticky <= (d_rem != 53'd0);
		e_win    <= ex - ez - 14'sd161;
		lz_q     <= {7'd0, ~(f_sgl ? d_quo[28] : d_quo[56])};
		rzero_q  <= 1'b0;
		state    <= S_NORM1;
	end

	F_RSQ: if (back_free) begin
		fin_result  <= {1'b0, rsq_bexp, rsqrte_table({rsq_top[0], mz[51:48]}), 45'd0};
		fin_set     <= 32'd0;
		fin_fr      <= 1'b0;
		fin_fi      <= 1'b0;
		fin_fprf_we <= 1'b1;
		fin_den     <= 1'b0;
		fin_compare <= 1'b0;
		fin_simple  <= 1'b0;
		state       <= S_PACK;
	end

	default: ; // F_SPEC handled by hand_now below
	endcase

	// ---- Back-end ----
	case (state)
	S_ADD1: begin
		{as_cb0_q, as0_q} <= as0_w;
		{zp_b0_q,  zp0_q} <= zp0_w;
		state <= S_ADD2;
	end

	S_ADD2: begin
		{as_cb1_q, as1_q} <= as1_w;
		{zp_b1_q,  zp1_q} <= zp1_w;
		state <= S_ADD3;
	end

	S_ADD3: begin
		as2_q    <= as2_w[53:0];
		zp2_q    <= zp2_w[53:0];
		as_neg_q <= eff_sub & as2_w[55];
		state    <= S_ADD4;
	end

	S_ADD4: begin
		r_q      <= as_neg_q ? {zp2_q, zp1_q, zp0_q} : {as2_q, as1_q, as0_q};
		r_sign   <= as_neg_q ? s_z : s_p;
		r_sticky <= zst;
		if (~eff_sub) begin
			lz_q    <= add_lz_eff;
			rzero_q <= 1'b0;
			state   <= S_NORM1;
		end
		else if (sub_z_big | sub_p_big) begin
			lz_q    <= sub_lz;
			rzero_q <= 1'b0;
			state   <= S_NORM1;
		end
		else begin
			state <= S_LZC1;
		end
	end

	S_LZC1: begin
		lzc_nz_q <= lzc_nz_w;
		for (int g = 0; g < 11; g++) lzc_grp_q[g] <= lzc_grp_w[g];
		state <= S_LZC2;
	end

	S_LZC2: begin
		lz_q    <= lzc_final_w;
		rzero_q <= (lzc_final_w == 8'd162) & ~r_sticky;
		state   <= S_NORM1;
	end

	S_NORM1: begin
		norm1_q <= shl162_coarse(r_q, lz_q[7:4]);
		top0_q  <= e_win + 14'sd161 - $signed({6'd0, lz_q});
		state   <= S_NORM2;
	end

	S_NORM2: begin
		norm_q     <= shl162_fine(norm1_q, lz_q[3:0]);
		tiny0_q    <= n2_tiny0;
		tiny1_q    <= n2_tiny1;
		top_fin0_q <= (~int_q & n2_tiny0 & ue) ? n2_top0_u : top0_q;
		top_fin1_q <= (~int_q & n2_tiny1 & ue) ? n2_top1_u : n2_top1;
		l0_q       <= n2_l0_w;
		l1_q       <= n2_l1_w;
		tc0_q      <= n2_tc0_w;
		tc1_q      <= n2_tc1_w;
		state      <= S_NORM3;
	end

	S_NORM3: begin
		w_q      <= norm[161:98];
		w_sticky <= r_sticky | st_w;
		tiny_q   <= ~int_q & tiny_sel;
		den_q    <= ~int_q & tiny_sel & ~ue;
		top_q    <= n_fix ? top_fin1_q : top_fin0_q;
		l_q      <= n_fix ? l1_q       : l0_q;
		tc_q     <= n_fix ? tc1_q      : tc0_q;
		k_q      <= sgl_q ? {40'd0, norm[161:138]} : {11'd0, norm[161:109]};
		rb_q     <= sgl_q ? norm[137] : norm[108];
		sk_q     <= r_sticky | (sgl_q ? st_s : st_d);
		state    <= (int_q | (tiny_sel & ~ue)) ? S_SHIFT1 : S_RND1;
	end

	S_SHIFT1: begin
		sh1_q    <= sh_c_v;
		sh1_st_q <= sh_c_s;
		state    <= S_SHIFT2;
	end

	S_SHIFT2: begin
		sh2_q    <= sh_f_v;
		sh2_st_q <= sh_f_s;
		state    <= S_SHIFT3;
	end

	S_SHIFT3: begin
		k_q   <= sh2_q[128:65];
		rb_q  <= sh2_q[64];
		sk_q  <= w_sticky | sh2_st_q | (|sh2_q[63:0]);
		state <= S_RND1;
	end

	S_RND1: begin
		kr_q      <= {1'b0, k_q} + {64'd0, rnd_up};
		up_q      <= rnd_up;
		inexact_q <= rnd_inexact;
		state     <= S_RND2;
	end

	S_RND2: begin
		r2_iovf_q <= i2_iovf;
		r2_ival_q <= i2_ival;
		if (sgl_q) begin
			r2_eres_q    <= s2_eres;
			r2_frac_q    <= {s2_carry ? 23'd0 : s2_snorm[22:0], 29'd0};
			r2_is_zero_q <= (kr_q[24:0] == 25'd0);
			r2_carry_q   <= s2_carry;
		end
		else if (den_q) begin
			r2_eres_q    <= 14'sd0;
			r2_frac_q    <= kr_q[51:0];
			r2_is_zero_q <= (kr_q[52:0] == 53'd0);
			r2_carry_q   <= kr_q[52];
		end
		else begin
			r2_eres_q    <= d2_eres;
			r2_frac_q    <= kr_q[53] ? 52'd0 : kr_q[51:0];
			r2_is_zero_q <= 1'b0;
			r2_carry_q   <= kr_q[53];
		end
		state <= S_RND3;
	end

	S_RND3: begin
		fin_result  <= rnd_result;
		fin_set     <= rnd_set;
		fin_fr      <= rnd_fr;
		fin_fi      <= rnd_fi;
		fin_fprf_we <= ~int_q;
		fin_den     <= rnd_den;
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
			out_set       <= 32'd0;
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
			out_set       <= fin_set;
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
			out_set       <= fin_set;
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

	default: ;
	endcase

	// ---- Front-to-back handoff ----
	if (hand_now) begin
		sgl_q   <= f_sgl;
		int_q   <= f_int;
		neg_q   <= f_neg;
		rn_q    <= f_rn;
		fpscr_q <= f_fpscr;
		s_p     <= s_p_f;
		s_z     <= s_z_f;
		fstate  <= F_IDLE;

		if (hand_spec) begin
			fin_result  <= sp_res_q;
			fin_set     <= sp_set_q;
			fin_fr      <= 1'b0;
			fin_fi      <= 1'b0;
			fin_fprf_we <= sp_fprf_we_q;
			fin_den     <= 1'b0;
			fin_compare <= sp_is_cmp_q;
			fin_simple  <= sp_is_simple_q;
			fin_cmp_cr  <= sp_cmp_cr_q;
			state       <= S_PACK;
		end
	end

	if (fstate == F_IDLE)
		pre_phase <= 3'd0;

	if (reset | flush) begin
		fstate      <= F_IDLE;
		state       <= S_IDLE;
		pre_phase   <= 3'd0;
		fin_compare <= 1'b0;
		fin_simple  <= 1'b0;
	end
end

assign req_ready   = (fstate == F_IDLE);
assign resp_valid  = (state == S_DONE);
assign result      = out_result;
assign result_we   = out_result_we;
assign fpscr_out   = out_fpscr;
assign cr_out      = out_cr;
assign fex         = out_fex;
assign set_out     = out_set;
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

	// 8-entry in-order FP Completion Queue commit port (CQ -> WB)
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

// Pack/unpack the 12 sticky FPSCR exception bits (0x1FF80700 minus reserved bit 10)
function automatic logic [11:0] pack_set12(input logic [31:0] s);
	pack_set12 = {s[28:19], s[9:8]};
endfunction

function automatic logic [31:0] unpack_set12(input logic [11:0] p);
	unpack_set12 = {3'd0, p[11:2], 9'd0, p[1:0], 8'd0};
endfunction

// ---- Pipelined DSP FPU core ----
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

// 4-entry request-order FIFO linking pipe responses to direct port vs CQ slot
logic [3:0]  fo_queued;
logic [2:0]  fo_slot [4];
logic [1:0]  fo_head, fo_tail;
logic [2:0]  fo_count;

// 8-entry in-order FP Completion Queue (packed 2D FF array: 0 M10Ks, 0 pass-through muxes)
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
	logic        vx;
	logic        fr;
	logic        fi;
	logic        fprf_we;
	logic [4:0]  fprf;
	logic        is_cmp;
	logic [3:0]  cr_val;
} cq_entry_t;

cq_entry_t [7:0] cq;
logic [7:0] cq_valid_v;
logic [7:0] cq_pend_v;
logic [2:0] cq_head, cq_tail;
logic [3:0] cq_cnt;

assign cq_count = cq_cnt;
assign cq_full  = (cq_cnt == 4'd8);
assign cq_empty = (cq_cnt == 4'd0);

wire req_can_accept = pipe_req_ready & (fo_count < 3'd4) & (~req_cq_push | ~cq_full);
wire req_fire       = req_valid & req_can_accept;
assign req_ready    = req_can_accept;

wire fo_head_queued = (fo_count != 3'd0) & fo_queued[fo_head];
wire pipe_to_cq     = pipe_resp_valid & fo_head_queued;
wire pipe_to_direct = pipe_resp_valid & ~fo_head_queued;
assign pipe_resp_ready = fo_head_queued ? 1'b1 : resp_ready;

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

// CQ head pop & registered commit output stage
wire cq_head_ready = (cq_cnt != 4'd0) & ~cq_pend_v[cq_head];
wire cq_do_pop     = cq_head_ready & (~cq_pop_valid | cq_pop_ready);

cq_entry_t cq_h;
assign cq_h = cq[cq_head];

// Fast flat FPSCR commit merge with 1-cycle CQ output-stage bypass:
// When an uncommitted fpscr_wr entry sits in cq_pop_valid, forward its merged
// cq_pop_fpscr_out so back-to-back CQ pops never lose sticky FPSCR flags.
wire        cq_fwd_fpscr  = cq_pop_valid & cq_pop_fpscr_wr;
wire [31:0] cq_base_fpscr = cq_fwd_fpscr ? cq_pop_fpscr_out : arch_fpscr_in;
wire [11:0] base_set12    = pack_set12(cq_base_fpscr);
wire        arch_vx       = |(arch_fpscr_in & 32'h01F80700);
wire        base_vx       = cq_fwd_fpscr ? cq_pop_fpscr_out[29] : arch_vx;
wire [31:0] cq_h_set32    = unpack_set12(cq_h.set12);
wire [3:0]  cq_new_exc4   = {
	|(cq_h.set12[11:9] & ~base_set12[11:9]),
	|(cq_h.set12[8:6]  & ~base_set12[8:6]),
	|(cq_h.set12[5:3]  & ~base_set12[5:3]),
	|(cq_h.set12[2:0]  & ~base_set12[2:0])
};
wire        cq_h_vx       = base_vx | cq_h.vx;
wire        cq_h_ox       = cq_base_fpscr[28] | cq_h.set12[11];
wire        cq_h_ux       = cq_base_fpscr[27] | cq_h.set12[10];
wire        cq_h_zx       = cq_base_fpscr[26] | cq_h.set12[9];
wire        cq_h_xx       = cq_base_fpscr[25] | cq_h.set12[8];
wire        cq_h_fex      = (cq_h_vx & cq_base_fpscr[7]) | (cq_h_ox & cq_base_fpscr[6]) |
                            (cq_h_ux & cq_base_fpscr[5]) | (cq_h_zx & cq_base_fpscr[4]) |
                            (cq_h_xx & cq_base_fpscr[3]);
wire        cq_h_fx       = cq_base_fpscr[31] | (|cq_new_exc4);
wire [31:0] cq_h_fpscr_or = cq_base_fpscr | cq_h_set32;

logic [31:0] cq_h_fpscr_merged;
always_comb begin
	if (cq_h.fpscr_wr) begin
		cq_h_fpscr_merged        = cq_h_fpscr_or;
		cq_h_fpscr_merged[31]    = cq_h_fx;
		cq_h_fpscr_merged[30]    = cq_h_fex;
		cq_h_fpscr_merged[29]    = cq_h_vx;
		if (~cq_h.is_cmp) begin
			cq_h_fpscr_merged[18] = cq_h.fr;
			cq_h_fpscr_merged[17] = cq_h.fi;
		end
		if (cq_h.fprf_we) begin
			cq_h_fpscr_merged[16:12] = cq_h.is_cmp ? {cq_base_fpscr[16], cq_h.fprf[3:0]} : cq_h.fprf;
		end
	end
	else begin
		cq_h_fpscr_merged = cq_base_fpscr;
	end
end
wire [3:0]  cq_h_cr_merged = cq_h.is_cmp ? cq_h.cr_val : cq_h_fpscr_merged[31:28];

always_comb begin
	cq_fpr_busy = 32'd0;
	for (int i = 0; i < 8; i++) begin
		if (cq_valid_v[i] & cq[i].frd_wr)
			cq_fpr_busy[cq[i].frd] = 1'b1;
	end
	if (cq_pop_valid & cq_pop_frd_we)
		cq_fpr_busy[cq_pop_frd] = 1'b1;
end

always_ff @(posedge clk) begin
	if (req_fire) begin
		fo_queued[fo_tail] <= req_cq_push;
		fo_slot[fo_tail]   <= cq_tail;
		fo_tail            <= fo_tail + 2'd1;
	end
	if (pipe_resp_valid & pipe_resp_ready & (fo_count != 3'd0))
		fo_head <= fo_head + 2'd1;

	case ({req_fire, pipe_resp_valid & pipe_resp_ready & (fo_count != 3'd0)})
		2'b10:   fo_count <= fo_count + 3'd1;
		2'b01:   fo_count <= fo_count - 3'd1;
		default: ;
	endcase

	if (req_fire & req_cq_push) begin
		cq[cq_tail].pc       <= req_pc;
		cq[cq_tail].insn     <= req_insn;
		cq[cq_tail].frd      <= req_frd;
		cq[cq_tail].frd_wr   <= req_frd_wr;
		cq[cq_tail].fpscr_wr <= req_fpscr_wr;
		cq[cq_tail].cr_wr    <= req_cr_wr;
		cq[cq_tail].cr_fld   <= req_cr_fld;
		cq_valid_v[cq_tail]  <= 1'b1;
		cq_pend_v[cq_tail]   <= 1'b1;
		cq_tail              <= cq_tail + 3'd1;
	end

	if (pipe_to_cq) begin
		cq[fo_slot[fo_head]].value    <= pipe_result;
		cq[fo_slot[fo_head]].we       <= pipe_result_we;
		cq[fo_slot[fo_head]].set12    <= pack_set12(pipe_set_out);
		cq[fo_slot[fo_head]].vx       <= |(pipe_set_out & 32'h01F80700);
		cq[fo_slot[fo_head]].fr       <= pipe_fr_out;
		cq[fo_slot[fo_head]].fi       <= pipe_fi_out;
		cq[fo_slot[fo_head]].fprf_we  <= pipe_fprf_we_out;
		cq[fo_slot[fo_head]].fprf     <= pipe_fprf_out;
		cq[fo_slot[fo_head]].is_cmp   <= pipe_cmp_out;
		cq[fo_slot[fo_head]].cr_val   <= pipe_cr_out;
		cq_pend_v[fo_slot[fo_head]]   <= 1'b0;
	end

	if (cq_do_pop) begin
		cq_valid_v[cq_head] <= 1'b0;
		cq_head             <= cq_head + 3'd1;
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

	case ({req_fire & req_cq_push, cq_do_pop})
		2'b10:   cq_cnt <= cq_cnt + 4'd1;
		2'b01:   cq_cnt <= cq_cnt - 4'd1;
		default: ;
	endcase

	if (reset | flush) begin
		fo_head      <= 2'd0;
		fo_tail      <= 2'd0;
		fo_count     <= 3'd0;
		cq_head      <= 3'd0;
		cq_tail      <= 3'd0;
		cq_cnt       <= 4'd0;
		cq_valid_v   <= 8'd0;
		cq_pend_v    <= 8'd0;
		cq_pop_valid <= 1'b0;
	end
	// Synchronous clear on reset forces cq into FF registers (0 M10Ks, 0 pass-through)
	if (reset) begin
		cq <= '0;
	end
end

// ---- Registered DSPPC604_fpscr wrapper ----
logic        fsys_v_q;
logic [4:0]  fsys_op_q;
logic [31:0] fsys_insn_q;
logic [31:0] fsys_fpscr_q;
logic [31:0] fsys_frb_q;
logic [31:0] fsys_next_w;
logic [3:0]  fsys_cr_w;

DSPPC604_fpscr u_fpscr (
	.op         (sys_op_t'(fsys_op_q)),
	.insn       (fsys_insn_q),
	.fpscr      (fsys_fpscr_q),
	.frb        (fsys_frb_q),
	.fpscr_next (fsys_next_w),
	.cr_field   (fsys_cr_w)
);

always_ff @(posedge clk) begin
	fsys_v_q     <= fsys_valid & ~reset & ~flush;
	fsys_op_q    <= fsys_op;
	fsys_insn_q  <= fsys_insn;
	fsys_fpscr_q <= fsys_fpscr_in;
	fsys_frb_q   <= fsys_frb_lo;

	fsys_resp_valid <= fsys_v_q & ~reset & ~flush;
	fsys_fpscr_out  <= fsys_next_w;
	fsys_cr_out     <= fsys_cr_w;
end
assign fsys_fex_out = fsys_fpscr_out[30];

// ---- Registered D2 -> WB lfs single-to-double denormal converter ----
logic        lfs_v_q;
logic [31:0] lfs_w_q;
fp_cls_t     lfs_cls_w;
assign lfs_cls_w = fp_classify_single(lfs_w_q);

always_ff @(posedge clk) begin
	lfs_v_q      <= lfs_valid_i & ~reset & ~flush;
	lfs_w_q      <= lfs_word_i;

	lfs_valid_o  <= lfs_v_q & ~reset & ~flush;
	lfs_double_o <= fp_single_to_double(lfs_w_q);
	lfs_cls_o    <= lfs_cls_w;
	lfs_is_den_o <= (lfs_w_q[30:23] == 8'd0) & (lfs_w_q[22:0] != 23'd0);
end

// ---- Registered stfs double-to-single converter ----
logic        stfs_v_q;
logic [63:0] stfs_d_q;

always_ff @(posedge clk) begin
	stfs_v_q     <= stfs_valid_i & ~reset & ~flush;
	stfs_d_q     <= stfs_double_i;

	stfs_valid_o <= stfs_v_q & ~reset & ~flush;
	stfs_word_o  <= fp_double_to_single(stfs_d_q);
end

endmodule

`default_nettype wire
