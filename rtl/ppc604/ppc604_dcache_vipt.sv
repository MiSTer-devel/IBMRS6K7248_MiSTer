// PowerPC 604 / 604e D1A->D1B->D2 VIPT Write-Back Data Cache & 2-Entry Coalescing Store Buffer
// - Switchable 16 KB (604, mode_604e=0) / 32 KB (604e, mode_604e=1) 4-way VIPT WB L1D
// - 32-byte lines, 64-bit wide per way in 100% reset-free Cyclone V M10Ks (32 data + 4 tag + 1 PLRU)
// - 4-KB virtual page synonym protection in 32 KB 604e mode + 2-set DMA/L2 snoops
// - D1A->D1B registers raw M10K tag/data/PLRU + MMU RPN/WIMG/fault outputs with zero combinational cone
// - D1B->D2 performs 20-bit 4-way RPN compare, 1-hot way index, 2-slot SB PA/byte CAM & reservation match
// - D2: 4:1 registered way mux + 2-entry x 64-bit Coalescing Store Buffer per-byte CAM forwarding and
//   speculative rollback on WB flush, MSR[LE] XOR 7/6/4/0 munging, exact unmunged/munged DAR on
//   0x0600 Alignment vs 0x0300 DSI, lwarx/stwcx. snoop-cleared granule, and dcbz, dcbf, dcbst, dcbi,
//   icbi, dcbt, dcbtst (non-faulting L2->L1 background prefetch)

`default_nettype none

module ppc604_dcache_vipt (
	input  wire         clk,
	input  wire         reset,

	// Mode & supervisor controls
	input  wire         mode_604e,        // 0: 16 KB (128 sets), 1: 32 KB (256 sets + PA[12] synonym guard)
	input  wire         msr_le,           // MSR[LE]: little-endian XOR 7/6/4/0 munging & alignment traps
	input  wire         msr_dr,           // MSR[DR]: for DABR[BT] translation match
	input  wire         hid0_dce,         // HID0[DCE]
	input  wire         hid0_dlock,       // HID0[DLOCK]
	input  wire         hid0_dcfi,        // HID0[DCFI] flash invalidate pulse
	input  wire  [31:0] dabr,             // SPR 1013: {DABR[0:28], BT, DW, DR}

	output logic        dcache_ready,     // Sweep complete
	output logic        sb_drain_empty,   // Store Buffer + background prefetch drained (for sync/eieio/PLL)

	// EX -> D1 pipeline request port
	input  wire         ex_valid,
	output logic        ex_ready,
	input  wire  [31:0] ex_ea,            // Unmunged effective address from EX AGU
	input  wire  [31:0] ex_insn,          // Raw instruction word for MPC604 0x0600 DSISR encoding
	input  wire         ex_we,            // Store / stwcx. / dcbz / dcbi
	input  wire         ex_rd,            // Load / lwarx / dcbst / dcbf / icbi
	input  wire  [2:0]  ex_cop,           // 0:WORD, 1:ZERO(dcbz), 2:FLUSH(dcbf), 3:STORE(dcbst), 4:INVAL(dcbi), 5:ICBI, 6:DCBT, 7:DCBTST
	input  wire  [3:0]  ex_size,          // 1, 2, 4, or 8 bytes
	input  wire         ex_sext,          // Halfword sign-extend (lha/lhau)
	input  wire         ex_brev,          // Byte-reversed (lhbrx/lwbrx/sthbrx/stwbrx)
	input  wire         ex_ljust,         // String left-justified (lswi/lswx/stswi/stswx)
	input  wire  [6:0]  ex_str_bytes,     // Total string byte count on first string op (0 otherwise)
	input  wire         ex_is_fp,         // Floating-point load/store
	input  wire         ex_is_fsgl,       // Single-precision FP in memory (lfs*/stfs*)
	input  wire         ex_wconv_pre,     // 1 if ex_wdata[31:0] is already converted for stfs*
	input  wire         ex_is_multi,      // lmw / stmw
	input  wire         ex_is_ext,        // eciwx / ecowx
	input  wire  [1:0]  ex_resv,          // 0:NONE, 1:SET(lwarx), 2:STORE(stwcx.)
	input  wire  [63:0] ex_wdata,         // Store data (32-bit in [31:0] or 64-bit double in [63:0])

	// Synchronous VIPT DTLB interface (connects directly to ppc604_mmu)
	output logic        mmu_d_req,
	output logic [31:0] mmu_d_ea,
	output logic        mmu_d_store,
	output logic        mmu_d_is_dcbz,
	output logic        mmu_d_is_hint,
	output logic        mmu_d_is_resv,
	output logic        mmu_d_is_ext,
	input  wire         mmu_d1_valid,
	input  wire         mmu_d1_hit,
	input  wire         mmu_d1_miss,
	input  wire  [19:0] mmu_d1_rpn,
	input  wire  [3:0]  mmu_d1_wimg,
	input  wire         mmu_d1_dsi_fault,
	input  wire         mmu_d1_align_fault,
	input  wire  [31:0] mmu_d1_dsisr,
	input  wire         mmu_ptw_busy,

	// Coherent Page-Table Walker slave port (from ppc604_mmu)
	input  wire         ptw_req,
	input  wire         ptw_we,
	input  wire  [31:2] ptw_addr,
	input  wire  [3:0]  ptw_be,
	input  wire  [31:0] ptw_wdata,
	output logic        ptw_ack,
	output logic [31:0] ptw_rdata,

	// D2 -> WB response & precise commit/flush handshake
	output logic        d2_resp_valid,
	input  wire         wb_ready,
	input  wire         wb_older_busy,    // 1 while WB holds an older unretired faultable op
	output logic [63:0] d2_rdata,
	output logic        d2_rdata_denorm,  // Single-precision denormal flag for WB lfs
	output logic        d2_stwcx_ok,      // stwcx. reservation hit outcome for CR0
	output logic        d2_store_alloc,   // Allocated speculative Store Buffer entry awaiting wb_store_commit
	output logic        d2_exc_valid,
	output logic        d2_exc_is_align,  // 1: 0x0600 Alignment, 0: 0x0300 DSI / DABR
	output logic [31:0] d2_dsisr,
	output logic [31:0] d2_dar,
	input  wire         wb_store_commit,  // Marks oldest uncommitted Store Buffer entry committed
	input  wire         wb_flush,         // Flushes D1, D2, and all uncommitted Store Buffer entries

	// icbi forward port to L1I
	output logic        icbi_req,
	output logic [31:5] icbi_addr,
	input  wire         icbi_ack,

	// External L2 / DMA snoop port
	input  wire         snoop_req,
	input  wire         snoop_we,
	input  wire  [31:5] snoop_addr,
	output logic        snoop_ack,

	// L2 / system memory master port
	output logic        mem_req,
	output logic        mem_we,
	output logic        mem_line,
	output logic        mem_dcbz,
	output logic [31:2] mem_addr,
	output logic [3:0]  mem_be,
	output logic [255:0] mem_wdata,
	input  wire         mem_ack,
	input  wire  [255:0] mem_rdata,

	// PMU event pulses
	output logic        pmu_l1d_hit,
	output logic        pmu_l1d_miss,
	output logic        pmu_dcache_stall
);

	localparam logic [2:0] COP_WORD   = 3'd0;
	localparam logic [2:0] COP_ZERO   = 3'd1; // dcbz
	localparam logic [2:0] COP_FLUSH  = 3'd2; // dcbf
	localparam logic [2:0] COP_STORE  = 3'd3; // dcbst
	localparam logic [2:0] COP_INVAL  = 3'd4; // dcbi
	localparam logic [2:0] COP_ICBI   = 3'd5; // icbi
	localparam logic [2:0] COP_DCBT   = 3'd6; // dcbt
	localparam logic [2:0] COP_DCBTST = 3'd7; // dcbtst

	localparam logic [1:0] RESV_NONE  = 2'd0;
	localparam logic [1:0] RESV_SET   = 2'd1; // lwarx
	localparam logic [1:0] RESV_STORE = 2'd2; // stwcx.

	localparam int WAYS = 4;
	localparam int SETS = 256;            // 256 sets in 604e (32 KB), 128 sets in 604 (16 KB)
	localparam int TAG_W = 22;            // {valid, dirty, rpn[19:0]}

	typedef struct packed {
		logic        valid;
		logic        dirty;
		logic [19:0] rpn;
	} l1d_tag_t;

	// MPC604 hardware-measured 0x0600 Alignment DSISR compact 12-bit encoder & 32-bit expander
	function automatic logic [11:0] align_d12_of(input logic [31:0] insn);
		logic [4:0] rd;
		logic       unused_i;
		begin
			unused_i = &{1'b0, insn[20:11], insn[0]};
			rd = (insn[31:26] == 6'd31 && insn[10:1] == 10'd1014) ? 5'd8 : insn[25:21];
			align_d12_of = (insn[31:26] == 6'd31)
				? {insn[2:1], insn[6],  insn[10:7],  rd ^ {5{1'b0 & unused_i}}}
				: {2'b00,     insn[26], insn[30:27], rd};
		end
	endfunction

	function automatic logic [31:0] expand_align_dsisr(input logic [11:0] d12);
		expand_align_dsisr = {15'd0, d12[11:5], d12[4:0], d12[4:0] - 5'd1};
	endfunction

	// MPC604 hardware-measured stfs double-to-single truncation (no rounding)
	function automatic logic [31:0] stfs_double_to_single(input logic [63:0] d);
		logic [52:0] m;
		logic [10:0] shift;
		logic        unused_m;
		begin
			shift    = 11'd897 - d[62:52];
			m        = (shift >= 11'd24) ? 53'd0 : ({1'b1, d[51:0]} >> shift[4:0]);
			unused_m = &{1'b0, m[52], m[28:0]};
			if (d[62:52] <= 11'd896)
				stfs_double_to_single = {d[63], 8'd0, m[51:29] ^ {23{1'b0 & unused_m}}};
			else
				stfs_double_to_single = {d[63:62], d[58:29]};
		end
	endfunction

	function automatic logic [2:0] plru_touch(input logic [2:0] tree, input logic [1:0] w);
		begin
			plru_touch    = tree;
			plru_touch[0] = ~w[1];
			if (w[1]) plru_touch[2] = ~w[0];
			else      plru_touch[1] = ~w[0];
		end
	endfunction

	function automatic logic [2:0] le_xor_of(
		input logic       le_en,
		input logic [2:0] cop,
		input logic [3:0] sz
	);
		begin
			if (~le_en || (cop != COP_WORD)) le_xor_of = 3'b000;
			else if (sz == 4'd1)             le_xor_of = 3'b111;
			else if (sz == 4'd2)             le_xor_of = 3'b110;
			else if (sz == 4'd4)             le_xor_of = 3'b100;
			else                             le_xor_of = 3'b000;
		end
	endfunction

	// =========================================================================
	// 100% Reset-Free M10K Arrays: 32 Data M10Ks + 4 Tag M10Ks + 1 PLRU M10K
	// =========================================================================
	logic [9:0]            data_raddr;
	logic [9:0]            data_waddr;
	logic [63:0]           data_wdata;
	logic [7:0]            way_byte_we [0:WAYS-1];
	logic [63:0]           way_rdata_raw [0:WAYS-1];

	genvar gw, gb;
	generate
		for (gw = 0; gw < WAYS; gw++) begin : g_way_data
			for (gb = 0; gb < 8; gb++) begin : g_byte
				(* ramstyle = "M10K, no_rw_check" *) logic [7:0] data_ram [0:1023];
				always_ff @(posedge clk) begin
					if (way_byte_we[gw][gb])
						data_ram[data_waddr] <= data_wdata[8*gb +: 8];
					way_rdata_raw[gw][8*gb +: 8] <= data_ram[data_raddr];
				end
			end
		end
	endgenerate

	logic [7:0]            tag_raddr;
	logic [7:0]            tag_waddr;
	logic [TAG_W-1:0]      tag_wdata;
	logic [WAYS-1:0]       tag_we;
	logic [TAG_W-1:0]      tag_raw_q [0:WAYS-1];

	generate
		for (gw = 0; gw < WAYS; gw++) begin : g_way_tag
			(* ramstyle = "M10K, no_rw_check" *) logic [TAG_W-1:0] tag_ram [0:SETS-1];
			always_ff @(posedge clk) begin
				if (tag_we[gw])
					tag_ram[tag_waddr] <= tag_wdata;
				tag_raw_q[gw] <= tag_ram[tag_raddr];
			end
		end
	endgenerate

	l1d_tag_t tag_ram_q [0:WAYS-1];
	always_comb begin
		for (int w = 0; w < WAYS; w++)
			tag_ram_q[w] = l1d_tag_t'(tag_raw_q[w]);
	end

	(* ramstyle = "M10K, no_rw_check" *) logic [2:0] plru_ram [0:SETS-1];
	logic                  plru_we;
	logic [7:0]            plru_waddr;
	logic [2:0]            plru_wdata;
	logic [2:0]            plru_ram_q;
	logic                  plru_coll_q;
	logic [2:0]            plru_wdata_q;

	always_ff @(posedge clk) begin
		if (plru_we)
			plru_ram[plru_waddr] <= plru_wdata;
		plru_ram_q <= plru_ram[tag_raddr];
	end

	wire [2:0] d1a_plru_val = plru_coll_q ? plru_wdata_q : plru_ram_q;

	// =========================================================================
	// Pipeline Registers (D1A, D1B, D2), Store Buffer, Reservation & FSM State
	// =========================================================================
	typedef struct packed {
		logic [31:0] ea;
		logic [11:0] align_d12;
		logic        fmt_done;
		logic        we;
		logic        rd;
		logic [2:0]  cop;
		logic [3:0]  size;
		logic        sext;
		logic        brev;
		logic        ljust;
		logic [6:0]  str_bytes;
		logic        is_fp;
		logic        is_fsgl;
		logic        wconv_pre;
		logic        is_multi;
		logic        is_ext;
		logic [1:0]  resv;
		logic [63:0] wdata;
	} req_op_t;

	// D1A stage registers (M10K + synchronous MMU readout stage; zero logic after MMU/M10K!)
	logic                  d1a_valid_q;
	logic                  d1a_stale_q;      // Set if D1A waited behind a stalled stage / M10K write and needs re-read
	req_op_t               d1a_op_q;
	logic                  d1a_pass2_q;      // 1 when D1A is executing pass 2 of an unaligned BE op
	logic [7:0]            d1a_set_idx_q;
	logic [2:0]            d1a_orig_off_q;

	// 2-entry non-shifting FIFO for younger D1B/D1A ops set aside when D2/D1B borrows D1A
	logic [1:0]            saved_cnt_q;
	logic                  saved_head_q;
	req_op_t               saved_op_q [0:1];
	(* keep = 1 *) req_op_t saved_head_op;
	assign saved_head_op = saved_head_q ? saved_op_q[1] : saved_op_q[0];

	// D1B stage registers (registered M10K + MMU outputs feeding FF-to-FF tag compare, 4:1 way mux & SB CAM)
	logic                  d1b_valid_q;
	logic                  d1b_stale_q;      // Set ONLY if non-idle FSM ran while D1B was waiting
	req_op_t               d1b_op_q;
	logic                  d1b_pass2_q;
	logic [7:0]            d1b_set_idx_q;
	logic [2:0]            d1b_orig_off_q;
	logic [2:0]            d1b_ea_munged_lo3_q;
	(* dont_merge *) logic [11:3] d1b_cam_ea_lo_q;
	logic                  d1b_align_pre_q;
	logic                  d1b_dabr_hit_q;
	logic                  d1b_cross_dw_q;
	logic [2:0]            d1b_bsel_idx_q [0:3];
	logic [3:0]            d1b_bsel_p0_q;
	logic [3:0]            d1b_bsel_en_q;
	logic                  d1b_bsel_sext_q;
	logic                  d1b_bsel_hi_en_q;
	logic                  d1b_bsel_hi_p0_q;
	logic [WAYS-1:0]       d1b_tag_valid_q;
	logic [19:0]           d1b_tag_rpn_q [0:WAYS-1];
	logic [63:0]           d1b_way_data_q [0:WAYS-1];
	logic [2:0]            d1b_plru_q;
	logic                  d1b_mmu_valid_q;
	logic                  d1b_mmu_hit_q;
	logic                  d1b_mmu_miss_q;
	logic [19:0]           d1b_mmu_rpn_q;
	(* dont_merge *) logic [19:0] d1b_tag_mmu_rpn_q;
	logic [3:2]            d1b_mmu_wimg_q;
	logic                  d1b_mmu_dsi_q;
	logic                  d1b_mmu_align_q;
	logic [5:0]            d1b_mmu_dsisr6_q;

	// D2 stage registers (Hard D1B -> D2 boundary with pre-muxed 64-bit hit data!)
	logic                  d2_valid_q;
	req_op_t               d2_op_q;
	logic                  d2_pass2_q;
	logic [7:0]            d2_set_idx_q;
	logic [2:0]            d2_orig_off_q;
	logic [2:0]            d2_bsel_idx_q [0:3];
	logic [3:0]            d2_bsel_p0_q;
	logic [3:0]            d2_bsel_en_q;
	logic                  d2_bsel_sext_q;
	logic                  d2_bsel_hi_en_q;
	logic                  d2_bsel_hi_p0_q;
	logic [1:0]            d2_sb_pa_hit_q;
	(* maxfan = 12 *) logic [1:0] d2_sb_byte_hit_q [0:7];
	logic                  d2_resv_match_q;
	logic                  d2_is_stwcx_q;
	logic                  d2_is_lwarx_q;
	logic                  d2_non_spec_q;
	logic                  d2_is_word_q;
	logic                  d2_is_hint_q;
	logic                  d2_is_icbi_q;
	logic                  d2_fast_imm_q;
	logic                  d2_fast_ld_q;
	logic                  d2_fast_st_q;
	logic                  d2_fast_cop_q;
	(* dont_merge *) logic d2_fsm_mmu_q;
	(* dont_merge *) logic d2_fsm_word_q;
	(* dont_merge *) logic d2_fsm_cop_q;
	(* dont_merge *) logic d2_fsm_icbi_q;
	(* dont_merge *) logic d2_fsm_zero_q;
	logic                  d2_p2_cand_q;
	logic                  d2_data_stale_q;
	logic [63:0]           d2_hit_way_dw_q;
	logic [4:0]            d2_hit_lfs_p_q;
	(* maxfan = 8 *) logic d2_init_hit_01_q;
	(* maxfan = 8 *) logic d2_init_hit_23_q;
	(* maxfan = 16 *) logic [1:0] d2_init_way_idx_q;
	logic                  d2_hit_ovr_en_q;
	logic                  d2_hit_ovr_val_q;
	logic                  d2_way_ovr_en_q;
	logic [1:0]            d2_way_ovr_idx_q;
	logic [2:0]            d2_plru_q;
	logic                  d2_mmu_valid_q;
	logic                  d2_mmu_hit_q;
	logic                  d2_mmu_miss_q;
	(* maxfan = 16 *) logic [19:0] d2_rpn_q;
	logic [3:2]            d2_wimg_hi_q;
	(* dont_merge *) logic [3:2]  d2_sb_wimg_q;
	logic                  d2_exc_valid_q;
	logic                  d2_exc_align_q;
	logic [6:0]            d2_dsi7_q;
	logic [11:3]           d2_ea_munged_lo_q;
	(* dont_merge *) logic [28:0] d2_cam_pa_dw_q;
	logic                  d2_cross_dw_q;

	// Resolved D2 buffers for multi-cycle operations (refill / uncached / pass-2)
	(* maxfan = 16 *) logic d2_resolved_q;
	logic [63:0]           d2_resolved_dw_q;
	logic [63:0]           d2_pass0_dw_q;    // Pass-0 pre-rotated load bytes

	// Saved Pass-0 store metadata for unaligned BE doubleword-crossing stores
	logic [28:0]           p0_st_pa_dw_q;
	logic [7:0]            p0_st_set_q;
	logic [1:0]            p0_st_way_q;
	logic                  p0_st_way_v_q;
	logic                  p0_st_ci_q;
	logic                  p0_st_wt_q;
	logic [7:0]            p0_st_be_q;

	// 2-Entry x 64-Bit Coalescing Store Buffer (reset-gated valid/commit/ptrs; reset-free addr/BE/data!)
	logic [1:0]            sb_valid_q;
	logic [1:0]            sb_comm_q;
	logic [1:0]            sb_pair_q;        // 1 on pass-0 of a 2-entry unaligned BE store pair (commits together)
	logic [1:0]            sb_unc_q;         // 1 if CI, WT, or DCE=0 (requires external mem_req write)
	logic [28:0]           sb_pa_dw_q [0:1]; // Physical doubleword address PA[31:3]
	logic [7:0]            sb_set_q   [0:1];
	logic [1:0]            sb_way_q   [0:1];
	logic [7:0]            sb_be_q    [0:1];
	logic [63:0]           sb_data_q  [0:1];
	logic [1:0]            sb_way_valid_q;
	(* maxfan = 32 *) logic       sb_head;          // Next entry to drain
	(* maxfan = 8  *) logic       sb_head_cam_q;    // Replicated local copy for 1-LUT6 D2 byte-CAM mux
	(* maxfan = 16 *) logic       sb_commit_ptr;    // Next speculative entry awaiting wb_store_commit
	(* maxfan = 32 *) logic       sb_tail;          // Next free slot to allocate
	(* maxfan = 32 *) logic [1:0] sb_count;
	(* maxfan = 32 *) logic [1:0] sb_comm_cnt_q;    // Registered committed-entry count
	(* maxfan = 32 *) logic       sb_has_comm_q;    // Registered (sb_comm_cnt_q != 0)

	// lwarx / stwcx. 32-byte physical reservation granule
	logic                  resv_valid_q;
	logic [31:5]           resv_pa_q;

	// 1-Entry Non-Faulting Background Prefetch Latch (dcbt / dcbtst)
	logic                  pf_pend_q;
	logic [19:0]           pf_rpn_q;
	logic [7:0]            pf_set_q;

	// Cache & Coherency Controller FSM: Explicit 27-bit One-Hot (0-LUT state decode, 2-LUT transitions)
	localparam int B_SWEEP       = 0;
	localparam int B_IDLE        = 1;
	localparam int B_MMU_WAIT    = 2;
	localparam int B_D1_RELAUNCH = 3;
	localparam int B_SYN_CHK     = 4;
	localparam int B_SYN_RES     = 5;
	localparam int B_WB_RD       = 6;
	localparam int B_WB_REQ      = 7;
	localparam int B_FILL_REQ    = 8;
	localparam int B_FILL_WR     = 9;
	localparam int B_ZERO_WR     = 10;
	localparam int B_UNC_REQ     = 11;
	localparam int B_ICBI_REQ    = 12;
	localparam int B_SB_UNC_REQ  = 13;
	localparam int B_SB_LOOK     = 14;
	localparam int B_SB_RES      = 15;
	localparam int B_SNOOP_RD    = 16;
	localparam int B_SNOOP_RES   = 17;
	localparam int B_PTW_LOOK    = 18;
	localparam int B_PTW_RES     = 19;
	localparam int B_PTW_MEM     = 20;
	localparam int B_PF_LOOK     = 21;
	localparam int B_PF_RES      = 22;
	localparam int B_COP_INV     = 23;
	localparam int B_FSM_WR      = 24;
	localparam int B_TAG_LAT     = 25;
	localparam int B_VIC_SEL     = 26;
	localparam int B_PRI_TAG     = 27;

	typedef enum logic [27:0] {
		S_SWEEP       = (28'd1 << B_SWEEP),
		S_IDLE        = (28'd1 << B_IDLE),
		S_MMU_WAIT    = (28'd1 << B_MMU_WAIT),
		S_D1_RELAUNCH = (28'd1 << B_D1_RELAUNCH),
		S_SYN_CHK     = (28'd1 << B_SYN_CHK),
		S_SYN_RES     = (28'd1 << B_SYN_RES),
		S_WB_RD       = (28'd1 << B_WB_RD),
		S_WB_REQ      = (28'd1 << B_WB_REQ),
		S_FILL_REQ    = (28'd1 << B_FILL_REQ),
		S_FILL_WR     = (28'd1 << B_FILL_WR),
		S_ZERO_WR     = (28'd1 << B_ZERO_WR),
		S_UNC_REQ     = (28'd1 << B_UNC_REQ),
		S_ICBI_REQ    = (28'd1 << B_ICBI_REQ),
		S_SB_UNC_REQ  = (28'd1 << B_SB_UNC_REQ),
		S_SB_LOOK     = (28'd1 << B_SB_LOOK),
		S_SB_RES      = (28'd1 << B_SB_RES),
		S_SNOOP_RD    = (28'd1 << B_SNOOP_RD),
		S_SNOOP_RES   = (28'd1 << B_SNOOP_RES),
		S_PTW_LOOK    = (28'd1 << B_PTW_LOOK),
		S_PTW_RES     = (28'd1 << B_PTW_RES),
		S_PTW_MEM     = (28'd1 << B_PTW_MEM),
		S_PF_LOOK     = (28'd1 << B_PF_LOOK),
		S_PF_RES      = (28'd1 << B_PF_RES),
		S_COP_INV     = (28'd1 << B_COP_INV),
		S_FSM_WR      = (28'd1 << B_FSM_WR),
		S_TAG_LAT     = (28'd1 << B_TAG_LAT),
		S_VIC_SEL     = (28'd1 << B_VIC_SEL),
		S_PRI_TAG     = (28'd1 << B_PRI_TAG)
	} dc_state_t;

	(* syn_encoding = "user" *) dc_state_t state;
	dc_state_t             fsm_next_state_q;
	dc_state_t             fsm_tag_ret_state_q;
	logic [WAYS-1:0]       fsm_way_pinned_q;
	logic [1:0]            fsm_d2_vic_way_q;
	logic                  fsm_d2_vic_dirty_q;
	logic [19:0]           fsm_d2_vic_rpn_q;
	logic                  fsm_lat_any_hit_q;
	logic [1:0]            fsm_lat_hit_way_q;
	logic                  fsm_lat_hit_dirty_q;
	logic [1:0]            fsm_lat_vic_way_q;
	logic                  fsm_lat_vic_dirty_q;
	logic [19:0]           fsm_lat_vic_rpn_q;
	logic [2:0]            fsm_lat_plru_q;
	logic [7:0]            sweep_idx_q;
	logic                  dcfi_pend_q;
	logic                  wb_rd_capt_q;
	logic [1:0]            wb_capt_idx_q;
	logic                  wb_rd_done_q;

	// Registered M10K write buffer for FSM lookup states (severs M10K-read -> tag-eq -> M10K-write critical path!)
	logic [WAYS-1:0]       fsm_wr_tag_we_q;
	logic [7:0]            fsm_wr_tag_addr_q;
	logic [TAG_W-1:0]      fsm_wr_tag_data_q;
	logic [1:0]            fsm_wr_data_way_q;
	logic [7:0]            fsm_wr_byte_we_q;
	logic [9:0]            fsm_wr_data_addr_q;
	logic [63:0]           fsm_wr_data_q;
	logic                  fsm_snoop_ack_q;
	logic                  fsm_ptw_ack_q;
	logic [31:0]           fsm_ptw_rdata_q;
	logic                  fsm_sb_pop_q;

	// FSM working registers
	logic [1:0]            fsm_owner_q;      // 0: D2 demand/cop, 1: SB miss/unc, 2: Snoop, 3: Background PF
	logic [19:0]           fsm_rpn_q;
	logic [7:0]            fsm_req_set_q;    // Primary target set
	logic [7:0]            fsm_cur_set_q;    // Active set for WB / invalidate
	logic [1:0]            fsm_way_q;
	(* maxfan = 16 *) logic [1:0] fsm_beat_q;
	logic                  fsm_after_wb_fill_q;
	logic                  fsm_after_wb_zero_q;
	logic                  fsm_snoop_set2_q; // 32 KB mode second snoop set pending
	logic                  fsm_snoop_we_q;
	logic                  fsm_unc_lo_q;     // Second 32-bit word of 64-bit uncached op
	logic                  fsm_unc_no_lo_q;  // Registered (d2_st_dw_be[3:0] == 4'b0000) for S_UNC_REQ
	logic [31:0]           fsm_unc_hi_q;
	logic [1:0]            fsm_sb_dw_q;      // Registered sb_pa_dw_q[sb_head][1:0] for S_FILL_WR merge
	logic [7:0]            fsm_sb_be_q;      // Registered sb_be_q[sb_head] for S_FILL_WR / S_SB_UNC_REQ
	logic                  fsm_sb_no_lo_q;   // Registered (sb_be_q[sb_head][3:0] == 4'b0000) for do_pop
	(* maxfan = 16 *) logic fsm_sb_merge_beat_q;
	logic [63:0]           line_buf_q [0:3]; // Shared 256-bit reset-free buffer (S_WB_RD / S_FILL_REQ)
	logic [19:0]           wb_rpn_q;

	// =========================================================================
	// Store Buffer Status & Age-Ordered Per-Byte CAM Forwarding
	// =========================================================================
	logic [1:0]            sb_comm_count;

	always_comb begin
		sb_comm_count = 2'd0;
		for (int i = 0; i < 2; i++) begin
			if (sb_valid_q[i] && sb_comm_q[i])
				sb_comm_count = sb_comm_count + 2'd1;
		end
	end

	assign dcache_ready   = ~state[B_SWEEP] & ~dcfi_pend_q;
	assign sb_drain_empty = (sb_count == 2'd0) & ~pf_pend_q & state[B_IDLE];

	// =========================================================================
	// D1A Stage Combinational Precompute (100% FF-driven from d1a_op_q; ZERO MMU/M10K logic!)
	// =========================================================================
	logic [2:0]            d1a_le_xor;
	logic [2:0]            d1a_ea_munged_lo3;
	logic                  d1a_align_w, d1a_align_le, d1a_align_s, d1a_align_z, d1a_align_pre;
	logic                  d1a_dabr_hit;
	logic                  d1a_cross_dw;

	always_comb begin
		d1a_le_xor        = le_xor_of(msr_le, d1a_op_q.cop, d1a_op_q.size);
		d1a_ea_munged_lo3 = d1a_op_q.ea[2:0] ^ d1a_le_xor;

		// Alignment checks on pass 0 (unmunged EA)
		d1a_align_w = ~d1a_pass2_q & (d1a_op_q.cop == COP_WORD) & (d1a_op_q.rd | d1a_op_q.we) &
		              (d1a_op_q.is_multi | d1a_op_q.is_fp | (d1a_op_q.size == 4'd8) | (d1a_op_q.resv != RESV_NONE)) &
		              (d1a_op_q.ea[1:0] != 2'b00);

		d1a_align_le = ~d1a_pass2_q & msr_le & (d1a_op_q.cop == COP_WORD) & (d1a_op_q.rd | d1a_op_q.we) &
		               (d1a_op_q.is_multi | d1a_op_q.ljust | (d1a_op_q.str_bytes != 7'd0) |
		                ((d1a_op_q.size == 4'd8) & (d1a_op_q.ea[2:0] != 3'b000)) |
		                ((d1a_op_q.size == 4'd4) & (d1a_op_q.ea[1:0] != 2'b00)) |
		                ((d1a_op_q.size == 4'd2) & d1a_op_q.ea[0]));

		d1a_align_s = ~d1a_pass2_q & (d1a_op_q.str_bytes != 7'd0) &
		              (({1'b0, d1a_op_q.ea[11:0]} + {6'd0, d1a_op_q.str_bytes} - 13'd1) >= 13'd4096) &
		              ((d1a_op_q.ea[1:0] != 2'b00) | (&d1a_op_q.ea[27:12]));

		d1a_align_z = (d1a_op_q.cop == COP_ZERO) & (~hid0_dce | hid0_dlock);

		d1a_align_pre = ~d1a_op_q.is_ext &
		                ~((d1a_op_q.cop == COP_DCBT) | (d1a_op_q.cop == COP_DCBTST)) &
		                (d1a_align_w | d1a_align_le | d1a_align_s | d1a_align_z);

		// Unaligned BE op crossing 64-bit doubleword boundary
		d1a_cross_dw = ~d1a_pass2_q & ~msr_le & (d1a_op_q.cop == COP_WORD) & (d1a_op_q.rd | d1a_op_q.we) &
		               ~d1a_op_q.is_ext & (({1'b0, d1a_op_q.ea[2:0]} + d1a_op_q.size) > 4'd8);

		// DABR match (MPC604UM §2.1.2.3: loads/stores and dcbz, qualified by BT == MSR[DR])
		d1a_dabr_hit = (dabr[2] == msr_dr) & (d1a_op_q.ea[31:3] == dabr[31:3]) &
		               (((d1a_op_q.cop == COP_WORD) & ((d1a_op_q.rd & dabr[0]) | (d1a_op_q.we & dabr[1]))) |
		                ((d1a_op_q.cop == COP_ZERO) & dabr[1]));
	end

	// Precompute D2 load byte-lane selects in D1A (k=0..3 byte crossbar; k=4..7 word-aligned lfd 2:1 mux!)
	logic [2:0]            d1a_bsel_idx_c [0:3];
	logic [3:0]            d1a_bsel_p0_c;
	logic [3:0]            d1a_bsel_en_c;
	logic                  d1a_bsel_sext_c;
	logic                  d1a_bsel_hi_en_c;
	logic                  d1a_bsel_hi_p0_c;
	logic [3:0]            d1a_win_pos_tmp;

	always_comb begin
		d1a_win_pos_tmp  = 4'd0;
		d1a_bsel_sext_c  = (d1a_op_q.size == 4'd2) & ~d1a_op_q.brev & ~d1a_op_q.ljust & d1a_op_q.sext;
		d1a_bsel_hi_en_c = (d1a_op_q.size == 4'd8);
		d1a_bsel_hi_p0_c = d1a_pass2_q & d1a_orig_off_q[2] & (d1a_op_q.size == 4'd8);
		for (int k = 0; k < 4; k++) begin
			d1a_bsel_en_c[k] = 1'b0;
			d1a_win_pos_tmp  = {1'b0, d1a_orig_off_q};

			if (d1a_op_q.size == 4'd8) begin
				d1a_bsel_en_c[k] = 1'b1;
				d1a_win_pos_tmp  = {1'b0, d1a_orig_off_q} + (4'd7 - 4'(k));
			end else if (d1a_op_q.brev) begin
				if (d1a_op_q.size == 4'd4) begin
					d1a_bsel_en_c[k] = 1'b1;
					d1a_win_pos_tmp  = {1'b0, d1a_orig_off_q} + 4'(k);
				end else if (k < 2) begin
					d1a_bsel_en_c[k] = 1'b1;
					d1a_win_pos_tmp  = {1'b0, d1a_orig_off_q} + 4'(k);
				end
			end else if (d1a_op_q.ljust) begin
				if ((4'd3 - 4'(k)) < d1a_op_q.size)
					d1a_bsel_en_c[k] = 1'b1;
				d1a_win_pos_tmp = {1'b0, d1a_orig_off_q} + (4'd3 - 4'(k));
			end else if (d1a_op_q.size == 4'd1) begin
				if (k == 0)
					d1a_bsel_en_c[k] = 1'b1;
				d1a_win_pos_tmp = {1'b0, d1a_orig_off_q};
			end else if (d1a_op_q.size == 4'd2) begin
				if (k < 2) begin
					d1a_bsel_en_c[k] = 1'b1;
					d1a_win_pos_tmp  = {1'b0, d1a_orig_off_q} + (4'd1 - 4'(k));
				end
			end else begin
				d1a_bsel_en_c[k] = 1'b1;
				d1a_win_pos_tmp  = {1'b0, d1a_orig_off_q} + (4'd3 - 4'(k));
			end

			d1a_bsel_idx_c[k] = ~d1a_win_pos_tmp[2:0];
			d1a_bsel_p0_c[k]  = d1a_pass2_q & ~d1a_win_pos_tmp[3] & (d1a_bsel_en_c[k] | ((k >= 2) & d1a_bsel_sext_c));
		end
	end

	// Precompute store formatting (stfs truncation + byte-reverse/size justify) in D1A
	logic [31:0]           d1a_st_w32_c;
	logic [31:0]           d1a_st_fmt32_c;
	logic [63:0]           d1a_st_fmt64_c;

	always_comb begin
		if (d1a_op_q.is_fp & d1a_op_q.is_fsgl & ~d1a_op_q.wconv_pre)
			d1a_st_w32_c = stfs_double_to_single(d1a_op_q.wdata);
		else
			d1a_st_w32_c = d1a_op_q.wdata[31:0];

		if (d1a_op_q.brev) begin
			if (d1a_op_q.size == 4'd4)
				d1a_st_fmt32_c = {d1a_st_w32_c[7:0], d1a_st_w32_c[15:8], d1a_st_w32_c[23:16], d1a_st_w32_c[31:24]};
			else
				d1a_st_fmt32_c = {d1a_st_w32_c[7:0], d1a_st_w32_c[15:8], 16'd0};
		end else if (d1a_op_q.ljust) begin
			d1a_st_fmt32_c = d1a_st_w32_c;
		end else if (d1a_op_q.size == 4'd1) begin
			d1a_st_fmt32_c = {d1a_st_w32_c[7:0], 24'd0};
		end else if (d1a_op_q.size == 4'd2) begin
			d1a_st_fmt32_c = {d1a_st_w32_c[15:0], 16'd0};
		end else begin
			d1a_st_fmt32_c = d1a_st_w32_c;
		end

		d1a_st_fmt64_c = d1a_op_q.fmt_done
		                 ? d1a_op_q.wdata
		                 : ((d1a_op_q.size == 4'd8) ? d1a_op_q.wdata : {d1a_st_fmt32_c, 32'd0});
	end

	// =========================================================================
	// D1B Stage Combinational Logic: 3-LUT6 Balanced 20b Tag Eq, 4:1 Way & Faults
	// =========================================================================
	function automatic logic [4:0] lfs_word_pred(input logic [30:0] w);
		lfs_word_pred = {(w[30:24] == 7'd0), ~w[23], (w[22:16] != 7'd0), (w[15:8] != 8'd0), (w[7:0] != 8'd0)};
	endfunction

	(* keep = 1 *) logic [WAYS-1:0] d1b_tag_lo_eq;
	(* keep = 1 *) logic [WAYS-1:0] d1b_tag_hi_eq;
	(* keep = 1 *) logic [1:0]      d1b_hit_way_idx_b [0:3];
	logic [1:0]            d1b_hit_way_idx;
	logic [4:0]            d1b_way_lfs_c [0:WAYS-1];
	logic                  d1b_exc_valid;
	logic                  d1b_exc_is_align;
	logic [6:0]            d1b_exc_dsi7;

	always_comb begin
		for (int w = 0; w < WAYS; w++) begin
			d1b_tag_lo_eq[w] = (d1b_tag_rpn_q[w][11:0] == d1b_tag_mmu_rpn_q[11:0]);
			d1b_tag_hi_eq[w] = d1b_tag_valid_q[w] & (d1b_tag_rpn_q[w][19:12] == d1b_tag_mmu_rpn_q[19:12]);
			d1b_way_lfs_c[w] = lfs_word_pred(d1b_orig_off_q[2] ? d1b_way_data_q[w][30:0] : d1b_way_data_q[w][62:32]);
		end

		d1b_hit_way_idx = {(d1b_tag_lo_eq[3] & d1b_tag_hi_eq[3]) | (d1b_tag_lo_eq[2] & d1b_tag_hi_eq[2]),
		                   (d1b_tag_lo_eq[3] & d1b_tag_hi_eq[3]) | (d1b_tag_lo_eq[1] & d1b_tag_hi_eq[1])};
		for (int b = 0; b < 4; b++) begin
			d1b_hit_way_idx_b[b] = {(d1b_tag_lo_eq[3] & d1b_tag_hi_eq[3]) | (d1b_tag_lo_eq[2] & d1b_tag_hi_eq[2]),
			                        (d1b_tag_lo_eq[3] & d1b_tag_hi_eq[3]) | (d1b_tag_lo_eq[1] & d1b_tag_hi_eq[1])};
		end

		// Exception priority: Pre-translation Alignment (0x0600) > MMU DSI (0x0300) >
		// dcbz W/I Alignment (0x0600) > DABR DSI (0x0300)
		d1b_exc_valid    = 1'b0;
		d1b_exc_is_align = 1'b0;
		d1b_exc_dsi7     = 7'd0;

		if (d1b_align_pre_q) begin
			d1b_exc_valid    = 1'b1;
			d1b_exc_is_align = 1'b1;
		end else if (d1b_mmu_valid_q & d1b_mmu_dsi_q) begin
			d1b_exc_valid    = 1'b1;
			d1b_exc_is_align = 1'b0;
			d1b_exc_dsi7     = {d1b_mmu_dsisr6_q[5:1], 1'b0, d1b_mmu_dsisr6_q[0]};
		end else if (d1b_mmu_valid_q & d1b_mmu_align_q) begin
			d1b_exc_valid    = 1'b1;
			d1b_exc_is_align = 1'b1;
		end else if (d1b_mmu_valid_q & d1b_mmu_hit_q & d1b_dabr_hit_q) begin
			d1b_exc_valid    = 1'b1;
			d1b_exc_is_align = 1'b0;
			d1b_exc_dsi7     = {4'b0000, d1b_op_q.we, 1'b1, 1'b0};
		end
	end

	// =========================================================================
	// D2 Stage: Pre-Muxed Hit DW, Flat 1-LUT6 2-Entry SB CAM & Byte Crossbar
	// =========================================================================
	logic [7:0]            d2_sb_any_byte;
	logic [7:0]            d2_sb_use_s1;
	(* keep = 1 *) logic [63:0] d2_sb_mux_dw;
	(* keep = 1 *) logic [63:0] d2_merged_dw;
	logic                  d2_raw_hit;
	logic                  d2_eff_hit;
	logic [1:0]            d2_eff_way;
	logic [28:0]           d2_pa_dw;
	logic                  d2_is_hint;
	logic                  d2_is_word;
	logic                  d2_is_ci;
	logic                  d2_is_wt;
	logic                  d2_is_unc;

	always_comb begin
		d2_raw_hit = d2_init_hit_01_q | d2_init_hit_23_q;
		d2_eff_hit = d2_hit_ovr_en_q ? d2_hit_ovr_val_q : d2_raw_hit;
		d2_eff_way = d2_way_ovr_en_q ? d2_way_ovr_idx_q : d2_init_way_idx_q;

		d2_pa_dw   = {d2_rpn_q, d2_ea_munged_lo_q[11:3]};
		d2_is_hint = d2_is_hint_q;
		d2_is_word = d2_is_word_q;
		d2_is_ci   = d2_wimg_hi_q[2];
		d2_is_wt   = d2_wimg_hi_q[3];
		d2_is_unc  = d2_is_word & (d2_is_ci | ~hid0_dce | (hid0_dlock & ~d2_eff_hit) |
		                           (d2_op_q.we & d2_is_wt & ~d2_eff_hit));

		// 1-LUT6 age-ordered 2-entry SB mux (5 inputs) -> 1-LUT6 merge (6 inputs)
		for (int b = 0; b < 8; b++) begin
			d2_sb_any_byte[b]      = |d2_sb_byte_hit_q[b];
			d2_sb_use_s1[b]        = d2_sb_byte_hit_q[b][1] & (~d2_sb_byte_hit_q[b][0] | ~sb_head_cam_q);
			d2_sb_mux_dw[8*b +: 8] = d2_sb_use_s1[b] ? sb_data_q[1][8*b +: 8] : sb_data_q[0][8*b +: 8];
			d2_merged_dw[8*b +: 8] = (|d2_sb_byte_hit_q[b])
			                         ? d2_sb_mux_dw[8*b +: 8]
			                         : (d2_resolved_q ? d2_resolved_dw_q[8*b +: 8] : d2_hit_way_dw_q[8*b +: 8]);
		end
	end

	// 4x8 byte crossbar for [31:0] + 1-LUT6 word-aligned lfd mux for [63:32]!
	(* keep = 1 *) logic [7:0] d2_m_byte [0:3];
	logic [63:0]           d2_rdata_comb;
	logic [4:0]            d2_res_lfs_p;
	logic [4:0]            d2_sb_lfs_p;
	logic [3:0]            d2_sb_hit_lfs;
	logic [4:0]            d2_mrg_lfs_p;

	always_comb begin
		for (int k = 0; k < 4; k++) begin
			d2_m_byte[k] = d2_merged_dw[8*d2_bsel_idx_q[k] +: 8];
			d2_rdata_comb[8*k +: 8] = d2_bsel_p0_q[k]
			                          ? d2_pass0_dw_q[8*k +: 8]
			                          : (d2_bsel_en_q[k]
			                             ? d2_m_byte[k]
			                             : {8{(k >= 2) & d2_bsel_sext_q & d2_m_byte[k][7]}});
		end
		d2_rdata_comb[63:32] = ~d2_bsel_hi_en_q ? 32'd0 :
		                       d2_bsel_hi_p0_q  ? d2_pass0_dw_q[63:32] :
		                       d2_orig_off_q[2] ? d2_merged_dw[31:0] :
		                                          d2_merged_dw[63:32];

		// 3-LUT lfs single-precision denormal detect using D1B->D2 pre-muxed byte predicates
		d2_res_lfs_p     = lfs_word_pred(d2_orig_off_q[2] ? d2_resolved_dw_q[30:0] : d2_resolved_dw_q[62:32]);
		d2_sb_lfs_p      = lfs_word_pred(d2_orig_off_q[2] ? d2_sb_mux_dw[30:0]     : d2_sb_mux_dw[62:32]);
		d2_sb_hit_lfs    = d2_orig_off_q[2] ? d2_sb_any_byte[3:0] : d2_sb_any_byte[7:4];
		d2_mrg_lfs_p[4]  = d2_sb_hit_lfs[3] ? d2_sb_lfs_p[4] : (d2_resolved_q ? d2_res_lfs_p[4] : d2_hit_lfs_p_q[4]);
		d2_mrg_lfs_p[3]  = d2_sb_hit_lfs[2] ? d2_sb_lfs_p[3] : (d2_resolved_q ? d2_res_lfs_p[3] : d2_hit_lfs_p_q[3]);
		d2_mrg_lfs_p[2]  = d2_sb_hit_lfs[2] ? d2_sb_lfs_p[2] : (d2_resolved_q ? d2_res_lfs_p[2] : d2_hit_lfs_p_q[2]);
		d2_mrg_lfs_p[1]  = d2_sb_hit_lfs[1] ? d2_sb_lfs_p[1] : (d2_resolved_q ? d2_res_lfs_p[1] : d2_hit_lfs_p_q[1]);
		d2_mrg_lfs_p[0]  = d2_sb_hit_lfs[0] ? d2_sb_lfs_p[0] : (d2_resolved_q ? d2_res_lfs_p[0] : d2_hit_lfs_p_q[0]);
	end

	assign d2_rdata        = d2_rdata_comb;
	assign d2_rdata_denorm = d2_mrg_lfs_p[4] & d2_mrg_lfs_p[3] & (d2_mrg_lfs_p[2] | d2_mrg_lfs_p[1] | d2_mrg_lfs_p[0]);

	// D2 Store 2-stage 4:1 + 2:1 cyclic 64-bit byte barrel rotator & byte-enable generation
	logic [15:0]           d2_st_base_be16;
	logic [15:0]           d2_st_sh_be16;
	(* keep = 1 *) logic [63:0] d2_st_rot4;
	logic [63:0]           d2_st_dw_data;
	logic [7:0]            d2_st_dw_be;

	always_comb begin
		d2_st_base_be16 = ~(16'hFFFF >> d2_op_q.size);
		d2_st_sh_be16   = d2_st_base_be16 >> d2_orig_off_q;
		case (d2_orig_off_q[1:0])
			2'd0: d2_st_rot4 = d2_op_q.wdata;
			2'd1: d2_st_rot4 = {d2_op_q.wdata[7:0],  d2_op_q.wdata[63:8]};
			2'd2: d2_st_rot4 = {d2_op_q.wdata[15:0], d2_op_q.wdata[63:16]};
			2'd3: d2_st_rot4 = {d2_op_q.wdata[23:0], d2_op_q.wdata[63:24]};
		endcase
		d2_st_dw_data   = d2_orig_off_q[2] ? {d2_st_rot4[31:0], d2_st_rot4[63:32]} : d2_st_rot4;
		d2_st_dw_be     = d2_pass2_q ? d2_st_sh_be16[7:0] : d2_st_sh_be16[15:8];
	end

	// Victim way selection in S_TAG_LAT using pre-registered fsm_way_pinned_q (3 LUT levels total!)
	logic [WAYS-1:0]       req_way_pinned;
	logic [WAYS-1:0]       vic_inv_unpin_c;
	logic [1:0]            plru_way_c;
	logic [1:0]            tag_lat_vic_way_c;
	logic                  tag_lat_vic_dirty_c;
	wire  [1:0]            pri_vic_way_c   = fsm_lat_vic_way_q;
	wire                   pri_vic_dirty_c = fsm_lat_vic_dirty_q;

	always_comb begin
		req_way_pinned = '0;
		for (int i = 0; i < 2; i++) begin
			if (sb_valid_q[i] && sb_way_valid_q[i] && ~sb_unc_q[i] && (sb_set_q[i] == fsm_req_set_q))
				req_way_pinned[sb_way_q[i]] = 1'b1;
		end
		vic_inv_unpin_c = ~{tag_ram_q[3].valid, tag_ram_q[2].valid,
		                    tag_ram_q[1].valid, tag_ram_q[0].valid} & ~fsm_way_pinned_q;
		plru_way_c      = d1a_plru_val[0] ? {1'b1, d1a_plru_val[2]} : {1'b0, d1a_plru_val[1]};
		if (|vic_inv_unpin_c) begin
			tag_lat_vic_way_c = vic_inv_unpin_c[0] ? 2'd0 :
			                    vic_inv_unpin_c[1] ? 2'd1 :
			                    vic_inv_unpin_c[2] ? 2'd2 : 2'd3;
		end else if (~fsm_way_pinned_q[plru_way_c]) begin
			tag_lat_vic_way_c = plru_way_c;
		end else begin
			tag_lat_vic_way_c = ~fsm_way_pinned_q[0] ? 2'd0 :
			                    ~fsm_way_pinned_q[1] ? 2'd1 :
			                    ~fsm_way_pinned_q[2] ? 2'd2 : 2'd3;
		end
		tag_lat_vic_dirty_c = tag_ram_q[tag_lat_vic_way_c].valid & tag_ram_q[tag_lat_vic_way_c].dirty;
	end

	// =========================================================================
	// D2 Completion / Stall / Store-Buffer Allocation Qualification
	// =========================================================================
	wire d2_is_stwcx      = d2_is_stwcx_q;
	wire d2_is_lwarx      = d2_is_lwarx_q;
	wire d2_stwcx_cond_ok = resv_valid_q & d2_resv_match_q;
	wire d2_do_store      = d2_is_word & d2_op_q.we & (~d2_is_stwcx | d2_stwcx_cond_ok);
	// 1-LUT6 2-entry Store Buffer free-space check (1 slot needed on single pass, 2 slots on pass 2)
	wire sb_has_space     = ~sb_count[1] & ~(d2_pass2_q & sb_count[0]);

	// Irreversible non-SB operations wait until WB has no older unretired faultable instruction (registered in D1->D2!)
	wire d2_needs_non_spec = d2_non_spec_q;

	// 2-LUT fast D2 hit/pass-2/FSM decode using D1->D2 predecoded d2_fast_*_q FFs
	wire d2_non_spec_blk = d2_needs_non_spec & wb_older_busy;
	wire d2_ld_data_ok   = (~d2_is_ci & hid0_dce & d2_eff_hit & ~d2_data_stale_q) | d2_resolved_q;
	wire d2_st_data_ok   = d2_is_ci | d2_is_wt | ~hid0_dce | hid0_dlock | d2_eff_hit;
	wire d2_body_ready_c = (d2_fast_ld_q  & d2_ld_data_ok) |
	                       (d2_fast_st_q  & ((d2_is_stwcx & ~d2_stwcx_cond_ok) | (d2_st_data_ok & sb_has_space))) |
	                       (d2_fast_cop_q & ((~hid0_dce & ~d2_is_icbi_q) | d2_resolved_q));
	wire d2_p2_body_c    = d2_p2_cand_q & (d2_op_q.rd ? d2_ld_data_ok : d2_st_data_ok);

	wire d2_hit_ready_fast = d2_valid_q & ~wb_flush & (d2_fast_imm_q | (~d2_non_spec_blk & d2_body_ready_c));

	wire d2_step_pass2 = d2_valid_q & ~wb_flush & ~d2_non_spec_blk & d2_p2_body_c;

	wire d2_need_fsm   = d2_valid_q & ~wb_flush & (
	                     d2_fsm_mmu_q |
	                     (~d2_non_spec_blk & (
	                         (d2_fsm_word_q & (d2_op_q.rd ? ~d2_ld_data_ok
	                                                      : (~(d2_is_stwcx & ~d2_stwcx_cond_ok) & ~d2_st_data_ok))) |
	                         (d2_fsm_cop_q  & ~(~hid0_dce & ~d2_fsm_icbi_q) & ~d2_resolved_q)
	                     )));

	logic d2_hit_ready_ref;
	logic d2_need_fsm_ref;
	logic d2_step_pass2_ref;

	always_comb begin
		d2_hit_ready_ref  = 1'b0;
		d2_need_fsm_ref   = 1'b0;
		d2_step_pass2_ref = 1'b0;

		if (d2_valid_q & ~wb_flush) begin
			if (d2_exc_valid_q) begin
				d2_hit_ready_ref = 1'b1;
			end else if (d2_is_hint) begin
				d2_hit_ready_ref = 1'b1;
			end else if (~d2_mmu_valid_q | d2_mmu_miss_q) begin
				d2_need_fsm_ref = 1'b1;
			end else if (d2_needs_non_spec & wb_older_busy) begin
				d2_hit_ready_ref = 1'b0;
			end else if (d2_is_word) begin
				if (d2_is_stwcx & ~d2_stwcx_cond_ok) begin
					d2_hit_ready_ref = 1'b1;
				end else if (d2_op_q.rd) begin
					if (d2_is_unc) begin
						if (d2_resolved_q) begin
							if (d2_cross_dw_q & ~d2_pass2_q) d2_step_pass2_ref = 1'b1;
							else                             d2_hit_ready_ref  = 1'b1;
						end else begin
							d2_need_fsm_ref = 1'b1;
						end
					end else if (d2_eff_hit & (~d2_data_stale_q | d2_resolved_q)) begin
						if (d2_cross_dw_q & ~d2_pass2_q) d2_step_pass2_ref = 1'b1;
						else                             d2_hit_ready_ref  = 1'b1;
					end else begin
						d2_need_fsm_ref = 1'b1;
					end
				end else begin
					if (d2_is_unc | d2_is_wt) begin
						if (d2_cross_dw_q & ~d2_pass2_q) d2_step_pass2_ref = 1'b1;
						else                             d2_hit_ready_ref  = sb_has_space;
					end else if (d2_eff_hit) begin
						if (d2_cross_dw_q & ~d2_pass2_q) d2_step_pass2_ref = 1'b1;
						else                             d2_hit_ready_ref  = sb_has_space;
					end else begin
						d2_need_fsm_ref = 1'b1;
					end
				end
			end else begin
				if (~hid0_dce & (d2_op_q.cop != COP_ICBI)) begin
					d2_hit_ready_ref = 1'b1;
				end else if (d2_resolved_q) begin
					d2_hit_ready_ref = 1'b1;
				end else begin
					d2_need_fsm_ref = 1'b1;
				end
			end
		end
	end

	assign d2_resp_valid   = state[B_IDLE] & d2_hit_ready_fast;
	assign d2_stwcx_ok     = d2_is_stwcx & d2_stwcx_cond_ok;
	assign d2_store_alloc  = d2_resp_valid & ~d2_exc_valid_q & d2_do_store;
	assign d2_exc_valid    = d2_exc_valid_q;
	assign d2_exc_is_align = d2_exc_align_q;
	assign d2_dsisr        = ~d2_exc_valid_q ? 32'd0 :
	                         d2_exc_align_q  ? expand_align_dsisr(d2_op_q.align_d12) :
	                                           {d2_dsi7_q[6:5], 2'b00, d2_dsi7_q[4:2], 2'b00, d2_dsi7_q[1], 1'b0, d2_dsi7_q[0], 20'd0};
	assign d2_dar          = d2_op_q.ea;

	wire d2_retiring = d2_resp_valid & wb_ready;
	wire d2_blocking = d2_valid_q & ~d2_retiring & ~wb_flush;

	// Fast 2-LUT store-buffer push qualification using D1->D2 registered d2_fast_st_q
	wire d2_store_push_idle_c = d2_valid_q & ~wb_flush & wb_ready &
	                            d2_fast_st_q & sb_has_space &
	                            (~d2_is_stwcx | (~wb_older_busy & d2_stwcx_cond_ok)) &
	                            d2_st_data_ok;
	wire d2_store_push_ok     = state[B_IDLE] & d2_store_push_idle_c;

	// Committed Store Buffer head classification
	wire sb_head_comm_cache = sb_valid_q[sb_head] & sb_comm_q[sb_head] & ~sb_unc_q[sb_head] & sb_way_valid_q[sb_head];
	wire sb_head_comm_other = sb_valid_q[sb_head] & sb_comm_q[sb_head] & (sb_unc_q[sb_head] | ~sb_way_valid_q[sb_head]);

	// Mux-free committed-other check across both SB slots (severs sb_head mux from ex_ready/d1_op_q!)
	wire sb_any_other_comm = (sb_comm_q[0] & (sb_unc_q[0] | ~sb_way_valid_q[0])) |
	                         (sb_comm_q[1] & (sb_unc_q[1] | ~sb_way_valid_q[1]));

	// Pause EX admission when FSM busy, snoop/PTW/DCFI pending, D2 stalled, or 2-entry Store Buffer needs drain
	wire urgent_bg_fast = snoop_req | ptw_req | hid0_dcfi | dcfi_pend_q |
	                      sb_comm_cnt_q[1] | (sb_has_comm_q & (sb_count[1] | (d2_valid_q & d2_pass2_q)));
	wire urgent_bg      = urgent_bg_fast | sb_any_other_comm;

	// Trigger 1-cycle registered M10K drain via S_FSM_WR (sb_head_comm_cache & urgent_bg == sb_head_comm_cache & urgent_bg_fast!)
	wire sb_drain_to_fsm_wr = state[B_IDLE] & sb_head_comm_cache & ~wb_store_commit & ~d2_step_pass2 &
	                          ((~d1b_valid_q & ~d1a_valid_q & ~ex_valid) | urgent_bg_fast |
	                           (d1b_valid_q & d1b_stale_q) | (~d1b_valid_q & d1a_valid_q & d1a_stale_q) |
	                           (saved_cnt_q != 2'd0) | (d2_valid_q & d2_need_fsm & ~wb_flush));

	assign ex_ready = state[B_IDLE] & ~d2_blocking &
	                  (saved_cnt_q == 2'd0) &
	                  ~(d1b_valid_q & d1b_stale_q) &
	                  ~(d1a_valid_q & d1a_stale_q) &
	                  ~urgent_bg & ~wb_flush;

	wire ex_launch = ex_valid & ex_ready;

	wire d1b_step_to_d2  = state[B_IDLE] & ~wb_flush & ~d2_step_pass2 & ~d2_blocking &
	                       d1b_valid_q & ~d1b_stale_q;
	wire d1b_blocking    = d1b_valid_q & ~d1b_step_to_d2 & ~wb_flush;
	wire d1a_step_to_d1b = state[B_IDLE] & ~wb_flush & ~d2_step_pass2 & ~d1b_blocking &
	                       d1a_valid_q & ~d1a_stale_q;

	// Decoupled stale-D1B / stale-D1A / saved-op relaunch strobes (mutually exclusive with higher-priority S_IDLE arms!)
	wire idle_relaunch_win = state[B_IDLE] & ~wb_flush & ~d2_valid_q &
	                         ~sb_has_comm_q & ~snoop_req & ~ptw_req;
	wire d1b_do_relaunch   = idle_relaunch_win & d1b_valid_q & d1b_stale_q;
	wire d1a_do_relaunch   = idle_relaunch_win & ~d1b_valid_q & d1a_valid_q & d1a_stale_q;
	wire d1_restore_saved  = idle_relaunch_win & ~d1b_valid_q & ~d1a_valid_q &
	                         ~wb_store_commit & (saved_cnt_q != 2'd0);

	wire do_pop_c      = (state[B_FILL_WR] & (fsm_beat_q == 2'd3) & (fsm_owner_q == 2'd1)) |
	                     (state[B_FSM_WR] & fsm_sb_pop_q) |
	                     (state[B_SB_UNC_REQ] & mem_ack & (fsm_unc_lo_q | fsm_sb_no_lo_q));

	// Pre-compare snoop_addr against d2_pa_dw and p0_st_pa_dw_q before per-slot muxing
	wire snoop_hit_d2_c = snoop_req & snoop_we & (d2_pa_dw[28:2]     == snoop_addr);
	wire snoop_hit_p0_c = snoop_req & snoop_we & (p0_st_pa_dw_q[28:2] == snoop_addr);

	// 1-LUT6 isolated D2 leaving-idle cone & 2-LUT lwarx retire strobe
	(* keep = 1 *) wire d2_leaving_idle_c = (wb_ready & (d2_fast_imm_q | (~(d2_needs_non_spec & wb_older_busy) & d2_body_ready_c))) |
	                                        (~(d2_needs_non_spec & wb_older_busy) & d2_p2_body_c);
	wire d2_lwarx_retire_c = state[B_IDLE] & wb_ready & d2_valid_q & ~wb_flush &
	                         ~wb_older_busy & d2_is_lwarx_q & d2_fast_ld_q & d2_ld_data_ok;
	logic fsm_resolved_nxt_c;

	// Pass-2 relaunch address for unaligned BE doubleword-crossing access
	wire [31:0] pass2_ea = {d2_op_q.ea[31:3] + 29'd1, 3'b000};

	// =========================================================================
	// M10K Read/Write Port & MMU Lookup Multiplexing
	// =========================================================================
	function automatic logic [7:0] calc_set_idx(input logic m604e, input logic bit12, input logic [6:0] lo7);
		calc_set_idx = {m604e & bit12, lo7};
	endfunction

	// Tag comparison helper for FSM secondary lookups: operates on REGISTERED S_TAG_LAT flip-flops!
	logic [WAYS-1:0]       fsm_raw_hit_vec;
	logic [WAYS-1:0]       fsm_raw_dirty_vec;
	logic                  fsm_tag_any_hit;
	logic [1:0]            fsm_tag_hit_way;
	logic                  fsm_tag_hit_dirty;

	always_comb begin
		for (int w = 0; w < WAYS; w++) begin
			fsm_raw_hit_vec[w]   = tag_ram_q[w].valid & (tag_ram_q[w].rpn == fsm_rpn_q);
			fsm_raw_dirty_vec[w] = tag_ram_q[w].dirty;
		end

		fsm_tag_any_hit   = fsm_lat_any_hit_q;
		fsm_tag_hit_way   = fsm_lat_hit_way_q;
		fsm_tag_hit_dirty = fsm_lat_hit_dirty_q;
	end

	logic                  wb_keep_clean_comb;

	always_comb begin
		automatic logic set_res_v;
		set_res_v =
		    (state[B_VIC_SEL] & (
		        (fsm_tag_any_hit & (d2_is_word | ((d2_op_q.cop == COP_STORE) & ~fsm_tag_hit_dirty))) |
		        (~fsm_tag_any_hit & ~mode_604e & ~d2_is_word & (d2_op_q.cop != COP_ZERO))
		    )) |
		    (state[B_SYN_RES] & (
		        (fsm_tag_any_hit & d2_valid_q &
		         ((d2_op_q.cop == COP_FLUSH) | (d2_op_q.cop == COP_STORE) | (d2_op_q.cop == COP_INVAL)) &
		         ~((d2_op_q.cop != COP_INVAL) & fsm_tag_hit_dirty)) |
		        (~fsm_tag_any_hit & (fsm_owner_q != 2'd3) & (d2_op_q.cop != COP_ZERO) & ~d2_is_word)
		    )) |
		    (state[B_WB_REQ]   & mem_ack & (fsm_owner_q == 2'd0) & ~fsm_after_wb_fill_q & ~fsm_after_wb_zero_q) |
		    (state[B_FILL_WR]  & (fsm_beat_q == 2'd3) & (fsm_owner_q == 2'd0)) |
		    (state[B_ZERO_WR]  & (fsm_beat_q == 2'd3)) |
		    (state[B_UNC_REQ]  & mem_ack & (fsm_unc_lo_q | fsm_unc_no_lo_q)) |
		    (state[B_ICBI_REQ] & icbi_ack) |
		    state[B_COP_INV];
		fsm_resolved_nxt_c = ~(state[B_D1_RELAUNCH] & d2_valid_q) & (d2_resolved_q | set_res_v);
	end

	logic [31:0]           rel_ea_comb;
	logic                  rel_we_comb;
	logic [2:0]            rel_cop_comb;
	logic [1:0]            rel_resv_comb;
	logic                  rel_ext_comb;
	logic [63:0]           fsm_way_dw_comb;
	logic [63:0]           ptw_dw_comb;
	logic [7:0]            data_w_sel_fwr_c;

	always_comb begin
		rel_ea_comb        = d2_valid_q ? d2_op_q.ea     : d1a_op_q.ea;
		rel_we_comb        = d2_valid_q ? d2_op_q.we     : d1a_op_q.we;
		rel_cop_comb       = d2_valid_q ? d2_op_q.cop    : d1a_op_q.cop;
		rel_resv_comb      = d2_valid_q ? d2_op_q.resv   : d1a_op_q.resv;
		rel_ext_comb       = d2_valid_q ? d2_op_q.is_ext : d1a_op_q.is_ext;
		wb_keep_clean_comb = ((fsm_owner_q == 2'd0) & (d2_op_q.cop == COP_STORE)) |
		                     ((fsm_owner_q == 2'd2) & ~fsm_snoop_we_q);
		fsm_way_dw_comb    = way_rdata_raw[state[B_WB_RD] ? fsm_way_q : fsm_tag_hit_way];
		ptw_dw_comb        = fsm_way_dw_comb;

		// Flat 4-way parallel M10K read address mux (holds read address across S_TAG_LAT so S_VIC_SEL/S_PTW_RES read M10K directly!)
		if (state[B_D1_RELAUNCH]) begin
			tag_raddr  = calc_set_idx(mode_604e, rel_ea_comb[12], rel_ea_comb[11:5]);
			data_raddr = {tag_raddr, rel_ea_comb[4:3]};
		end else if (state[B_SYN_CHK]) begin
			tag_raddr  = {~fsm_req_set_q[7], fsm_req_set_q[6:0]};
			data_raddr = {tag_raddr, 2'd0};
		end else if (state[B_WB_RD] | state[B_PRI_TAG] | state[B_SB_LOOK] |
		             state[B_SNOOP_RD] | state[B_PTW_LOOK] | state[B_PF_LOOK] | state[B_TAG_LAT]) begin
			tag_raddr  = fsm_cur_set_q;
			data_raddr = {fsm_cur_set_q,
			              ({2{state[B_WB_RD]}}                                                         & fsm_beat_q) |
			              ({2{state[B_PRI_TAG]  | (state[B_TAG_LAT] & fsm_tag_ret_state_q[B_VIC_SEL])}} & d2_ea_munged_lo_q[4:3]) |
			              ({2{state[B_SB_LOOK]}}                                                       & fsm_sb_dw_q) |
			              ({2{state[B_PTW_LOOK] | (state[B_TAG_LAT] & fsm_tag_ret_state_q[B_PTW_RES])}} & ptw_addr[4:3])};
		end else begin
			tag_raddr  = calc_set_idx(mode_604e, ex_ea[12], ex_ea[11:5]);
			data_raddr = {tag_raddr, ex_ea[4:3]};
		end

		// Flat 2-bit M10K data/tag write-port muxes (zero 28-state WideOr trees!)
		for (int w = 0; w < WAYS; w++)
			way_byte_we[w] = 8'h00;
		data_waddr = (state[B_FILL_WR] | state[B_ZERO_WR])
		             ? {fsm_req_set_q, fsm_beat_q}
		             : fsm_wr_data_addr_q;
		for (int b = 0; b < 8; b++) begin
			data_w_sel_fwr_c[b]  = ~state[B_FILL_WR] | (fsm_sb_merge_beat_q & fsm_sb_be_q[b]);
			data_wdata[8*b +: 8] = state[B_ZERO_WR]     ? 8'h00 :
			                       data_w_sel_fwr_c[b]  ? fsm_wr_data_q[8*b +: 8] :
			                                              line_buf_q[fsm_beat_q][8*b +: 8];
		end

		tag_we    = 4'b0000;
		tag_waddr = state[B_SWEEP]   ? sweep_idx_q :
		            state[B_WB_REQ]  ? fsm_cur_set_q :
		            (state[B_FILL_WR] | state[B_ZERO_WR] | state[B_COP_INV]) ? fsm_req_set_q :
		                               fsm_wr_tag_addr_q;
		tag_wdata = '0;

		plru_we    = 1'b0;
		plru_waddr = d2_set_idx_q;
		plru_wdata = plru_touch(d2_plru_q, d2_eff_way);

		// Defaults: MMU D1 launch port
		mmu_d_req     = 1'b0;
		mmu_d_ea      = ex_ea;
		mmu_d_store   = ex_we;
		mmu_d_is_dcbz = (ex_cop == COP_ZERO);
		mmu_d_is_hint = (ex_cop == COP_DCBT) | (ex_cop == COP_DCBTST);
		mmu_d_is_resv = (ex_resv != RESV_NONE);
		mmu_d_is_ext  = ex_is_ext;

		// Defaults: external buses
		mem_req    = 1'b0;
		mem_we     = 1'b0;
		mem_line   = 1'b1;
		mem_dcbz   = 1'b0;
		mem_addr   = {fsm_rpn_q, fsm_req_set_q[6:0], 3'b000};
		mem_be     = 4'b1111;
		mem_wdata  = {line_buf_q[0], line_buf_q[1], line_buf_q[2], line_buf_q[3]};

		icbi_req   = 1'b0;
		icbi_addr  = {d2_rpn_q, d2_ea_munged_lo_q[11:5]};
		snoop_ack  = 1'b0;
		ptw_ack    = fsm_ptw_ack_q;
		ptw_rdata  = fsm_ptw_rdata_q;

		unique case (1'b1)
			state[B_SWEEP]: begin
				tag_we     = 4'b1111;
				tag_waddr  = sweep_idx_q;
				tag_wdata  = '0;
				plru_we    = 1'b1;
				plru_waddr = sweep_idx_q;
				plru_wdata = 3'd0;
			end

			state[B_IDLE]: begin
				mmu_d_req = ex_launch;
				if (d2_retiring & ~d2_exc_valid_q & d2_is_word & ~d2_is_unc & d2_eff_hit) begin
					plru_we    = 1'b1;
					plru_waddr = d2_set_idx_q;
					plru_wdata = plru_touch(d2_plru_q, d2_eff_way);
				end
			end

			state[B_D1_RELAUNCH]: begin
				mmu_d_req     = 1'b1;
				mmu_d_ea      = rel_ea_comb;
				mmu_d_store   = rel_we_comb;
				mmu_d_is_dcbz = (rel_cop_comb == COP_ZERO);
				mmu_d_is_hint = (rel_cop_comb == COP_DCBT) | (rel_cop_comb == COP_DCBTST);
				mmu_d_is_resv = (rel_resv_comb != RESV_NONE);
				mmu_d_is_ext  = rel_ext_comb;
			end

			state[B_WB_REQ]: begin
				mem_req   = 1'b1;
				mem_we    = 1'b1;
				mem_line  = 1'b1;
				mem_addr  = {wb_rpn_q, fsm_cur_set_q[6:0], 3'b000};
				mem_wdata = {line_buf_q[0], line_buf_q[1], line_buf_q[2], line_buf_q[3]};
				if (mem_ack) begin
					tag_we[fsm_way_q] = 1'b1;
					tag_waddr         = fsm_cur_set_q;
					tag_wdata         = wb_keep_clean_comb
					                    ? {1'b1, 1'b0, wb_rpn_q}
					                    : '0;
				end
			end

			state[B_FILL_REQ]: begin
				mem_req   = 1'b1;
				mem_we    = 1'b0;
				mem_line  = 1'b1;
				mem_addr  = {fsm_rpn_q, fsm_req_set_q[6:0], 3'b000};
			end

			state[B_FILL_WR]: begin
				way_byte_we[fsm_way_q] = 8'hFF;
				if (fsm_beat_q == 2'd3) begin
					tag_we[fsm_way_q] = 1'b1;
					tag_wdata         = {1'b1, (fsm_owner_q == 2'd1), fsm_rpn_q};
					plru_we           = 1'b1;
					plru_waddr        = fsm_req_set_q;
					plru_wdata        = plru_touch((fsm_owner_q == 2'd0) ? d2_plru_q : fsm_lat_plru_q, fsm_way_q);
				end
			end

			state[B_ZERO_WR]: begin
				way_byte_we[fsm_way_q] = 8'hFF;
				if (fsm_beat_q == 2'd3) begin
					tag_we[fsm_way_q] = 1'b1;
					tag_wdata         = {1'b1, 1'b1, fsm_rpn_q};
					plru_we           = 1'b1;
					plru_waddr        = fsm_req_set_q;
					plru_wdata        = plru_touch(d2_plru_q, fsm_way_q);
				end
			end

			state[B_UNC_REQ]: begin
				mem_req   = 1'b1;
				mem_we    = 1'b0;
				mem_line  = 1'b0;
				mem_addr  = {d2_pa_dw, fsm_unc_lo_q};
				mem_be    = fsm_unc_lo_q ? d2_st_dw_be[3:0] : d2_st_dw_be[7:4];
			end

			state[B_SB_UNC_REQ]: begin
				mem_req   = 1'b1;
				mem_we    = 1'b1;
				mem_line  = 1'b0;
				mem_addr  = {fsm_rpn_q, fsm_req_set_q[6:0], fsm_sb_dw_q, fsm_unc_lo_q};
				mem_be    = fsm_unc_lo_q ? fsm_sb_be_q[3:0] : fsm_sb_be_q[7:4];
				mem_wdata = {224'd0, fsm_unc_lo_q ? fsm_wr_data_q[31:0] : fsm_wr_data_q[63:32]};
			end

			state[B_COP_INV]: begin
				if (d2_op_q.cop != COP_STORE)
					tag_we[fsm_way_q] = 1'b1;
			end

			state[B_FSM_WR]: begin
				tag_we                         = fsm_wr_tag_we_q;
				tag_wdata                      = fsm_wr_tag_data_q;
				way_byte_we[fsm_wr_data_way_q] = fsm_wr_byte_we_q;
				snoop_ack                      = fsm_snoop_ack_q;
			end

			state[B_ICBI_REQ]: begin
				icbi_req  = 1'b1;
				icbi_addr = {d2_rpn_q, d2_ea_munged_lo_q[11:5]};
			end

			state[B_SNOOP_RES]: begin
				if (~hid0_dce) begin
					snoop_ack = 1'b1;
				end else if (~(fsm_tag_any_hit & fsm_tag_hit_dirty) &
				             ~(fsm_tag_any_hit & fsm_snoop_we_q) & ~fsm_snoop_set2_q) begin
					snoop_ack = 1'b1;
				end
			end

			state[B_PTW_MEM]: begin
				mem_req   = 1'b1;
				mem_we    = ptw_we;
				mem_line  = 1'b0;
				mem_addr  = ptw_addr;
				mem_be    = ptw_be;
				mem_wdata = {224'd0, ptw_wdata};
			end

			default: begin
			end
		endcase
	end

	// Any tag write that invalidates or installs a new line unpins matching Store Buffer / Pass-0 ways
	wire tag_inv_or_repl = (|tag_we) & (~tag_wdata[TAG_W-1] | state[B_FILL_WR] | state[B_ZERO_WR]);

	// PMU event pulses
	assign pmu_l1d_hit      = d2_retiring & ~d2_exc_valid_q & d2_is_word & ~d2_is_unc & ~d2_resolved_q;
	assign pmu_l1d_miss     = state[B_FILL_REQ] & mem_ack & (fsm_owner_q == 2'd0);
	assign pmu_dcache_stall = ex_valid & ~ex_ready;

	// =========================================================================
	// Balanced 4-LUT6 D1B->D2 2-Entry Store Buffer CAM Precompute (Zero Coalesce Cone!)
	// =========================================================================
	logic [28:0]           d1b_pa_dw_cam_c;
	logic                  d1b_ci_cam_c;
	(* keep = 1 *) logic   cam_eq_d2_hi_c, cam_eq_d2_lo_c;
	(* keep = 1 *) logic   cam_eq_p0_hi_c, cam_eq_p0_lo_c;
	(* keep = 1 *) logic [1:0] cam_eq_sb_hi_c, cam_eq_sb_lo_c;
	(* keep = 1 *) logic [7:0] cam_push_d2_be_c, cam_push_p0_be_c;
	(* keep = 1 *) logic [1:0] cam_base_pa_c;
	(* keep = 1 *) logic [1:0] cam_base_be_c [0:7];
	logic [1:0]            d1b_sb_pa_hit_nxt;
	logic [1:0]            d1b_sb_byte_hit_nxt [0:7];

	always_comb begin
		d1b_pa_dw_cam_c = {d1b_mmu_rpn_q, d1b_cam_ea_lo_q};
		d1b_ci_cam_c    = d1b_mmu_wimg_q[2];

		cam_eq_d2_hi_c  = (d2_cam_pa_dw_q[28:14] == d1b_pa_dw_cam_c[28:14]);
		cam_eq_d2_lo_c  = ~d1b_ci_cam_c & (d2_cam_pa_dw_q[13:0] == d1b_pa_dw_cam_c[13:0]);
		cam_eq_p0_hi_c  = (p0_st_pa_dw_q[28:14] == d1b_pa_dw_cam_c[28:14]);
		cam_eq_p0_lo_c  = ~d1b_ci_cam_c & (p0_st_pa_dw_q[13:0] == d1b_pa_dw_cam_c[13:0]);

		for (int b = 0; b < 8; b++) begin
			cam_push_d2_be_c[b] = cam_eq_d2_hi_c & cam_eq_d2_lo_c & d2_st_dw_be[b];
			cam_push_p0_be_c[b] = cam_eq_p0_hi_c & cam_eq_p0_lo_c & p0_st_be_q[b];
		end

		for (int i = 0; i < 2; i++) begin
			automatic logic slot_push_v, slot_p0_v;
			cam_eq_sb_hi_c[i] = sb_valid_q[i] & (sb_pa_dw_q[i][28:14] == d1b_pa_dw_cam_c[28:14]);
			cam_eq_sb_lo_c[i] = ~d1b_ci_cam_c & (sb_pa_dw_q[i][13:0]  == d1b_pa_dw_cam_c[13:0]);
			cam_base_pa_c[i]  = cam_eq_sb_hi_c[i] & cam_eq_sb_lo_c[i];

			slot_push_v = d2_store_push_idle_c & ((i[0] == sb_tail) | d2_pass2_q);
			slot_p0_v   = d2_pass2_q & (i[0] == sb_tail);

			d1b_sb_pa_hit_nxt[i] = slot_push_v
			                       ? (slot_p0_v ? (cam_eq_p0_hi_c & cam_eq_p0_lo_c) : (cam_eq_d2_hi_c & cam_eq_d2_lo_c))
			                       : cam_base_pa_c[i];
			for (int b = 0; b < 8; b++) begin
				cam_base_be_c[b][i]       = cam_eq_sb_hi_c[i] & cam_eq_sb_lo_c[i] & sb_be_q[i][b];
				d1b_sb_byte_hit_nxt[b][i] = slot_push_v
				                            ? (slot_p0_v ? cam_push_p0_be_c[b] : cam_push_d2_be_c[b])
				                            : cam_base_be_c[b][i];
			end
		end
	end

	// =========================================================================
	// Sequential Control: Pipeline Advancement, Store Buffer & Cache FSM
	// =========================================================================
	// Replicate D1A->D1B, D1B->D2 & Store-Buffer LAB clock-enables and 1-LUT data selects!
	(* keep = 1 *) wire [1:0]      sb_push_en_lo;
	(* keep = 1 *) wire [1:0]      sb_push_en_hi;
	(* keep = 1 *) wire [3:0]      d1a_op_we_bank;
	(* keep = 1 *) wire [3:0]      d1a_sel_d2_b;
	(* keep = 1 *) wire [3:0]      d1a_sel_d1b_b;
	(* keep = 1 *) wire [3:0]      d1a_sel_sav_b;
	wire d1a_we_fast_c    = (state[B_D1_RELAUNCH] & d2_valid_q) |
	                        (state[B_IDLE] & (d1b_do_relaunch | ~d1a_valid_q | (~wb_flush & ~d1a_stale_q & ~d1b_valid_q)));
	wire d1a_we_d2_gate_c = state[B_IDLE] & ~wb_flush & ~d1a_stale_q & ~d1b_stale_q;
	generate
		for (gw = 0; gw < 2; gw++) begin : g_sb_en
			assign sb_push_en_lo[gw] = ~reset & ~wb_flush & d2_store_push_ok &
			                           ((gw[0] == sb_tail) | d2_pass2_q);
			assign sb_push_en_hi[gw] = ~reset & ~wb_flush & d2_store_push_ok &
			                           ((gw[0] == sb_tail) | d2_pass2_q);
		end
		for (gw = 0; gw < WAYS; gw++) begin : g_step_en
			assign d1a_op_we_bank[gw] = d1a_we_fast_c | (state[B_IDLE] & d2_step_pass2) |
			                            (d1a_we_d2_gate_c & (~d2_valid_q | d2_retiring));
			assign d1a_sel_d2_b[gw]   = d2_valid_q & (state[B_D1_RELAUNCH] | (state[B_IDLE] & d2_p2_cand_q));
			assign d1a_sel_d1b_b[gw]  = d1b_valid_q & d1b_stale_q;
			assign d1a_sel_sav_b[gw]  = (saved_cnt_q != 2'd0);
		end
	endgenerate

	// Reset-free Datapath, Payload, Store-Buffer Data/Addr/BE, CAM & Shared 256-bit Line Buffer!
	always_ff @(posedge clk) begin
		if (d1a_step_to_d1b) begin
			for (int w = 0; w < WAYS; w++) begin
				d1b_way_data_q[w]  <= way_rdata_raw[w];
				d1b_tag_valid_q[w] <= tag_ram_q[w].valid;
				d1b_tag_rpn_q[w]   <= tag_ram_q[w].rpn;
			end
			d1b_plru_q          <= d1a_plru_val;
			d1b_mmu_valid_q     <= mmu_d1_valid;
			d1b_mmu_hit_q       <= mmu_d1_hit;
			d1b_mmu_miss_q      <= mmu_d1_miss;
			d1b_mmu_rpn_q       <= mmu_d1_rpn;
			d1b_tag_mmu_rpn_q   <= mmu_d1_rpn;
			d1b_mmu_wimg_q      <= mmu_d1_wimg[3:2];
			d1b_mmu_dsi_q       <= mmu_d1_dsi_fault;
			d1b_mmu_align_q     <= mmu_d1_align_fault;
			d1b_mmu_dsisr6_q    <= {mmu_d1_dsisr[31:30], mmu_d1_dsisr[27:25], mmu_d1_dsisr[20]};
			d1b_op_q            <= d1a_op_q;
			d1b_op_q.wdata      <= d1a_st_fmt64_c;
			d1b_op_q.fmt_done   <= 1'b1;
			d1b_set_idx_q       <= d1a_set_idx_q;
			d1b_orig_off_q      <= d1a_orig_off_q;
			d1b_ea_munged_lo3_q <= d1a_ea_munged_lo3;
			d1b_cam_ea_lo_q     <= d1a_op_q.ea[11:3];
			d1b_align_pre_q     <= d1a_align_pre;
			d1b_dabr_hit_q      <= d1a_dabr_hit;
			d1b_cross_dw_q      <= d1a_cross_dw;
			for (int k = 0; k < 4; k++)
				d1b_bsel_idx_q[k] <= d1a_bsel_idx_c[k];
			d1b_bsel_p0_q       <= d1a_bsel_p0_c;
			d1b_bsel_en_q       <= d1a_bsel_en_c;
			d1b_bsel_sext_q     <= d1a_bsel_sext_c;
			d1b_bsel_hi_en_q    <= d1a_bsel_hi_en_c;
			d1b_bsel_hi_p0_q    <= d1a_bsel_hi_p0_c;
		end

		if (d1b_step_to_d2) begin : d1b_rf_to_d2_blk
			automatic logic cop_act_v, mmu_pend_v, word_act_v;

			for (int b = 0; b < 4; b++)
				d2_hit_way_dw_q[16*b +: 16] <= d1b_way_data_q[d1b_hit_way_idx_b[b]][16*b +: 16];
			d2_hit_lfs_p_q    <= d1b_way_lfs_c[d1b_hit_way_idx];
			// Pure 3-LUT6 tag hit & way registers with zero FSM muxes on .D!
			d2_init_hit_01_q  <= d1b_mmu_valid_q & d1b_mmu_hit_q &
			                     ((d1b_tag_lo_eq[0] & d1b_tag_hi_eq[0]) | (d1b_tag_lo_eq[1] & d1b_tag_hi_eq[1]));
			d2_init_hit_23_q  <= d1b_mmu_valid_q & d1b_mmu_hit_q &
			                     ((d1b_tag_lo_eq[2] & d1b_tag_hi_eq[2]) | (d1b_tag_lo_eq[3] & d1b_tag_hi_eq[3]));
			d2_init_way_idx_q <= d1b_hit_way_idx;
			d2_sb_wimg_q      <= d1b_mmu_wimg_q;
			d2_cam_pa_dw_q    <= {d1b_mmu_rpn_q, d1b_op_q.ea[11:3]};
			d2_resv_match_q   <= d2_lwarx_retire_c
			                     ? ({d2_rpn_q, d2_ea_munged_lo_q[11:5]} == {d1b_mmu_rpn_q, d1b_op_q.ea[11:5]})
			                     : (resv_pa_q == {d1b_mmu_rpn_q, d1b_op_q.ea[11:5]});
			d2_op_q           <= d1b_op_q;
			if (d1b_exc_valid & ~d1b_exc_is_align)
				d2_op_q.ea[2:0] <= d1b_ea_munged_lo3_q;

			cop_act_v  = ~d1b_exc_valid & d1b_mmu_valid_q & ~d1b_mmu_miss_q &
			             (d1b_op_q.cop != COP_WORD) & (d1b_op_q.cop != COP_DCBT) &
			             (d1b_op_q.cop != COP_DCBTST);
			mmu_pend_v = ~d1b_exc_valid &
			             ~((d1b_op_q.cop == COP_DCBT) | (d1b_op_q.cop == COP_DCBTST)) &
			             (~d1b_mmu_valid_q | d1b_mmu_miss_q);
			word_act_v = ~d1b_exc_valid & d1b_mmu_valid_q & ~d1b_mmu_miss_q &
			             (d1b_op_q.cop == COP_WORD);

			d2_is_stwcx_q     <= (d1b_op_q.resv == RESV_STORE);
			d2_is_lwarx_q     <= (d1b_op_q.resv == RESV_SET);
			d2_non_spec_q     <= ((d1b_op_q.cop != COP_WORD) & (d1b_op_q.cop != COP_DCBT) & (d1b_op_q.cop != COP_DCBTST)) |
			                     (d1b_op_q.resv != RESV_NONE) |
			                     ((d1b_op_q.cop == COP_WORD) & d1b_op_q.rd & d1b_mmu_wimg_q[2]);
			d2_is_word_q      <= (d1b_op_q.cop == COP_WORD);
			d2_is_hint_q      <= (d1b_op_q.cop == COP_DCBT) | (d1b_op_q.cop == COP_DCBTST);
			d2_is_icbi_q      <= (d1b_op_q.cop == COP_ICBI);
			d2_fast_imm_q     <= d1b_exc_valid | (d1b_op_q.cop == COP_DCBT) | (d1b_op_q.cop == COP_DCBTST);
			d2_fast_ld_q      <= word_act_v & d1b_op_q.rd & ~(d1b_cross_dw_q & ~d1b_pass2_q);
			d2_fast_st_q      <= word_act_v & d1b_op_q.we & ~(d1b_cross_dw_q & ~d1b_pass2_q);
			d2_fast_cop_q     <= cop_act_v;
			d2_fsm_mmu_q      <= mmu_pend_v;
			d2_fsm_word_q     <= word_act_v;
			d2_fsm_cop_q      <= cop_act_v;
			d2_fsm_icbi_q     <= (d1b_op_q.cop == COP_ICBI);
			d2_fsm_zero_q     <= (d1b_op_q.cop == COP_ZERO);
			d2_p2_cand_q      <= word_act_v & d1b_cross_dw_q & ~d1b_pass2_q;

			d2_set_idx_q      <= d1b_set_idx_q;
			d2_orig_off_q     <= d1b_orig_off_q;
			for (int k = 0; k < 4; k++)
				d2_bsel_idx_q[k] <= d1b_bsel_idx_q[k];
			d2_bsel_p0_q      <= d1b_bsel_p0_q;
			d2_bsel_en_q      <= d1b_bsel_en_q;
			d2_bsel_sext_q    <= d1b_bsel_sext_q;
			d2_bsel_hi_en_q   <= d1b_bsel_hi_en_q;
			d2_bsel_hi_p0_q   <= d1b_bsel_hi_p0_q;
			d2_mmu_valid_q    <= d1b_mmu_valid_q;
			d2_mmu_hit_q      <= d1b_mmu_hit_q;
			d2_mmu_miss_q     <= d1b_mmu_miss_q;
			d2_rpn_q          <= d1b_mmu_rpn_q;
			d2_wimg_hi_q      <= d1b_mmu_wimg_q;
			d2_dsi7_q         <= d1b_exc_dsi7;
			d2_ea_munged_lo_q <= d1b_op_q.ea[11:3];
			d2_cross_dw_q     <= d1b_cross_dw_q;
		end

		if (d1b_step_to_d2) begin
			d2_plru_q <= d1b_plru_q;
		end else if (state[B_VIC_SEL]) begin
			d2_plru_q <= fsm_lat_plru_q;
		end

		// Hardware-SCLR + ENA D2 SB CAM hit vectors (do_pop_c is 0 in S_IDLE, mapping cleanly to Cyclone V SCLR!)
		for (int i = 0; i < 2; i++) begin
			if (do_pop_c & (sb_head == i[0])) begin
				d2_sb_pa_hit_q[i] <= 1'b0;
				for (int b = 0; b < 8; b++)
					d2_sb_byte_hit_q[b][i] <= 1'b0;
			end else if (d1b_step_to_d2) begin
				d2_sb_pa_hit_q[i] <= d1b_sb_pa_hit_nxt[i];
				for (int b = 0; b < 8; b++)
					d2_sb_byte_hit_q[b][i] <= d1b_sb_byte_hit_nxt[b][i];
			end
		end

		// Reset-free 2-entry Store Buffer data (0 mux LUTs!), address, BE, and pinning metadata
		for (int i = 0; i < 2; i++) begin
			if (sb_push_en_lo[i])
				sb_data_q[i][31:0]  <= d2_st_dw_data[31:0];
			if (sb_push_en_hi[i])
				sb_data_q[i][63:32] <= d2_st_dw_data[63:32];

			if (~reset & ~wb_flush & d2_store_push_ok & ((i[0] == sb_tail) | d2_pass2_q)) begin
				automatic logic use_p0_v;
				use_p0_v          = (i[0] == sb_tail) & d2_pass2_q;
				sb_pair_q[i]      <= use_p0_v;
				sb_unc_q[i]       <= use_p0_v ? (p0_st_ci_q | p0_st_wt_q | ~hid0_dce)
				                              : (d2_sb_wimg_q[2] | d2_sb_wimg_q[3] | ~hid0_dce | (hid0_dlock & ~d2_eff_hit));
				sb_pa_dw_q[i]     <= use_p0_v ? p0_st_pa_dw_q : d2_pa_dw;
				sb_set_q[i]       <= use_p0_v ? p0_st_set_q   : d2_set_idx_q;
				sb_way_q[i]       <= use_p0_v ? p0_st_way_q   : d2_eff_way;
				sb_be_q[i]        <= use_p0_v ? p0_st_be_q    : d2_st_dw_be;
				sb_way_valid_q[i] <= use_p0_v ? (p0_st_way_v_q & ~snoop_hit_p0_c)
				                              : (d2_eff_hit & hid0_dce & ~d2_sb_wimg_q[2] & ~snoop_hit_d2_c);
			end else if (sb_valid_q[i] &
			             ((snoop_req & snoop_we & (sb_pa_dw_q[i][28:2] == snoop_addr)) |
			              (tag_inv_or_repl & (sb_set_q[i] == tag_waddr) & tag_we[sb_way_q[i]]))) begin
				sb_way_valid_q[i] <= 1'b0;
			end
		end

		// D1A payload & set/offset registers (4 replicated 35-FF clock enables + 2-input local select wires!)
		if (d1a_op_we_bank[0]) begin
			if (d1a_sel_d2_b[0]) begin
				if (state[B_IDLE]) begin
					d1a_op_q.ea   <= pass2_ea;
					d1a_set_idx_q <= calc_set_idx(mode_604e, pass2_ea[12], pass2_ea[11:5]);
				end else begin
					d1a_op_q.ea   <= d2_op_q.ea;
					d1a_set_idx_q <= calc_set_idx(mode_604e, d2_op_q.ea[12], d2_op_q.ea[11:5]);
				end
				d1a_orig_off_q <= d2_orig_off_q;
			end else if (d1a_sel_d1b_b[0]) begin
				d1a_op_q.ea    <= d1b_op_q.ea;
				d1a_set_idx_q  <= d1b_set_idx_q;
				d1a_orig_off_q <= d1b_orig_off_q;
			end else if (d1a_sel_sav_b[0]) begin
				d1a_op_q.ea    <= saved_head_op.ea;
				d1a_set_idx_q  <= calc_set_idx(mode_604e, saved_head_op.ea[12], saved_head_op.ea[11:5]);
				d1a_orig_off_q <= saved_head_op.ea[2:0] ^ le_xor_of(msr_le, saved_head_op.cop, saved_head_op.size);
			end else begin
				d1a_op_q.ea    <= ex_ea;
				d1a_set_idx_q  <= calc_set_idx(mode_604e, ex_ea[12], ex_ea[11:5]);
				d1a_orig_off_q <= ex_ea[2:0] ^ le_xor_of(msr_le, ex_cop, ex_size);
			end
		end
		if (d1a_op_we_bank[1]) begin
			if (d1a_sel_d2_b[1]) begin
				d1a_op_q.align_d12 <= d2_op_q.align_d12;
				d1a_op_q.fmt_done  <= d2_op_q.fmt_done;
				d1a_op_q.we        <= d2_op_q.we;
				d1a_op_q.rd        <= d2_op_q.rd;
				d1a_op_q.cop       <= d2_op_q.cop;
				d1a_op_q.size      <= d2_op_q.size;
				d1a_op_q.sext      <= d2_op_q.sext;
				d1a_op_q.brev      <= d2_op_q.brev;
				d1a_op_q.ljust     <= d2_op_q.ljust;
				d1a_op_q.str_bytes <= d2_op_q.str_bytes;
				d1a_op_q.is_fp     <= d2_op_q.is_fp;
				d1a_op_q.is_fsgl   <= d2_op_q.is_fsgl;
				d1a_op_q.wconv_pre <= d2_op_q.wconv_pre;
				d1a_op_q.is_multi  <= d2_op_q.is_multi;
				d1a_op_q.is_ext    <= d2_op_q.is_ext;
				d1a_op_q.resv      <= d2_op_q.resv;
			end else if (d1a_sel_d1b_b[1]) begin
				d1a_op_q.align_d12 <= d1b_op_q.align_d12;
				d1a_op_q.fmt_done  <= d1b_op_q.fmt_done;
				d1a_op_q.we        <= d1b_op_q.we;
				d1a_op_q.rd        <= d1b_op_q.rd;
				d1a_op_q.cop       <= d1b_op_q.cop;
				d1a_op_q.size      <= d1b_op_q.size;
				d1a_op_q.sext      <= d1b_op_q.sext;
				d1a_op_q.brev      <= d1b_op_q.brev;
				d1a_op_q.ljust     <= d1b_op_q.ljust;
				d1a_op_q.str_bytes <= d1b_op_q.str_bytes;
				d1a_op_q.is_fp     <= d1b_op_q.is_fp;
				d1a_op_q.is_fsgl   <= d1b_op_q.is_fsgl;
				d1a_op_q.wconv_pre <= d1b_op_q.wconv_pre;
				d1a_op_q.is_multi  <= d1b_op_q.is_multi;
				d1a_op_q.is_ext    <= d1b_op_q.is_ext;
				d1a_op_q.resv      <= d1b_op_q.resv;
			end else if (d1a_sel_sav_b[1]) begin
				d1a_op_q.align_d12 <= saved_head_op.align_d12;
				d1a_op_q.fmt_done  <= saved_head_op.fmt_done;
				d1a_op_q.we        <= saved_head_op.we;
				d1a_op_q.rd        <= saved_head_op.rd;
				d1a_op_q.cop       <= saved_head_op.cop;
				d1a_op_q.size      <= saved_head_op.size;
				d1a_op_q.sext      <= saved_head_op.sext;
				d1a_op_q.brev      <= saved_head_op.brev;
				d1a_op_q.ljust     <= saved_head_op.ljust;
				d1a_op_q.str_bytes <= saved_head_op.str_bytes;
				d1a_op_q.is_fp     <= saved_head_op.is_fp;
				d1a_op_q.is_fsgl   <= saved_head_op.is_fsgl;
				d1a_op_q.wconv_pre <= saved_head_op.wconv_pre;
				d1a_op_q.is_multi  <= saved_head_op.is_multi;
				d1a_op_q.is_ext    <= saved_head_op.is_ext;
				d1a_op_q.resv      <= saved_head_op.resv;
			end else begin
				d1a_op_q.align_d12 <= align_d12_of(ex_insn);
				d1a_op_q.fmt_done  <= 1'b0;
				d1a_op_q.we        <= ex_we;
				d1a_op_q.rd        <= ex_rd;
				d1a_op_q.cop       <= ex_cop;
				d1a_op_q.size      <= ex_size;
				d1a_op_q.sext      <= ex_sext;
				d1a_op_q.brev      <= ex_brev;
				d1a_op_q.ljust     <= ex_ljust;
				d1a_op_q.str_bytes <= ex_str_bytes;
				d1a_op_q.is_fp     <= ex_is_fp;
				d1a_op_q.is_fsgl   <= ex_is_fsgl;
				d1a_op_q.wconv_pre <= ex_wconv_pre;
				d1a_op_q.is_multi  <= ex_is_multi;
				d1a_op_q.is_ext    <= ex_is_ext;
				d1a_op_q.resv      <= ex_resv;
			end
		end
		if (d1a_op_we_bank[2]) begin
			d1a_op_q.wdata[31:0] <= d1a_sel_d2_b[2]  ? d2_op_q.wdata[31:0]      :
			                        d1a_sel_d1b_b[2] ? d1b_op_q.wdata[31:0]     :
			                        d1a_sel_sav_b[2] ? saved_head_op.wdata[31:0]:
			                                           ex_wdata[31:0];
		end
		if (d1a_op_we_bank[3]) begin
			d1a_op_q.wdata[63:32] <= d1a_sel_d2_b[3]  ? d2_op_q.wdata[63:32]      :
			                         d1a_sel_d1b_b[3] ? d1b_op_q.wdata[63:32]     :
			                         d1a_sel_sav_b[3] ? saved_head_op.wdata[63:32]:
			                                            ex_wdata[63:32];
		end

		// Zero-mux non-shifting saved queue: slot 0 captures d1b_op_q only, slot 1 captures d1a_op_q only!
		if (~wb_flush & ((state[B_IDLE] & d2_step_pass2) | (state[B_D1_RELAUNCH] & d2_valid_q)) & d1b_valid_q)
			saved_op_q[0] <= d1b_op_q;
		if (~wb_flush & (((state[B_IDLE] & d2_step_pass2) | (state[B_D1_RELAUNCH] & d2_valid_q)) | d1b_do_relaunch) & d1a_valid_q)
			saved_op_q[1] <= d1a_op_q;

		if (state[B_IDLE] & d2_valid_q & d2_p2_cand_q) begin
			for (int k = 0; k < 4; k++) begin
				d2_pass0_dw_q[8*k +: 8] <= d2_bsel_en_q[k]
				                           ? d2_m_byte[k]
				                           : {8{(k >= 2) & d2_bsel_sext_q & d2_m_byte[k][7]}};
			end
			d2_pass0_dw_q[63:32] <= d2_merged_dw[31:0];
			p0_st_pa_dw_q <= d2_cam_pa_dw_q;
			p0_st_set_q   <= d2_set_idx_q;
			p0_st_way_q   <= d2_eff_way;
			p0_st_ci_q    <= d2_is_ci;
			p0_st_wt_q    <= d2_is_wt;
			p0_st_be_q    <= d2_st_dw_be;
		end
		if (state[B_IDLE] & d2_step_pass2) begin
			p0_st_way_v_q <= d2_eff_hit & hid0_dce & ~d2_is_ci & ~snoop_hit_d2_c;
		end else if ((snoop_req & snoop_we & (p0_st_pa_dw_q[28:2] == snoop_addr)) |
		             (tag_inv_or_repl & (p0_st_set_q == tag_waddr) & tag_we[p0_st_way_q])) begin
			p0_st_way_v_q <= 1'b0;
		end

		if (d2_lwarx_retire_c)
			resv_pa_q <= {d2_rpn_q, d2_ea_munged_lo_q[11:5]};
		if (state[B_IDLE] & d2_retiring & ~d2_exc_valid_q & d2_is_hint &
		    d2_mmu_valid_q & d2_mmu_hit_q & ~d2_is_ci & hid0_dce & ~hid0_dlock & ~d2_eff_hit & ~pf_pend_q) begin
			pf_rpn_q <= d2_rpn_q;
			pf_set_q <= d2_set_idx_q;
		end

		// Shared 256-bit reset-free 2:1 line buffer (disjoint across S_FILL_REQ and S_WB_RD)
		for (int w = 0; w < WAYS; w++) begin
			if ((state[B_FILL_REQ] & mem_ack) | (state[B_WB_RD] & wb_rd_capt_q & (wb_capt_idx_q == 2'(w))))
				line_buf_q[w] <= state[B_FILL_REQ] ? mem_rdata[255 - 64*w -: 64] : fsm_way_dw_comb;
		end

		// Reset-free D2 resolved DW buffer & FSM working address/tag/data latches
		if (do_pop_c & d2_valid_q & d2_sb_pa_hit_q[sb_head]) begin
			for (int b = 0; b < 8; b++) begin
				if (sb_be_q[sb_head][b])
					d2_resolved_dw_q[8*b +: 8] <= sb_data_q[sb_head][8*b +: 8];
			end
		end else if (state[B_VIC_SEL] & fsm_tag_any_hit & d2_is_word) begin
			d2_resolved_dw_q <= fsm_way_dw_comb;
		end else if (state[B_FILL_WR] & (fsm_owner_q == 2'd0) & (fsm_beat_q == d2_ea_munged_lo_q[4:3])) begin
			d2_resolved_dw_q <= data_wdata;
		end else if (state[B_UNC_REQ] & mem_ack & (fsm_unc_lo_q | fsm_unc_no_lo_q)) begin
			d2_resolved_dw_q <= fsm_unc_lo_q
			                    ? {fsm_unc_hi_q, mem_rdata[31:0]}
			                    : {mem_rdata[31:0], 32'd0};
		end

		if (state[B_UNC_REQ] & mem_ack & ~fsm_unc_lo_q)
			fsm_unc_hi_q <= mem_rdata[31:0];

		fsm_way_pinned_q <= req_way_pinned;
		if (state[B_TAG_LAT]) begin
			fsm_lat_any_hit_q   <= |fsm_raw_hit_vec;
			fsm_lat_hit_way_q   <= {fsm_raw_hit_vec[3] | fsm_raw_hit_vec[2],
			                        fsm_raw_hit_vec[3] | fsm_raw_hit_vec[1]};
			fsm_lat_hit_dirty_q <= |(fsm_raw_hit_vec & fsm_raw_dirty_vec);
			fsm_lat_plru_q      <= d1a_plru_val;
			fsm_lat_vic_way_q   <= tag_lat_vic_way_c;
			fsm_lat_vic_dirty_q <= tag_lat_vic_dirty_c;
			fsm_lat_vic_rpn_q   <= tag_ram_q[tag_lat_vic_way_c].rpn;
		end
		if (state[B_VIC_SEL]) begin
			fsm_d2_vic_way_q   <= fsm_lat_vic_way_q;
			fsm_d2_vic_dirty_q <= fsm_lat_vic_dirty_q;
			fsm_d2_vic_rpn_q   <= fsm_lat_vic_rpn_q;
		end
		if (state[B_WB_RD] & ~wb_rd_done_q)
			wb_capt_idx_q <= fsm_beat_q;
		if (state[B_PTW_RES] & hid0_dce & fsm_tag_any_hit)
			fsm_ptw_rdata_q <= ptw_addr[2] ? ptw_dw_comb[31:0] : ptw_dw_comb[63:32];
		else if (state[B_PTW_MEM] & mem_ack)
			fsm_ptw_rdata_q <= mem_rdata[31:0];

		if (~state[B_FSM_WR]) begin
			fsm_wr_data_q     <= state[B_PTW_RES] ? {ptw_wdata, ptw_wdata} : sb_data_q[sb_head];
			fsm_wr_tag_addr_q <= state[B_IDLE]    ? sb_set_q[sb_head]      : fsm_cur_set_q;
			fsm_wr_tag_data_q <= (state[B_SYN_RES] | state[B_SNOOP_RES])
			                     ? '0
			                     : (state[B_IDLE] ? {1'b1, 1'b1, sb_pa_dw_q[sb_head][28:9]}
			                                      : {1'b1, 1'b1, fsm_rpn_q});
		end

		// Reset-free FSM state-return, working address, and writeback RPN latches
		// (Unconditional in S_IDLE so d2_step_pass2 / sb_drain_to_fsm_wr never gate 36 address FFs!)
		unique case (1'b1)
			state[B_IDLE]: begin
				fsm_wr_data_addr_q <= {sb_set_q[sb_head], sb_pa_dw_q[sb_head][1:0]};
				fsm_next_state_q   <= S_IDLE;
				fsm_sb_dw_q        <= sb_pa_dw_q[sb_head][1:0];
				fsm_sb_be_q        <= sb_be_q[sb_head];
				if (sb_head_comm_other) begin
					fsm_rpn_q     <= sb_pa_dw_q[sb_head][28:9];
					fsm_req_set_q <= sb_set_q[sb_head];
					fsm_cur_set_q <= sb_set_q[sb_head];
				end else if (snoop_req & ~sb_has_comm_q & ~wb_store_commit) begin
					fsm_rpn_q     <= snoop_addr[31:12];
					fsm_cur_set_q <= calc_set_idx(mode_604e, snoop_addr[12], snoop_addr[11:5]);
				end else if (ptw_req & ~sb_has_comm_q & ~wb_store_commit) begin
					fsm_rpn_q     <= ptw_addr[31:12];
					fsm_cur_set_q <= calc_set_idx(mode_604e, ptw_addr[12], ptw_addr[11:5]);
				end else begin
					fsm_rpn_q     <= d2_valid_q ? d2_rpn_q     : pf_rpn_q;
					fsm_req_set_q <= d2_valid_q ? d2_set_idx_q : pf_set_q;
					fsm_cur_set_q <= d2_valid_q ? d2_set_idx_q : pf_set_q;
				end
			end
			state[B_PRI_TAG]: begin
				fsm_cur_set_q       <= fsm_req_set_q;
				fsm_tag_ret_state_q <= S_VIC_SEL;
			end
			state[B_VIC_SEL]: begin
				if (fsm_tag_any_hit) begin
					if (~d2_is_word & (d2_op_q.cop != COP_ZERO) & (d2_op_q.cop != COP_INVAL) & fsm_tag_hit_dirty)
						wb_rpn_q <= fsm_rpn_q;
				end else if (~mode_604e & (d2_is_word | (d2_op_q.cop == COP_ZERO)) & pri_vic_dirty_c) begin
					wb_rpn_q <= fsm_lat_vic_rpn_q;
				end
			end
			state[B_MMU_WAIT]: begin
				if (~wb_flush & ~(snoop_req | sb_has_comm_q | wb_store_commit) & ptw_req) begin
					fsm_rpn_q     <= ptw_addr[31:12];
					fsm_cur_set_q <= calc_set_idx(mode_604e, ptw_addr[12], ptw_addr[11:5]);
				end
			end
			state[B_SYN_CHK]: begin
				fsm_cur_set_q       <= {~fsm_req_set_q[7], fsm_req_set_q[6:0]};
				fsm_tag_ret_state_q <= S_SYN_RES;
			end
			state[B_SYN_RES]: begin
				if (fsm_tag_any_hit) begin
					if (d2_valid_q & (d2_op_q.cop == COP_ZERO)) begin
						fsm_cur_set_q    <= fsm_req_set_q;
						wb_rpn_q         <= fsm_d2_vic_rpn_q;
						fsm_next_state_q <= fsm_d2_vic_dirty_q ? S_WB_RD : S_ZERO_WR;
					end else if (d2_valid_q & ((d2_op_q.cop == COP_FLUSH) | (d2_op_q.cop == COP_STORE) | (d2_op_q.cop == COP_INVAL))) begin
						if ((d2_op_q.cop != COP_INVAL) & fsm_tag_hit_dirty)
							wb_rpn_q <= fsm_rpn_q;
						else if (d2_op_q.cop != COP_STORE)
							fsm_next_state_q <= S_IDLE;
					end else begin
						if (fsm_tag_hit_dirty) begin
							wb_rpn_q <= fsm_rpn_q;
						end else begin
							fsm_cur_set_q <= fsm_req_set_q;
							if ((fsm_owner_q == 2'd0) & fsm_d2_vic_dirty_q) begin
								wb_rpn_q         <= fsm_d2_vic_rpn_q;
								fsm_next_state_q <= S_WB_RD;
							end else begin
								fsm_next_state_q <= S_FILL_REQ;
							end
						end
					end
				end else begin
					fsm_cur_set_q <= fsm_req_set_q;
					if ((fsm_owner_q != 2'd3) & ((d2_op_q.cop == COP_ZERO) | d2_is_word) & fsm_d2_vic_dirty_q)
						wb_rpn_q <= fsm_d2_vic_rpn_q;
				end
			end
			state[B_WB_REQ]: begin
				if (mem_ack) begin
					if (fsm_owner_q == 2'd2) begin
						if (fsm_snoop_set2_q)
							fsm_cur_set_q <= {~fsm_cur_set_q[7], fsm_cur_set_q[6:0]};
					end else if (fsm_after_wb_fill_q) begin
						fsm_cur_set_q <= fsm_req_set_q;
						if ((fsm_cur_set_q[7] != fsm_req_set_q[7]) & (fsm_owner_q == 2'd0) & fsm_d2_vic_dirty_q)
							wb_rpn_q <= fsm_d2_vic_rpn_q;
					end else if (fsm_after_wb_zero_q) begin
						fsm_cur_set_q <= fsm_req_set_q;
					end
				end
			end
			state[B_SB_LOOK]: fsm_tag_ret_state_q <= S_SB_RES;
			state[B_SB_RES]: begin
				if (fsm_tag_any_hit) begin
					fsm_wr_data_addr_q <= {fsm_cur_set_q, fsm_sb_dw_q};
					fsm_next_state_q   <= sb_unc_q[sb_head] ? S_SB_UNC_REQ : S_IDLE;
				end else if (fsm_snoop_set2_q) begin
					fsm_cur_set_q <= {~fsm_cur_set_q[7], fsm_cur_set_q[6:0]};
				end else if (~sb_unc_q[sb_head] & hid0_dce & ~hid0_dlock &
				             ~(snoop_req & snoop_we & ({fsm_rpn_q, fsm_req_set_q[6:0]} == snoop_addr))) begin
					fsm_cur_set_q <= fsm_req_set_q;
					if ((fsm_cur_set_q[7] == fsm_req_set_q[7]) & pri_vic_dirty_c)
						wb_rpn_q <= fsm_lat_vic_rpn_q;
				end
			end
			state[B_SNOOP_RD]: fsm_tag_ret_state_q <= S_SNOOP_RES;
			state[B_SNOOP_RES]: begin
				if (hid0_dce) begin
					if (fsm_tag_any_hit & fsm_tag_hit_dirty) begin
						wb_rpn_q <= fsm_rpn_q;
					end else if (fsm_tag_any_hit & fsm_snoop_we_q) begin
						if (fsm_snoop_set2_q) begin
							fsm_cur_set_q    <= {~fsm_cur_set_q[7], fsm_cur_set_q[6:0]};
							fsm_next_state_q <= S_SNOOP_RD;
						end else begin
							fsm_next_state_q <= S_IDLE;
						end
					end else if (fsm_snoop_set2_q) begin
						fsm_cur_set_q <= {~fsm_cur_set_q[7], fsm_cur_set_q[6:0]};
					end
				end
			end
			state[B_PTW_LOOK]: fsm_tag_ret_state_q <= S_PTW_RES;
			state[B_PTW_RES]: begin
				if (hid0_dce & fsm_tag_any_hit) begin
					fsm_wr_data_addr_q <= {fsm_cur_set_q, ptw_addr[4:3]};
					fsm_next_state_q   <= S_IDLE;
				end else if (hid0_dce & fsm_snoop_set2_q) begin
					fsm_cur_set_q <= {~fsm_cur_set_q[7], fsm_cur_set_q[6:0]};
				end
			end
			state[B_PTW_MEM]: begin
				if (mem_ack)
					fsm_next_state_q <= S_IDLE;
			end
			state[B_PF_LOOK]: fsm_tag_ret_state_q <= S_PF_RES;
			state[B_PF_RES]: begin
				if (~fsm_tag_any_hit) begin
					if (fsm_snoop_set2_q)
						fsm_cur_set_q <= {~fsm_req_set_q[7], fsm_req_set_q[6:0]};
					else if (fsm_cur_set_q[7] != fsm_req_set_q[7])
						fsm_cur_set_q <= fsm_req_set_q;
					else if (pri_vic_dirty_c)
						wb_rpn_q <= fsm_lat_vic_rpn_q;
				end
			end
			default: ;
		endcase
	end

	// Slim Reset-Gated Control Registers (~98 control/valid/state FFs ONLY!)
	always_ff @(posedge clk) begin
		plru_coll_q  <= plru_we & (plru_waddr == tag_raddr);
		plru_wdata_q <= plru_wdata;

		if (reset) begin
			state               <= S_SWEEP;
			sweep_idx_q         <= 8'd0;
			dcfi_pend_q         <= 1'b0;
			d1a_valid_q         <= 1'b0;
			d1a_stale_q         <= 1'b0;
			d1a_pass2_q         <= 1'b0;
			d1b_valid_q         <= 1'b0;
			d1b_stale_q         <= 1'b0;
			d1b_pass2_q         <= 1'b0;
			saved_cnt_q         <= 2'd0;
			saved_head_q        <= 1'b0;
			wb_rd_capt_q        <= 1'b0;
			wb_rd_done_q        <= 1'b0;
			fsm_wr_tag_we_q     <= 4'b0000;
			fsm_wr_data_way_q   <= 2'd0;
			fsm_wr_byte_we_q    <= 8'h00;
			fsm_snoop_ack_q     <= 1'b0;
			fsm_ptw_ack_q       <= 1'b0;
			fsm_sb_pop_q        <= 1'b0;
			d2_valid_q          <= 1'b0;
			d2_pass2_q          <= 1'b0;
			d2_data_stale_q     <= 1'b0;
			d2_hit_ovr_en_q     <= 1'b0;
			d2_hit_ovr_val_q    <= 1'b0;
			d2_way_ovr_en_q     <= 1'b0;
			d2_way_ovr_idx_q    <= 2'd0;
			d2_exc_valid_q      <= 1'b0;
			d2_exc_align_q      <= 1'b0;
			d2_resolved_q       <= 1'b0;
			sb_valid_q          <= 2'b00;
			sb_comm_q           <= 2'b00;
			sb_head             <= 1'b0;
			sb_head_cam_q       <= 1'b0;
			sb_commit_ptr       <= 1'b0;
			sb_tail             <= 1'b0;
			sb_count            <= 2'd0;
			sb_comm_cnt_q       <= 2'd0;
			sb_has_comm_q       <= 1'b0;
			resv_valid_q        <= 1'b0;
			pf_pend_q           <= 1'b0;
			fsm_owner_q         <= 2'd0;
			fsm_way_q           <= 2'd0;
			fsm_beat_q          <= 2'd0;
			fsm_after_wb_fill_q <= 1'b0;
			fsm_after_wb_zero_q <= 1'b0;
			fsm_snoop_set2_q    <= 1'b0;
			fsm_snoop_we_q      <= 1'b0;
			fsm_unc_lo_q        <= 1'b0;
			fsm_unc_no_lo_q     <= 1'b0;
			fsm_sb_no_lo_q      <= 1'b0;
			fsm_sb_merge_beat_q <= 1'b0;
		end else begin
			if (hid0_dcfi)
				dcfi_pend_q <= 1'b1;

			// Single-LUT6 final register for d2_resolved_q
			d2_resolved_q <= ~wb_flush & (state[B_IDLE]
			                 ? (d2_valid_q & d2_resolved_q & ~d2_leaving_idle_c)
			                 : fsm_resolved_nxt_c);

			// Standalone 2-LUT6 beat counter
			if (state[B_WB_RD]) begin
				if (~wb_rd_done_q & (fsm_beat_q != 2'd3))
					fsm_beat_q <= fsm_beat_q + 2'd1;
			end else if (state[B_FILL_WR] | state[B_ZERO_WR]) begin
				fsm_beat_q <= fsm_beat_q + 2'd1;
			end else begin
				fsm_beat_q <= 2'd0;
			end

			if (state[B_FILL_REQ])
				fsm_sb_merge_beat_q <= (fsm_owner_q == 2'd1) & (fsm_sb_dw_q == 2'd0);
			else if (state[B_FILL_WR])
				fsm_sb_merge_beat_q <= (fsm_owner_q == 2'd1) & ((fsm_beat_q + 2'd1) == fsm_sb_dw_q);
			else
				fsm_sb_merge_beat_q <= 1'b0;

			// -----------------------------------------------------------------
			// Flat Mutually-Exclusive 2-Entry Store Buffer Pointer & Count Control
			// (do_pop_c and d2_store_push_ok are pairwise disjoint!)
			// -----------------------------------------------------------------
			begin : sb_seq_blk
				automatic logic       do_push_any;
				automatic logic       next_head, next_tail, next_cptr;
				automatic logic [1:0] next_cnt, next_ccnt, kept_cnt, commit_inc;
				automatic logic [1:0] kept_vec;
				automatic logic       is_kept, will_commit;

				do_push_any = d2_store_push_ok;
				will_commit = wb_store_commit & sb_valid_q[sb_commit_ptr] & ~sb_comm_q[sb_commit_ptr];
				commit_inc  = will_commit ? (sb_pair_q[sb_commit_ptr] ? 2'd2 : 2'd1) : 2'd0;

				if (do_pop_c & d2_valid_q & d2_sb_pa_hit_q[sb_head] & ~d2_resolved_q)
					d2_data_stale_q <= 1'b1;

				next_head = do_pop_c ? ~sb_head : sb_head;
				next_cptr = (will_commit & ~sb_pair_q[sb_commit_ptr]) ? ~sb_commit_ptr : sb_commit_ptr;

				for (int i = 0; i < 2; i++) begin
					is_kept = sb_valid_q[i] & ~(do_pop_c & (i[0] == sb_head)) &
					          (sb_comm_q[i] |
					           (will_commit & ((i[0] == sb_commit_ptr) | sb_pair_q[sb_commit_ptr])));
					kept_vec[i] = is_kept;
				end
				kept_cnt = {kept_vec[1] & kept_vec[0], kept_vec[1] ^ kept_vec[0]};

				if (wb_flush) begin
					sb_valid_q <= kept_vec;
					sb_comm_q  <= kept_vec;
					next_tail  = next_cptr;
					next_cnt   = kept_cnt;
					next_ccnt  = kept_cnt;
				end else begin
					if (do_pop_c) begin
						sb_valid_q[sb_head] <= 1'b0;
						sb_comm_q[sb_head]  <= 1'b0;
					end
					if (will_commit) begin
						sb_comm_q[sb_commit_ptr] <= 1'b1;
						if (sb_pair_q[sb_commit_ptr])
							sb_comm_q[~sb_commit_ptr] <= 1'b1;
					end
					for (int i = 0; i < 2; i++) begin
						if (do_push_any & ((i[0] == sb_tail) | d2_pass2_q)) begin
							sb_valid_q[i] <= 1'b1;
							sb_comm_q[i]  <= 1'b0;
						end
					end

					next_tail = (do_push_any & ~d2_pass2_q) ? ~sb_tail : sb_tail;
					next_cnt  = do_pop_c    ? (sb_count - 2'd1) :
					            do_push_any ? (sb_count + (d2_pass2_q ? 2'd2 : 2'd1)) :
					                          sb_count;
					next_ccnt = sb_comm_cnt_q + commit_inc - {1'b0, do_pop_c};
				end

				sb_head        <= next_head;
				sb_head_cam_q  <= next_head;
				sb_tail        <= next_tail;
				sb_commit_ptr  <= next_cptr;
				sb_count       <= next_cnt;
				sb_comm_cnt_q  <= next_ccnt;
				sb_has_comm_q  <= wb_flush
				                  ? (|kept_vec)
				                  : (will_commit | (do_pop_c ? sb_comm_cnt_q[1] : sb_has_comm_q));
			end

			// lwarx / stwcx. reservation updates at D2 non-speculative retirement & snoop invalidation
			if (snoop_req & snoop_we & resv_valid_q & (resv_pa_q == snoop_addr))
				resv_valid_q <= 1'b0;

			if (d2_lwarx_retire_c)
				resv_valid_q <= ~(snoop_req & snoop_we & ({d2_rpn_q, d2_ea_munged_lo_q[11:5]} == snoop_addr));

			if (d2_retiring & ~d2_exc_valid_q) begin
				if (d2_is_stwcx)
					resv_valid_q <= 1'b0;

				// dcbt / dcbtst non-faulting background prefetch enqueue
				if (d2_is_hint & d2_mmu_valid_q & d2_mmu_hit_q & ~d2_is_ci &
				    hid0_dce & ~hid0_dlock & ~d2_eff_hit & ~pf_pend_q) begin
					pf_pend_q <= 1'b1;
				end
			end

			// Keep latched D2 hit state coherent via lightweight override FFs whenever background FSM modifies D2's set!
			if (state[B_FSM_WR] & d2_valid_q) begin
				if ((|fsm_wr_tag_we_q) & ~fsm_wr_tag_data_q[TAG_W-1] & (d2_set_idx_q == fsm_wr_tag_addr_q) &
				    fsm_wr_tag_we_q[d2_eff_way]) begin
					d2_hit_ovr_en_q  <= 1'b1;
					d2_hit_ovr_val_q <= 1'b0;
				end
				if ((|fsm_wr_byte_we_q) & ~d2_resolved_q & ~d2_is_ci &
				    (fsm_wr_data_addr_q == {d2_set_idx_q, d2_ea_munged_lo_q[4:3]})) begin
					d2_data_stale_q <= 1'b1;
				end
			end
			if (state[B_FILL_WR] & (fsm_owner_q != 2'd0) & d2_valid_q & (d2_set_idx_q == fsm_req_set_q)) begin
				if ((fsm_way_q == d2_eff_way) & (fsm_rpn_q != d2_rpn_q)) begin
					d2_hit_ovr_en_q  <= 1'b1;
					d2_hit_ovr_val_q <= 1'b0;
				end
			end
			if (state[B_WB_REQ] & mem_ack & (fsm_owner_q != 2'd0) & ~wb_keep_clean_comb &
			    d2_valid_q & (d2_set_idx_q == fsm_cur_set_q) & (fsm_way_q == d2_eff_way)) begin
				d2_hit_ovr_en_q  <= 1'b1;
				d2_hit_ovr_val_q <= 1'b0;
			end

			// -----------------------------------------------------------------
			// Pipeline Control Registers: EX -> D1A -> D1B -> D2 & 2-Entry Saved Queue
			// -----------------------------------------------------------------
			if (wb_flush) begin
				d1a_valid_q     <= 1'b0;
				d1a_stale_q     <= 1'b0;
				d1a_pass2_q     <= 1'b0;
				d1b_valid_q     <= 1'b0;
				d1b_stale_q     <= 1'b0;
				d1b_pass2_q     <= 1'b0;
				saved_cnt_q     <= 2'd0;
				d2_valid_q      <= 1'b0;
				d2_pass2_q      <= 1'b0;
				d2_data_stale_q <= 1'b0;
			end else if (state[B_IDLE]) begin
				if (d2_step_pass2) begin
					if (d1b_valid_q | d1a_valid_q) begin
						saved_cnt_q  <= (d1b_valid_q & d1a_valid_q) ? 2'd2 : 2'd1;
						saved_head_q <= ~d1b_valid_q;
					end
					d1b_valid_q     <= 1'b0;
					d1b_stale_q     <= 1'b0;
					d1b_pass2_q     <= 1'b0;
					d1a_valid_q     <= 1'b1;
					d1a_stale_q     <= 1'b1;
					d1a_pass2_q     <= 1'b1;
					d2_valid_q      <= 1'b0;
					d2_data_stale_q <= 1'b0;
				end else begin
					if (d1b_step_to_d2) begin
						d2_valid_q      <= 1'b1;
						d2_pass2_q      <= d1b_pass2_q;
						d2_data_stale_q <= 1'b0;
						d2_hit_ovr_en_q <= 1'b0;
						d2_way_ovr_en_q <= 1'b0;
						d2_exc_valid_q  <= d1b_exc_valid;
						d2_exc_align_q  <= d1b_exc_is_align;
					end else if (d2_retiring) begin
						d2_valid_q      <= 1'b0;
						d2_pass2_q      <= 1'b0;
						d2_data_stale_q <= 1'b0;
					end

					if (d1a_step_to_d1b) begin
						d1b_valid_q <= 1'b1;
						d1b_stale_q <= sb_drain_to_fsm_wr | sb_head_comm_other |
						               (snoop_req & ~sb_has_comm_q & ~wb_store_commit) |
						               (ptw_req   & ~sb_has_comm_q & ~wb_store_commit) |
						               (d2_valid_q & d2_need_fsm & ~wb_flush & ~sb_has_comm_q);
						d1b_pass2_q <= d1a_pass2_q;
					end else if (d1b_step_to_d2 | d1b_do_relaunch) begin
						d1b_valid_q <= 1'b0;
						d1b_stale_q <= 1'b0;
						d1b_pass2_q <= 1'b0;
					end else if (d1b_valid_q &
					             (sb_drain_to_fsm_wr | sb_head_comm_other |
					              (snoop_req & ~sb_has_comm_q & ~wb_store_commit) |
					              (ptw_req   & ~sb_has_comm_q & ~wb_store_commit) |
					              (d2_valid_q & d2_need_fsm & ~wb_flush & ~sb_has_comm_q))) begin
						d1b_stale_q <= 1'b1;
					end

					if (d1b_do_relaunch) begin
						if (d1a_valid_q) begin
							saved_cnt_q  <= 2'd1;
							saved_head_q <= 1'b1;
						end
						d1a_valid_q <= 1'b1;
						d1a_stale_q <= 1'b0;
						d1a_pass2_q <= d1b_pass2_q;
					end else if (d1_restore_saved) begin
						d1a_valid_q  <= 1'b1;
						d1a_stale_q  <= 1'b0;
						d1a_pass2_q  <= 1'b0;
						saved_cnt_q  <= saved_cnt_q - 2'd1;
						saved_head_q <= 1'b1;
					end else if (ex_launch) begin
						d1a_valid_q <= 1'b1;
						d1a_stale_q <= 1'b0;
						d1a_pass2_q <= 1'b0;
					end else if (d1a_step_to_d1b) begin
						d1a_valid_q <= 1'b0;
						d1a_stale_q <= 1'b0;
						d1a_pass2_q <= 1'b0;
					end else if (d1a_valid_q & ~d1a_do_relaunch) begin
						d1a_stale_q <= 1'b1;
					end
				end
			end else begin
				if (d1b_valid_q)
					d1b_stale_q <= 1'b1;
				if (d1a_valid_q & ~state[B_D1_RELAUNCH])
					d1a_stale_q <= 1'b1;
			end

			// -----------------------------------------------------------------
			// Cache, Store-Buffer Drain, Snoop, PTW & Prefetch One-Hot FSM
			// Every arm explicitly assigns `state` so `state_ena == 1'b1` (0-LUT ENA!)
			// -----------------------------------------------------------------
			unique case (1'b1)
				state[B_SWEEP]: begin
					if (sweep_idx_q == 8'(SETS - 1)) begin
						state       <= S_IDLE;
						sweep_idx_q <= 8'd0;
					end else begin
						sweep_idx_q <= sweep_idx_q + 8'd1;
						state       <= S_SWEEP;
					end
				end

				state[B_IDLE]: begin
					if (d2_step_pass2) begin
						state <= S_D1_RELAUNCH;
					end else if (sb_drain_to_fsm_wr) begin
						fsm_wr_tag_we_q   <= (4'b0001 << sb_way_q[sb_head]);
						fsm_wr_data_way_q <= sb_way_q[sb_head];
						fsm_wr_byte_we_q  <= sb_be_q[sb_head];
						fsm_snoop_ack_q   <= 1'b0;
						fsm_ptw_ack_q     <= 1'b0;
						fsm_sb_pop_q      <= 1'b1;
						state             <= S_FSM_WR;
					end else if (sb_head_comm_other) begin
						fsm_owner_q         <= 2'd1;
						fsm_sb_no_lo_q      <= (sb_be_q[sb_head][3:0] == 4'b0000);
						fsm_after_wb_fill_q <= 1'b0;
						fsm_after_wb_zero_q <= 1'b0;
						if (sb_unc_q[sb_head]) begin
							fsm_unc_lo_q     <= (sb_be_q[sb_head][7:4] == 4'b0000);
							fsm_snoop_set2_q <= mode_604e & hid0_dce;
							state            <= hid0_dce ? S_SB_LOOK : S_SB_UNC_REQ;
						end else begin
							fsm_snoop_set2_q <= mode_604e;
							state            <= S_SB_LOOK;
						end
					end else if (snoop_req & ~sb_has_comm_q & ~wb_store_commit) begin
						fsm_owner_q         <= 2'd2;
						fsm_snoop_we_q      <= snoop_we;
						fsm_snoop_set2_q    <= mode_604e;
						fsm_after_wb_fill_q <= 1'b0;
						fsm_after_wb_zero_q <= 1'b0;
						state               <= S_SNOOP_RD;
					end else if (ptw_req & ~sb_has_comm_q & ~wb_store_commit) begin
						fsm_snoop_set2_q <= mode_604e;
						state            <= S_PTW_LOOK;
					end else if ((hid0_dcfi | dcfi_pend_q) & (sb_count == 2'd0) &
					             ~d2_valid_q & ~d1b_valid_q & ~d1a_valid_q & (saved_cnt_q == 2'd0)) begin
						dcfi_pend_q <= 1'b0;
						sweep_idx_q <= 8'd0;
						state       <= S_SWEEP;
					end else begin
						fsm_way_q           <= d2_eff_way;
						fsm_after_wb_fill_q <= 1'b0;
						fsm_after_wb_zero_q <= 1'b0;

						if (d2_valid_q & d2_need_fsm & ~wb_flush & ~sb_has_comm_q) begin
							fsm_owner_q <= 2'd0;
							if (~d2_mmu_valid_q | d2_mmu_miss_q) begin
								state <= S_MMU_WAIT;
							end else if (d2_is_word & d2_is_unc) begin
								fsm_unc_lo_q    <= (d2_st_dw_be[7:4] == 4'b0000);
								fsm_unc_no_lo_q <= (d2_st_dw_be[3:0] == 4'b0000);
								state           <= S_UNC_REQ;
							end else if (d2_fsm_icbi_q) begin
								state <= S_ICBI_REQ;
							end else if (d2_fsm_zero_q & d2_eff_hit) begin
								state <= S_ZERO_WR;
							end else begin
								state <= S_PRI_TAG;
							end
						end else if (d1b_do_relaunch | d1a_do_relaunch | d1_restore_saved) begin
							state <= S_D1_RELAUNCH;
						end else if (pf_pend_q & ~d2_valid_q & ~d1b_valid_q & ~d1a_valid_q &
						             (saved_cnt_q == 2'd0) & ~ex_valid & ~sb_has_comm_q) begin
							fsm_owner_q      <= 2'd3;
							fsm_snoop_set2_q <= mode_604e;
							pf_pend_q        <= 1'b0;
							state            <= S_PF_LOOK;
						end else begin
							state <= S_IDLE;
						end
					end
				end

				state[B_PRI_TAG]: state <= S_TAG_LAT;

				state[B_VIC_SEL]: begin
					if (fsm_tag_any_hit) begin
						if (d2_is_word) begin
							d2_data_stale_q  <= 1'b0;
							d2_hit_ovr_en_q  <= 1'b1;
							d2_hit_ovr_val_q <= 1'b1;
							d2_way_ovr_en_q  <= 1'b1;
							d2_way_ovr_idx_q <= fsm_tag_hit_way;
							state            <= S_IDLE;
						end else if (d2_op_q.cop == COP_ZERO) begin
							fsm_way_q <= fsm_tag_hit_way;
							state     <= S_ZERO_WR;
						end else if ((d2_op_q.cop != COP_INVAL) & fsm_tag_hit_dirty) begin
							fsm_way_q <= fsm_tag_hit_way;
							state     <= S_WB_RD;
						end else if (d2_op_q.cop != COP_STORE) begin
							fsm_way_q <= fsm_tag_hit_way;
							state     <= S_COP_INV;
						end else begin
							d2_data_stale_q <= 1'b0;
							state           <= S_IDLE;
						end
					end else if (mode_604e) begin
						state <= S_SYN_CHK;
					end else if (~d2_is_word & (d2_op_q.cop != COP_ZERO)) begin
						d2_data_stale_q <= 1'b0;
						state           <= S_IDLE;
					end else begin
						fsm_way_q <= pri_vic_way_c;
						if (pri_vic_dirty_c) begin
							fsm_after_wb_zero_q <= (d2_op_q.cop == COP_ZERO);
							fsm_after_wb_fill_q <= (d2_op_q.cop != COP_ZERO);
							state               <= S_WB_RD;
						end else if (d2_op_q.cop == COP_ZERO) begin
							state <= S_ZERO_WR;
						end else begin
							state <= S_FILL_REQ;
						end
					end
				end

				state[B_MMU_WAIT]: begin
					if (wb_flush | snoop_req | sb_has_comm_q | wb_store_commit) begin
						state <= S_IDLE;
					end else if (ptw_req) begin
						fsm_snoop_set2_q <= mode_604e;
						state            <= S_PTW_LOOK;
					end else if (~mmu_ptw_busy) begin
						state <= S_D1_RELAUNCH;
					end else begin
						state <= S_MMU_WAIT;
					end
				end

				state[B_D1_RELAUNCH]: begin
					if (wb_flush) begin
						d1a_valid_q     <= 1'b0;
						d1a_stale_q     <= 1'b0;
						d1b_valid_q     <= 1'b0;
						d1b_stale_q     <= 1'b0;
						saved_cnt_q     <= 2'd0;
						d2_valid_q      <= 1'b0;
						d2_data_stale_q <= 1'b0;
					end else if (d2_valid_q) begin
						if (d1b_valid_q | d1a_valid_q) begin
							saved_cnt_q  <= (d1b_valid_q & d1a_valid_q) ? 2'd2 : 2'd1;
							saved_head_q <= ~d1b_valid_q;
						end
						d1b_valid_q     <= 1'b0;
						d1b_stale_q     <= 1'b0;
						d1b_pass2_q     <= 1'b0;
						d1a_valid_q     <= 1'b1;
						d1a_stale_q     <= 1'b0;
						d1a_pass2_q     <= d2_pass2_q;
						d2_valid_q      <= 1'b0;
						d2_data_stale_q <= 1'b0;
					end else begin
						d1a_stale_q <= 1'b0;
					end
					state <= S_IDLE;
				end

				state[B_SYN_CHK]: state <= S_TAG_LAT;

				state[B_TAG_LAT]: state <= fsm_tag_ret_state_q;

				state[B_SYN_RES]: begin
					fsm_wr_tag_we_q   <= 4'b0000;
					fsm_wr_byte_we_q  <= 8'h00;
					fsm_snoop_ack_q   <= 1'b0;
					fsm_ptw_ack_q     <= 1'b0;
					fsm_sb_pop_q      <= 1'b0;

					if (fsm_tag_any_hit) begin
						if (d2_valid_q & (d2_op_q.cop == COP_ZERO)) begin
							fsm_wr_tag_we_q[fsm_tag_hit_way] <= 1'b1;
							fsm_way_q                        <= fsm_d2_vic_way_q;
							if (fsm_d2_vic_dirty_q)
								fsm_after_wb_zero_q <= 1'b1;
							state <= S_FSM_WR;
						end else if (d2_valid_q & ((d2_op_q.cop == COP_FLUSH) | (d2_op_q.cop == COP_STORE) | (d2_op_q.cop == COP_INVAL))) begin
							if ((d2_op_q.cop != COP_INVAL) & fsm_tag_hit_dirty) begin
								fsm_way_q <= fsm_tag_hit_way;
								state     <= S_WB_RD;
							end else if (d2_op_q.cop != COP_STORE) begin
								fsm_wr_tag_we_q[fsm_tag_hit_way] <= 1'b1;
								d2_data_stale_q                  <= 1'b0;
								state                            <= S_FSM_WR;
							end else begin
								d2_data_stale_q <= 1'b0;
								state           <= S_IDLE;
							end
						end else begin
							if (fsm_tag_hit_dirty) begin
								fsm_way_q           <= fsm_tag_hit_way;
								fsm_after_wb_fill_q <= 1'b1;
								state               <= S_WB_RD;
							end else begin
								fsm_wr_tag_we_q[fsm_tag_hit_way] <= 1'b1;
								if ((fsm_owner_q == 2'd0) & fsm_d2_vic_dirty_q) begin
									fsm_way_q           <= fsm_d2_vic_way_q;
									fsm_after_wb_fill_q <= 1'b1;
								end else if (fsm_owner_q == 2'd0) begin
									fsm_way_q <= fsm_d2_vic_way_q;
								end
								state <= S_FSM_WR;
							end
						end
					end else begin
						if (fsm_owner_q == 2'd3) begin
							state <= fsm_after_wb_fill_q ? S_WB_RD : S_FILL_REQ;
						end else if (d2_op_q.cop == COP_ZERO) begin
							fsm_way_q <= fsm_d2_vic_way_q;
							if (fsm_d2_vic_dirty_q) begin
								fsm_after_wb_zero_q <= 1'b1;
								state               <= S_WB_RD;
							end else begin
								state <= S_ZERO_WR;
							end
						end else if (d2_is_word) begin
							fsm_way_q <= fsm_d2_vic_way_q;
							if (fsm_d2_vic_dirty_q) begin
								fsm_after_wb_fill_q <= 1'b1;
								state               <= S_WB_RD;
							end else begin
								state <= S_FILL_REQ;
							end
						end else begin
							d2_data_stale_q <= 1'b0;
							state           <= S_IDLE;
						end
					end
				end

				state[B_WB_RD]: begin
					if (~wb_rd_done_q) begin
						wb_rd_capt_q <= 1'b1;
						if (fsm_beat_q == 2'd3)
							wb_rd_done_q <= 1'b1;
						state <= S_WB_RD;
					end else begin
						wb_rd_capt_q <= 1'b0;
						wb_rd_done_q <= 1'b0;
						state        <= S_WB_REQ;
					end
				end

				state[B_WB_REQ]: begin
					if (mem_ack) begin
						if (fsm_owner_q == 2'd2) begin
							if (fsm_snoop_set2_q)
								fsm_snoop_set2_q <= 1'b0;
							state <= S_SNOOP_RD;
						end else if (fsm_after_wb_fill_q) begin
							fsm_after_wb_fill_q <= 1'b0;
							if ((fsm_cur_set_q[7] != fsm_req_set_q[7]) & (fsm_owner_q == 2'd0) & fsm_d2_vic_dirty_q) begin
								fsm_way_q           <= fsm_d2_vic_way_q;
								fsm_after_wb_fill_q <= 1'b1;
								state               <= S_WB_RD;
							end else begin
								if (fsm_owner_q == 2'd0)
									fsm_way_q <= fsm_d2_vic_way_q;
								state <= S_FILL_REQ;
							end
						end else if (fsm_after_wb_zero_q) begin
							fsm_after_wb_zero_q <= 1'b0;
							fsm_way_q           <= fsm_d2_vic_way_q;
							state               <= S_ZERO_WR;
						end else begin
							if (fsm_owner_q == 2'd0)
								d2_data_stale_q <= 1'b0;
							state <= S_IDLE;
						end
					end else begin
						state <= S_WB_REQ;
					end
				end

				state[B_FILL_REQ]: begin
					state <= mem_ack ? S_FILL_WR : S_FILL_REQ;
				end

				state[B_FILL_WR]: begin
					if (fsm_owner_q == 2'd0) begin
						d2_data_stale_q  <= 1'b0;
						d2_hit_ovr_en_q  <= 1'b1;
						d2_hit_ovr_val_q <= 1'b1;
						d2_way_ovr_en_q  <= 1'b1;
						d2_way_ovr_idx_q <= fsm_way_q;
					end
					state <= (fsm_beat_q == 2'd3) ? S_IDLE : S_FILL_WR;
				end

				state[B_ZERO_WR]: begin
					if (fsm_beat_q == 2'd3) begin
						d2_data_stale_q <= 1'b0;
						state           <= S_IDLE;
					end else begin
						state <= S_ZERO_WR;
					end
				end

				state[B_UNC_REQ]: begin
					if (mem_ack) begin
						if (~fsm_unc_lo_q & ~fsm_unc_no_lo_q) begin
							fsm_unc_lo_q <= 1'b1;
							state        <= S_UNC_REQ;
						end else begin
							d2_data_stale_q  <= 1'b0;
							d2_hit_ovr_en_q  <= 1'b1;
							d2_hit_ovr_val_q <= 1'b0;
							state            <= S_IDLE;
						end
					end else begin
						state <= S_UNC_REQ;
					end
				end

				state[B_SB_LOOK]: state <= S_TAG_LAT;

				state[B_SB_RES]: begin
					if (fsm_tag_any_hit) begin
						fsm_wr_tag_we_q   <= sb_unc_q[sb_head] ? 4'b0000 : (4'b0001 << fsm_tag_hit_way);
						fsm_wr_data_way_q <= fsm_tag_hit_way;
						fsm_wr_byte_we_q  <= fsm_sb_be_q;
						fsm_snoop_ack_q   <= 1'b0;
						fsm_ptw_ack_q     <= 1'b0;
						fsm_sb_pop_q      <= ~sb_unc_q[sb_head];
						if (sb_unc_q[sb_head])
							fsm_unc_lo_q <= (fsm_sb_be_q[7:4] == 4'b0000);
						state <= S_FSM_WR;
					end else if (fsm_snoop_set2_q) begin
						fsm_snoop_set2_q <= 1'b0;
						state            <= S_SB_LOOK;
					end else if (sb_unc_q[sb_head] | ~hid0_dce | hid0_dlock |
					             (snoop_req & snoop_we & ({fsm_rpn_q, fsm_req_set_q[6:0]} == snoop_addr))) begin
						fsm_unc_lo_q <= (fsm_sb_be_q[7:4] == 4'b0000);
						state        <= S_SB_UNC_REQ;
					end else if (fsm_cur_set_q[7] != fsm_req_set_q[7]) begin
						state <= S_SB_LOOK;
					end else begin
						fsm_way_q <= pri_vic_way_c;
						if (pri_vic_dirty_c) begin
							fsm_after_wb_fill_q <= 1'b1;
							state               <= S_WB_RD;
						end else begin
							state <= S_FILL_REQ;
						end
					end
				end

				state[B_SB_UNC_REQ]: begin
					if (mem_ack) begin
						if (~fsm_unc_lo_q & ~fsm_sb_no_lo_q) begin
							fsm_unc_lo_q <= 1'b1;
							state        <= S_SB_UNC_REQ;
						end else begin
							state <= S_IDLE;
						end
					end else begin
						state <= S_SB_UNC_REQ;
					end
				end

				state[B_ICBI_REQ]: begin
					if (icbi_ack) begin
						d2_data_stale_q <= 1'b0;
						state           <= S_IDLE;
					end else begin
						state <= S_ICBI_REQ;
					end
				end

				state[B_SNOOP_RD]: state <= S_TAG_LAT;

				state[B_SNOOP_RES]: begin
					if (~hid0_dce) begin
						state <= S_IDLE;
					end else if (fsm_tag_any_hit & fsm_tag_hit_dirty) begin
						fsm_way_q <= fsm_tag_hit_way;
						state     <= S_WB_RD;
					end else if (fsm_tag_any_hit & fsm_snoop_we_q) begin
						fsm_wr_tag_we_q  <= (4'b0001 << fsm_tag_hit_way);
						fsm_wr_byte_we_q <= 8'h00;
						fsm_ptw_ack_q    <= 1'b0;
						fsm_sb_pop_q     <= 1'b0;
						if (fsm_snoop_set2_q) begin
							fsm_snoop_set2_q <= 1'b0;
							fsm_snoop_ack_q  <= 1'b0;
						end else begin
							fsm_snoop_ack_q <= 1'b1;
						end
						state <= S_FSM_WR;
					end else if (fsm_snoop_set2_q) begin
						fsm_snoop_set2_q <= 1'b0;
						state            <= S_SNOOP_RD;
					end else begin
						state <= S_IDLE;
					end
				end

				state[B_PTW_LOOK]: state <= S_TAG_LAT;

				state[B_PTW_RES]: begin
					if (hid0_dce & fsm_tag_any_hit) begin
						fsm_wr_tag_we_q   <= ptw_we ? (4'b0001 << fsm_tag_hit_way) : 4'b0000;
						fsm_wr_data_way_q <= fsm_tag_hit_way;
						fsm_wr_byte_we_q  <= ptw_we ? (ptw_addr[2] ? {4'b0000, ptw_be} : {ptw_be, 4'b0000}) : 8'h00;
						fsm_snoop_ack_q   <= 1'b0;
						fsm_ptw_ack_q     <= 1'b1;
						fsm_sb_pop_q      <= 1'b0;
						state             <= S_FSM_WR;
					end else if (hid0_dce & fsm_snoop_set2_q) begin
						fsm_snoop_set2_q <= 1'b0;
						state            <= S_PTW_LOOK;
					end else begin
						state <= S_PTW_MEM;
					end
				end

				state[B_PTW_MEM]: begin
					if (mem_ack) begin
						fsm_wr_tag_we_q  <= 4'b0000;
						fsm_wr_byte_we_q <= 8'h00;
						fsm_snoop_ack_q  <= 1'b0;
						fsm_ptw_ack_q    <= 1'b1;
						fsm_sb_pop_q     <= 1'b0;
						state            <= S_FSM_WR;
					end else begin
						state <= S_PTW_MEM;
					end
				end

				state[B_PF_LOOK]: state <= S_TAG_LAT;

				state[B_PF_RES]: begin
					if (fsm_tag_any_hit) begin
						state <= S_IDLE;
					end else if (fsm_snoop_set2_q) begin
						fsm_snoop_set2_q <= 1'b0;
						state            <= S_PF_LOOK;
					end else if (fsm_cur_set_q[7] != fsm_req_set_q[7]) begin
						state <= S_PF_LOOK;
					end else begin
						fsm_way_q <= pri_vic_way_c;
						if (pri_vic_dirty_c) begin
							fsm_after_wb_fill_q <= 1'b1;
							state               <= S_WB_RD;
						end else begin
							state <= S_FILL_REQ;
						end
					end
				end

				state[B_COP_INV]: begin
					d2_data_stale_q <= 1'b0;
					state           <= S_IDLE;
				end

				state[B_FSM_WR]: begin
					fsm_wr_tag_we_q  <= 4'b0000;
					fsm_wr_byte_we_q <= 8'h00;
					fsm_snoop_ack_q  <= 1'b0;
					fsm_ptw_ack_q    <= 1'b0;
					fsm_sb_pop_q     <= 1'b0;
					state            <= fsm_next_state_q;
				end

				default: state <= S_IDLE;
			endcase
		end
	end

	/* synthesis translate_off */
	logic [63:0] dbg_pass0_raw_dw_q;
	logic [63:0] dbg_rdata_ref;
	logic [31:0] dbg_lfs_word;
	always_comb begin
		dbg_lfs_word = d2_orig_off_q[2] ? d2_merged_dw[31:0] : d2_merged_dw[63:32];
		for (int k = 0; k < 4; k++) begin
			automatic logic [7:0] sb_v;
			sb_v = d2_bsel_p0_q[k]
			       ? dbg_pass0_raw_dw_q[8*d2_bsel_idx_q[k] +: 8]
			       : d2_merged_dw[8*d2_bsel_idx_q[k] +: 8];
			dbg_rdata_ref[8*k +: 8] = d2_bsel_en_q[k]
			                          ? sb_v
			                          : {8{(k >= 2) & d2_bsel_sext_q & sb_v[7]}};
		end
		dbg_rdata_ref[63:32] = (d2_op_q.size != 4'd8) ? 32'd0 :
		                       (d2_pass2_q & d2_orig_off_q[2]) ? dbg_pass0_raw_dw_q[31:0] :
		                       d2_orig_off_q[2] ? d2_merged_dw[31:0] : d2_merged_dw[63:32];
	end
	logic [2:0] dbg_inflight_q;
	logic dbg_was_idle_or_mmuw_q;
	logic [WAYS-1:0] dbg_way_hit_ref_q;
	wire d1a_op_load_idle_c = d2_step_pass2 | d1b_do_relaunch | ~d1a_valid_q |
	                          (~wb_flush & ~d1a_stale_q & (~d1b_valid_q | (~d1b_stale_q & ~d2_blocking)));
	wire d1a_op_we_c = (state[B_D1_RELAUNCH] & d2_valid_q) | (state[B_IDLE] & d1a_op_load_idle_c);
	req_op_t dbg_d1a_op_ref_q;
	req_op_t dbg_saved_ref_q [0:1];
	logic [127:0] dbg_st_sh128;
	assign dbg_st_sh128 = {d2_op_q.wdata, 64'd0} >> {d2_orig_off_q, 3'b000};
	always_ff @(posedge clk) begin
		if (~wb_flush) begin
			if (((state[B_IDLE] & d2_step_pass2) | (state[B_D1_RELAUNCH] & d2_valid_q)) & (d1b_valid_q | d1a_valid_q)) begin
				if (saved_cnt_q != 2'd0)
					$fatal(1, "Saved push while saved_cnt_q != 0!");
				dbg_saved_ref_q[0] <= d1b_valid_q ? d1b_op_q : d1a_op_q;
				if (d1b_valid_q & d1a_valid_q)
					dbg_saved_ref_q[1] <= d1a_op_q;
			end else if (d1b_do_relaunch & d1a_valid_q) begin
				if (saved_cnt_q != 2'd0)
					$fatal(1, "Relaunch saved push while saved_cnt_q != 0!");
				dbg_saved_ref_q[0] <= d1a_op_q;
			end else if (d1_restore_saved) begin
				if (saved_head_op != dbg_saved_ref_q[0])
					$fatal(1, "saved_head_op mismatch with dbg_saved_ref_q[0]!");
				dbg_saved_ref_q[0] <= dbg_saved_ref_q[1];
			end
		end
		if (state[B_IDLE] & d2_valid_q & d2_p2_cand_q)
			dbg_pass0_raw_dw_q <= d2_merged_dw;
		if (reset) begin
			dbg_way_hit_ref_q <= 4'b0000;
		end else begin
			if (state[B_FSM_WR] & d2_valid_q & (|fsm_wr_tag_we_q) & ~fsm_wr_tag_data_q[TAG_W-1] & (d2_set_idx_q == fsm_wr_tag_addr_q)) begin
				for (int w = 0; w < WAYS; w++)
					if (fsm_wr_tag_we_q[w]) dbg_way_hit_ref_q[w] <= 1'b0;
			end
			if (state[B_FILL_WR] & (fsm_owner_q != 2'd0) & d2_valid_q & (d2_set_idx_q == fsm_req_set_q)) begin
				if ((fsm_way_q == d2_eff_way) & (fsm_rpn_q != d2_rpn_q))
					dbg_way_hit_ref_q[fsm_way_q] <= 1'b0;
			end
			if (state[B_WB_REQ] & mem_ack & (fsm_owner_q != 2'd0) & ~wb_keep_clean_comb &
			    d2_valid_q & (d2_set_idx_q == fsm_cur_set_q)) begin
				dbg_way_hit_ref_q[fsm_way_q] <= 1'b0;
			end
			if (~wb_flush & state[B_IDLE] & ~d2_step_pass2 & d1b_step_to_d2) begin
				for (int w = 0; w < WAYS; w++)
					dbg_way_hit_ref_q[w] <= d1b_mmu_valid_q & d1b_mmu_hit_q & d1b_tag_lo_eq[w] & d1b_tag_hi_eq[w];
			end
			if (state[B_VIC_SEL] & fsm_tag_any_hit & d2_is_word)
				dbg_way_hit_ref_q <= (4'b0001 << fsm_tag_hit_way);
			if (state[B_FILL_WR] & (fsm_owner_q == 2'd0))
				dbg_way_hit_ref_q <= (4'b0001 << fsm_way_q);
			if (state[B_UNC_REQ] & mem_ack & (fsm_unc_lo_q | fsm_unc_no_lo_q))
				dbg_way_hit_ref_q <= 4'b0000;
		end
		if (d1a_op_we_c) begin
			if ((state[B_D1_RELAUNCH] & d2_valid_q) | (state[B_IDLE] & d2_step_pass2)) begin
				dbg_d1a_op_ref_q <= d2_op_q;
				if (state[B_IDLE])
					dbg_d1a_op_ref_q.ea <= pass2_ea;
			end else if (d1b_do_relaunch) begin
				dbg_d1a_op_ref_q <= d1b_op_q;
			end else if (d1_restore_saved) begin
				dbg_d1a_op_ref_q <= dbg_saved_ref_q[0];
			end else begin
				dbg_d1a_op_ref_q.ea        <= ex_ea;
				dbg_d1a_op_ref_q.align_d12 <= align_d12_of(ex_insn);
				dbg_d1a_op_ref_q.fmt_done  <= 1'b0;
				dbg_d1a_op_ref_q.we        <= ex_we;
				dbg_d1a_op_ref_q.rd        <= ex_rd;
				dbg_d1a_op_ref_q.cop       <= ex_cop;
				dbg_d1a_op_ref_q.size      <= ex_size;
				dbg_d1a_op_ref_q.sext      <= ex_sext;
				dbg_d1a_op_ref_q.brev      <= ex_brev;
				dbg_d1a_op_ref_q.ljust     <= ex_ljust;
				dbg_d1a_op_ref_q.str_bytes <= ex_str_bytes;
				dbg_d1a_op_ref_q.is_fp     <= ex_is_fp;
				dbg_d1a_op_ref_q.is_fsgl   <= ex_is_fsgl;
				dbg_d1a_op_ref_q.wconv_pre <= ex_wconv_pre;
				dbg_d1a_op_ref_q.is_multi  <= ex_is_multi;
				dbg_d1a_op_ref_q.is_ext    <= ex_is_ext;
				dbg_d1a_op_ref_q.resv      <= ex_resv;
				dbg_d1a_op_ref_q.wdata     <= ex_wdata;
			end
		end
		if (~reset & ~$onehot0({do_pop_c, d2_store_push_ok}))
			$fatal(1, "SB pop/push mutual-exclusivity violated!");
		if (~reset & state[B_FILL_WR] & (fsm_sb_merge_beat_q != ((fsm_owner_q == 2'd1) & (fsm_beat_q == fsm_sb_dw_q))))
			$fatal(1, "fsm_sb_merge_beat_q mismatch!");
		if (~reset & mmu_d1_valid & mmu_d1_dsi_fault & ((mmu_d1_dsisr & ~32'hCE10_0000) != 32'd0))
			$fatal(1, "Unexpected mmu_d1_dsisr bits set: %08h", mmu_d1_dsisr);
		if (~reset & d2_store_push_ok) begin
			for (int b = 0; b < 8; b++) begin
				if (d2_st_dw_be[b] && (d2_st_dw_data[8*b +: 8] != (d2_pass2_q ? dbg_st_sh128[8*b +: 8] : dbg_st_sh128[64 + 8*b +: 8])))
					$fatal(1, "Cyclic d2_st_dw_data mismatch on cur lane %0d", b);
				if (d2_pass2_q && p0_st_be_q[b] && (d2_st_dw_data[8*b +: 8] != dbg_st_sh128[64 + 8*b +: 8]))
					$fatal(1, "Cyclic d2_st_dw_data mismatch on p0 lane %0d", b);
			end
		end
		if (~reset & (d1a_op_we_bank != {4{d1a_op_we_c}}))
			$fatal(1, "d1a_op_we_bank mismatch");
		if (~reset & d1a_valid_q & (d1a_op_q != dbg_d1a_op_ref_q))
			$fatal(1, "d1a_op_q diverged from reference!");
		dbg_was_idle_or_mmuw_q <= ~reset & (state[B_IDLE] | state[B_MMU_WAIT]);
		if (reset | wb_flush) begin
			dbg_inflight_q <= 3'd0;
		end else begin
			case ({ex_launch, d2_retiring})
				2'b10:   dbg_inflight_q <= dbg_inflight_q + 3'd1;
				2'b01:   dbg_inflight_q <= dbg_inflight_q - 3'd1;
				default: ;
			endcase
			if (dbg_inflight_q != ({2'd0, d2_valid_q} + {2'd0, d1b_valid_q} + {2'd0, d1a_valid_q} + {1'b0, saved_cnt_q}))
				$fatal(1, "D-cache internal inflight mismatch: cnt=%0d d2=%0b d1b=%0b d1a=%0b saved=%0d",
				       dbg_inflight_q, d2_valid_q, d1b_valid_q, d1a_valid_q, saved_cnt_q);
			if ((saved_cnt_q != 2'd0) & (({1'b0, d2_valid_q} + {1'b0, d1b_valid_q} + {1'b0, d1a_valid_q}) > 2'd1))
				$fatal(1, "saved_cnt_q invariant violated: saved=%0d d2=%0b d1b=%0b d1a=%0b",
				       saved_cnt_q, d2_valid_q, d1b_valid_q, d1a_valid_q);
			if (ex_launch & d1a_valid_q & ~d1a_step_to_d1b)
				$fatal(1, "ex_launch overwrote occupied D1A!");
			if (d1a_step_to_d1b & d1b_valid_q & ~d1b_step_to_d2)
				$fatal(1, "d1a_step_to_d1b overwrote occupied D1B!");
			if (d1b_step_to_d2 & d2_valid_q & ~d2_retiring)
				$fatal(1, "d1b_step_to_d2 overwrote occupied D2!");
		end
		if (~reset & d2_resp_valid & ~d2_exc_valid_q & d2_is_word & d2_op_q.rd & (d2_rdata_comb != dbg_rdata_ref))
			$fatal(1, "d2_rdata_comb mismatch: got=%016h exp=%016h sz=%0d p2=%0b p0=%04b en=%04b sext=%0b p0dw=%016h",
			       d2_rdata_comb, dbg_rdata_ref, d2_op_q.size, d2_pass2_q, d2_bsel_p0_q, d2_bsel_en_q, d2_bsel_sext_q, d2_pass0_dw_q);
		if (~reset & d2_valid_q & (d2_rdata_denorm != ((dbg_lfs_word[30:23] == 8'd0) & (dbg_lfs_word[22:0] != 23'd0))))
			$fatal(1, "d2_rdata_denorm mismatch: got=%0b word=%08h", d2_rdata_denorm, dbg_lfs_word);
		if (~reset & (d2_lwarx_retire_c != (d2_retiring & ~d2_exc_valid_q & d2_is_lwarx)))
			$fatal(1, "d2_lwarx_retire_c mismatch");
		if (~reset & state[B_UNC_REQ] & (fsm_unc_no_lo_q != (d2_st_dw_be[3:0] == 4'b0000)))
			$fatal(1, "fsm_unc_no_lo_q mismatch");
		if (~reset & d2_valid_q & (d2_sb_wimg_q != d2_wimg_hi_q))
			$fatal(1, "d2_sb_wimg_q mismatch");
		if (~reset & ~$onehot(state))
			$fatal(1, "One-hot FSM invariant violated: state=%0h", state);
		if (~reset & fsm_ptw_ack_q & ~state[B_FSM_WR])
			$fatal(1, "fsm_ptw_ack_q high outside S_FSM_WR!");
		if (~reset & ((state[B_WB_REQ] & fsm_after_wb_fill_q) | state[B_SB_RES] | state[B_PF_RES]) &
		    (fsm_cur_set_q[6:0] != fsm_req_set_q[6:0]))
			$fatal(1, "fsm_cur_set_q[6:0] diverged from fsm_req_set_q[6:0]!");
		if (~reset & (d2_hit_ready_fast != d2_hit_ready_ref))
			$fatal(1, "d2_hit_ready_fast mismatch");
		if (~reset & (d2_step_pass2 != d2_step_pass2_ref))
			$fatal(1, "d2_step_pass2 mismatch");
		if (~reset & (d2_need_fsm != d2_need_fsm_ref))
			$fatal(1, "d2_need_fsm mismatch");
		if (~reset & (d2_store_push_ok != (d2_retiring & ~d2_exc_valid_q & d2_do_store)))
			$fatal(1, "d2_store_push_ok mismatch");
		if (~reset & d2_valid_q & ~d2_exc_valid_q & d2_mmu_valid_q & d2_mmu_hit_q) begin
			if (d2_eff_hit != (|dbg_way_hit_ref_q))
				$fatal(1, "d2_eff_hit mismatch");
			if (d2_eff_hit & ~dbg_way_hit_ref_q[d2_eff_way])
				$fatal(1, "d2_eff_way mismatch");
			for (int i = 0; i < 2; i++) begin
				if (d2_sb_pa_hit_q[i] != (sb_valid_q[i] & ~d2_is_ci & (sb_pa_dw_q[i] == d2_pa_dw)))
					$fatal(1, "d2_sb_pa_hit_q mismatch on slot %0d", i);
				for (int b = 0; b < 8; b++) begin
					if (d2_sb_byte_hit_q[b][i] != (d2_sb_pa_hit_q[i] & sb_be_q[i][b]))
						$fatal(1, "d2_sb_byte_hit_q mismatch on slot %0d byte %0d", i, b);
				end
			end
			if ((d2_is_stwcx_q != (d2_op_q.resv == RESV_STORE)) ||
			    (d2_is_lwarx_q != (d2_op_q.resv == RESV_SET)) ||
			    (d2_non_spec_q != ((~d2_is_word & ~d2_is_hint) | d2_is_stwcx_q | d2_is_lwarx_q | (d2_is_word & d2_op_q.rd & d2_is_ci))))
				$fatal(1, "d2_non_spec_q mismatch");
			if (d2_is_stwcx & (d2_stwcx_cond_ok != (resv_valid_q & (resv_pa_q == {d2_rpn_q, d2_ea_munged_lo_q[11:5]}))))
				$fatal(1, "d2_resv_match_q mismatch");
		end
		if (~reset & ((sb_head_comm_cache & urgent_bg) != (sb_head_comm_cache & urgent_bg_fast)))
			$fatal(1, "urgent_bg_fast equivalence mismatch");
		if (~reset & ((sb_comm_cnt_q != sb_comm_count) | (sb_has_comm_q != (sb_comm_count != 2'd0))))
			$fatal(1, "sb_comm_cnt_q mismatch: q=%0d has=%0b exp=%0d", sb_comm_cnt_q, sb_has_comm_q, sb_comm_count);
		if (~reset & dbg_was_idle_or_mmuw_q & (state[B_SNOOP_RD] | state[B_PTW_LOOK]) & (sb_comm_count != 2'd0))
			$fatal(1, "Snoop or PTW bypassed committed Store Buffer entry!");
		if (~reset & state[B_PRI_TAG] & d2_valid_q & d2_is_word & d2_is_unc)
			$fatal(1, "Uncached/CI op entered cacheable S_PRI_TAG!");
		if (~reset & ((state[B_FILL_WR] & (fsm_owner_q == 2'd1)) | state[B_SB_UNC_REQ])) begin
			if ((fsm_wr_data_q  != sb_data_q[sb_head]) ||
			    (fsm_sb_be_q    != sb_be_q[sb_head])   ||
			    ({fsm_rpn_q, fsm_req_set_q[6:0], fsm_sb_dw_q} != sb_pa_dw_q[sb_head]) ||
			    (fsm_sb_no_lo_q != (sb_be_q[sb_head][3:0] == 4'b0000)))
				$fatal(1, "SB FSM merge/unc payload mismatch");
		end
	end
	/* synthesis translate_on */

	wire _unused_dcache_ok = &{1'b0, mmu_d1_wimg[1:0],
	                           mmu_d1_dsisr[29:28], mmu_d1_dsisr[24:21], mmu_d1_dsisr[19:0],
	                           sb_comm_count, d2_hit_ready_ref, d2_need_fsm_ref, d2_step_pass2_ref};

endmodule

`default_nettype wire
