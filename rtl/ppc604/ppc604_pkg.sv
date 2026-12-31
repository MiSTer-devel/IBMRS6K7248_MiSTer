//
//  PowerPC 604 / 604e 8-Stage Pipeline Shared Types & Interfaces
//  References: PowerPC 604 RISC Microprocessor User's Manual (MPC604UM/AD),
//              PowerPC 604e RISC Microprocessor User's Manual (MPC604EUM/AD)
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//

`default_nettype none

package ppc604_pkg;

	import DSPPC604_pkg::*;

	// PowerPC 32-bit wrap-around rotate mask: ones from MB through ME
	// (PowerPC bit 0 = MSB [31], bit 31 = LSB [0]), wrapping when MB > ME.
	function automatic logic [31:0] ppc_rot_mask(input logic [4:0] mb, input logic [4:0] me);
		logic [31:0] m1;
		logic [31:0] m2;
		begin
			m1 = 32'hFFFF_FFFF >> mb;
			m2 = 32'hFFFF_FFFF << (5'd31 - me);
			ppc_rot_mask = (mb <= me) ? (m1 & m2) : (m1 | m2);
		end
	endfunction

	// ITLB / IBAT (or DTLB / DBAT) synchronous translation result arriving in IF2 / D1.
	typedef struct packed {
		logic        valid;      // translation hit (BAT, real mode, or TLB hit)
		logic        fault;      // ISI / DSI / alignment translation exception
		logic        align;      // dcbz on W or I page alignment fault (D-side)
		logic [19:0] rpn;        // physical page number PA[31:12] (rpn[0] == PA[12])
		logic [3:0]  wimg;       // {W, I, M, G} page attributes
		logic [31:0] srr1_dsisr; // ISI SRR1 cause bits (I-side) or DSISR bits (D-side)
	} tlb_xlate_t;

	// Registered Fetch Queue output packet (IF2 -> ID).
	typedef struct packed {
		logic [31:0] pc;         // architectural instruction EA (unmunged)
		logic [31:0] insn;       // 32-bit instruction word (0 on isi_fault)
		logic [31:0] pred_pc;    // predicted next fetch EA
		logic [31:0] srr1_info;  // ISI SRR1 cause bits when isi_fault == 1
		logic        isi_fault;  // 0x0400 ISI translation/protection fault
		logic        iabr_match; // 0x1300 IABR effective address + mode match
		logic        btb_hit;    // BTB matched this fetch PC
		logic        btb_way;    // matching or chosen replacement BTB way
		logic [1:0]  btb_cnt;    // 2-bit saturating BTB counter
		logic        itt_hit;    // BTB entry uses ITT indirect prediction
		logic [11:0] itt_idx;    // 4096-entry ITT index (pc[13:2] ^ spec_hist)
		logic        fold;       // unconditional relative b at pc+4 folded
		logic        cf;         // conditional branch at pc+4 folded
		logic [1:0]  cf_kind;    // 0: bc, 1: bclr, 2: bcctr
		logic [4:0]  cf_bo;      // folded conditional branch BO
		logic [4:0]  cf_bi;      // folded conditional branch BI
		logic [1:0]  cf_bh;      // folded conditional branch BH (insn[12:11])
		logic [29:0] cf_tgt;     // folded bc target[31:2]
	} if2_to_id_t;

	// Registered Register-File output packet (RF -> EX).
	typedef struct packed {
		logic [31:0] pc;         // architectural instruction EA
		logic [31:0] insn;       // 32-bit instruction word
		dec_t        dec;        // sequenced micro-op decode
		logic        illegal;    // unimplemented opcode (~dec.valid & ~isi_fault)
		logic        first;      // first micro-op of macro-instruction
		logic        last;       // last micro-op of macro-instruction
		logic        isi_fault;  // 0x0400 ISI fault
		logic [31:0] srr1_info;  // ISI SRR1 cause bits
		logic        iabr_match; // 0x1300 IABR breakpoint match
		logic [31:0] pred_pc;    // predicted next PC
		logic [31:0] cr_select;  // one-hot CR bit selector (32'h8000_0000 >> bi)
		logic        btb_hit;
		logic        btb_way;
		logic [1:0]  btb_cnt;
		logic        itt_hit;
		logic [11:0] itt_idx;
		logic        fold;
		logic        cf;
		logic [1:0]  cf_kind;
		logic [4:0]  cf_bo;
		logic [4:0]  cf_bi;
		logic [1:0]  cf_bh;
		logic [29:0] cf_tgt;
		logic [31:0] op_a;       // GPR operand A (0 when !dec.ra_rd)
		logic [31:0] op_b;       // GPR operand B or dec.imm (when dec.b_imm)
		logic [31:0] op_c;       // GPR store data operand C (rS)
		logic [31:0] rot_mask;   // pre-fetched 32-bit wrap-around mask(mb, me)
		logic [63:0] fop_a;      // 64-bit FPR operand frA
		logic [63:0] fop_b;      // 64-bit FPR operand frB / frS
		logic [63:0] fop_c;      // 64-bit FPR operand frC
	} rf_to_ex_t;

	// Writeback commit packet (WB -> RF).
	typedef struct packed {
		logic        valid;      // WB commit valid
		logic        gpr_we0;    // primary GPR write enable (rD)
		logic [5:0]  gpr_rd0;    // primary GPR index (0..31, 32 = REG_TEMP)
		logic [31:0] gpr_wdata0; // primary GPR write data
		logic        gpr_we1;    // secondary GPR write enable (update rA / paired lmw)
		logic [5:0]  gpr_rd1;    // secondary GPR index (0..31, 32 = REG_TEMP)
		logic [31:0] gpr_wdata1; // secondary GPR write data
		logic        fpr_we;     // 64-bit FPR write enable
		logic [4:0]  fpr_rd;     // FPR index (0..31)
		logic [63:0] fpr_wdata;  // 64-bit FPR write data
	} wb_commit_t;

	// Branch resolution, predictor training & fold-epoch feedback (EX/WB -> IF1).
	typedef struct packed {
		logic        valid;      // an instruction is leaving EX (ex_leave)
		logic        final_ok;   // last micro-op retiring without abort/exception
		logic        first_uop;  // first micro-op of instruction
		logic        fault_kill; // late D1/D2/WB memory/trap fault cancelling EX
		logic        epoch_step; // context/code sync event (icbi, isync, tlbie, mtsr, BAT/SDR1/HID0/IABR write)
		logic        is_rfi;
		logic        is_mtmsr;
		logic        is_xlate;
		logic        is_sc;
		logic [31:0] pc;
		logic [31:0] insn;
		br_t         br_kind;    // resolved branch kind (including cf)
		br_t         orig_br;    // instruction's own decoded branch kind
		logic        br_aa;
		logic        br_lk;
		logic [4:0]  bo;
		logic [4:0]  bi;
		logic        br_taken;
		logic [31:0] br_target;
		logic [31:0] next_pc;
		logic        pc_miss;
		logic        btb_hit;
		logic        btb_way;
		logic [1:0]  btb_cnt;
		logic        itt_hit;
		logic [11:0] itt_idx;
		logic        was_fold;
		logic        was_cf;
		logic [4:0]  cf_bo;
		logic [4:0]  cf_bi;
		logic [1:0]  cf_bh;
		logic        cfok_class; // int, FP, or plain word load/store eligible to host folded cf
		logic        cr_wr;
		logic [2:0]  cr_fld;
	} br_upd_t;

	// Downstream pipeline hazard status (EX / D1 / D2 / multi-cycle units -> RF scoreboard).
	typedef struct packed {
		logic        ex_load_valid; // load in EX (cycle 1 of 2-cycle D1/D2 load-use latency)
		logic        ex_load_fp;
		logic [5:0]  ex_load_rd;
		logic        d1_load_valid; // load in D1 (cycle 2 of 2-cycle D1/D2 load-use latency)
		logic        d1_load_fp;
		logic [5:0]  d1_load_rd;
		logic        d2_load_stall; // load held in D2 (L1D miss or lfs denormal wait)
		logic        d2_load_fp;
		logic [5:0]  d2_load_rd;
		logic [32:0] gpr_busy_mask; // external multi-cycle GPR writers in flight
		logic [31:0] fpr_busy_mask; // external FPU / Completion-Queue FPR writers in flight
		logic        xer_busy;      // older in-flight mtspr XER before commit
	} pipe_hazard_t;

endpackage

`default_nettype wire
