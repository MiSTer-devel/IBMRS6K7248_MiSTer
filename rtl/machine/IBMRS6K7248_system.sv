//============================================================================
//
//  IBMRS6K7248 - Full System Integration
//
//  Clock domains:
//    clk     (66.7..133.3 MHz): PowerPC 604 CPU + 128 KB 4-way write-back
//                               snooping L2 cache (IBMRS6K7248_l2cache)
//    clk_bus (60.0 MHz fixed) : Carolina planar devices, MPC105, Fire Coral,
//                               S3 Vision864, NCR 53C810, PCnet, SCSI target
//    clk_b   (100.0 MHz fixed): 4-port HPS DDR3 arbiter (IBMRS6K7248_ddrarb),
//                               S3 video scanout, PCnet mailbox, ROM uploader
//
//  HPS DDR3 memory map (64-bit word addresses / byte addresses):
//    29'h03FE_0000 (0x1FF0_0000,   64 KB): Port B PCnet mailbox (Priority 2)
//    29'h0480_0000 (0x2400_0000,    2 MB): Port A S3 Vision864 VRAM (Priority 1)
//    29'h0488_0000 (0x2440_0000,    1 MB): Port C System ROM (Priority 3)
//    29'h0600_0000 (0x3000_0000,  256 MB): Port C Main System RAM (Priority 3)
//
//============================================================================

module IBMRS6K7248_system
#(
	parameter bit          USE_PPC604_V2 = 1'b1,  // 1: 8-stage ppc604_core (604/604e); 0: legacy DSPPC604
	parameter int unsigned CPU_HZ    = 109_090_909,
	parameter int unsigned BUS_HZ    = 60_000_000,
	parameter int unsigned TB_HZ     = 16_666_667,
	parameter int unsigned L2_SETS_LOG2 = 10,     // 10: 128 KB (137 M10Ks), 11: 256 KB
	parameter int unsigned PERF      = 0,
	parameter int unsigned LE_MODE   = 1,
	parameter int unsigned UART_FAST = 0,
	parameter int unsigned RTC_FAST  = 0,
	parameter int unsigned STO_UNIT  = BUS_HZ / 16000
)
(
	input  logic         clk,             // CPU & L2 clock (clk_cpu: 66.7..133.3 MHz)
	input  logic         reset,           // active-high CPU reset (in clk)
	input  logic         clk_bus,         // planar bus clock (fixed 60.0 MHz)
	input  logic         reset_bus,       // active-high planar reset (in clk_bus)
	input  logic         pll_pause_req,   // live PLL C1 reconfig pause request (async)
	output logic         pll_pause_ack,   // CPU & L2 quiescent acknowledge (in clk)
	input  logic [3:0]   hid1_pll_cfg,    // live PLL ratio bits for 604e HID1[0:3] (async)
	input  logic [31:0]  reset_pc,
	input  logic [8:0]   simm_cfg,        // SIMM pairs up to 192 MB (in clk_bus)
	input  logic         rom_512k,        // 512 KB ROM flag (in clk_bus)
	input  logic [7:0]   planar_id,       // planar ID at port 0852 (in clk_bus)

	// Memory & ROM upload domain (clk_b = 100.0 MHz)
	input  logic         clk_b,
	input  logic         reset_b,         // active-high system/video reset (held during ROM download)
	input  logic         reset_mem,       // active-high DDR3 arbiter/L2-mem reset (0 during ROM upload)
	input  logic         up_wr,
	input  logic [26:0]  up_addr,
	input  logic [7:0]   up_data,
	output logic         up_busy,

	// Keyboard/mouse, RTC, NVRAM maintenance, speaker, audio, FM, joystick, MIDI, floppy (in clk_bus)
	input  logic [10:0]  ps2_key,
	input  logic [24:0]  ps2_mouse,
	input  logic         rtc_set,
	input  logic [55:0]  rtc_time,
	input  logic [12:0]  nv_m_addr,
	input  logic         nv_m_we,
	input  logic [7:0]   nv_m_wdata,
	output logic [7:0]   nv_m_q,
	output logic         nv_m_ok,
	output logic [7:0]   nv_wr_seq,
	output logic         speaker,
	output logic [15:0]  aud_l,
	output logic [15:0]  aud_r,
	output logic         fm_cs,
	output logic         fm_we,
	output logic [1:0]   fm_a,
	output logic [7:0]   fm_wdata,
	input  logic [7:0]   fm_rdata,
	output logic [7:0]   fm_vol,
	input  logic [5:0]   joy1,
	input  logic [5:0]   joy2,
	input  logic [15:0]  ana1,
	input  logic [15:0]  ana2,
	output logic         midi_tx,
	input  logic         midi_rx,
	input  logic         fd_in,
	input  logic         fd_ro,
	input  logic [12:0]  fd_blocks,
	input  logic         fd_mounted,
	output logic         fd_req,
	output logic         fd_we,
	output logic [12:0]  fd_lba,
	input  logic         fd_ack,
	output logic [8:0]   fd_buf_a,
	input  logic [7:0]   fd_buf_q,
	output logic         fd_buf_we,
	output logic [7:0]   fd_buf_d,
	output logic         kbc_reset,

	// COM1
	output logic         com1_txd,
	input  logic         com1_rxd,
	input  logic         com1_cts_n,
	output logic         com1_rts_n,

	// HPS DDR3 Avalon-MM master port & S3 video scanout (in clk_b)
	input  logic         net_on,
	input  logic         ddr_busy,
	output logic [7:0]   ddr_burstcnt,
	output logic [28:0]  ddr_addr,
	input  logic [63:0]  ddr_dout,
	input  logic         ddr_dout_ready,
	output logic         ddr_rd,
	output logic [63:0]  ddr_din,
	output logic [7:0]   ddr_be,
	output logic         ddr_we,
	output logic         vid_ce,
	output logic [7:0]   vid_r,
	output logic [7:0]   vid_g,
	output logic [7:0]   vid_b,
	output logic         vid_hs,
	output logic         vid_vs,
	output logic         vid_hblank,
	output logic         vid_vblank,

	// SCSI block devices 0-2 (hps_io), sd_* in clk_b
	input  logic [2:0]   img_present,
	input  logic [31:0]  img_blocks [3],
	output logic [31:0]  sd_lba [3],
	output logic [5:0]   sd_blk_cnt [3],
	output logic [2:0]   sd_rd,
	output logic [2:0]   sd_wr,
	input  logic [2:0]   sd_ack,
	input  logic [13:0]  sd_buff_addr,
	input  logic [7:0]   sd_buff_dout,
	output logic [7:0]   sd_buff_din [3],
	input  logic         sd_buff_wr,
	input  logic         cd_change,
	output logic         scsi_activity,

	// Device access monitor (in clk_bus)
	output logic         io_ev,
	output logic         io_we,
	output logic         io_stub,
	output logic         io_ncr,
	output logic [31:0]  io_addr,
	output logic [3:0]   io_be,
	output logic [31:0]  io_wdata,
	output logic [31:0]  io_rdata,

	// CPU retirement trace (in clk)
	output logic         trace_valid,
	output logic         trace_last,
	output logic [31:0]  trace_pc,
	output logic [31:0]  trace_insn,
	output logic [31:0]  trace_msr,
	output logic [31:0]  trace_lr,
	output logic [31:0]  trace_ctr,
	output logic         trace_reg_we,
	output logic [6:0]   trace_reg_idx,
	output logic [63:0]  trace_reg_val,
	output logic         trace_dreq,
	output logic         trace_dwe,
	output logic [31:2]  trace_daddr
);

// PCnet wire side (clk_bus -> enetbox) and video DDRAM port (va_*)
logic         en_tx_pend, en_tx_done, en_rx_free, en_rx_we, en_rx_post, en_padr_ok;
logic [10:0]  en_tx_len, en_tx_a, en_rx_a, en_rx_len;
logic [7:0]   en_tx_q, en_rx_d;
logic [5:0]   en_rx_hash;
logic [47:0]  en_aprom_mac, en_padr;
logic [159:0] en_dbg;
logic         va_busy, va_dout_ready, va_rd, va_we;
logic [7:0]   va_burstcnt, va_be;
logic [28:0]  va_addr;
logic [63:0]  va_dout, va_din;

// L2 DDR3 Port C wires (in clk_b)
logic         l2_ddr_busy, l2_ddr_dout_ready, l2_ddr_rd, l2_ddr_we;
logic [7:0]   l2_ddr_burstcnt, l2_ddr_be;
logic [28:0]  l2_ddr_addr;
logic [63:0]  l2_ddr_dout, l2_ddr_din;

// CPU <-> L2 signals (in clk)
logic         cpu_c_req, cpu_c_we, cpu_c_line, cpu_c_dcbz, cpu_c_ack;
logic [31:2]  cpu_c_addr;
logic [3:0]   cpu_c_be;
logic [255:0] cpu_c_wdata, cpu_c_rdata;
logic         cpu_ext_irq, cpu_tb_tick;
logic         cpu_quiescent;
logic         l2_pmu_hit, l2_pmu_miss;
logic         l1_snoop_req, l1_snoop_we, l1_snoop_ack;
logic [31:5]  l1_snoop_addr;

// L2 MMIO bypass -> bus_cdc signals (in clk)
logic         l2_ready;
logic         l2_io_req, l2_io_we, l2_io_line, l2_io_ack;
logic [31:2]  l2_io_addr;
logic [3:0]   l2_io_be;
logic [255:0] l2_io_wdata, l2_io_rdata;

// Bus-side CPU/irq/tb signals (in clk_bus)
logic         bus_c_req, bus_c_we, bus_c_line, bus_c_ack;
logic [31:2]  bus_c_addr;
logic [3:0]   bus_c_be;
logic [255:0] bus_c_wdata, bus_c_rdata;
logic         bus_ext_irq, bus_tb_tick;

// 53C810 SCSI bus (in clk_bus)
logic         sb_sel, sb_sel_atn, sb_sel_done, sb_sel_fail, sb_bsy, sb_req, sb_ack, sb_ackhold, sb_atn, sb_rst;
logic [2:0]   sb_sel_id, sb_phase;
logic [7:0]   sb_tdata, sb_idata;
logic [15:0]  card_l, card_r;

// Registered domain resets
logic         cpu_reset = 1'b1;
always_ff @(posedge clk) cpu_reset <= reset;

logic         bus_reset = 1'b1;
always_ff @(posedge clk_bus) bus_reset <= reset_bus;

// ---- MPC105 & SIMM bank configuration sync (clk_bus -> clk) ----------------
logic [7:0]   bus_bank_en, bus_bk_dram, bus_bk_big, bus_bk_huge;
logic [79:0]  bus_bank_start, bus_bank_end;
logic [63:0]  bus_bk_base;

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic [7:0]   bank_en_s1, bank_en_s2, bk_dram_s1, bk_dram_s2, bk_big_s1, bk_big_s2, bk_huge_s1, bk_huge_s2;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic [79:0]  bank_start_s1, bank_start_s2, bank_end_s1, bank_end_s2;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic [63:0]  bk_base_s1, bk_base_s2;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         rom_512k_s1, rom_512k_s2;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         mode_604e_s1, mode_604e_s2;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic [3:0]   hid1_pll_s1, hid1_pll_s2;

always_ff @(posedge clk) begin
	bank_en_s1    <= bus_bank_en;
	bank_en_s2    <= bank_en_s1;
	bank_start_s1 <= bus_bank_start;
	bank_start_s2 <= bank_start_s1;
	bank_end_s1   <= bus_bank_end;
	bank_end_s2   <= bank_end_s1;
	bk_dram_s1    <= bus_bk_dram;
	bk_dram_s2    <= bk_dram_s1;
	bk_big_s1     <= bus_bk_big;
	bk_big_s2     <= bk_big_s1;
	bk_huge_s1    <= bus_bk_huge;
	bk_huge_s2    <= bk_huge_s1;
	bk_base_s1    <= bus_bk_base;
	bk_base_s2    <= bk_base_s1;
	rom_512k_s1   <= rom_512k;
	rom_512k_s2   <= rom_512k_s1;
	mode_604e_s1  <= (planar_id == 8'hF7) || (planar_id == 8'hF6); // 7248-133 -> MPC604e (PVR 0x00090204, 32K/32K L1)
	mode_604e_s2  <= mode_604e_s1;
	hid1_pll_s1   <= hid1_pll_cfg;
	hid1_pll_s2   <= hid1_pll_s1;
end

// ---- Floating memory-bus value crossing (clk -> clk_bus) -------------------
logic         l2_fb_we;
logic [31:0]  l2_fb_wdata;
logic         fb_tog;
logic [31:0]  fb_wdata_hold;

always_ff @(posedge clk) begin
	if (cpu_reset) begin
		fb_tog <= 1'b0;
	end else if (l2_fb_we) begin
		fb_wdata_hold <= l2_fb_wdata;
		fb_tog        <= ~fb_tog;
	end
end

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         fb_s1, fb_s2;
logic         fb_seen;
logic         bus_fb_we;
logic [31:0]  bus_fb_wdata;

always_ff @(posedge clk_bus) begin
	if (bus_reset) begin
		fb_s1     <= 1'b0;
		fb_s2     <= 1'b0;
		fb_seen   <= 1'b0;
		bus_fb_we <= 1'b0;
	end else begin
		fb_s1     <= fb_tog;
		fb_s2     <= fb_s1;
		bus_fb_we <= (fb_s2 ^ fb_seen);
		if (fb_s2 ^ fb_seen) begin
			fb_seen      <= fb_s2;
			bus_fb_wdata <= fb_wdata_hold;
		end
	end
end

// ---- Planar 64-bit DMA 2-toggle CDC bridge (clk_bus <-> clk) ---------------
logic         bus_dma_req, bus_dma_we, bus_dma_le, bus_dma_ack, bus_dma_err;
logic [31:3]  bus_dma_addr;
logic [7:0]   bus_dma_be;
logic [63:0]  bus_dma_wdata, bus_dma_rdata;

logic         dm_cdc_busy;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         dm_req_tog;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         dm_ack_s1, dm_ack_s2;
logic         dm_ack_seen;
logic         dm_q_we, dm_q_le;
logic [31:3]  dm_q_addr;
logic [7:0]   dm_q_be;
logic [63:0]  dm_q_wdata;

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         dm_ack_tog;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         dm_req_s1, dm_req_s2;
logic         dm_req_seen;
logic         cpu_dm_pend, cpu_dm_we, cpu_dm_le;
logic [31:3]  cpu_dm_addr;
logic [7:0]   cpu_dm_be;
logic [63:0]  cpu_dm_wdata;
logic [63:0]  dm_resp_rdata;
logic         dm_resp_err;

logic         l2_dma_req, l2_dma_ack, l2_dma_err;
logic [63:0]  l2_dma_rdata;

always_ff @(posedge clk_bus) begin
	if (bus_reset) begin
		dm_cdc_busy <= 1'b0;
		dm_req_tog  <= 1'b0;
		dm_ack_s1   <= 1'b0;
		dm_ack_s2   <= 1'b0;
		dm_ack_seen <= 1'b0;
		bus_dma_ack <= 1'b0;
		bus_dma_err <= 1'b0;
	end else begin
		dm_ack_s1   <= dm_ack_tog;
		dm_ack_s2   <= dm_ack_s1;
		bus_dma_ack <= 1'b0;

		if (!dm_cdc_busy && bus_dma_req && !bus_dma_ack) begin
			dm_q_we     <= bus_dma_we;
			dm_q_le     <= bus_dma_le;
			dm_q_addr   <= bus_dma_addr;
			dm_q_be     <= bus_dma_be;
			dm_q_wdata  <= bus_dma_wdata;
			dm_req_tog  <= ~dm_req_tog;
			dm_cdc_busy <= 1'b1;
		end

		if (dm_cdc_busy && (dm_ack_s2 ^ dm_ack_seen)) begin
			dm_cdc_busy   <= 1'b0;
			dm_ack_seen   <= dm_ack_s2;
			bus_dma_rdata <= dm_resp_rdata;
			bus_dma_err   <= dm_resp_err;
			bus_dma_ack   <= 1'b1;
		end
	end
end

always_ff @(posedge clk) begin
	if (cpu_reset) begin
		dm_req_s1   <= 1'b0;
		dm_req_s2   <= 1'b0;
		dm_req_seen <= 1'b0;
		dm_ack_tog  <= 1'b0;
		cpu_dm_pend <= 1'b0;
	end else begin
		dm_req_s1 <= dm_req_tog;
		dm_req_s2 <= dm_req_s1;

		if (!cpu_dm_pend && (dm_req_s2 ^ dm_req_seen)) begin
			dm_req_seen  <= dm_req_s2;
			cpu_dm_pend  <= 1'b1;
			cpu_dm_we    <= dm_q_we;
			cpu_dm_le    <= dm_q_le;
			cpu_dm_addr  <= dm_q_addr;
			cpu_dm_be    <= dm_q_be;
			cpu_dm_wdata <= dm_q_wdata;
		end else if (cpu_dm_pend && l2_dma_ack) begin
			cpu_dm_pend   <= 1'b0;
			dm_resp_rdata <= l2_dma_rdata;
			dm_resp_err   <= l2_dma_err;
			dm_ack_tog    <= ~dm_ack_tog;
		end
	end
end

// ---- L2 DDR3 Port-C activity monitor (clk_b -> clk) for PLL pause gate -----
logic [2:0]   l2_rd_rem_b;
logic         l2_mem_act_b;

always_ff @(posedge clk_b) begin
	if (reset_mem) begin
		l2_rd_rem_b  <= 3'd0;
		l2_mem_act_b <= 1'b0;
	end else begin
		if (l2_ddr_rd && !l2_ddr_busy) begin
			l2_rd_rem_b <= l2_ddr_burstcnt[2:0];
		end else if (l2_ddr_dout_ready && (l2_rd_rem_b != 3'd0)) begin
			l2_rd_rem_b <= l2_rd_rem_b - 3'd1;
		end
		l2_mem_act_b <= l2_ddr_rd || l2_ddr_we || (l2_rd_rem_b != 3'd0);
	end
end

// ---- Live PLL C1 reconfig pause gate (in clk) ------------------------------
// Drains all in-flight CPU L2/MMIO requests, planar DMA snoops, and background
// L2 stream prefetches before asserting pll_pause_ack without deadlock.
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         pause_req_s1, pause_req_s2;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         l2_mem_act_s1, l2_mem_act_s2;
logic         pause_gate;
logic         cpu_c_inflight;
logic         dma_inflight;
logic [3:0]   quiesce_cnt;

wire          cpu_quiet_ok = USE_PPC604_V2 ? cpu_quiescent : 1'b1;
wire          block_cpu_c  = pause_gate & cpu_quiet_ok & ~cpu_c_inflight & ~l1_snoop_req;
wire          block_dma    = pause_gate & ~dma_inflight;
wire          l2_c_req     = cpu_c_req & ~block_cpu_c;
assign        l2_dma_req   = cpu_dm_pend & ~block_dma;
wire          l2_enable_g  = ~(pause_gate & cpu_quiet_ok & ~cpu_c_inflight & ~dma_inflight);
wire          l2_all_quiet = pause_gate && cpu_quiet_ok && l2_ready &&
                             !cpu_c_inflight && !dma_inflight &&
                             !l2_c_req && !l2_dma_req &&
                             !cpu_c_ack && !l2_dma_ack &&
                             !l2_io_req && !l1_snoop_req && !l2_mem_act_s2;

always_ff @(posedge clk) begin
	pause_req_s1  <= pll_pause_req;
	pause_req_s2  <= pause_req_s1;
	l2_mem_act_s1 <= l2_mem_act_b;
	l2_mem_act_s2 <= l2_mem_act_s1;
	if (cpu_reset) begin
		cpu_c_inflight <= 1'b0;
		dma_inflight   <= 1'b0;
		quiesce_cnt    <= 4'd0;
		pause_gate     <= pause_req_s2;
		pll_pause_ack  <= pause_req_s2;
	end else begin
		if (cpu_c_ack) cpu_c_inflight <= 1'b0;
		else if (~cpu_c_inflight & l2_c_req & l2_ready & ~cpu_c_ack) cpu_c_inflight <= 1'b1;

		if (l2_dma_ack) dma_inflight <= 1'b0;
		else if (~dma_inflight & l2_dma_req & l2_ready & ~l2_dma_ack) dma_inflight <= 1'b1;

		if (!pause_req_s2) begin
			pause_gate    <= 1'b0;
			pll_pause_ack <= 1'b0;
			quiesce_cnt   <= 4'd0;
		end else begin
			pause_gate <= 1'b1;
			if (!pll_pause_ack) begin
				if (l2_all_quiet) begin
					if (quiesce_cnt == 4'd15) pll_pause_ack <= 1'b1;
					else                      quiesce_cnt   <= quiesce_cnt + 4'd1;
				end else begin
					quiesce_cnt <= 4'd0;
				end
			end
		end
	end
end

// ---- PowerPC 604/604e CPU + 128 KB Write-Back L2 ---------------------------
generate
	if (USE_PPC604_V2) begin : gen_ppc604_v2
		ppc604_core #(
			.PERF    (PERF),
			.LE_MODE (LE_MODE)
		) cpu (
			.clk           (clk),
			.reset         (cpu_reset),
			.reset_pc      (reset_pc),
			.mode_604e     (mode_604e_s2),
			.hid1_pll_cfg  (hid1_pll_s2),
			.ext_irq       (cpu_ext_irq),
			.tb_tick       (cpu_tb_tick),
			.bus_mchk_err  (1'b0),
			.fetch_pause   (pause_gate),
			.cpu_quiescent (cpu_quiescent),
			.pmu_l2_hit    (l2_pmu_hit),
			.pmu_l2_miss   (l2_pmu_miss),
			.mem_req       (cpu_c_req),
			.mem_we        (cpu_c_we),
			.mem_line      (cpu_c_line),
			.mem_dcbz      (cpu_c_dcbz),
			.mem_addr      (cpu_c_addr),
			.mem_be        (cpu_c_be),
			.mem_wdata     (cpu_c_wdata),
			.mem_ack       (cpu_c_ack),
			.mem_rdata     (cpu_c_rdata),
			.snoop_req     (l1_snoop_req),
			.snoop_we      (l1_snoop_we),
			.snoop_addr    (l1_snoop_addr),
			.snoop_ack     (l1_snoop_ack),
			.trace_valid, .trace_last, .trace_pc, .trace_insn, .trace_fold(), .trace_fold_insn(),
			.trace_reg2_we(), .trace_reg2_idx(), .trace_reg2_val(), .trace_reg_we, .trace_reg_idx, .trace_reg_val,
			.trace_cr(), .trace_xer(), .trace_lr, .trace_ctr, .trace_fpscr(), .trace_msr,
			.trace_dreq, .trace_dwe, .trace_dkind(), .trace_daddr, .trace_dbe(), .trace_dwdata(),
			.perf_cnt(), .dbg_ev(), .dbg_rec()
		);
	end else begin : gen_dsppc604
		assign cpu_c_dcbz    = 1'b0;
		assign cpu_quiescent = 1'b1;
		DSPPC604 #(
			.IC_IDXW (7),
			.DC_IDXW (7),
			.PERF    (PERF),
			.LE_MODE (LE_MODE)
		) cpu (
			.clk, .reset(cpu_reset), .reset_pc,
			.ext_irq(cpu_ext_irq), .tb_tick(cpu_tb_tick),
			.mem_req(cpu_c_req), .mem_we(cpu_c_we), .mem_line(cpu_c_line), .mem_addr(cpu_c_addr), .mem_be(cpu_c_be),
			.mem_wdata(cpu_c_wdata), .mem_ack(cpu_c_ack), .mem_rdata(cpu_c_rdata),
			.snoop_req(l1_snoop_req), .snoop_we(l1_snoop_we), .snoop_addr(l1_snoop_addr), .snoop_ack(l1_snoop_ack),
			.trace_valid, .trace_last, .trace_pc, .trace_insn, .trace_fold(), .trace_fold_insn(),
			.trace_reg2_we(), .trace_reg2_idx(), .trace_reg2_val(), .trace_reg_we, .trace_reg_idx, .trace_reg_val,
			.trace_cr(), .trace_xer(), .trace_lr, .trace_ctr, .trace_fpscr(), .trace_msr,
			.trace_dreq, .trace_dwe, .trace_dkind(), .trace_daddr, .trace_dbe(), .trace_dwdata(),
			.perf_cnt(), .dbg_ev(), .dbg_rec()
		);
	end
endgenerate

IBMRS6K7248_l2cache #(
	.SETS_LOG2 (L2_SETS_LOG2)
) l2cache (
	.clk               (clk),
	.reset             (cpu_reset),
	.l2_ready          (l2_ready),
	.l2_enable         (l2_enable_g),
	.flush_all_req     (1'b0),
	.inval_all_req     (1'b0),
	.flush_all_ack     (),
	.pmu_l2_hit        (l2_pmu_hit),
	.pmu_l2_miss       (l2_pmu_miss),

	.bank_en           (bank_en_s2),
	.bank_start        (bank_start_s2),
	.bank_end          (bank_end_s2),
	.bk_dram           (bk_dram_s2),
	.bk_big            (bk_big_s2),
	.bk_huge           (bk_huge_s2),
	.bk_base           (bk_base_s2),
	.rom_512k          (rom_512k_s2),
	.fb_bus_we         (l2_fb_we),
	.fb_bus_wdata      (l2_fb_wdata),

	.c_req             (l2_c_req),
	.c_we              (cpu_c_we),
	.c_line            (cpu_c_line),
	.c_dcbz            (cpu_c_dcbz),
	.c_addr            (cpu_c_addr),
	.c_be              (cpu_c_be),
	.c_wdata           (cpu_c_wdata),
	.c_ack             (cpu_c_ack),
	.c_rdata           (cpu_c_rdata),

	.l1_snoop_req      (l1_snoop_req),
	.l1_snoop_we       (l1_snoop_we),
	.l1_snoop_addr     (l1_snoop_addr),
	.l1_snoop_ack      (l1_snoop_ack),

	.io_req            (l2_io_req),
	.io_we             (l2_io_we),
	.io_line           (l2_io_line),
	.io_addr           (l2_io_addr),
	.io_be             (l2_io_be),
	.io_wdata          (l2_io_wdata),
	.io_ack            (l2_io_ack),
	.io_rdata          (l2_io_rdata),

	.snoop_req         (1'b0),
	.snoop_we          (1'b0),
	.snoop_addr        (27'd0),
	.snoop_ack         (),

	.dma_req           (l2_dma_req),
	.dma_we            (cpu_dm_we),
	.dma_le            (cpu_dm_le),
	.dma_nosnoop       (1'b0),
	.dma_addr          (cpu_dm_addr),
	.dma_be            (cpu_dm_be),
	.dma_wdata         (cpu_dm_wdata),
	.dma_ack           (l2_dma_ack),
	.dma_rdata         (l2_dma_rdata),
	.dma_err           (l2_dma_err),

	.clk_mem           (clk_b),
	.reset_mem         (reset_mem),
	.mem_up_wr         (up_wr),
	.mem_up_addr       (up_addr),
	.mem_up_data       (up_data),
	.mem_up_busy       (up_busy),

	.mem_ddr_busy      (l2_ddr_busy),
	.mem_ddr_burstcnt  (l2_ddr_burstcnt),
	.mem_ddr_addr      (l2_ddr_addr),
	.mem_ddr_dout      (l2_ddr_dout),
	.mem_ddr_dout_ready(l2_ddr_dout_ready),
	.mem_ddr_rd        (l2_ddr_rd),
	.mem_ddr_din       (l2_ddr_din),
	.mem_ddr_be        (l2_ddr_be),
	.mem_ddr_we        (l2_ddr_we)
);

// Async L2 MMIO bypass (clk) <-> Planar Bus (clk_bus = 60 MHz) bridge
IBMRS6K7248_bus_cdc #(
	.BEW        (4),
	.BUS_HZ     (BUS_HZ),
	.TB_HZ      (TB_HZ),
	.INT_TB_NCO (1'b0)
) bus_cdc (
	.clk_cpu        (clk),
	.reset_cpu      (cpu_reset),
	.c_req          (l2_io_req),
	.c_we           (l2_io_we),
	.c_line         (l2_io_line),
	.c_addr         (l2_io_addr),
	.c_be           (l2_io_be),
	.c_wdata        (l2_io_wdata),
	.c_ack          (l2_io_ack),
	.c_rdata        (l2_io_rdata),
	.cpu_snoop_req  (),
	.cpu_snoop_we   (),
	.cpu_snoop_addr (),
	.cpu_snoop_ack  (1'b1),
	.cpu_ext_irq    (cpu_ext_irq),
	.cpu_tb_tick    (cpu_tb_tick),

	.clk_bus        (clk_bus),
	.reset_bus      (bus_reset),
	.bus_c_req      (bus_c_req),
	.bus_c_we       (bus_c_we),
	.bus_c_line     (bus_c_line),
	.bus_c_addr     (bus_c_addr),
	.bus_c_be       (bus_c_be),
	.bus_c_wdata    (bus_c_wdata),
	.bus_c_ack      (bus_c_ack),
	.bus_c_rdata    (bus_c_rdata),
	.bus_snoop_req  (1'b0),
	.bus_snoop_we   (1'b0),
	.bus_snoop_addr (27'd0),
	.bus_snoop_ack  (),
	.bus_ext_irq    (bus_ext_irq),
	.bus_tb_tick    (bus_tb_tick)
);

// S3 VRAM port (in clk_bus) and video mode registers
logic         v_req, v_we, v_ack;
logic [20:2]  v_addr;
logic [3:0]   v_be;
logic [31:0]  v_wdata, v_rdata;
logic [11:0]  h_total, h_disp, h_ss, h_sl;
logic [10:0]  v_total, v_disp, v_ss, v_cur_x, v_cur_y, v_cur_base;
logic [2:0]   v_depth;
logic [4:0]   v_sl;
logic [20:0]  v_start;
logic [11:0]  v_pitch;
logic         v_screen_on, v_cur_on, vretrace_v, disp_en_v, v_cur_x11;
logic [23:0]  v_cur_fg, v_cur_bg;
logic [7:0]   v_pix_mask, pal_vaddr;
logic [6:0]   v_pll_m;
logic [7:0]   v_pll_n;
logic [17:0]  pal_vq;
logic [151:0] v_txt;
logic [12:0]  font_vaddr;
logic [7:0]   font_vq;
logic         vb_req, vb_we, vb_line, vb_ack;
logic [31:2]  vb_addr;
logic [3:0]   vb_be;
logic [255:0] vb_wdata, vb_rdata;
logic [255:0] v_rdata_w;

IBMRS6K7248_machine #(
	.CPU_HZ    (BUS_HZ),
	.TB_HZ     (TB_HZ),
	.LE_MODE   (LE_MODE),
	.UART_FAST (UART_FAST),
	.RTC_FAST  (RTC_FAST),
	.STO_UNIT  (STO_UNIT)
) machine (
	.clk          (clk_bus),
	.reset        (bus_reset),
	.simm_cfg     (simm_cfg),
	.rom_512k     (rom_512k),
	.planar_id    (planar_id),
	.bank_en_o    (bus_bank_en),
	.bank_start_o (bus_bank_start),
	.bank_end_o   (bus_bank_end),
	.bk_dram_o    (bus_bk_dram),
	.bk_big_o     (bus_bk_big),
	.bk_huge_o    (bus_bk_huge),
	.bk_base_o    (bus_bk_base),
	.fb_we        (bus_fb_we),
	.fb_wdata     (bus_fb_wdata),
	.c_req        (bus_c_req),
	.c_we         (bus_c_we),
	.c_line       (bus_c_line),
	.c_addr       (bus_c_addr),
	.c_be         (bus_c_be),
	.c_wdata      (bus_c_wdata),
	.c_ack        (bus_c_ack),
	.c_rdata      (bus_c_rdata),
	.dma_req      (bus_dma_req),
	.dma_we       (bus_dma_we),
	.dma_le       (bus_dma_le),
	.dma_addr     (bus_dma_addr),
	.dma_be       (bus_dma_be),
	.dma_wdata    (bus_dma_wdata),
	.dma_ack      (bus_dma_ack),
	.dma_rdata    (bus_dma_rdata),
	.dma_err      (bus_dma_err),
	.sb_sel, .sb_sel_id, .sb_sel_atn, .sb_sel_done, .sb_sel_fail, .sb_bsy, .sb_req, .sb_phase, .sb_tdata,
	.sb_ack, .sb_idata, .sb_ackhold, .sb_atn, .sb_rst,
	.ext_irq(bus_ext_irq), .tb_tick(bus_tb_tick), .kbc_reset, .speaker, .aud_l(card_l), .aud_r(card_r),
	.fm_cs, .fm_we, .fm_a, .fm_wdata, .fm_rdata, .fm_vol, .joy1, .joy2, .ana1, .ana2, .midi_tx, .midi_rx,
	.fd_in, .fd_ro, .fd_blocks, .fd_mounted, .fd_req, .fd_we, .fd_lba, .fd_ack, .fd_buf_a, .fd_buf_q, .fd_buf_we, .fd_buf_d,
	.hd_present(img_present[0]), .hd_blocks(img_blocks[0]),
	.ps2_key, .ps2_mouse, .rtc_set, .rtc_time,
	.nv_m_addr, .nv_m_we, .nv_m_wdata, .nv_m_q, .nv_m_ok, .nv_wr_seq,
	.v_req, .v_we, .v_addr, .v_be, .v_wdata, .v_ack, .v_rdata,
	.clk_v(clk_b), .h_total, .h_disp, .h_ss, .h_sl, .v_total, .v_disp, .v_ss, .v_sl, .v_depth, .v_start, .v_pitch,
	.v_screen_on, .v_pix_mask, .v_pll_m, .v_pll_n, .v_cur_on, .v_cur_x, .v_cur_y, .v_cur_base, .v_cur_x11, .v_cur_fg, .v_cur_bg,
	.pal_vaddr, .pal_vq, .v_txt, .font_vaddr, .font_vq, .vretrace_v, .disp_en_v,
	.en_tx_pend, .en_tx_len, .en_tx_a, .en_tx_q, .en_tx_done, .en_rx_free, .en_rx_we, .en_rx_a, .en_rx_d,
	.en_rx_post, .en_rx_len, .en_rx_hash, .en_aprom_mac, .en_padr, .en_padr_ok, .en_dbg,
	.com1_txd, .com1_rxd, .com1_cts_n, .com1_rts_n,
	.io_ev, .io_we, .io_stub, .io_ncr, .io_addr, .io_be, .io_wdata, .io_rdata
);

// ---- SCSI targets (in clk_bus, hps_io side in clk_b) -----------------------
logic signed [15:0] cd_l, cd_r;
IBMRS6K7248_scsitgt #(.CLK_HZ(BUS_HZ)) scsi (
	.clk(clk_bus), .rst(bus_reset), .clk_h(clk_b),
	.sel(sb_sel), .sel_id(sb_sel_id), .sel_atn(sb_sel_atn), .sel_done(sb_sel_done), .sel_fail(sb_sel_fail),
	.bsy(sb_bsy), .req(sb_req), .phase(sb_phase), .tdata(sb_tdata),
	.ack(sb_ack), .idata(sb_idata), .ackhold(sb_ackhold), .atn(sb_atn), .brst(sb_rst),
	.img_present, .img_blocks, .sd_lba, .sd_blk_cnt, .sd_rd, .sd_wr, .sd_ack,
	.sd_buff_addr, .sd_buff_dout, .sd_buff_din, .sd_buff_wr,
	.cd_change, .cd_l, .cd_r, .activity(scsi_activity)
);

`ifdef IBMRS6K7248_CDAUDIO
always_ff @(posedge clk_bus) begin
	logic signed [16:0] l, r;
	l = 17'($signed(card_l)) + 17'(cd_l);
	r = 17'($signed(card_r)) + 17'(cd_r);
	aud_l <= (l[16] != l[15]) ? (l[16] ? 16'h8000 : 16'h7FFF) : l[15:0];
	aud_r <= (r[16] != r[15]) ? (r[16] ? 16'h8000 : 16'h7FFF) : r[15:0];
end
`else
assign aud_l = card_l;
assign aud_r = card_r;
wire unused_cd = &{1'b0, cd_l, cd_r};
`endif

// ---- S3 VRAM port (clk_bus -> clk_b) & video scanout (DDR_BASE 29'h0480_0000) --
assign v_rdata = v_rdata_w[31:0];

DSPPC604_memcdc vcdc (
	.clk_a(clk_bus), .reset_a(bus_reset),
	.a_req(v_req), .a_we(v_we), .a_line(1'b0), .a_addr({11'd0, v_addr}), .a_be(v_be), .a_wdata({224'd0, v_wdata}),
	.a_ack(v_ack), .a_rdata(v_rdata_w),
	.clk_b, .reset_b,
	.b_req(vb_req), .b_we(vb_we), .b_line(vb_line), .b_addr(vb_addr), .b_be(vb_be), .b_wdata(vb_wdata),
	.b_ack(vb_ack), .b_rdata(vb_rdata)
);

logic [31:0]  vb_rdata32;
assign vb_rdata = {224'd0, vb_rdata32};
IBMRS6K7248_s3video s3video (
	.clk(clk_b), .reset(reset_b),
	.c_req(vb_req), .c_we(vb_we), .c_addr(vb_addr[20:2]), .c_be(vb_be), .c_wdata(vb_wdata[31:0]),
	.c_ack(vb_ack), .c_rdata(vb_rdata32),
	.ddr_busy(va_busy), .ddr_burstcnt(va_burstcnt), .ddr_addr(va_addr), .ddr_dout(va_dout), .ddr_dout_ready(va_dout_ready),
	.ddr_rd(va_rd), .ddr_din(va_din), .ddr_be(va_be), .ddr_we(va_we),
	.h_total, .h_disp, .h_ss, .h_sl, .v_total, .v_disp, .v_ss, .v_sl, .depth(v_depth),
	.start(v_start), .pitch(v_pitch), .screen_on(v_screen_on), .pix_mask(v_pix_mask),
	.pll_m(v_pll_m), .pll_n(v_pll_n), .cur_on(v_cur_on), .cur_x(v_cur_x), .cur_y(v_cur_y), .cur_base(v_cur_base),
	.cur_x11(v_cur_x11), .cur_fg(v_cur_fg), .cur_bg(v_cur_bg),
	.pal_addr(pal_vaddr), .pal_q(pal_vq), .txt(v_txt), .font_addr(font_vaddr), .font_q(font_vq),
	.vretrace(vretrace_v), .disp_en(disp_en_v),
	.ce_pix(vid_ce), .r(vid_r), .g(vid_g), .b(vid_b), .hs(vid_hs), .vs(vid_vs), .hblank(vid_hblank), .vblank(vid_vblank)
);

// ---- PCnet HPS DDR3 mailbox & 4-port DDRAM arbiter (in clk_b) --------------
logic         nb_req, nb_we, nb_ack;
logic [12:0]  nb_addr;
logic [63:0]  nb_wdata, nb_rdata;
logic [1:0]   net_on_s;
always_ff @(posedge clk_b) net_on_s <= {net_on_s[0], net_on};
`ifndef IBMRS6K7248_LITE
IBMRS6K7248_enetbox enetbox (
	.clk(clk_b), .reset(reset_b), .ena(net_on_s[1]),
	.tx_pend(en_tx_pend), .tx_len(en_tx_len), .m_tx_a(en_tx_a), .m_tx_q(en_tx_q), .m_tx_done(en_tx_done),
	.rx_free(en_rx_free), .m_rx_we(en_rx_we), .m_rx_a(en_rx_a), .m_rx_d(en_rx_d), .m_rx_post(en_rx_post),
	.m_rx_len(en_rx_len), .m_rx_hash(en_rx_hash), .aprom_mac(en_aprom_mac), .padr(en_padr), .padr_ok(en_padr_ok),
	.dbg(en_dbg),
	.nb_req, .nb_we, .nb_addr, .nb_wdata, .nb_ack, .nb_rdata
);
`else
assign en_tx_a = '0;  assign en_tx_done = 1'b0;  assign en_rx_we = 1'b0;  assign en_rx_a = '0;  assign en_rx_d = '0;
assign en_rx_post = 1'b0;  assign en_rx_len = '0;  assign en_rx_hash = '0;  assign en_aprom_mac = '0;
assign nb_req = 1'b0;  assign nb_we = 1'b0;  assign nb_addr = '0;  assign nb_wdata = '0;
`endif

IBMRS6K7248_ddrarb ddrarb (
	.clk          (clk_b),
	.reset        (reset_mem),

	// Port A (Priority 1): S3 Vision864 scanout & VRAM
	.a_busy       (va_busy),
	.a_burstcnt   (va_burstcnt),
	.a_addr       (va_addr),
	.a_dout       (va_dout),
	.a_dout_ready (va_dout_ready),
	.a_rd         (va_rd),
	.a_din        (va_din),
	.a_be         (va_be),
	.a_we         (va_we),

	// Port B (Priority 2): PCnet HPS DDR3 mailbox
	.nb_req       (nb_req),
	.nb_we        (nb_we),
	.nb_addr      (nb_addr),
	.nb_wdata     (nb_wdata),
	.nb_ack       (nb_ack),
	.nb_rdata     (nb_rdata),

	// Port C (Priority 3): L2 cache, planar DMA & ioctl ROM loader
	.c_busy       (l2_ddr_busy),
	.c_burstcnt   (l2_ddr_burstcnt),
	.c_addr       (l2_ddr_addr),
	.c_dout       (l2_ddr_dout),
	.c_dout_ready (l2_ddr_dout_ready),
	.c_rd         (l2_ddr_rd),
	.c_din        (l2_ddr_din),
	.c_be         (l2_ddr_be),
	.c_we         (l2_ddr_we),

	// Port D (Priority 4): unused
	.d_busy       (),
	.d_burstcnt   (8'd1),
	.d_addr       (29'd0),
	.d_dout       (),
	.d_dout_ready (),
	.d_rd         (1'b0),
	.d_din        (64'd0),
	.d_be         (8'hFF),
	.d_we         (1'b0),

	// MiSTer DDRAM master port
	.ddr_busy, .ddr_burstcnt, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we
);

wire unused_sys = &{1'b0, vb_line, vb_addr[31:21], vb_wdata[255:32], v_rdata_w[255:32]};

endmodule
