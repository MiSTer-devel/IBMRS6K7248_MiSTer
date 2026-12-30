//============================================================================
//
//  IBMRS6K7248 - the machine around the CPU
//  The CPU (clk), async bus/snoop bridge, planar machine (clk_bus = 60 MHz),
//  and memory crossing (clk_b = 100 MHz), as one block:
//
//    DSPPC604 (clk) <--> IBMRS6K7248_bus_cdc <--> IBMRS6K7248_machine (clk_bus)
//                                                    |-- RAM/ROM --> DSPPC604_memcdc --> b_* (clk_b)
//                                                    +-- 53C810 ---> IBMRS6K7248_scsitgt --> sd_* (clk_b)
//
//============================================================================

module IBMRS6K7248_system
#(
	parameter int unsigned CPU_HZ = 109_090_909,
	parameter int unsigned BUS_HZ = 60_000_000,
	parameter int unsigned TB_HZ  = 16_666_667,
	parameter int unsigned PERF   = 0,            // 1: the CPU's performance counters
	parameter int unsigned LE_MODE = 1,           // 1: little-endian mode, the CPU's munging and the MPC105's swap
	parameter int unsigned UART_FAST = 0,         // 1 (the bench only): the serial ports at CLK_HZ / 16
	parameter int unsigned RTC_FAST  = 0,         // 1 (the bench only): the RTC's seconds 64 x faster
	parameter int unsigned STO_UNIT = BUS_HZ / 16000  // 53C810 selection timeout unit in clk_bus
)
(
	input  logic         clk,             // CPU clock (clk_cpu: 66.7..133.3 MHz)
	input  logic         reset,           // active-high reset in clk_cpu
	input  logic         clk_bus,         // planar bus clock (fixed 60.0 MHz)
	input  logic         reset_bus,       // active-high reset in clk_bus
	input  logic         pll_pause_req,   // live PLL C1 reconfig pause request (async, 2-FF synced)
	output logic         pll_pause_ack,   // CPU bus-quiescent acknowledge (in clk_cpu)
	input  logic [31:0]  reset_pc,
	input  logic [8:0]   simm_cfg,        // SIMM pairs (in clk_bus)
	input  logic [4:0]   rom_at,          // ROM offset (in clk_bus)
	input  logic         rom_512k,        // 512 KB ROM flag (in clk_bus)
	input  logic [7:0]   planar_id,       // planar ID at port 0852 (in clk_bus)

	// memory, in the memory's clock (clk_b = 100 MHz), by SDRAM offset
	input  logic         clk_b,
	input  logic         reset_b,
	output logic         b_req,
	output logic         b_we,
	output logic         b_line,
	output logic [31:2]  b_addr,
	output logic [3:0]   b_be,
	output logic [255:0] b_wdata,
	input  logic         b_ack,
	input  logic [255:0] b_rdata,

	// keyboard/mouse (synced inside machine), RTC set pulse (in clk_bus), speaker, audio (in clk_bus)
	input  logic [10:0]  ps2_key,
	input  logic [24:0]  ps2_mouse,
	input  logic         rtc_set,
	input  logic [55:0]  rtc_time,
	// RTC maintenance port (IBMRS6K7248_nvsave), in clk_bus
	input  logic [12:0]  nv_m_addr,
	input  logic         nv_m_we,
	input  logic [7:0]   nv_m_wdata,
	output logic [7:0]   nv_m_q,
	output logic         nv_m_ok,
	output logic [7:0]   nv_wr_seq,
	output logic         speaker,
	output logic [15:0]  aud_l,           // CS4232 codec and Sound Blaster, signed, in clk_bus
	output logic [15:0]  aud_r,
	// FM synth ports, joystick, MIDI (in clk_bus)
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
	// floppy image (IBMRS6K7248_fdimg), in clk_bus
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

	// COM1, 1 when idle; asynchronous in
	output logic         com1_txd,
	input  logic         com1_rxd,
	input  logic         com1_cts_n,
	output logic         com1_rts_n,

	// S3 VRAM in DDR3 (DDRAM port) and video scanout, in clk_b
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

	// device accesses (in clk_bus)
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

// CPU-side bus/snoop/irq/tb signals (in clk)
logic         c_req, c_we, c_line, c_ack;
logic [31:2]  c_addr;
logic [3:0]   c_be;
logic [255:0] c_wdata, c_rdata;
logic         cpu_ext_irq, cpu_tb_tick;
logic         cpu_snoop_req, cpu_snoop_we, cpu_snoop_ack;
logic [31:5]  cpu_snoop_addr;

// Bus-side CPU/snoop/irq/tb signals (in clk_bus)
logic         bus_c_req, bus_c_we, bus_c_line, bus_c_ack;
logic [31:2]  bus_c_addr;
logic [3:0]   bus_c_be;
logic [255:0] bus_c_wdata, bus_c_rdata;
logic         bus_ext_irq, bus_tb_tick;
logic         bus_snoop_req, bus_snoop_we, bus_snoop_ack;
logic [31:5]  bus_snoop_addr;

// Planar memory port (in clk_bus -> DSPPC604_memcdc -> clk_b)
logic         m_req, m_we, m_line, m_ack;
logic [31:2]  m_addr;
logic [3:0]   m_be;
logic [255:0] m_wdata, m_rdata;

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

// ---- Live PLL C1 reconfig pause gate (in clk) ------------------------------
// Drains any in-flight CPU bus request and DMA snoop before asserting
// pll_pause_ack without cross-channel deadlock:
//   - snoop_inflight allows snoop-triggered dirty L1D writebacks (c_req)
//   - c_inflight allows arriving DMA snoops to break bus dm_hold stalls
//   - cpu_snoop_ack passes ungated to bus_cdc
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic         pause_req_s1, pause_req_s2;
logic         pause_gate;
logic         c_inflight;
logic         snoop_inflight;

wire          block_c           = pause_gate & ~snoop_inflight;
wire          block_snoop       = pause_gate & ~c_inflight & ~snoop_inflight;
wire          cdc_c_req         = c_req & ~block_c;
wire          cpu_snoop_req_g   = cpu_snoop_req & ~block_snoop;

always_ff @(posedge clk) begin
	pause_req_s1 <= pll_pause_req;
	pause_req_s2 <= pause_req_s1;
	if (cpu_reset) begin
		c_inflight     <= 1'b0;
		snoop_inflight <= 1'b0;
		pause_gate     <= pause_req_s2;
		pll_pause_ack  <= pause_req_s2;
	end else begin
		if (c_ack) c_inflight <= 1'b0;
		else if (~c_inflight & cdc_c_req & ~c_ack) c_inflight <= 1'b1;

		if (cpu_snoop_ack) snoop_inflight <= 1'b0;
		else if (~snoop_inflight & cpu_snoop_req_g) snoop_inflight <= 1'b1;

		if (!pause_req_s2) begin
			pause_gate    <= 1'b0;
			pll_pause_ack <= 1'b0;
		end else begin
			pause_gate <= 1'b1;
			if (pause_gate && !c_inflight && !snoop_inflight &&
			    !c_ack && !cpu_snoop_ack && !cdc_c_req && !cpu_snoop_req_g) begin
				pll_pause_ack <= 1'b1;
			end
		end
	end
end

DSPPC604 #(.PERF(PERF), .LE_MODE(LE_MODE)) cpu (
	.clk, .reset(cpu_reset), .reset_pc,
	.ext_irq(cpu_ext_irq), .tb_tick(cpu_tb_tick),
	.mem_req(c_req), .mem_we(c_we), .mem_line(c_line), .mem_addr(c_addr), .mem_be(c_be),
	.mem_wdata(c_wdata), .mem_ack(c_ack), .mem_rdata(c_rdata),
	.snoop_req(cpu_snoop_req_g), .snoop_we(cpu_snoop_we), .snoop_addr(cpu_snoop_addr), .snoop_ack(cpu_snoop_ack),
	.trace_valid, .trace_last, .trace_pc, .trace_insn, .trace_fold(), .trace_fold_insn(),
	.trace_reg2_we(), .trace_reg2_idx(), .trace_reg2_val(), .trace_reg_we, .trace_reg_idx, .trace_reg_val,
	.trace_cr(), .trace_xer(), .trace_lr, .trace_ctr, .trace_fpscr(), .trace_msr,
	.trace_dreq, .trace_dwe, .trace_dkind(), .trace_daddr, .trace_dbe(), .trace_dwdata(),
	.perf_cnt(), .dbg_ev(), .dbg_rec()
);

// Async CPU (clk) <-> Planar Bus (clk_bus = 60 MHz) bridge
IBMRS6K7248_bus_cdc #(
	.BEW        (4),
	.BUS_HZ     (BUS_HZ),
	.TB_HZ      (TB_HZ),
	.INT_TB_NCO (1'b0)
) bus_cdc (
	.clk_cpu        (clk),
	.reset_cpu      (cpu_reset),
	.c_req          (cdc_c_req),
	.c_we           (c_we),
	.c_line         (c_line),
	.c_addr         (c_addr),
	.c_be           (c_be),
	.c_wdata        (c_wdata),
	.c_ack          (c_ack),
	.c_rdata        (c_rdata),
	.cpu_snoop_req  (cpu_snoop_req),
	.cpu_snoop_we   (cpu_snoop_we),
	.cpu_snoop_addr (cpu_snoop_addr),
	.cpu_snoop_ack  (cpu_snoop_ack),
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
	.bus_snoop_req  (bus_snoop_req),
	.bus_snoop_we   (bus_snoop_we),
	.bus_snoop_addr (bus_snoop_addr),
	.bus_snoop_ack  (bus_snoop_ack),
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
	.clk(clk_bus), .reset(bus_reset), .simm_cfg, .rom_at, .rom_512k, .planar_id,
	.c_req(bus_c_req), .c_we(bus_c_we), .c_line(bus_c_line), .c_addr(bus_c_addr),
	.c_be(bus_c_be), .c_wdata(bus_c_wdata), .c_ack(bus_c_ack), .c_rdata(bus_c_rdata),
	.m_req, .m_we, .m_line, .m_addr, .m_be, .m_wdata, .m_ack, .m_rdata,
	.snoop_req(bus_snoop_req), .snoop_we(bus_snoop_we), .snoop_addr(bus_snoop_addr), .snoop_ack(bus_snoop_ack),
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

// ---- S3 VRAM port (clk_bus -> clk_b) & video scanout -----------------------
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

DSPPC604_memcdc cdc (
	.clk_a(clk_bus), .reset_a(bus_reset),
	.a_req(m_req), .a_we(m_we), .a_line(m_line), .a_addr(m_addr), .a_be(m_be), .a_wdata(m_wdata),
	.a_ack(m_ack), .a_rdata(m_rdata),
	.clk_b, .reset_b,
	.b_req, .b_we, .b_line, .b_addr, .b_be, .b_wdata, .b_ack, .b_rdata
);

// ---- PCnet HPS DDR3 mailbox & DDRAM arbiter (in clk_b) ---------------------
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
	.clk(clk_b), .reset(reset_b),
	.a_busy(va_busy), .a_burstcnt(va_burstcnt), .a_addr(va_addr), .a_dout(va_dout), .a_dout_ready(va_dout_ready),
	.a_rd(va_rd), .a_din(va_din), .a_be(va_be), .a_we(va_we),
	.nb_req, .nb_we, .nb_addr, .nb_wdata, .nb_ack, .nb_rdata,
	.ddr_busy, .ddr_burstcnt, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we
);

endmodule
