//============================================================================
//
//  IBMRS6K7248 - Phase 2 L2 Cache & 4-Port HPS DDR3 Arbiter Torture Wrapper
//
//  Combines IBMRS6K7248_l2cache + IBMRS6K7248_ddrarb with built-in Avalon-MM
//  f2h_sdram1 protocol & MiSTer ascal-exclusion assertions (0x2000_0000..
//  0x207F_FFFF = 29'h0400_0000..29'h040F_FFFF forbidden).
//
//============================================================================

`default_nettype none

module l2_ddr3_tb
#(
	parameter int SETS_LOG2 = 10
)
(
	// Asynchronous CPU clock domain (66.7..133.3 MHz)
	input  logic         clk_cpu,
	input  logic         reset_cpu,
	output logic         l2_ready,
	input  logic         l2_enable,
	input  logic         flush_all_req,
	input  logic         inval_all_req,
	output logic         flush_all_ack,
	output logic         pmu_l2_hit,
	output logic         pmu_l2_miss,

	// Decoded MPC105 8-bank configuration
	input  logic [7:0]   bank_en,
	input  logic [79:0]  bank_start,
	input  logic [79:0]  bank_end,
	input  logic [7:0]   bk_dram,
	input  logic [7:0]   bk_big,
	input  logic [7:0]   bk_huge,
	input  logic [63:0]  bk_base,
	input  logic         rom_512k,
	output logic         fb_bus_we,
	output logic [31:0]  fb_bus_wdata,

	// Upstream CPU / L1 request port (clk_cpu)
	input  logic         c_req,
	input  logic         c_we,
	input  logic         c_line,
	input  logic         c_dcbz,
	input  logic [31:2]  c_addr,
	input  logic [3:0]   c_be,
	input  logic [255:0] c_wdata,
	output logic         c_ack,
	output logic [255:0] c_rdata,

	// Upstream L1I / L1D snoop port (clk_cpu)
	output logic         l1_snoop_req,
	output logic         l1_snoop_we,
	output logic [31:5]  l1_snoop_addr,
	input  logic         l1_snoop_ack,

	// Downstream MMIO / non-RAM bypass port (clk_cpu)
	output logic         io_req,
	output logic         io_we,
	output logic         io_line,
	output logic [31:2]  io_addr,
	output logic [3:0]   io_be,
	output logic [255:0] io_wdata,
	input  logic         io_ack,
	input  logic [255:0] io_rdata,

	// Planar DMA snoop slave port (clk_cpu)
	input  logic         snoop_req,
	input  logic         snoop_we,
	input  logic [31:5]  snoop_addr,
	output logic         snoop_ack,

	// Planar 64-bit DMA port (clk_cpu)
	input  logic         dma_req,
	input  logic         dma_we,
	input  logic         dma_le,
	input  logic         dma_nosnoop,
	input  logic [31:3]  dma_addr,
	input  logic [7:0]   dma_be,
	input  logic [63:0]  dma_wdata,
	output logic         dma_ack,
	output logic [63:0]  dma_rdata,
	output logic         dma_err,

	// 100 MHz DDR3 memory clock domain
	input  logic         clk_mem,
	input  logic         reset_mem,

	// ioctl ROM byte uploader (clk_mem)
	input  logic         mem_up_wr,
	input  logic [26:0]  mem_up_addr,
	input  logic [7:0]   mem_up_data,
	output logic         mem_up_busy,

	// Port A (Priority 1): S3 Vision864 scanout & VRAM master stimulus (clk_mem)
	output logic         a_busy,
	input  logic [7:0]   a_burstcnt,
	input  logic [28:0]  a_addr,
	output logic [63:0]  a_dout,
	output logic         a_dout_ready,
	input  logic         a_rd,
	input  logic [63:0]  a_din,
	input  logic [7:0]   a_be,
	input  logic         a_we,

	// Port B (Priority 2): PCnet Ethernet mailbox stimulus (clk_mem)
	input  logic         nb_req,
	input  logic         nb_we,
	input  logic [12:0]  nb_addr,
	input  logic [63:0]  nb_wdata,
	output logic         nb_ack,
	output logic [63:0]  nb_rdata,

	// Port D (Priority 4): auxiliary port stimulus (clk_mem)
	output logic         d_busy,
	input  logic [7:0]   d_burstcnt,
	input  logic [28:0]  d_addr,
	output logic [63:0]  d_dout,
	output logic         d_dout_ready,
	input  logic         d_rd,
	input  logic [63:0]  d_din,
	input  logic [7:0]   d_be,
	input  logic         d_we,

	// External HPS DDR3 Avalon-MM slave BFM (clk_mem)
	input  logic         ddr_busy,
	output logic [7:0]   ddr_burstcnt,
	output logic [28:0]  ddr_addr,
	input  logic [63:0]  ddr_dout,
	input  logic         ddr_dout_ready,
	output logic         ddr_rd,
	output logic [63:0]  ddr_din,
	output logic [7:0]   ddr_be,
	output logic         ddr_we
);

logic        l2_ddr_busy;
logic [7:0]  l2_ddr_burstcnt;
logic [28:0] l2_ddr_addr;
logic [63:0] l2_ddr_dout;
logic        l2_ddr_dout_ready;
logic        l2_ddr_rd;
logic [63:0] l2_ddr_din;
logic [7:0]  l2_ddr_be;
logic        l2_ddr_we;

IBMRS6K7248_l2cache #(
	.SETS_LOG2      (SETS_LOG2),
	.RAM_DDR_BASE   (29'h0600_0000),
	.ROM_DDR_BASE   (29'h0488_0000),
	.DMA_PCI_WINDOW (1'b1)
) u_l2 (
	.clk                (clk_cpu),
	.reset              (reset_cpu),
	.l2_ready           (l2_ready),
	.l2_enable          (l2_enable),
	.flush_all_req      (flush_all_req),
	.inval_all_req      (inval_all_req),
	.flush_all_ack      (flush_all_ack),
	.pmu_l2_hit         (pmu_l2_hit),
	.pmu_l2_miss        (pmu_l2_miss),
	.bank_en            (bank_en),
	.bank_start         (bank_start),
	.bank_end           (bank_end),
	.bk_dram            (bk_dram),
	.bk_big             (bk_big),
	.bk_huge            (bk_huge),
	.bk_base            (bk_base),
	.rom_512k           (rom_512k),
	.fb_bus_we          (fb_bus_we),
	.fb_bus_wdata       (fb_bus_wdata),
	.c_req              (c_req),
	.c_we               (c_we),
	.c_line             (c_line),
	.c_dcbz             (c_dcbz),
	.c_addr             (c_addr),
	.c_be               (c_be),
	.c_wdata            (c_wdata),
	.c_ack              (c_ack),
	.c_rdata            (c_rdata),
	.l1_snoop_req       (l1_snoop_req),
	.l1_snoop_we        (l1_snoop_we),
	.l1_snoop_addr      (l1_snoop_addr),
	.l1_snoop_ack       (l1_snoop_ack),
	.io_req             (io_req),
	.io_we              (io_we),
	.io_line            (io_line),
	.io_addr            (io_addr),
	.io_be              (io_be),
	.io_wdata           (io_wdata),
	.io_ack             (io_ack),
	.io_rdata           (io_rdata),
	.snoop_req          (snoop_req),
	.snoop_we           (snoop_we),
	.snoop_addr         (snoop_addr),
	.snoop_ack          (snoop_ack),
	.dma_req            (dma_req),
	.dma_we             (dma_we),
	.dma_le             (dma_le),
	.dma_nosnoop        (dma_nosnoop),
	.dma_addr           (dma_addr),
	.dma_be             (dma_be),
	.dma_wdata          (dma_wdata),
	.dma_ack            (dma_ack),
	.dma_rdata          (dma_rdata),
	.dma_err            (dma_err),
	.clk_mem            (clk_mem),
	.reset_mem          (reset_mem),
	.mem_up_wr          (mem_up_wr),
	.mem_up_addr        (mem_up_addr),
	.mem_up_data        (mem_up_data),
	.mem_up_busy        (mem_up_busy),
	.mem_ddr_busy       (l2_ddr_busy),
	.mem_ddr_burstcnt   (l2_ddr_burstcnt),
	.mem_ddr_addr       (l2_ddr_addr),
	.mem_ddr_dout       (l2_ddr_dout),
	.mem_ddr_dout_ready (l2_ddr_dout_ready),
	.mem_ddr_rd         (l2_ddr_rd),
	.mem_ddr_din        (l2_ddr_din),
	.mem_ddr_be         (l2_ddr_be),
	.mem_ddr_we         (l2_ddr_we)
);

IBMRS6K7248_ddrarb #(
	.MBOX (29'h03FE_0000)
) u_arb (
	.clk            (clk_mem),
	.reset          (reset_mem),
	.a_busy         (a_busy),
	.a_burstcnt     (a_burstcnt),
	.a_addr         (a_addr),
	.a_dout         (a_dout),
	.a_dout_ready   (a_dout_ready),
	.a_rd           (a_rd),
	.a_din          (a_din),
	.a_be           (a_be),
	.a_we           (a_we),
	.nb_req         (nb_req),
	.nb_we          (nb_we),
	.nb_addr        (nb_addr),
	.nb_wdata       (nb_wdata),
	.nb_ack         (nb_ack),
	.nb_rdata       (nb_rdata),
	.c_busy         (l2_ddr_busy),
	.c_burstcnt     (l2_ddr_burstcnt),
	.c_addr         (l2_ddr_addr),
	.c_dout         (l2_ddr_dout),
	.c_dout_ready   (l2_ddr_dout_ready),
	.c_rd           (l2_ddr_rd),
	.c_din          (l2_ddr_din),
	.c_be           (l2_ddr_be),
	.c_we           (l2_ddr_we),
	.d_busy         (d_busy),
	.d_burstcnt     (d_burstcnt),
	.d_addr         (d_addr),
	.d_dout         (d_dout),
	.d_dout_ready   (d_dout_ready),
	.d_rd           (d_rd),
	.d_din          (d_din),
	.d_be           (d_be),
	.d_we           (d_we),
	.ddr_busy       (ddr_busy),
	.ddr_burstcnt   (ddr_burstcnt),
	.ddr_addr       (ddr_addr),
	.ddr_dout       (ddr_dout),
	.ddr_dout_ready (ddr_dout_ready),
	.ddr_rd         (ddr_rd),
	.ddr_din        (ddr_din),
	.ddr_be         (ddr_be),
	.ddr_we         (ddr_we)
);

`ifdef USE_QNEXT_BFMS
qnext_f2h_sdram_guard #(
	.ADDR_WIDTH        (29),
	.BURST_WIDTH       (8),
	.BYTE_SHIFT        (3),
	.ALLOW_RESET_ABORT (1'b0)
) u_f2h_guard (
	.clk            (clk_mem),
	.reset          (reset_mem),
	.ddram_busy     (ddr_busy),
	.ddram_rd       (ddr_rd),
	.ddram_we       (ddr_we),
	.ddram_addr     (ddr_addr),
	.ddram_burstcnt (ddr_burstcnt),
	.ddram_din      (ddr_din),
	.ddram_be       (ddr_be)
);
`endif

// Built-in Avalon-MM waitrequest stability, 64 MB boundary, and ascal exclusion checks
logic        prev_busy;
logic        prev_rd;
logic        prev_we;
logic [28:0] prev_addr;
logic [7:0]  prev_burst;

initial begin
	prev_busy  = 1'b0;
	prev_rd    = 1'b0;
	prev_we    = 1'b0;
	prev_addr  = 29'd0;
	prev_burst = 8'd0;
end

always @(posedge clk_mem) begin
	if (prev_busy && prev_rd && !ddr_rd) begin
		$fatal(1, "Avalon-MM violation: ddr_rd dropped while ddr_busy==1 (addr=%h)", prev_addr);
	end
	if (prev_busy && prev_we && !ddr_we) begin
		$fatal(1, "Avalon-MM violation: ddr_we dropped while ddr_busy==1 (addr=%h)", prev_addr);
	end
	if (prev_busy && (prev_rd || prev_we) && ((ddr_addr != prev_addr) || (ddr_burstcnt != prev_burst))) begin
		$fatal(1, "Avalon-MM violation: ddr_addr/burstcnt mutated while ddr_busy==1");
	end
	if (ddr_rd && ddr_we) begin
		$fatal(1, "Avalon-MM violation: simultaneous ddr_rd and ddr_we");
	end
	if ((ddr_rd || ddr_we) && (ddr_burstcnt != 8'd0)) begin
		logic [29:0] st_w;
		logic [29:0] ed_w;
		st_w = {1'b0, ddr_addr};
		ed_w = {1'b0, ddr_addr} + {22'd0, ddr_burstcnt} - 30'd1;
		if (st_w[29:23] != ed_w[29:23]) begin
			$fatal(1, "Avalon-MM violation: burst crosses 64 MB boundary (addr=%h burst=%0d)", ddr_addr, ddr_burstcnt);
		end
		// MiSTer sys_top ascal framebuffer exclusion: 0x2000_0000..0x207F_FFFF = 29'h0400_0000..29'h040F_FFFF
		if ((ed_w >= 30'h0400_0000) && (st_w <= 30'h040F_FFFF)) begin
			$fatal(1, "DDR3 map violation: core transaction collided with ascal 0x2000_0000..0x207F_FFFF (addr=%h)", ddr_addr);
		end
	end
	prev_busy  <= ddr_busy;
	prev_rd    <= ddr_rd;
	prev_we    <= ddr_we;
	prev_addr  <= ddr_addr;
	prev_burst <= ddr_burstcnt;
end

endmodule

`default_nettype wire
