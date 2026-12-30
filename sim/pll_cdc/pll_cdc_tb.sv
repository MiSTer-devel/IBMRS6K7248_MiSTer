//============================================================================
//
//  Standalone testbench wrapper for:
//    1) IBMRS6K7248_pll_ctrl connected to real sys/pll_cfg/pll_cfg.v and a
//       Cyclone V fPLL DPRIO register slave model
//    2) IBMRS6K7248_bus_cdc (both external-tick and internal-NCO modes)
//
//============================================================================
`default_nettype none

// Behavioral models of Cyclone V primitives instantiated by sys/pll_cfg/altera_pll_reconfig_core.v
module altera_std_synchronizer #(
	parameter int depth = 3
) (
	input  wire clk,
	input  wire reset_n,
	input  wire din,
	output wire dout
);
	reg [depth-1:0] pipe;
	always @(posedge clk or negedge reset_n) begin
		if (!reset_n) pipe <= {depth{1'b0}};
		else          pipe <= {pipe[depth-2:0], din};
	end
	assign dout = pipe[depth-1];
endmodule

/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSEDSIGNAL */
module cyclonev_lcell_comb #(
	parameter [63:0] lut_mask   = 64'hAAAAAAAAAAAAAAAA,
	parameter        dont_touch = "on"
) (
	input  wire dataa,
	input  wire datab,
	input  wire datac,
	input  wire datad,
	input  wire datae,
	input  wire dataf,
	output wire combout
);
	// Match altera_pll_reconfig_core's exact LUT masks for fpll_1, dprio_read, and cnt_sel[4:0]
	wire [5:0] idx = {dataf, datae, datad, datac, datab, dataa};
	assign combout = lut_mask[idx];
endmodule

// Unused generate-branch stubs referenced by defparam in altera_pll_reconfig_core.v
module stratixv_lcell_comb #(parameter [63:0] lut_mask = 64'd0, parameter dont_touch = "on")
	(input wire dataa, datab, datac, datad, datae, dataf, output wire combout);
	assign combout = 1'b0;
endmodule
module arriav_lcell_comb #(parameter [63:0] lut_mask = 64'd0, parameter dont_touch = "on")
	(input wire dataa, datab, datac, datad, datae, dataf, output wire combout);
	assign combout = 1'b0;
endmodule
module arriavgz_lcell_comb #(parameter [63:0] lut_mask = 64'd0, parameter dont_touch = "on")
	(input wire dataa, datab, datac, datad, datae, dataf, output wire combout);
	assign combout = 1'b0;
endmodule
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on UNUSEDPARAM */

module pll_cdc_tb (
	// ---- PLL controller + real pll_cfg domain (50 MHz mgmt_clk) -------------
	input  logic         mgmt_clk,
	input  logic         mgmt_reset,
	input  logic         pll_locked_in,
	input  logic [2:0]   speed_sel,
	output logic         pause_req,
	input  logic         pause_ack,
	output logic         pll_busy,
	output logic [4:0]   active_div,
	output logic [3:0]   hid1_pll_cfg,

	// Observability of Avalon-MM & fPLL DPRIO registers
	output logic         mgmt_waitrequest,
	output logic         mgmt_read,
	output logic         mgmt_write,
	output logic [5:0]   mgmt_address,
	output logic [31:0]  mgmt_writedata,
	output logic [15:0]  dprio_c0,
	output logic [15:0]  dprio_c1,
	output logic [15:0]  dprio_c2,
	output logic [15:0]  dprio_m,
	output logic [15:0]  dprio_n,
	output logic [15:0]  dprio_bypass_0_3,
	output logic [15:0]  dprio_odd_0_3,
	output logic [31:0]  dprio_write_count,
	output logic         dprio_init_seen,

	// ---- Bus CDC bridge domain (clk_cpu <-> clk_bus) ------------------------
	input  logic         clk_cpu,
	input  logic         reset_cpu,
	input  logic         clk_bus,
	input  logic         reset_bus,

	input  logic         c_req,
	input  logic         c_we,
	input  logic         c_line,
	input  logic [31:2]  c_addr,
	input  logic [3:0]   c_be,
	input  logic [255:0] c_wdata,
	output logic         c_ack,
	output logic [255:0] c_rdata,

	output logic         cpu_snoop_req,
	output logic         cpu_snoop_we,
	output logic [31:5]  cpu_snoop_addr,
	input  logic         cpu_snoop_ack,

	output logic         cpu_ext_irq,
	output logic         cpu_tb_tick,
	output logic         cpu_tb_tick_nco,

	output logic         bus_c_req,
	output logic         bus_c_we,
	output logic         bus_c_line,
	output logic [31:2]  bus_c_addr,
	output logic [3:0]   bus_c_be,
	output logic [255:0] bus_c_wdata,
	input  logic         bus_c_ack,
	input  logic [255:0] bus_c_rdata,

	input  logic         bus_snoop_req,
	input  logic         bus_snoop_we,
	input  logic [31:5]  bus_snoop_addr,
	output logic         bus_snoop_ack,

	input  logic         bus_ext_irq,
	input  logic         bus_tb_tick
);

	// ---- 1. IBMRS6K7248_pll_ctrl + real sys/pll_cfg/pll_cfg.v ---------------
	wire [63:0] reconfig_to_pll;
	wire [63:0] reconfig_from_pll;
	wire [31:0] mgmt_readdata_unused;

	IBMRS6K7248_pll_ctrl #(
		.INIT_DIV    (11),
		.LOCK_SETTLE (8)
	) u_pll_ctrl (
		.mgmt_clk         (mgmt_clk),
		.mgmt_reset       (mgmt_reset),
		.pll_locked       (pll_locked_in),
		.speed_sel        (speed_sel),
		.pause_req        (pause_req),
		.pause_ack        (pause_ack),
		.busy             (pll_busy),
		.active_div       (active_div),
		.hid1_pll_cfg     (hid1_pll_cfg),
		.mgmt_waitrequest (mgmt_waitrequest),
		.mgmt_read        (mgmt_read),
		.mgmt_write       (mgmt_write),
		.mgmt_address     (mgmt_address),
		.mgmt_writedata   (mgmt_writedata)
	);

	pll_cfg u_pll_cfg (
		.mgmt_clk          (mgmt_clk),
		.mgmt_reset        (mgmt_reset),
		.mgmt_waitrequest  (mgmt_waitrequest),
		.mgmt_read         (mgmt_read),
		.mgmt_readdata     (mgmt_readdata_unused),
		.mgmt_write        (mgmt_write),
		.mgmt_address      (mgmt_address),
		.mgmt_writedata    (mgmt_writedata),
		.reconfig_to_pll   (reconfig_to_pll),
		.reconfig_from_pll (reconfig_from_pll)
	);

	// Cyclone V fPLL DPRIO slave model (2-cycle read latency matching altera_pll_reconfig_core)
	wire        dprio_clk       = reconfig_to_pll[0];
	wire        dprio_write     = reconfig_to_pll[2];
	wire        dprio_read      = reconfig_to_pll[3];
	wire [5:0]  dprio_addr      = reconfig_to_pll[9:4];
	wire [15:0] dprio_wdata     = reconfig_to_pll[25:10];
	wire        dprio_mdio_dis  = reconfig_to_pll[29];

	logic [15:0] dprio_mem [0:63];
	logic [15:0] dprio_rd_s1, dprio_rd_s2;

	always_ff @(posedge dprio_clk) begin
		if (mgmt_reset) begin
			for (int k = 0; k < 64; k++) dprio_mem[k] <= 16'h0000;
			// Initial 1200 MHz VCO configuration matching rtl/pll/pll_0002.v:
			//   C0 = 20 (hi=10, lo=10, bypass=0, odd=0) at 5'h00
			//   C1 = 11 (hi=6,  lo=5,  bypass=0, odd=1) at 5'h01
			//   C2 = 12 (hi=6,  lo=6,  bypass=0, odd=0) at 5'h02
			//   M  = 24 (hi=12, lo=12, bypass=0, odd=0) at 5'h12
			//   N  = 1  (hi=0,  lo=0,  bypass=1, odd=0) at 5'h13
			//   5'h15 bypass bits: [5]=N(1), [4]=M(0), [3]=C0(0), [2]=C1(0), [1]=C2(0), [0]=C3(1)
			//   5'h17 odd bits:    [5]=N(0), [4]=M(0), [3]=C0(0), [2]=C1(1), [1]=C2(0), [0]=C3(0)
			dprio_mem[6'h00] <= {8'd10, 8'd10};
			dprio_mem[6'h01] <= {8'd6,  8'd5};
			dprio_mem[6'h02] <= {8'd6,  8'd6};
			dprio_mem[6'h12] <= {8'd12, 8'd12};
			dprio_mem[6'h13] <= {8'd0,  8'd0};
			dprio_mem[6'h15] <= 16'hA521; // upper sentinel bits 0xA500 + N=1, C3=1
			dprio_mem[6'h17] <= 16'h5A04; // upper sentinel bits 0x5A00 + C1_odd=1
			dprio_rd_s1       <= 16'h0000;
			dprio_rd_s2       <= 16'h0000;
			dprio_write_count <= 32'd0;
			dprio_init_seen   <= 1'b0;
		end else begin
			if (!dprio_mdio_dis) dprio_init_seen <= 1'b1;

			// Ignore fpll_dprio_init's 64-cycle zero-clear while mdio_dis == 1 (hardware DPRIO shift-load)
			if (!dprio_mdio_dis && dprio_write) begin
				dprio_mem[dprio_addr] <= dprio_wdata;
				dprio_write_count     <= dprio_write_count + 32'd1;
			end

			if (dprio_read) dprio_rd_s1 <= dprio_mem[dprio_addr];
			dprio_rd_s2 <= dprio_rd_s1;
		end
	end

	assign reconfig_from_pll = {46'd0, 1'b1, pll_locked_in, dprio_rd_s2};

	assign dprio_c0         = dprio_mem[6'h00];
	assign dprio_c1         = dprio_mem[6'h01];
	assign dprio_c2         = dprio_mem[6'h02];
	assign dprio_m          = dprio_mem[6'h12];
	assign dprio_n          = dprio_mem[6'h13];
	assign dprio_bypass_0_3 = dprio_mem[6'h15];
	assign dprio_odd_0_3    = dprio_mem[6'h17];

	// ---- 2. IBMRS6K7248_bus_cdc (external tb_tick mode) ---------------------
	IBMRS6K7248_bus_cdc #(
		.BEW        (4),
		.BUS_HZ     (60_000_000),
		.TB_HZ      (16_666_667),
		.INT_TB_NCO (1'b0)
	) u_bus_cdc (
		.clk_cpu        (clk_cpu),
		.reset_cpu      (reset_cpu),
		.c_req          (c_req),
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
		.reset_bus      (reset_bus),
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

	// ---- 3. IBMRS6K7248_bus_cdc (internal 16.666667 MHz NCO mode) -----------
	/* verilator lint_off PINCONNECTEMPTY */
	IBMRS6K7248_bus_cdc #(
		.BEW        (4),
		.BUS_HZ     (60_000_000),
		.TB_HZ      (16_666_667),
		.INT_TB_NCO (1'b1)
	) u_bus_cdc_nco (
		.clk_cpu        (clk_cpu),
		.reset_cpu      (reset_cpu),
		.c_req          (1'b0),
		.c_we           (1'b0),
		.c_line         (1'b0),
		.c_addr         (30'd0),
		.c_be           (4'd0),
		.c_wdata        (256'd0),
		.c_ack          (),
		.c_rdata        (),
		.cpu_snoop_req  (),
		.cpu_snoop_we   (),
		.cpu_snoop_addr (),
		.cpu_snoop_ack  (1'b0),
		.cpu_ext_irq    (),
		.cpu_tb_tick    (cpu_tb_tick_nco),
		.clk_bus        (clk_bus),
		.reset_bus      (reset_bus),
		.bus_c_req      (),
		.bus_c_we       (),
		.bus_c_line     (),
		.bus_c_addr     (),
		.bus_c_be       (),
		.bus_c_wdata    (),
		.bus_c_ack      (1'b0),
		.bus_c_rdata    (256'd0),
		.bus_snoop_req  (1'b0),
		.bus_snoop_we   (1'b0),
		.bus_snoop_addr (27'd0),
		.bus_snoop_ack  (),
		.bus_ext_irq    (1'b0),
		.bus_tb_tick    (1'b0)
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire _unused_tb = &{1'b0, mgmt_readdata_unused, reconfig_to_pll[63:30], reconfig_to_pll[28:26], reconfig_to_pll[1]};

endmodule

`default_nettype wire
