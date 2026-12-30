//============================================================================
//
//  IBMRS6K7248 - Asynchronous CPU <-> Planar Bus CDC Bridge
//
//  Bridges clk_cpu (66.7..133.3 MHz) and fixed 60.0 MHz clk_bus across four
//  independent, non-blocking channels:
//    1) CPU -> planar bus requests (c_* <-> bus_c_*), 2-toggle handshake
//    2) Planar -> CPU DMA snoops (bus_snoop_* <-> cpu_snoop_*), 2-toggle
//       handshake completely decoupled from channel 1 to prevent deadlock
//       when CPU requests and DMA snoops collide simultaneously
//    3) Level-sensitive external interrupt (bus_ext_irq -> cpu_ext_irq), 2-FF
//    4) Loss-free 16.666667 MHz timebase tick crossing (4-bit Gray counter
//       in clk_bus -> single-cycle pulses in clk_cpu)
//
//============================================================================
`default_nettype none

module IBMRS6K7248_bus_cdc #(
	parameter int unsigned BEW        = 4,
	parameter int unsigned BUS_HZ     = 60_000_000,
	parameter int unsigned TB_HZ      = 16_666_667,
	parameter bit          INT_TB_NCO = 1'b0 // 0: cross bus_tb_tick; 1: internal TB_HZ/BUS_HZ NCO
) (
	// CPU clock domain (clk_cpu)
	input  logic           clk_cpu,
	input  logic           reset_cpu,

	input  logic           c_req,
	input  logic           c_we,
	input  logic           c_line,
	input  logic [31:2]    c_addr,
	input  logic [BEW-1:0] c_be,
	input  logic [255:0]   c_wdata,
	output logic           c_ack,
	output logic [255:0]   c_rdata,

	output logic           cpu_snoop_req,
	output logic           cpu_snoop_we,
	output logic [31:5]    cpu_snoop_addr,
	input  logic           cpu_snoop_ack,

	output logic           cpu_ext_irq,
	output logic           cpu_tb_tick,

	// Planar bus clock domain (clk_bus, 60.0 MHz)
	input  logic           clk_bus,
	input  logic           reset_bus,

	output logic           bus_c_req,
	output logic           bus_c_we,
	output logic           bus_c_line,
	output logic [31:2]    bus_c_addr,
	output logic [BEW-1:0] bus_c_be,
	output logic [255:0]   bus_c_wdata,
	input  logic           bus_c_ack,
	input  logic [255:0]   bus_c_rdata,

	input  logic           bus_snoop_req,
	input  logic           bus_snoop_we,
	input  logic [31:5]    bus_snoop_addr,
	output logic           bus_snoop_ack,

	input  logic           bus_ext_irq,
	input  logic           bus_tb_tick
);

	// ---- Channel 1: CPU -> Planar bus request/response ----------------------
	logic           c_busy;
	logic           c_tog;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic           c_ack_s1, c_ack_s2;
	logic           c_ack_seen;

	logic           cq_we, cq_line;
	logic [31:2]    cq_addr;
	logic [BEW-1:0] cq_be;
	logic [255:0]   cq_wdata;

	logic           b_busy;
	logic           b_ack_tog;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic           b_req_s1, b_req_s2;
	logic           b_req_seen;
	logic [255:0]   b_rdata_q;

	wire c_answer  = c_ack_s2 ^ c_ack_seen;
	wire b_arrival = b_req_s2 ^ b_req_seen;

	always_ff @(posedge clk_cpu) begin
		if (reset_cpu) begin
			c_busy     <= 1'b0;
			c_tog      <= 1'b0;
			c_ack      <= 1'b0;
			c_ack_seen <= 1'b0;
		end else begin
			c_ack <= 1'b0;
			if (~c_busy) begin
				cq_we    <= c_we;
				cq_line  <= c_line;
				cq_addr  <= c_addr;
				cq_be    <= c_be;
				cq_wdata <= c_wdata;
			end
			if (~c_busy & c_req & ~c_ack) begin
				c_tog  <= ~c_tog;
				c_busy <= 1'b1;
			end
			if (c_busy & c_answer) begin
				c_busy     <= 1'b0;
				c_ack      <= 1'b1;
				c_rdata    <= b_rdata_q;
				c_ack_seen <= c_ack_s2;
			end
		end
	end

	always_ff @(posedge clk_bus) begin
		if (reset_bus) begin
			b_busy     <= 1'b0;
			b_req_seen <= 1'b0;
			b_ack_tog  <= 1'b0;
		end else begin
			if (~b_busy & b_arrival) begin
				b_busy     <= 1'b1;
				b_req_seen <= b_req_s2;
			end
			if (b_busy & bus_c_ack) begin
				b_busy    <= 1'b0;
				b_rdata_q <= bus_c_rdata;
				b_ack_tog <= ~b_ack_tog;
			end
		end
	end

	assign bus_c_req   = b_busy;
	assign bus_c_we    = cq_we;
	assign bus_c_line  = cq_line;
	assign bus_c_addr  = cq_addr;
	assign bus_c_be    = cq_be;
	assign bus_c_wdata = cq_wdata;

	always_ff @(posedge clk_bus) begin
		if (reset_bus) begin
			b_req_s1 <= 1'b0;
			b_req_s2 <= 1'b0;
		end else begin
			b_req_s1 <= c_tog;
			b_req_s2 <= b_req_s1;
		end
	end

	always_ff @(posedge clk_cpu) begin
		if (reset_cpu) begin
			c_ack_s1 <= 1'b0;
			c_ack_s2 <= 1'b0;
		end else begin
			c_ack_s1 <= b_ack_tog;
			c_ack_s2 <= c_ack_s1;
		end
	end

	// ---- Channel 2: Planar -> CPU DMA snoop (independent of Channel 1) ------
	logic        bs_busy;
	logic        bs_tog;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic        bs_ack_s1, bs_ack_s2;
	logic        bs_ack_seen;
	logic        bsq_we;
	logic [31:5] bsq_addr;

	logic        cs_busy;
	logic        cs_ack_tog;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic        cs_req_s1, cs_req_s2;
	logic        cs_req_seen;

	wire bs_answer  = bs_ack_s2 ^ bs_ack_seen;
	wire cs_arrival = cs_req_s2 ^ cs_req_seen;

	always_ff @(posedge clk_bus) begin
		if (reset_bus) begin
			bs_busy       <= 1'b0;
			bs_tog        <= 1'b0;
			bus_snoop_ack <= 1'b0;
			bs_ack_seen   <= 1'b0;
		end else begin
			bus_snoop_ack <= 1'b0;
			if (~bs_busy) begin
				bsq_we   <= bus_snoop_we;
				bsq_addr <= bus_snoop_addr;
			end
			if (~bs_busy & bus_snoop_req & ~bus_snoop_ack) begin
				bs_tog  <= ~bs_tog;
				bs_busy <= 1'b1;
			end
			if (bs_busy & bs_answer) begin
				bs_busy       <= 1'b0;
				bus_snoop_ack <= 1'b1;
				bs_ack_seen   <= bs_ack_s2;
			end
		end
	end

	always_ff @(posedge clk_cpu) begin
		if (reset_cpu) begin
			cs_busy     <= 1'b0;
			cs_req_seen <= 1'b0;
			cs_ack_tog  <= 1'b0;
		end else begin
			if (~cs_busy & cs_arrival) begin
				cs_busy     <= 1'b1;
				cs_req_seen <= cs_req_s2;
			end
			if (cs_busy & cpu_snoop_ack) begin
				cs_busy    <= 1'b0;
				cs_ack_tog <= ~cs_ack_tog;
			end
		end
	end

	assign cpu_snoop_req  = cs_busy;
	assign cpu_snoop_we   = bsq_we;
	assign cpu_snoop_addr = bsq_addr;

	always_ff @(posedge clk_cpu) begin
		if (reset_cpu) begin
			cs_req_s1 <= 1'b0;
			cs_req_s2 <= 1'b0;
		end else begin
			cs_req_s1 <= bs_tog;
			cs_req_s2 <= cs_req_s1;
		end
	end

	always_ff @(posedge clk_bus) begin
		if (reset_bus) begin
			bs_ack_s1 <= 1'b0;
			bs_ack_s2 <= 1'b0;
		end else begin
			bs_ack_s1 <= cs_ack_tog;
			bs_ack_s2 <= bs_ack_s1;
		end
	end

	// ---- Channel 3: External interrupt level 2-FF sync ----------------------
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic ext_irq_s1, ext_irq_s2;

	always_ff @(posedge clk_cpu) begin
		if (reset_cpu) begin
			ext_irq_s1 <= 1'b0;
			ext_irq_s2 <= 1'b0;
		end else begin
			ext_irq_s1 <= bus_ext_irq;
			ext_irq_s2 <= ext_irq_s1;
		end
	end

	assign cpu_ext_irq = ext_irq_s2;

	// ---- Channel 4: Loss-free 16.666667 MHz timebase tick crossing ----------
	// 4-bit Gray counter absorbs up to 15 ticks across clk_bus -> clk_cpu
	// (including brief clk_cpu pauses during live PLL C1 reconfiguration).
	localparam logic [31:0] TB_INC = 32'((64'(TB_HZ) << 32) / 64'(BUS_HZ));

	logic [31:0] tb_nco_acc;
	logic        tb_nco_tick;
	logic [3:0]  tb_cnt_bus;
	logic [3:0]  tb_gray_bus;

	wire       tb_pulse_bus = INT_TB_NCO ? tb_nco_tick : bus_tb_tick;
	wire [3:0] tb_next_cnt  = tb_cnt_bus + 4'd1;

	always_ff @(posedge clk_bus) begin
		if (reset_bus) begin
			tb_nco_acc  <= 32'd0;
			tb_nco_tick <= 1'b0;
			tb_cnt_bus  <= 4'd0;
			tb_gray_bus <= 4'd0;
		end else begin
			{tb_nco_tick, tb_nco_acc} <= {1'b0, tb_nco_acc} + {1'b0, TB_INC};
			if (tb_pulse_bus) begin
				tb_cnt_bus  <= tb_next_cnt;
				tb_gray_bus <= tb_next_cnt ^ {1'b0, tb_next_cnt[3:1]};
			end
		end
	end

	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic [3:0] tb_gray_s1, tb_gray_s2;
	logic [3:0] tb_cnt_cpu;

	wire [3:0] tb_bin_s = {
		tb_gray_s2[3],
		tb_gray_s2[3] ^ tb_gray_s2[2],
		tb_gray_s2[3] ^ tb_gray_s2[2] ^ tb_gray_s2[1],
		tb_gray_s2[3] ^ tb_gray_s2[2] ^ tb_gray_s2[1] ^ tb_gray_s2[0]
	};

	always_ff @(posedge clk_cpu) begin
		if (reset_cpu) begin
			tb_gray_s1  <= 4'd0;
			tb_gray_s2  <= 4'd0;
			tb_cnt_cpu  <= 4'd0;
			cpu_tb_tick <= 1'b0;
		end else begin
			tb_gray_s1 <= tb_gray_bus;
			tb_gray_s2 <= tb_gray_s1;
			if (tb_cnt_cpu != tb_bin_s) begin
				cpu_tb_tick <= 1'b1;
				tb_cnt_cpu  <= tb_cnt_cpu + 4'd1;
			end else begin
				cpu_tb_tick <= 1'b0;
			end
		end
	end

endmodule

`default_nettype wire
