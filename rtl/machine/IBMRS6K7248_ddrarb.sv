//============================================================================
//
//  IBMRS6K7248 - 4-port priority HPS DDR3 arbiter (clk_mem 100 MHz)
//
//  Arbitrates the MiSTer framework's 64-bit Avalon-MM DDRAM port across:
//    Port A (Priority 1): IBMRS6K7248_s3video (29'h0480_0000, up to 32-word
//                         scanout bursts + 1-word VRAM CPU/GE beats)
//    Port B (Priority 2): IBMRS6K7248_enetbox (29'h03FE_0000, 1-word mailbox)
//    Port C (Priority 3): IBMRS6K7248_l2cache (29'h0488_0000 system ROM +
//                         29'h0600_0000..29'h07FF_FFFF 256 MB main RAM,
//                         4x64-bit cache-line bursts and 64-bit masked beats)
//    Port D (Priority 4): auxiliary Avalon-MM burst master (optional)
//
//  Once granted, a port retains ownership until its read data or multi-beat
//  write burst completes. Warm resets complete any active Avalon-MM command
//  and drain in-flight read beats before returning to idle so Cyclone V
//  f2h_sdram1 never experiences a mid-burst abort.
//
//============================================================================

`default_nettype none

module IBMRS6K7248_ddrarb
#(
	parameter logic [28:0] MBOX = 29'h03FE_0000           // byte 1FF0_0000, in 64-bit words
)
(
	input  logic        clk,
	input  logic        reset,

	// Port A (Priority 1): S3 Vision864 scanout & VRAM access
	output logic        a_busy,
	input  logic [7:0]  a_burstcnt,
	input  logic [28:0] a_addr,
	output logic [63:0] a_dout,
	output logic        a_dout_ready,
	input  logic        a_rd,
	input  logic [63:0] a_din,
	input  logic [7:0]  a_be,
	input  logic        a_we,

	// Port B (Priority 2): PCnet HPS DDR3 mailbox
	input  logic        nb_req,
	input  logic        nb_we,
	input  logic [12:0] nb_addr,
	input  logic [63:0] nb_wdata,
	output logic        nb_ack,
	output logic [63:0] nb_rdata,

`ifdef VERILATOR
  `define IBMRS6K_ARB_DFLT(val) = val
`else
  `define IBMRS6K_ARB_DFLT(val)
`endif

	// Port C (Priority 3): L2 cache, DMA & ioctl ROM loader
	output logic        c_busy,
	input  logic [7:0]  c_burstcnt `IBMRS6K_ARB_DFLT(8'd1),
	input  logic [28:0] c_addr     `IBMRS6K_ARB_DFLT(29'd0),
	output logic [63:0] c_dout,
	output logic        c_dout_ready,
	input  logic        c_rd       `IBMRS6K_ARB_DFLT(1'b0),
	input  logic [63:0] c_din      `IBMRS6K_ARB_DFLT(64'd0),
	input  logic [7:0]  c_be       `IBMRS6K_ARB_DFLT(8'hFF),
	input  logic        c_we       `IBMRS6K_ARB_DFLT(1'b0),

	// Port D (Priority 4): optional auxiliary Avalon-MM port
	output logic        d_busy,
	input  logic [7:0]  d_burstcnt `IBMRS6K_ARB_DFLT(8'd1),
	input  logic [28:0] d_addr     `IBMRS6K_ARB_DFLT(29'd0),
	output logic [63:0] d_dout,
	output logic        d_dout_ready,
	input  logic        d_rd       `IBMRS6K_ARB_DFLT(1'b0),
	input  logic [63:0] d_din      `IBMRS6K_ARB_DFLT(64'd0),
	input  logic [7:0]  d_be       `IBMRS6K_ARB_DFLT(8'hFF),
	input  logic        d_we       `IBMRS6K_ARB_DFLT(1'b0),

`undef IBMRS6K_ARB_DFLT

	// MiSTer DDRAM Avalon-MM master port
	input  logic        ddr_busy,
	output logic [7:0]  ddr_burstcnt,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we
);

localparam logic [31:0] WARM_TOKEN = 32'hD35A_9C61;

typedef enum logic [3:0] {
	R_IDLE = 4'd0,
	R_A    = 4'd1,
	R_A_WR = 4'd2,
	R_A_RD = 4'd3,
	R_B    = 4'd4,
	R_B_RD = 4'd5,
	R_C    = 4'd6,
	R_C_WR = 4'd7,
	R_C_RD = 4'd8,
	R_D    = 4'd9,
	R_D_WR = 4'd10,
	R_D_RD = 4'd11
} rst_t;

rst_t        r;
logic [7:0]  left;
logic        q_rd;
logic        q_we;
logic [28:0] q_addr;
logic [7:0]  q_burst;
logic        flushing;
logic [31:0] warm_arm;

wire act_a = (r == R_A) || (r == R_A_WR);
wire act_b = (r == R_B);
wire act_c = (r == R_C) || (r == R_C_WR);
wire act_d = (r == R_D) || (r == R_D_WR);

wire cmd_phase = (r == R_A) || (r == R_B) || (r == R_C) || (r == R_D);
wire wr_phase  = (r == R_A_WR) || (r == R_C_WR) || (r == R_D_WR);

logic [63:0] mux_din;
logic [7:0]  mux_be;

always_comb begin
	if (act_a) begin
		mux_din = a_din;
		mux_be  = a_be;
	end else if (act_b) begin
		mux_din = nb_wdata;
		mux_be  = 8'hFF;
	end else if (act_c) begin
		mux_din = c_din;
		mux_be  = c_be;
	end else if (act_d) begin
		mux_din = d_din;
		mux_be  = d_be;
	end else begin
		mux_din = 64'd0;
		mux_be  = 8'h00;
	end
end

assign ddr_burstcnt = q_burst;
assign ddr_addr     = q_addr;
assign ddr_din      = flushing ? 64'd0 : mux_din;
assign ddr_be       = flushing ? 8'h00 : mux_be;
assign ddr_rd       = cmd_phase && q_rd;
assign ddr_we       = (cmd_phase && q_we) || wr_phase;

assign a_busy       = !act_a || flushing || ddr_busy;
assign c_busy       = !act_c || flushing || ddr_busy;
assign d_busy       = !act_d || flushing || ddr_busy;

assign a_dout       = ddr_dout;
assign a_dout_ready = (r == R_A_RD) && !flushing && ddr_dout_ready;

assign nb_rdata     = ddr_dout;

assign c_dout       = ddr_dout;
assign c_dout_ready = (r == R_C_RD) && !flushing && ddr_dout_ready;

assign d_dout       = ddr_dout;
assign d_dout_ready = (r == R_D_RD) && !flushing && ddr_dout_ready;

always_ff @(posedge clk) begin
	nb_ack <= 1'b0;

	if (!reset) begin
		warm_arm <= WARM_TOKEN;
	end

	case (r)
		R_IDLE: begin
			flushing <= 1'b0;
			if (!reset) begin
				if (a_rd || a_we) begin
					r       <= R_A;
					q_rd    <= a_rd;
					q_we    <= !a_rd && a_we;
					q_addr  <= a_addr;
					q_burst <= (a_burstcnt == 8'd0) ? 8'd1 : a_burstcnt;
				end else if (nb_req && !nb_ack) begin
					r       <= R_B;
					q_rd    <= !nb_we;
					q_we    <= nb_we;
					q_addr  <= MBOX + {16'd0, nb_addr};
					q_burst <= 8'd1;
				end else if (c_rd || c_we) begin
					r       <= R_C;
					q_rd    <= c_rd;
					q_we    <= !c_rd && c_we;
					q_addr  <= c_addr;
					q_burst <= (c_burstcnt == 8'd0) ? 8'd1 : c_burstcnt;
				end else if (d_rd || d_we) begin
					r       <= R_D;
					q_rd    <= d_rd;
					q_we    <= !d_rd && d_we;
					q_addr  <= d_addr;
					q_burst <= (d_burstcnt == 8'd0) ? 8'd1 : d_burstcnt;
				end
			end
		end

		R_A: if (!ddr_busy) begin
			if (q_rd) begin
				left <= q_burst;
				r    <= R_A_RD;
			end else if (q_we && (q_burst > 8'd1)) begin
				left <= q_burst - 8'd1;
				r    <= R_A_WR;
			end else begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_A_WR: if (!ddr_busy) begin
			left <= left - 8'd1;
			if (left == 8'd1) begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_A_RD: if (ddr_dout_ready) begin
			left <= left - 8'd1;
			if (left == 8'd1) begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_B: if (!ddr_busy) begin
			if (q_we) begin
				nb_ack   <= !flushing && !reset;
				flushing <= 1'b0;
				r        <= R_IDLE;
			end else begin
				left <= 8'd1;
				r    <= R_B_RD;
			end
		end

		R_B_RD: if (ddr_dout_ready) begin
			nb_ack   <= !flushing && !reset;
			flushing <= 1'b0;
			r        <= R_IDLE;
		end

		R_C: if (!ddr_busy) begin
			if (q_rd) begin
				left <= q_burst;
				r    <= R_C_RD;
			end else if (q_we && (q_burst > 8'd1)) begin
				left <= q_burst - 8'd1;
				r    <= R_C_WR;
			end else begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_C_WR: if (!ddr_busy) begin
			left <= left - 8'd1;
			if (left == 8'd1) begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_C_RD: if (ddr_dout_ready) begin
			left <= left - 8'd1;
			if (left == 8'd1) begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_D: if (!ddr_busy) begin
			if (q_rd) begin
				left <= q_burst;
				r    <= R_D_RD;
			end else if (q_we && (q_burst > 8'd1)) begin
				left <= q_burst - 8'd1;
				r    <= R_D_WR;
			end else begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_D_WR: if (!ddr_busy) begin
			left <= left - 8'd1;
			if (left == 8'd1) begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		R_D_RD: if (ddr_dout_ready) begin
			left <= left - 8'd1;
			if (left == 8'd1) begin
				flushing <= 1'b0;
				r        <= R_IDLE;
			end
		end

		default: begin
			flushing <= 1'b0;
			r        <= R_IDLE;
		end
	endcase

	if (reset) begin
		nb_ack <= 1'b0;
		if (warm_arm != WARM_TOKEN) begin
			r        <= R_IDLE;
			left     <= 8'd0;
			q_rd     <= 1'b0;
			q_we     <= 1'b0;
			q_addr   <= 29'd0;
			q_burst  <= 8'd1;
			flushing <= 1'b0;
		end else if (r != R_IDLE) begin
			flushing <= 1'b1;
		end
	end
end

endmodule

`default_nettype wire
