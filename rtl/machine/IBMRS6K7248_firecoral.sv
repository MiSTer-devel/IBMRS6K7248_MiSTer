`default_nettype none
//============================================================================
//
//  IBMRS6K7248 - IBM 27-82660 "Fire Coral" PCI-ISA bridge (1014:000A)
//
//  PCI Bus 0 Device 11 on the Carolina planar:
//    - PCI configuration header (Vendor/Device 1014:000A, Command, Class
//      060100, BAR0 8-byte I/O window)
//    - Indexed internal register file behind BAR0 (index at BAR0+0, data at
//      BAR0+4), backed by synchronous M10K block RAM with deterministic zero
//      power-on state.
//
//============================================================================

module IBMRS6K7248_firecoral
(
	input  logic        clk,
	input  logic        reset,

	// PCI configuration port
	input  logic        sel,
	input  logic        we,
	input  logic [7:2]  reg_n,
	input  logic [3:0]  be,            // bit k: byte k (little-endian)
	input  logic [31:0] wdata,
	output logic [31:0] rdata,

	// BAR0 index/data window decode
	output logic        io_on,
	output logic [31:3] io_base,

	// BAR0 index/data I/O port (rdata valid the cycle after io_sel)
	input  logic        io_sel,
	input  logic        io_we,
	input  logic [2:0]  io_off,
	input  logic [7:0]  io_wdata,
	output logic [7:0]  io_rdata
);

// ---- PCI configuration header ---------------------------------------------
logic [31:0]     stored;
logic [1:0][7:0] r01;
logic [3:0][7:0] r04;

genvar bl;
generate for (bl = 0; bl < 4; bl = bl + 1) begin : lane
	(* ramstyle = "M10K" *) logic [7:0] b [64];
	initial begin
		for (int i = 0; i < 64; i++) b[i] = 8'h00;
	end
	always_ff @(posedge clk) begin
		if (sel & we & be[bl]) b[reg_n] <= wdata[8 * bl +: 8];
		if (sel & ~we) stored[8 * bl +: 8] <= b[reg_n];
	end
end endgenerate

always_ff @(posedge clk) begin
	if (sel & we) begin
		for (int k = 0; k < 4; k++) begin
			if (be[k]) begin
				if (reg_n == 6'h01 && k < 2) r01[k] <= wdata[8 * k +: 8];
				if (reg_n == 6'h04)          r04[k] <= wdata[8 * k +: 8];
			end
		end
	end
	if (reset) begin
		r01 <= '0;
		r04 <= '0;
	end
end

wire [31:0] bar0 = {r04[3], r04[2], r04[1], r04[0][7:3], 3'b001};
logic [7:2] rn_q;
always_ff @(posedge clk) begin
	if (reset) rn_q <= 6'h00;
	else if (sel & ~we) rn_q <= reg_n;
end

always_comb begin
	case (rn_q)
		6'h00:   rdata = 32'h000A_1014;
		6'h01:   rdata = {16'h0200, r01[1], r01[0]};
		6'h02:   rdata = 32'h0601_0000;
		6'h04:   rdata = bar0;
		default: rdata = stored;
	endcase
end

assign io_on   = r01[0][0];
assign io_base = bar0[31:3];

// ---- BAR0 indexed internal registers --------------------------------------
(* ramstyle = "M10K" *) logic [7:0] iregs [256];
initial begin
	for (int i = 0; i < 256; i++) iregs[i] = 8'h00;
end

logic [7:0] index, index_q, ireg_q;
logic [2:0] io_off_q;

always_ff @(posedge clk) begin
	if (io_sel && io_we && io_off == 3'd4) iregs[index] <= io_wdata;
	if (io_sel && !io_we) ireg_q <= iregs[index];
end

always_ff @(posedge clk) begin
	if (io_sel) begin
		if (io_we) begin
			if (io_off == 3'd0) index <= io_wdata;
		end else begin
			io_off_q <= io_off;
			index_q  <= index;
		end
	end
	if (reset) begin
		index    <= 8'h00;
		index_q  <= 8'h00;
		io_off_q <= 3'd1;
	end
end

assign io_rdata = (io_off_q == 3'd0) ? index_q :
                  (io_off_q == 3'd4) ? ireg_q  : 8'h00;

endmodule
`default_nettype wire
