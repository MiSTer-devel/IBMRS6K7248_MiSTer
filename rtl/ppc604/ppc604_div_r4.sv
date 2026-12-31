`default_nettype none

// PowerPC 604/604e 32x32 Radix-4 integer divider (divw/divwu/divwo/divwuo).
// Executes 1 radix-4 restoring step (2 quotient bits) per cycle with
// registered input and output boundaries for >= 120 MHz Cyclone V closure,
// leading zero bit-pair skipping on the dividend magnitude, and bit-exact
// MPC604 undefined-divide results (divisor == 0 and 0x80000000 / -1).

module ppc604_div_r4
(
	input  logic        clk,
	input  logic        reset,
	input  logic        start,
	input  logic        flush,
	input  logic        ack,
	input  logic        is_signed,
	input  logic        oe,
	input  logic        so_in,
	input  logic [31:0] a,
	input  logic [31:0] b,

	output logic        ready,
	output logic        done,
	output logic [31:0] quotient,
	output logic        overflow,
	output logic        so_out,
	output logic [3:0]  cr0_out
);

typedef enum logic [2:0] {
	S_IDLE,
	S_PREP,
	S_DVS3,
	S_RUN,
	S_FIX,
	S_DONE
} state_t;

state_t      state;
logic [31:0] a_q;
logic [31:0] b_q;
logic        signed_q;
logic        oe_q;
logic        so_in_q;

logic [3:0]  count;
logic [31:0] rem;
logic [31:0] quo;
logic [31:0] dvs;
logic [33:0] dvs3;
logic        neg;

// Registered-input preparation (S_PREP)
wire        a_neg   = signed_q & a_q[31];
wire        b_neg   = signed_q & b_q[31];
wire [31:0] a_mag   = a_neg ? (32'd0 - a_q) : a_q;
wire [31:0] b_mag   = b_neg ? (32'd0 - b_q) : b_q;
wire        by_zero = (b_q == 32'd0);
wire        too_big = signed_q & (a_q == 32'h80000000) & (b_q == 32'hFFFFFFFF);
// MPC604 hardware-defined quotient for divisor == 0
wire [31:0] dz_quo  = {a_q[27:0], a_neg ? 4'h0 : 4'hF};
wire        dz_zero = a_neg & (a_q[27:0] == 28'd0);
wire        dz_so   = so_in_q | oe_q;

// Leading zero bit-pair skip in S_DVS3 (parallel with 3 * dvs)
logic [3:0] lz_pairs;
always_comb begin
	lz_pairs = 4'd15;
	for (int i = 14; i >= 0; i--) begin
		if (quo[31 - 2*i -: 2] != 2'b00)
			lz_pairs = i[3:0];
	end
end
wire        quo_zero = (quo == 32'd0);
wire [31:0] quo_pre  = quo << {lz_pairs, 1'b0};

// Single radix-4 restoring iteration (2 quotient bits/cycle)
wire [33:0] rem_sh = {rem, quo[31:30]};
wire [34:0] diff1  = {1'b0, rem_sh} - {3'b000, dvs};
wire [34:0] diff2  = {1'b0, rem_sh} - {2'b00, dvs, 1'b0};
wire [34:0] diff3  = {1'b0, rem_sh} - {1'b0, dvs3};

logic [1:0]  digit;
logic [31:0] rem_nx;
always_comb begin
	if (~diff3[34])      begin digit = 2'd3; rem_nx = diff3[31:0]; end
	else if (~diff2[34]) begin digit = 2'd2; rem_nx = diff2[31:0]; end
	else if (~diff1[34]) begin digit = 2'd1; rem_nx = diff1[31:0]; end
	else                 begin digit = 2'd0; rem_nx = rem_sh[31:0]; end
end

// Sign restore and CR0 flags (S_FIX)
wire [31:0] q_signed = neg ? (32'd0 - quo) : quo;
wire        q_zero   = (quo == 32'd0);
wire        q_neg    = q_signed[31];

always_ff @(posedge clk) begin
	case (state)
	S_IDLE: begin
		if (start) begin
			a_q      <= a;
			b_q      <= b;
			signed_q <= is_signed;
			oe_q     <= oe;
			so_in_q  <= so_in;
			state    <= S_PREP;
		end
	end

	S_PREP: begin
		rem <= 32'd0;
		quo <= a_mag;
		dvs <= b_mag;
		neg <= a_neg ^ b_neg;
		if (by_zero) begin
			quotient <= dz_quo;
			overflow <= 1'b1;
			so_out   <= dz_so;
			cr0_out  <= {dz_quo[31], ~dz_quo[31] & ~dz_zero, dz_zero, dz_so};
			state    <= S_DONE;
		end
		else if (too_big) begin
			quotient <= 32'd1;
			overflow <= 1'b1;
			so_out   <= dz_so;
			cr0_out  <= {1'b0, 1'b1, 1'b0, dz_so};
			state    <= S_DONE;
		end
		else begin
			overflow <= 1'b0;
			state    <= S_DVS3;
		end
	end

	S_DVS3: begin
		dvs3 <= {2'b00, dvs} + {1'b0, dvs, 1'b0};
		if (quo_zero) begin
			quotient <= 32'd0;
			overflow <= 1'b0;
			so_out   <= so_in_q;
			cr0_out  <= {1'b0, 1'b0, 1'b1, so_in_q};
			state    <= S_DONE;
		end
		else begin
			quo   <= quo_pre;
			count <= 4'd15 - lz_pairs;
			state <= S_RUN;
		end
	end

	S_RUN: begin
		rem <= rem_nx;
		quo <= {quo[29:0], digit};
		if (count == 4'd0)
			state <= S_FIX;
		else
			count <= count - 4'd1;
	end

	S_FIX: begin
		quotient <= q_signed;
		overflow <= 1'b0;
		so_out   <= so_in_q;
		cr0_out  <= {q_neg, ~q_neg & ~q_zero, q_zero, so_in_q};
		state    <= S_DONE;
	end

	default: begin
		if (ack)
			state <= S_IDLE;
	end
	endcase

	if (reset | flush)
		state <= S_IDLE;
end

assign ready = (state == S_IDLE);
assign done  = (state == S_DONE);

endmodule

`default_nettype wire
