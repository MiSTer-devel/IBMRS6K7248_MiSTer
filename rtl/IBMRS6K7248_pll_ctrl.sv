//============================================================================
//
//  IBMRS6K7248 - Live AN-661 Cyclone V fPLL C1 Reconfiguration Controller
//
//  Runs in mgmt_clk (50 MHz) and drives sys/pll_cfg.v (altera_pll_reconfig)
//  to update only post-scale counter C1 (outclk_1 = clk_cpu) off the fixed
//  1200.0 MHz VCO, leaving C0 (60 MHz clk_bus) and C2 (100 MHz clk_mem)
//  untouched. Pauses the CPU via 4-phase pause_req/pause_ack before writing
//  START_REG, then releases pause_req after mgmt_waitrequest clears and
//  pll_locked stays asserted.
//
//============================================================================
`default_nettype none

module IBMRS6K7248_pll_ctrl #(
	parameter int unsigned INIT_DIV    = 11,  // compiled C1 divider (default 11 -> 109.09 MHz)
	parameter int unsigned LOCK_SETTLE = 8    // mgmt_clk cycles of stable lock before unpausing
) (
	input  logic        mgmt_clk,
	input  logic        mgmt_reset,
	input  logic        pll_locked,

	// Speed preset (async from OSD status):
	//   3'd0: C1=11 (109.09 MHz)  3'd1: C1=10 (120.00 MHz)  3'd2: C1=9  (133.33 MHz)
	//   3'd3: C1=12 (100.00 MHz)  3'd4: C1=15 (80.00 MHz)   3'd5: C1=18 (66.67 MHz)
	input  logic [2:0]  speed_sel,

	// 4-phase CPU pause handshake (pause_ack synced internally)
	output logic        pause_req,
	input  logic        pause_ack,

	// Status and MPC604EUM HID1[0:3] bus-ratio encoding relative to 60 MHz clk_bus
	output logic        busy,
	output logic [4:0]  active_div,
	output logic [3:0]  hid1_pll_cfg,

	// Avalon-MM master port to altera_pll_reconfig (sys/pll_cfg.v)
	input  logic        mgmt_waitrequest,
	output logic        mgmt_read,
	output logic        mgmt_write,
	output logic [5:0]  mgmt_address,
	output logic [31:0] mgmt_writedata
);

	// Altera AN-661 / altera_pll_reconfig_core Avalon-MM register offsets
	localparam logic [5:0] ADDR_MODE       = 6'b000000; // 0x00: 0 = waitrequest mode
	localparam logic [5:0] ADDR_START      = 6'b000010; // 0x02: trigger DPRIO update
	localparam logic [5:0] ADDR_C_COUNTERS = 6'b000101; // 0x05: {cnt_sel[22:18], odd[17], bypass[16], hi[15:8], lo[7:0]}
	localparam logic [4:0] CNT_SEL_C1      = 5'd1;

	localparam int unsigned SETTLE_W = (LOCK_SETTLE <= 1) ? 1 : $clog2(LOCK_SETTLE + 1);
	localparam logic [SETTLE_W-1:0] SETTLE_TARGET = SETTLE_W'(LOCK_SETTLE);

	// Synchronize async inputs into mgmt_clk
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic locked_s1, locked_s2;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic pause_ack_s1, pause_ack_s2;
	(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
	logic [2:0] sel_s1, sel_s2;
	logic [2:0] sel_prev, sel_stable;
	logic [1:0] sel_cnt;
	logic       sel_valid;

	always_ff @(posedge mgmt_clk) begin
		if (mgmt_reset) begin
			locked_s1    <= 1'b0;
			locked_s2    <= 1'b0;
			pause_ack_s1 <= 1'b0;
			pause_ack_s2 <= 1'b0;
			sel_s1       <= 3'd0;
			sel_s2       <= 3'd0;
			sel_prev     <= 3'd0;
			sel_stable   <= 3'd0;
			sel_cnt      <= 2'd0;
			sel_valid    <= 1'b0;
		end else begin
			locked_s1    <= pll_locked;
			locked_s2    <= locked_s1;
			pause_ack_s1 <= pause_ack;
			pause_ack_s2 <= pause_ack_s1;
			sel_s1       <= speed_sel;
			sel_s2       <= sel_s1;

			// Require 4 identical samples after 2-FF sync to prevent multi-bit skew capture
			if (sel_s2 == sel_prev) begin
				if (sel_cnt == 2'd3) begin
					sel_stable <= sel_s2;
					sel_valid  <= 1'b1;
				end else begin
					sel_cnt <= sel_cnt + 2'd1;
				end
			end else begin
				sel_prev <= sel_s2;
				sel_cnt  <= 2'd0;
			end
		end
	end

	function automatic logic [4:0] sel_to_div(input logic [2:0] sel);
		case (sel)
			3'd0:    sel_to_div = 5'd11; // 109.09 MHz
			3'd1:    sel_to_div = 5'd10; // 120.00 MHz
			3'd2:    sel_to_div = 5'd9;  // 133.33 MHz
			3'd3:    sel_to_div = 5'd12; // 100.00 MHz
			3'd4:    sel_to_div = 5'd15; // 80.00 MHz
			3'd5:    sel_to_div = 5'd18; // 66.67 MHz
			default: sel_to_div = 5'd11;
		endcase
	endfunction

	// Encode C1 divider for altera_pll_reconfig C_COUNTERS_REG:
	//   [22:18] = counter select (5'd1 = C1)
	//   [17]    = odd_div_duty_en
	//   [16]    = bypass_en (0 for all C1 >= 9)
	//   [15:8]  = hi_cnt
	//   [7:0]   = lo_cnt
	function automatic logic [31:0] encode_c1_word(input logic [4:0] div);
		logic [7:0] lo_cnt;
		logic [7:0] hi_cnt;
		logic       odd_div;
		begin
			lo_cnt  = {4'd0, div[4:1]};
			hi_cnt  = {4'd0, div[4:1]} + {7'd0, div[0]};
			odd_div = div[0];
			encode_c1_word = {9'd0, CNT_SEL_C1, odd_div, 1'b0, hi_cnt, lo_cnt};
		end
	endfunction

	// MPC604EUM HID1[0:3] (PLL_CFG[0:3]) nearest bus-ratio strap vs 60 MHz clk_bus:
	//   4'b0000 = 1:1   (66.7 MHz)
	//   4'b1100 = 1.5:1 (80 / 100 MHz)
	//   4'b0100 = 2:1   (109.1 / 120 / 133.3 MHz)
	function automatic logic [3:0] div_to_hid1(input logic [4:0] div);
		case (div)
			5'd18:   div_to_hid1 = 4'b0000;
			5'd15:   div_to_hid1 = 4'b1100;
			5'd12:   div_to_hid1 = 4'b1100;
			5'd11:   div_to_hid1 = 4'b0100;
			5'd10:   div_to_hid1 = 4'b0100;
			5'd9:    div_to_hid1 = 4'b0100;
			default: div_to_hid1 = 4'b0100;
		endcase
	endfunction

	wire [4:0] req_div = sel_to_div(sel_stable);

	typedef enum logic [3:0] {
		ST_IDLE,
		ST_PAUSE_WAIT,
		ST_WR_MODE,
		ST_WR_C1,
		ST_C1_GAP,
		ST_WR_START,
		ST_START_WAIT,
		ST_WAIT_DONE,
		ST_PAUSE_RELEASE
	} state_t;

	state_t             state;
	logic [4:0]         pend_div;
	logic [SETTLE_W-1:0] settle_cnt;

	always_ff @(posedge mgmt_clk) begin
		if (mgmt_reset) begin
			state          <= ST_IDLE;
			active_div     <= 5'(INIT_DIV);
			pend_div       <= 5'(INIT_DIV);
			pause_req      <= 1'b0;
			mgmt_write     <= 1'b0;
			mgmt_address   <= 6'd0;
			mgmt_writedata <= 32'd0;
			settle_cnt     <= '0;
		end else begin
			case (state)
				ST_IDLE: begin
					mgmt_write <= 1'b0;
					pause_req  <= 1'b0;
					if (sel_valid && locked_s2 && !mgmt_waitrequest && (req_div != active_div)) begin
						pend_div  <= req_div;
						pause_req <= 1'b1;
						state     <= ST_PAUSE_WAIT;
					end
				end

				ST_PAUSE_WAIT: begin
					if (pause_ack_s2) begin
						mgmt_write     <= 1'b1;
						mgmt_address   <= ADDR_MODE;
						mgmt_writedata <= 32'd0; // Waitrequest mode
						state          <= ST_WR_MODE;
					end
				end

				ST_WR_MODE: begin
					if (!mgmt_waitrequest) begin
						mgmt_write     <= 1'b1;
						mgmt_address   <= ADDR_C_COUNTERS;
						mgmt_writedata <= encode_c1_word(pend_div);
						state          <= ST_WR_C1;
					end
				end

				ST_WR_C1: begin
					if (!mgmt_waitrequest) begin
						// 1-cycle gap lets altera_pll_reconfig_core latch temp_c_cnt_*[1] before START
						mgmt_write <= 1'b0;
						state      <= ST_C1_GAP;
					end
				end

				ST_C1_GAP: begin
					mgmt_write     <= 1'b1;
					mgmt_address   <= ADDR_START;
					mgmt_writedata <= 32'd1;
					state          <= ST_WR_START;
				end

				ST_WR_START: begin
					if (!mgmt_waitrequest) begin
						mgmt_write <= 1'b0;
						settle_cnt <= '0;
						state      <= ST_START_WAIT;
					end
				end

				// Allow 1 cycle for altera_pll_reconfig_core to enter WAIT_ON_LOCK and assert waitrequest
				ST_START_WAIT: begin
					settle_cnt <= '0;
					state      <= ST_WAIT_DONE;
				end

				ST_WAIT_DONE: begin
					if (!mgmt_waitrequest && locked_s2) begin
						if (settle_cnt == SETTLE_TARGET) begin
							active_div <= pend_div;
							pause_req  <= 1'b0;
							state      <= ST_PAUSE_RELEASE;
						end else begin
							settle_cnt <= settle_cnt + 1'b1;
						end
					end else begin
						settle_cnt <= '0;
					end
				end

				ST_PAUSE_RELEASE: begin
					if (!pause_ack_s2) state <= ST_IDLE;
				end

				default: state <= ST_IDLE;
			endcase
		end
	end

	assign mgmt_read    = 1'b0;
	assign busy         = (state != ST_IDLE);
	assign hid1_pll_cfg = div_to_hid1(active_div);

endmodule

`default_nettype wire
