`default_nettype none
//============================================================================
//  IBMRS6K7248 - ANSI X3.221 (ATA-2) IDE hard disk controller (primary IDE
//  channel ports 0x1F0..0x1F7 and 0x3F6 on Power Series 830/850)
//
//  Implements an ATA-2 fixed disk unit backed by IBMRS6K7248_scsitgt target
//  ID 0 through a 16 KB (32-sector) M10K buffer:
//    - 1F0 data (8/16/32-bit PIO), 1F1 error/features, 1F2 sector count,
//      1F3 sector number (LBA 7:0), 1F4/1F5 cylinder low/high (LBA 15:8,
//      23:16), 1F6 drive/head (DRV, LBA, head / LBA 27:24), 1F7 status /
//      command, 3F6 alternate status / device control (nIEN, SRST)
//    - Exact sequential cylinder geometry divider (default 16x63 = 1008
//      sectors/cylinder plus programmable INITIALIZE DEVICE PARAMETERS 91h
//      CHS translation and bounds checking)
//    - Commands: IDENTIFY DEVICE (ECh), READ/WRITE SECTORS (20h/21h,
//      30h/31h), WRITE VERIFY (3Ch), READ VERIFY (40h/41h), READ/WRITE
//      MULTIPLE (C4h/C5h), SET MULTIPLE MODE (C6h, power-of-2 1/2/4/8 and
//      0 disable), INITIALIZE DEVICE PARAMETERS (91h), EXECUTE DEVICE
//      DIAGNOSTIC (90h), RECALIBRATE (1xh), SEEK (7xh), SET FEATURES (EFh),
//      power/standby/flush commands; ATA-2 inter-block BSY=1, DRQ=0
//      turnaround before INTRQ.
//============================================================================

module IBMRS6K7248_idehd #(
	parameter int unsigned CLK_HZ = 70_000_000,
	parameter bit          UNIT   = 1'b0
) (
	input  logic        clk,
	input  logic        reset,
	input  logic        en,

	input  logic        sel,                   // 1F0-1F7 (cs1 = 0) or 3F6 (cs1 = 1)
	input  logic        cs1,
	input  logic        we,
	input  logic [2:0]  reg_a,
	input  logic [3:0]  be,
	input  logic [7:0]  wd8,
	input  logic [31:0] wdata,
	output logic [31:0] rdata,
	output logic        irq,
	output logic        selected,

	input  logic [31:0] blocks,

	// Initiator interface to IBMRS6K7248_scsitgt
	output logic        want,
	input  logic        grant,
	output logic        i_sel,
	output logic [2:0]  i_sel_id,
	input  logic        sel_done,
	input  logic        sel_fail,
	input  logic        bsy,
	input  logic        req,
	input  logic [2:0]  phase,
	input  logic [7:0]  tdata,
	output logic        ack,
	output logic [7:0]  idata
);

localparam logic [2:0]  DISK_ID    = 3'd0;
localparam logic [2:0]  P_DOUT     = 3'b000, P_DIN = 3'b001, P_CMD = 3'b010, P_STAT = 3'b011;
localparam int unsigned LATENCY_US = 2000;
localparam int unsigned BLK_LAT_US = 20;
localparam logic [31:0] LAT_CYC    = 32'(CLK_HZ / 1_000_000) * 32'(LATENCY_US);
localparam logic [31:0] BLK_CYC    = 32'(CLK_HZ / 1_000_000) * 32'(BLK_LAT_US);
localparam logic [4:0]  DEF_HEADS  = 5'd16;
localparam logic [7:0]  DEF_SPT    = 8'd63;
localparam logic [12:0] DEF_SPC    = 13'd1008;
localparam logic [8:0]  CHUNK      = 9'd32;

// Taskfile state
logic [7:0] features, err, scnt, snum, cyl_l, cyl_h, drv;
logic       bsy_s, drdy, drq, errb, nien, srst, ipend;
assign      selected = (drv[4] == UNIT);
assign      irq      = ipend & ~nien & selected;
wire  [7:0] status   = srst ? 8'h80 : {bsy_s, drdy, 1'b0, 1'b1, drq, 2'b00, errb};

// Programmable & default CHS geometry with exact 32-step restoring divider
logic [4:0]  cur_heads;
logic [7:0]  cur_spt;
logic        chs_init;
logic [12:0] cur_spc;
logic [15:0] cyls_id, cur_cyls;
logic [31:0] cur_cap, blocks_q;
logic        geom_prep, geom_run;
logic [5:0]  div_cnt;
logic [31:0] div0_n, div0_q, div1_n, div1_q;
logic [12:0] div0_r, div1_r;
wire         geom_busy = geom_prep | geom_run;

wire        chs_bad = (snum == 8'd0) || (snum > cur_spt) || ({1'b0, drv[3:0]} >= cur_heads);

typedef enum logic [3:0] {
	S_IDLE, S_GEOM, S_PREP, S_ID, S_WANT, S_SEL, S_RUN, S_HOST, S_NEXT, S_DONE, S_ABORT
} st_t;
st_t         s;
logic        wr, verify, multi, is_id;
logic        abort_irq, abort_sel;
logic [1:0]  prep_phase;
logic [3:0]  prep_cnt;
logic [28:0] mul_mc;
logic [7:0]  mul_mp;
logic [31:0] lba;
logic [27:0] end_lba;
logic [8:0]  left;
logic [5:0]  chunk;
logic [3:0]  mult;
logic [14:0] hptr, hlen, cend;
logic [13:0] tptr;
logic [31:0] acc;
logic [3:0]  ci;
logic [7:0]  stat_b, idw;
logic [31:0] lat_cnt;
wire         lat_ok = (lat_cnt == 32'd0);

// 16 KB (32-sector) data buffer in M10K
(* ramstyle = "M10K" *) logic [31:0] buf_mem [4096];
initial begin
	for (int i = 0; i < 4096; i++) buf_mem[i] = 32'd0;
end

logic [11:0] bwa, bra, bra_q;
logic [31:0] bwd, brq;
logic        bwe;
wire         host_rd = (s == S_HOST || s == S_NEXT) && !wr;
wire  [11:0] rda     = host_rd ? hptr[13:2] : bra;

always_ff @(posedge clk) begin
	if (bwe) buf_mem[bwa] <= bwd;
	brq   <= buf_mem[rda];
	bra_q <= rda;
end

// ATA-2 IDENTIFY DEVICE words
function automatic logic [15:0] ident(input logic [7:0] w);
	case (w)
		8'd0:    ident = 16'h0040;
		8'd1:    ident = cyls_id;
		8'd3:    ident = {11'd0, DEF_HEADS};
		8'd6:    ident = {8'd0, DEF_SPT};
		8'd10:   ident = 16'h3030; 8'd11: ident = 16'h3030; 8'd12: ident = 16'h3032;
		8'd23:   ident = 16'h312E; 8'd24: ident = 16'h3030;
		8'd27:   ident = 16'h4942; 8'd28: ident = 16'h4D20; 8'd29: ident = 16'h4844;
		8'd30:   ident = 16'h2D4D; 8'd31: ident = 16'h6953; 8'd32: ident = 16'h5465; 8'd33: ident = 16'h7220;
		8'd47:   ident = 16'h8008; // READ/WRITE MULTIPLE max 8 sectors
		8'd49:   ident = 16'h0A00; // IORDY + LBA supported
		8'd51:   ident = 16'h0200; // PIO cycle timing mode 2
		8'd53:   ident = 16'h0003; // words 54-58 and 64-70 valid
		8'd54:   ident = cur_cyls;
		8'd55:   ident = {11'd0, cur_heads};
		8'd56:   ident = {8'd0, cur_spt};
		8'd57:   ident = cur_cap[15:0];
		8'd58:   ident = cur_cap[31:16];
		8'd59:   ident = (mult != 4'd0) ? {8'h01, 4'd0, mult} : 16'h0000;
		8'd60:   ident = blocks[15:0];
		8'd61:   ident = blocks[31:16];
		8'd64:   ident = 16'h0003; // PIO modes 3, 4
		8'd67:   ident = 16'd120;  // 120 ns min PIO cycle without IORDY
		8'd68:   ident = 16'd120;  // 120 ns min PIO cycle with IORDY
		8'd80:   ident = 16'h001E; // ATA-1..4
		default: ident = ((w >= 8'd13 && w <= 8'd19) || w == 8'd25 || w == 8'd26 ||
		                  (w >= 8'd34 && w <= 8'd46)) ? 16'h2020 : 16'h0000;
	endcase
endfunction
wire [15:0] idv = ident(idw);

// Data port byte-lane addressing
wire [1:0]  dbase     = be[1] ? 2'd0 : be[2] ? {hptr[1], 1'b0} : hptr[1:0];
wire [2:0]  nb        = be[1] ? 3'd4 : be[2] ? 3'd2 : 3'd1;
wire        unused_be = &{1'b0, be[3], be[0]};
wire [14:0] hnext     = hptr + {12'd0, nb};
wire        dsel      = sel && en && !srst && selected && !cs1 && reg_a == 3'd0 && drq;
wire        bus_live  = (s == S_SEL) || (s == S_RUN) || (s == S_ABORT);
wire        tf_cmd    = sel && en && we && (
                            (cs1 && (wd8[2] || srst)) ||
                            (!cs1 && !srst && reg_a == 3'd7 && (wd8 == 8'h90 || selected))
                        );

// 10-byte READ(10) / WRITE(10) CDB for active chunk
function automatic logic [7:0] cdb(input logic [3:0] i);
	case (i)
		4'd0:    cdb = wr ? 8'h2A : 8'h28;
		4'd2:    cdb = lba[31:24];
		4'd3:    cdb = lba[23:16];
		4'd4:    cdb = lba[15:8];
		4'd5:    cdb = lba[7:0];
		4'd8:    cdb = {2'd0, chunk};
		default: cdb = 8'h00;
	endcase
endfunction

wire [3:0] hb = multi ? mult : 4'd1;
function automatic logic [14:0] block_end(input logic [14:0] p, input logic [14:0] e);
	logic [14:0] step_b;
	step_b    = {2'd0, hb, 9'd0};
	block_end = (p + step_b > e) ? e : (p + step_b);
endfunction

function automatic logic [5:0] next_chunk(input logic [8:0] n);
	next_chunk = (n > CHUNK) ? 6'd32 : n[5:0];
endfunction

task automatic finish(input logic ok);
	bsy_s <= 1'b0;
	drdy  <= 1'b1;
	drq   <= 1'b0;
	errb  <= !ok;
	err   <= ok ? 8'h00 : 8'h40;
	if (ok && !is_id) begin
		scnt <= 8'h00;
		if (drv[6]) {drv[3:0], cyl_h, cyl_l, snum} <= end_lba[27:0];
	end
	is_id <= 1'b0;
	ipend <= !ok || wr || verify;
	s     <= S_IDLE;
endtask

task automatic advance();
	logic [8:0]  rest;
	logic [5:0]  nc;
	logic [14:0] ce;
	rest = left - {3'd0, chunk};
	nc   = next_chunk(rest);
	ce   = {nc, 9'd0};
	if (rest == 9'd0) s <= S_DONE;
	else begin
		left  <= rest;
		lba   <= lba + {26'd0, chunk};
		chunk <= nc;
		cend  <= ce;
		hptr  <= 15'd0;
		if (wr) begin
			hlen    <= block_end(15'd0, ce);
			drq     <= 1'b0;
			bsy_s   <= 1'b1;
			lat_cnt <= BLK_CYC;
			s       <= S_NEXT;
		end else begin
			s <= S_WANT;
		end
	end
endtask

always_ff @(posedge clk) begin
	bwe   <= 1'b0;
	ack   <= 1'b0;
	i_sel <= 1'b0;

	if (lat_cnt != 32'd0) lat_cnt <= lat_cnt - 32'd1;

	// ---- Sequential geometry divider (blocks / 1008 and blocks / (cur_heads * cur_spt))
	if (geom_prep) begin
		cur_spc   <= (cur_heads[0] ? {5'd0, cur_spt}          : 13'd0) +
		             (cur_heads[1] ? {4'd0, cur_spt, 1'b0}    : 13'd0) +
		             (cur_heads[2] ? {3'd0, cur_spt, 2'b00}   : 13'd0) +
		             (cur_heads[3] ? {2'd0, cur_spt, 3'b000}  : 13'd0) +
		             (cur_heads[4] ? {1'd0, cur_spt, 4'b0000} : 13'd0);
		blocks_q  <= blocks;
		div0_n    <= blocks;
		div1_n    <= blocks;
		div0_q    <= 32'd0;
		div1_q    <= 32'd0;
		div0_r    <= 13'd0;
		div1_r    <= 13'd0;
		div_cnt   <= 6'd32;
		geom_prep <= 1'b0;
		geom_run  <= 1'b1;
	end else if (geom_run) begin
		if (div_cnt != 6'd0) begin
			logic [13:0] r0_sh, r1_sh;
			r0_sh  = {div0_r, div0_n[31]};
			r1_sh  = {div1_r, div1_n[31]};
			div0_n <= {div0_n[30:0], 1'b0};
			div1_n <= {div1_n[30:0], 1'b0};
			if (r0_sh >= {1'b0, DEF_SPC}) begin
				div0_r <= 13'(r0_sh - {1'b0, DEF_SPC});
				div0_q <= {div0_q[30:0], 1'b1};
			end else begin
				div0_r <= r0_sh[12:0];
				div0_q <= {div0_q[30:0], 1'b0};
			end
			if (r1_sh >= {1'b0, cur_spc}) begin
				div1_r <= 13'(r1_sh - {1'b0, cur_spc});
				div1_q <= {div1_q[30:0], 1'b1};
			end else begin
				div1_r <= r1_sh[12:0];
				div1_q <= {div1_q[30:0], 1'b0};
			end
			div_cnt <= div_cnt - 6'd1;
		end else begin
			cyls_id <= (div0_q > 32'd16383) ? 16'd16383 : div0_q[15:0];
			if (div1_q > (chs_init ? 32'd65535 : 32'd16383)) begin
				cur_cyls <= chs_init ? 16'd65535 : 16'd16383;
				cur_cap  <= (chs_init ? {3'd0, cur_spc, 16'd0} : {5'd0, cur_spc, 14'd0}) - {19'd0, cur_spc};
			end else begin
				cur_cyls <= div1_q[15:0];
				cur_cap  <= blocks_q - {19'd0, div1_r};
			end
			geom_run <= 1'b0;
		end
	end else if (blocks != blocks_q && s == S_IDLE) begin
		geom_prep <= 1'b1;
	end

	// ---- PIO data port
	if (dsel) begin
		hptr <= hnext;
		if (we) begin
			for (int k = 0; k < 4; k++) begin
				if (k < {29'd0, nb}) begin
					logic [1:0] idx;
					idx = dbase + k[1:0];
					acc[{idx, 3'b000} +: 8] <= wdata[31 - 8 * k -: 8];
				end
			end
			if (hnext[1:0] == 2'd0 || hnext >= hlen) begin
				bwe <= 1'b1;
				bwa <= hptr[13:2];
				bwd <= acc;
				for (int k = 0; k < 4; k++) begin
					if (k < {29'd0, nb}) begin
						logic [1:0] idx;
						idx = dbase + k[1:0];
						bwd[{idx, 3'b000} +: 8] <= wdata[31 - 8 * k -: 8];
					end
				end
			end
		end
		if (hnext >= hlen && s == S_HOST) begin
			if (hnext >= cend) begin
				if (wr) begin
					drq   <= 1'b0;
					bsy_s <= 1'b1;
					s     <= S_WANT;
				end else if (left == {3'd0, chunk}) begin
					drq   <= 1'b0;
					bsy_s <= 1'b0;
					drdy  <= 1'b1;
					s     <= S_IDLE;
					if (!is_id) begin
						scnt <= 8'h00;
						if (drv[6]) {drv[3:0], cyl_h, cyl_l, snum} <= end_lba[27:0];
					end
					is_id <= 1'b0;
				end else begin
					drq   <= 1'b0;
					bsy_s <= 1'b1;
					advance();
				end
			end else begin
				drq     <= 1'b0;
				bsy_s   <= 1'b1;
				hlen    <= block_end(hnext, cend);
				lat_cnt <= BLK_CYC;
				s       <= S_NEXT;
			end
		end
	end

	// ---- Device Control (3F6)
	if (sel && en && we && cs1) begin
		nien <= wd8[1];
		srst <= wd8[2];
		if (wd8[2]) begin
			drv <= 8'h00; drq <= 1'b0; drdy <= 1'b1; errb <= 1'b0; err <= 8'h01;
			snum <= 8'h01; scnt <= 8'h01; cyl_l <= 8'h00; cyl_h <= 8'h00;
			ipend <= 1'b0; mult <= 4'd0; wr <= 1'b0; verify <= 1'b0; multi <= 1'b0; is_id <= 1'b0;
			cur_heads <= DEF_HEADS; cur_spt <= DEF_SPT; chs_init <= 1'b0;
			geom_prep <= 1'b1; geom_run <= 1'b0; abort_irq <= 1'b0;
			if (bus_live) begin
				s         <= S_ABORT;
				bsy_s     <= 1'b1;
				abort_sel <= (s == S_SEL) || (s == S_ABORT && abort_sel);
			end else begin
				s         <= S_IDLE;
				bsy_s     <= 1'b0;
				abort_sel <= 1'b0;
			end
		end else if (srst) begin
			drv <= 8'h00; drdy <= 1'b1; errb <= 1'b0; err <= 8'h01;
			snum <= 8'h01; scnt <= 8'h01; cyl_l <= 8'h00; cyl_h <= 8'h00;
		end
	end

	// ---- Taskfile registers (1F1-1F7)
	if (sel && en && we && !cs1) begin
		if (reg_a == 3'd6) drv <= wd8;
		else if (!srst) case (reg_a)
			3'd1: features <= wd8;
			3'd2: scnt     <= wd8;
			3'd3: snum     <= wd8;
			3'd4: cyl_l    <= wd8;
			3'd5: cyl_h    <= wd8;
			3'd7: begin
				if (wd8 == 8'h90) begin
					// ATA-2 9.10: EXECUTE DEVICE DIAGNOSTIC runs on both devices and selects Device 0
					drv <= 8'h00; snum <= 8'h01; scnt <= 8'h01; cyl_l <= 8'h00; cyl_h <= 8'h00;
					err <= 8'h01; errb <= 1'b0; drdy <= 1'b1; drq <= 1'b0;
					wr <= 1'b0; verify <= 1'b0; multi <= 1'b0; is_id <= 1'b0;
					if (bus_live) begin
						s         <= S_ABORT;
						bsy_s     <= 1'b1;
						ipend     <= 1'b0;
						abort_irq <= (UNIT == 1'b0);
						abort_sel <= (s == S_SEL) || (s == S_ABORT && abort_sel);
					end else begin
						s         <= S_IDLE;
						bsy_s     <= 1'b0;
						ipend     <= (UNIT == 1'b0);
						abort_irq <= 1'b0;
						abort_sel <= 1'b0;
					end
				end else if (selected && !bus_live) begin
					ipend   <= 1'b0;
					errb    <= 1'b0;
					err     <= 8'h00;
					drq     <= 1'b0;
					bsy_s   <= 1'b0;
					wr      <= 1'b0;
					verify  <= 1'b0;
					multi   <= 1'b0;
					is_id   <= 1'b0;
					s       <= S_IDLE;
					lat_cnt <= LAT_CYC;
					case (wd8)
						8'hEC: begin
							s      <= S_ID;
							bsy_s  <= 1'b1;
							idw    <= 8'd0;
							stat_b <= 8'h00;
							is_id  <= 1'b1;
						end
						8'h20, 8'h21, 8'h30, 8'h31, 8'h3C, 8'h40, 8'h41, 8'hC4, 8'hC5: begin
							logic [8:0]  n0;
							logic [5:0]  nc0;
							logic [14:0] c0;
							logic [14:0] hb0;
							logic        w0, m0;
							n0  = (scnt == 8'd0) ? 9'd256 : {1'b0, scnt};
							nc0 = next_chunk(n0);
							c0  = {nc0, 9'd0};
							w0  = (wd8 == 8'h30) || (wd8 == 8'h31) || (wd8 == 8'h3C) || (wd8 == 8'hC5);
							m0  = wd8[7];
							hb0 = {2'd0, (m0 ? mult : 4'd1), 9'd0};
							wr     <= w0;
							verify <= wd8[6] && !wd8[7];
							multi  <= m0;
							left   <= n0;
							chunk  <= nc0;
							hptr   <= 15'd0;
							cend   <= c0;
							hlen   <= (hb0 > c0) ? c0 : hb0;
							if (m0 && mult == 4'd0) begin
								errb  <= 1'b1;
								err   <= 8'h04;
								drdy  <= 1'b1;
								ipend <= 1'b1;
							end else if (!drv[6] && chs_bad) begin
								errb  <= 1'b1;
								err   <= 8'h10;
								drdy  <= 1'b1;
								ipend <= 1'b1;
							end else if (drv[6]) begin
								lba        <= {4'd0, drv[3:0], cyl_h, cyl_l, snum};
								prep_phase <= 2'd2;
								bsy_s      <= 1'b1;
								s          <= S_PREP;
							end else begin
								lba        <= {28'd0, drv[3:0]};
								mul_mc     <= {13'd0, cyl_h, cyl_l};
								mul_mp     <= {3'd0, cur_heads};
								prep_cnt   <= 4'd5;
								prep_phase <= 2'd0;
								bsy_s      <= 1'b1;
								s          <= S_PREP;
							end
						end
						8'hC6: begin
							drdy  <= 1'b1;
							ipend <= 1'b1;
							if (scnt == 8'd0) begin
								mult <= 4'd0;
							end else if (scnt == 8'd1 || scnt == 8'd2 || scnt == 8'd4 || scnt == 8'd8) begin
								mult <= scnt[3:0];
							end else begin
								mult <= 4'd0;
								errb <= 1'b1;
								err  <= 8'h04;
							end
						end
						8'h91: begin
							if (scnt == 8'd0) begin
								drdy  <= 1'b1;
								errb  <= 1'b1;
								err   <= 8'h04;
								ipend <= 1'b1;
							end else begin
								cur_heads <= {1'b0, drv[3:0]} + 5'd1;
								cur_spt   <= scnt;
								chs_init  <= 1'b1;
								geom_prep <= 1'b1;
								geom_run  <= 1'b0;
								bsy_s     <= 1'b1;
								s         <= S_GEOM;
							end
						end
						8'hEF: begin
							logic bad_mode;
							bad_mode = (scnt[7:3] == 5'b00000 && scnt[2:0] > 3'd1) ||
							           (scnt[7:3] == 5'b00001 && scnt[2:0] > 3'd4) ||
							           (scnt[7:3] > 5'b00001);
							drdy  <= 1'b1;
							ipend <= 1'b1;
							if (features == 8'h03 && bad_mode) begin
								errb <= 1'b1;
								err  <= 8'h04;
							end
						end
						8'h10, 8'h11, 8'h12, 8'h13, 8'h14, 8'h15, 8'h16, 8'h17,
						8'h18, 8'h19, 8'h1A, 8'h1B, 8'h1C, 8'h1D, 8'h1E, 8'h1F,
						8'h70, 8'h71, 8'h72, 8'h73, 8'h74, 8'h75, 8'h76, 8'h77,
						8'h78, 8'h79, 8'h7A, 8'h7B, 8'h7C, 8'h7D, 8'h7E, 8'h7F,
						8'hE0, 8'hE1, 8'hE2, 8'hE3, 8'hE5, 8'hE6, 8'hE7: begin
							drdy  <= 1'b1;
							ipend <= 1'b1;
						end
						default: begin
							drdy  <= 1'b1;
							errb  <= 1'b1;
							err   <= 8'h04;
							ipend <= 1'b1;
						end
					endcase
				end
			end
			default: ;
		endcase
	end

	if (sel && en && !we && !cs1 && reg_a == 3'd7 && selected) ipend <= 1'b0;

	// ---- Command state machine
	if (!tf_cmd) case (s)
		S_GEOM: if (!geom_busy) begin
			bsy_s <= 1'b0;
			drdy  <= 1'b1;
			ipend <= 1'b1;
			s     <= S_IDLE;
		end
		S_PREP: case (prep_phase)
			2'd0: if (prep_cnt != 4'd0) begin
				if (mul_mp[0]) lba <= lba + {3'd0, mul_mc};
				mul_mc   <= {mul_mc[27:0], 1'b0};
				mul_mp   <= {1'b0, mul_mp[7:1]};
				prep_cnt <= prep_cnt - 4'd1;
			end else begin
				mul_mc     <= {8'd0, lba[20:0]};
				mul_mp     <= cur_spt;
				lba        <= {24'd0, snum} - 32'd1;
				prep_cnt   <= 4'd8;
				prep_phase <= 2'd1;
			end
			2'd1: if (prep_cnt != 4'd0) begin
				if (mul_mp[0]) lba <= lba + {3'd0, mul_mc};
				mul_mc   <= {mul_mc[27:0], 1'b0};
				mul_mp   <= {1'b0, mul_mp[7:1]};
				prep_cnt <= prep_cnt - 4'd1;
			end else begin
				prep_phase <= 2'd2;
			end
			default: begin
				end_lba <= lba[27:0] + {19'd0, left} - 28'd1;
				if ({1'b0, lba} + {24'd0, left} > {1'b0, blocks}) begin
					bsy_s <= 1'b0;
					drdy  <= 1'b1;
					errb  <= 1'b1;
					err   <= 8'h10;
					ipend <= 1'b1;
					s     <= S_IDLE;
				end else if (wr) begin
					bsy_s <= 1'b0;
					drq   <= 1'b1;
					s     <= S_HOST;
				end else begin
					s <= S_WANT;
				end
			end
		endcase
		S_ID: if (!geom_busy) begin
			if (!idw[0]) acc[15:0] <= idv;
			else begin
				bwe <= 1'b1;
				bwa <= {5'b00000, idw[7:1]};
				bwd <= {idv, acc[15:0]};
			end
			if (idw != 8'd255 || lat_ok) idw <= idw + 8'd1;
			if (idw == 8'd255 && lat_ok) begin
				bsy_s <= 1'b0;
				drq   <= 1'b1;
				hptr  <= 15'd0;
				bra   <= 12'd0;
				hlen  <= 15'd512;
				cend  <= 15'd512;
				ipend <= 1'b1;
				s     <= S_HOST;
				wr    <= 1'b0;
				multi <= 1'b0;
				left  <= 9'd1;
				chunk <= 6'd1;
			end
		end
		S_WANT: if (grant && !bsy && lat_ok) begin
			i_sel  <= 1'b1;
			s      <= S_SEL;
			ci     <= 4'd0;
			tptr   <= 14'd0;
			bra    <= 12'd0;
			stat_b <= 8'h00;
		end
		S_SEL: begin
			if (sel_fail) begin stat_b <= 8'h02; s <= S_DONE; end
			else if (sel_done) s <= S_RUN;
		end
		S_RUN: begin
			if (!bsy && !req) begin
				if (stat_b != 8'h00) s <= S_DONE;
				else if (wr || verify) advance();
				else begin
					hptr  <= 15'd0;
					hlen  <= block_end(15'd0, cend);
					drq   <= 1'b1;
					bsy_s <= 1'b0;
					ipend <= 1'b1;
					s     <= S_HOST;
				end
			end else if (req && !ack) begin
				case (phase)
					P_CMD: begin
						idata <= cdb(ci);
						ack   <= 1'b1;
						ci    <= ci + 4'd1;
					end
					P_DIN: begin
						acc[{tptr[1:0], 3'b000} +: 8] <= tdata;
						bwe <= 1'b1;
						bwa <= tptr[13:2];
						bwd <= acc;
						bwd[{tptr[1:0], 3'b000} +: 8] <= tdata;
						tptr <= tptr + 14'd1;
						ack  <= 1'b1;
					end
					P_DOUT: begin
						bra   <= tptr[13:2];
						idata <= brq[{tptr[1:0], 3'b000} +: 8];
						if (bra == tptr[13:2] && bra_q == tptr[13:2]) begin
							ack  <= 1'b1;
							tptr <= tptr + 14'd1;
						end
					end
					P_STAT: begin
						stat_b <= tdata;
						ack    <= 1'b1;
					end
					default: ack <= 1'b1;
				endcase
			end
		end
		S_HOST: ;
		S_NEXT: if (lat_ok) begin
			bsy_s <= 1'b0;
			drq   <= 1'b1;
			ipend <= 1'b1;
			s     <= S_HOST;
		end
		S_DONE: if (lat_ok) finish(stat_b == 8'h00);
		S_ABORT: begin
			if (abort_sel) begin
				if (sel_fail) begin
					abort_sel <= 1'b0;
					bsy_s     <= 1'b0;
					ipend     <= abort_irq & ~srst;
					abort_irq <= 1'b0;
					s         <= S_IDLE;
				end else if (sel_done || bsy) begin
					abort_sel <= 1'b0;
				end
			end else if (!bsy && !req) begin
				bsy_s     <= 1'b0;
				ipend     <= abort_irq & ~srst;
				abort_irq <= 1'b0;
				s         <= S_IDLE;
			end else if (req && !ack) begin
				idata <= 8'h00;
				ack   <= 1'b1;
			end
		end
		default: ;
	endcase

	if (reset || !en) begin
		s <= S_IDLE; drq <= 1'b0; bsy_s <= 1'b0; drdy <= 1'b1; errb <= 1'b0; err <= 8'h01;
		features <= 8'h00; snum <= 8'h01; scnt <= 8'h01; cyl_l <= 8'h00; cyl_h <= 8'h00;
		ipend <= 1'b0; drv <= 8'h00; nien <= 1'b0; srst <= 1'b0; lat_cnt <= 32'd0;
		mult <= 4'd0; wr <= 1'b0; verify <= 1'b0; multi <= 1'b0; is_id <= 1'b0;
		abort_irq <= 1'b0; abort_sel <= 1'b0; lba <= 32'd0; end_lba <= 28'd0;
		prep_phase <= 2'd0; prep_cnt <= 4'd0; mul_mc <= 29'd0; mul_mp <= 8'd0;
		left <= 9'd0; chunk <= 6'd0; hptr <= 15'd0; hlen <= 15'd0; cend <= 15'd0;
		tptr <= 14'd0; acc <= 32'd0; ci <= 4'd0; stat_b <= 8'h00; idw <= 8'd0;
		bra <= 12'd0; idata <= 8'h00;
		cur_heads <= DEF_HEADS; cur_spt <= DEF_SPT; chs_init <= 1'b0; cur_spc <= DEF_SPC;
		cyls_id <= 16'd0; cur_cyls <= 16'd0; cur_cap <= 32'd0; blocks_q <= 32'd0;
		geom_prep <= en & ~reset; geom_run <= 1'b0; div_cnt <= 6'd0;
		div0_n <= 32'd0; div0_q <= 32'd0; div0_r <= 13'd0;
		div1_n <= 32'd0; div1_q <= 32'd0; div1_r <= 13'd0;
	end
end

assign want     = (s == S_WANT) || (s == S_SEL) || (s == S_RUN) || (s == S_ABORT);
assign i_sel_id = DISK_ID;

wire [1:0] db0 = dbase;
wire [1:0] db1 = dbase + 2'd1;

always_ff @(posedge clk) if (sel) begin
	logic [7:0] v;
	if (!en || !selected) v = 8'h00;
	else if (cs1) v = status;
	else case (reg_a)
		3'd1:    v = err;
		3'd2:    v = scnt;
		3'd3:    v = snum;
		3'd4:    v = cyl_l;
		3'd5:    v = cyl_h;
		3'd6:    v = drv | 8'hA0;
		default: v = status;
	endcase
	if (en && selected && !cs1 && reg_a == 3'd0)
		rdata <= {brq[{db0, 3'b000} +: 8], brq[{db1, 3'b000} +: 8], brq[23:16], brq[31:24]};
	else
		rdata <= {4{v}};
end

endmodule
`default_nettype wire
