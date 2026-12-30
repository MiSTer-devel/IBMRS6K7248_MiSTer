`default_nettype none
//============================================================================
//  IBMRS6K7248 - SFF-8020i ATAPI CD-ROM controller (secondary IDE master,
//  ports 0x170..0x177 and 0x376 behind Fire Coral on Power Series 830/850)
//
//  Implements an SFF-8020i Rev 2.6 / ANSI X3.221 (ATA-2) packet master
//  bridging 12-byte ATAPI packets to IBMRS6K7248_scsitgt target ID 3 through
//  a 4 KB M10K sector buffer:
//    - 1F0 data (8/16/32-bit PIO), 1F1 error/features, 1F2 interrupt reason /
//      sector count, 1F3 sector, 1F4/1F5 byte count low/high, 1F6 drive/head,
//      1F7 status/command, 3F6 alternate status / device control (nIEN, SRST)
//    - Commands: PACKET (A0h, DATA IN and DATA OUT), IDENTIFY PACKET DEVICE
//      (A1h), DEVICE RESET (08h), EXECUTE DEVICE DIAGNOSTIC (90h, independent
//      of DRV bit), IDENTIFY DEVICE (ECh, aborted with 01/01/14/EB signature),
//      SET FEATURES (EFh, PIO transfer modes accepted, DMA modes aborted),
//      power/standby/flush commands; mid-packet SRST/08h/90h drains the
//      shared SCSI target bus cleanly before returning to idle.
//============================================================================

module IBMRS6K7248_atapi #(
	parameter int unsigned CLK_HZ = 70_000_000
) (
	input  logic        clk,
	input  logic        reset,
	input  logic        en,

	input  logic        sel,                   // 1F0-1F7 (cs1 = 0) or 3F6 (cs1 = 1)
	input  logic        cs1,
	input  logic        we,
	input  logic [2:0]  reg_a,
	input  logic [3:0]  be,                    // data port byte enables (bit 3 = lane 0)
	input  logic [7:0]  wd8,
	input  logic [31:0] wdata,
	output logic [31:0] rdata,
	output logic        irq,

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

localparam logic [2:0]  CD_ID      = 3'd3;
localparam logic [2:0]  P_DOUT     = 3'b000, P_DIN = 3'b001, P_CMD = 3'b010, P_STAT = 3'b011;
localparam int unsigned LATENCY_US = 2000;
localparam logic [31:0] LAT_CYC    = 32'(CLK_HZ / 1_000_000) * 32'(LATENCY_US);

// Taskfile state
logic [7:0] features, err, scnt, ireason, sect, bcl, bch, drv;
logic       bsy_s, drdy, drq, errb, nien, srst, ipend;
wire        dev1   = drv[4];
assign      irq    = ipend & ~nien & ~dev1;
wire  [7:0] status = srst ? 8'h80 : {bsy_s, drdy, 1'b0, 1'b1, drq, 2'b00, errb};

typedef enum logic [3:0] {
	A_IDLE, A_ID, A_PKT, A_WANT, A_SEL, A_RUN, A_HOST, A_FILL, A_END, A_ABORT
} ast_t;
ast_t        a;
logic        pkt;
logic        out_dir;
logic        abort_irq, abort_sel;
logic [15:0] limit;
wire  [12:0] lim_e = (limit == 16'd0 || limit > 16'd4096) ? 13'd4096 :
                     (limit == 16'd1)                     ? 13'd2    : {limit[12:1], 1'b0};
logic [12:0] hptr, hlen;
logic [12:0] tptr;
logic [31:0] acc;
logic [3:0]  ci;
logic [7:0]  cdb_op;
logic [15:0] dout_rem;
logic [7:0]  stat_b;
logic [7:0]  idw;
logic [31:0] lat_cnt;
wire         lat_ok = (lat_cnt == 32'd0);

// 4 KB PIO/packet buffer in M10K
(* ramstyle = "M10K" *) logic [31:0] buf_mem [1024];
initial begin
	for (int i = 0; i < 1024; i++) buf_mem[i] = 32'd0;
end

logic [9:0]  bwa, bra, bra_q;
logic [31:0] bwd, brq;
logic        bwe;
wire         host_rd = (a == A_HOST) && !out_dir;
wire  [9:0]  rda     = host_rd ? hptr[11:2] : bra;

always_ff @(posedge clk) begin
	if (bwe) buf_mem[bwa] <= bwd;
	brq   <= buf_mem[rda];
	bra_q <= rda;
end

// SFF-8020i IDENTIFY PACKET DEVICE words
function automatic logic [15:0] ident(input logic [7:0] w);
	case (w)
		8'd0:    ident = 16'h85C0; // ATAPI CD-ROM, removable, 12-byte packet
		8'd10:   ident = 16'h3030; 8'd11: ident = 16'h3030; 8'd12: ident = 16'h3031;
		8'd23:   ident = 16'h312E; 8'd24: ident = 16'h3030;
		8'd27:   ident = 16'h4942; 8'd28: ident = 16'h4D20; 8'd29: ident = 16'h4344;
		8'd30:   ident = 16'h524D; 8'd31: ident = 16'h3030; 8'd32: ident = 16'h3230; 8'd33: ident = 16'h3320;
		8'd49:   ident = 16'h0A00; // IORDY + LBA supported
		8'd51:   ident = 16'h0200; // PIO timing mode 2
		8'd53:   ident = 16'h0002; // words 64-70 valid
		8'd64:   ident = 16'h0003; // PIO modes 3, 4
		8'd67:   ident = 16'd120;  // 120 ns min PIO cycle without IORDY
		8'd68:   ident = 16'd120;  // 120 ns min PIO cycle with IORDY
		8'd80:   ident = 16'h001E; // ATA/ATAPI-4
		default: ident = ((w >= 8'd13 && w <= 8'd19) || w == 8'd25 || w == 8'd26 ||
		                  (w >= 8'd34 && w <= 8'd46)) ? 16'h2020 : 16'h0000;
	endcase
endfunction
wire [15:0] idv = ident(idw);

// Data port byte-lane addressing
wire [1:0]  dbase     = be[1] ? 2'd0 : be[2] ? {hptr[1], 1'b0} : hptr[1:0];
wire [2:0]  nb        = be[1] ? 3'd4 : be[2] ? 3'd2 : 3'd1;
wire        unused_be = &{1'b0, be[3], be[0]};
wire [12:0] hnext     = hptr + {10'd0, nb};
wire        dsel      = sel && en && !srst && !dev1 && !cs1 && reg_a == 3'd0 && drq;
wire        bus_live  = (a == A_SEL) || (a == A_ABORT) || (pkt && (bsy || req));
wire        tf_cmd    = sel && en && we && (
                            (cs1 && (wd8[2] || srst)) ||
                            (!cs1 && !srst && reg_a == 3'd7 && (wd8 == 8'h90 || !dev1))
                        );

always_ff @(posedge clk) begin
	bwe   <= 1'b0;
	ack   <= 1'b0;
	i_sel <= 1'b0;

	if (lat_cnt != 32'd0) lat_cnt <= lat_cnt - 32'd1;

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
				bwa <= hptr[11:2];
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
		if (hnext >= hlen) begin
			drq <= 1'b0;
			if (a == A_PKT) begin
				a       <= A_WANT;
				bsy_s   <= 1'b1;
				pkt     <= 1'b1;
				lat_cnt <= LAT_CYC;
			end else if (a == A_HOST) begin
				if (!pkt) begin
					a     <= A_IDLE;
					bsy_s <= 1'b0;
				end else begin
					bsy_s <= 1'b1;
					hptr  <= 13'd0;
					bra   <= 10'd0;
					a     <= out_dir ? A_RUN : A_FILL;
				end
			end
		end
	end

	// ---- Device Control (3F6 / 376)
	if (sel && en && we && cs1) begin
		nien <= wd8[1];
		srst <= wd8[2];
		if (wd8[2]) begin
			drv <= 8'h00; drq <= 1'b0; drdy <= 1'b1; errb <= 1'b0; err <= 8'h01;
			sect <= 8'h01; scnt <= 8'h01; ireason <= 8'h01; bcl <= 8'h14; bch <= 8'hEB;
			ipend <= 1'b0; out_dir <= 1'b0; tptr <= 13'd0; abort_irq <= 1'b0;
			if (bus_live) begin
				a         <= A_ABORT;
				pkt       <= 1'b1;
				bsy_s     <= 1'b1;
				abort_sel <= (a == A_SEL) || (a == A_ABORT && abort_sel);
			end else begin
				a         <= A_IDLE;
				pkt       <= 1'b0;
				bsy_s     <= 1'b0;
				abort_sel <= 1'b0;
			end
		end else if (srst) begin
			drv <= 8'h00; drdy <= 1'b1; errb <= 1'b0; err <= 8'h01;
			sect <= 8'h01; scnt <= 8'h01; ireason <= 8'h01; bcl <= 8'h14; bch <= 8'hEB;
		end
	end

	// ---- Taskfile registers (1F1-1F7 / 171-177)
	if (sel && en && we && !cs1) begin
		if (reg_a == 3'd6) drv <= wd8;
		else if (!srst) case (reg_a)
			3'd1: features <= wd8;
			3'd2: scnt     <= wd8;
			3'd3: sect     <= wd8;
			3'd4: bcl      <= wd8;
			3'd5: bch      <= wd8;
			3'd7: begin
				if (wd8 == 8'h90) begin
					// ATA-2 9.10: EXECUTE DEVICE DIAGNOSTIC runs regardless of DRV and selects Device 0
					drv <= 8'h00; sect <= 8'h01; scnt <= 8'h01; ireason <= 8'h01; bcl <= 8'h14; bch <= 8'hEB;
					err <= 8'h01; errb <= 1'b0; drdy <= 1'b1; drq <= 1'b0; out_dir <= 1'b0; tptr <= 13'd0;
					if (bus_live) begin
						a         <= A_ABORT;
						pkt       <= 1'b1;
						bsy_s     <= 1'b1;
						ipend     <= 1'b0;
						abort_irq <= 1'b1;
						abort_sel <= (a == A_SEL) || (a == A_ABORT && abort_sel);
					end else begin
						a         <= A_IDLE;
						pkt       <= 1'b0;
						bsy_s     <= 1'b0;
						ipend     <= 1'b1;
						abort_irq <= 1'b0;
						abort_sel <= 1'b0;
					end
				end else if (!dev1) begin
					if (wd8 == 8'h08) begin
						// SFF-8020i DEVICE RESET: signature + DRDY=1, no INTRQ
						sect <= 8'h01; scnt <= 8'h01; ireason <= 8'h01; bcl <= 8'h14; bch <= 8'hEB;
						err <= 8'h01; errb <= 1'b0; drdy <= 1'b1; drq <= 1'b0; out_dir <= 1'b0; tptr <= 13'd0;
						ipend <= 1'b0; abort_irq <= 1'b0;
						if (bus_live) begin
							a         <= A_ABORT;
							pkt       <= 1'b1;
							bsy_s     <= 1'b1;
							abort_sel <= (a == A_SEL) || (a == A_ABORT && abort_sel);
						end else begin
							a         <= A_IDLE;
							pkt       <= 1'b0;
							bsy_s     <= 1'b0;
							abort_sel <= 1'b0;
						end
					end else if (!bus_live) begin
						ipend   <= 1'b0;
						errb    <= 1'b0;
						err     <= 8'h00;
						drq     <= 1'b0;
						bsy_s   <= 1'b0;
						pkt     <= 1'b0;
						out_dir <= 1'b0;
						tptr    <= 13'd0;
						a       <= A_IDLE;
						lat_cnt <= LAT_CYC;
						case (wd8)
							8'hA0: begin
								a       <= A_PKT;
								drq     <= 1'b1;
								hptr    <= 13'd0;
								hlen    <= 13'd12;
								ireason <= 8'h01;
								limit   <= {bch, bcl};
							end
							8'hA1: begin
								a     <= A_ID;
								bsy_s <= 1'b1;
								idw   <= 8'd0;
								drdy  <= 1'b1;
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
							8'hE0, 8'hE1, 8'hE3, 8'hE5, 8'hE7, 8'h91: begin
								drdy  <= 1'b1;
								ipend <= 1'b1;
							end
							default: begin
								errb  <= 1'b1;
								err   <= 8'h04;
								ipend <= 1'b1;
								drdy  <= 1'b1;
								if (wd8 == 8'hEC) begin
									sect    <= 8'h01;
									ireason <= 8'h01;
									bcl     <= 8'h14;
									bch     <= 8'hEB;
								end
							end
						endcase
					end
				end
			end
			default: ;
		endcase
	end

	// Primary Status read on selected Device 0 clears INTRQ
	if (sel && en && !we && !cs1 && reg_a == 3'd7 && !dev1) ipend <= 1'b0;

	// ---- Packet / Identify / Abort engine
	if (!tf_cmd) case (a)
		A_ID: begin
			if (!idw[0]) acc[15:0] <= idv;
			else begin
				bwe <= 1'b1;
				bwa <= {3'b000, idw[7:1]};
				bwd <= {idv, acc[15:0]};
			end
			if (idw != 8'd255 || lat_ok) idw <= idw + 8'd1;
			if (idw == 8'd255 && lat_ok) begin
				bsy_s   <= 1'b0;
				drq     <= 1'b1;
				hptr    <= 13'd0;
				hlen    <= 13'd512;
				ireason <= 8'h02;
				ipend   <= 1'b1;
				a       <= A_HOST;
				out_dir <= 1'b0;
			end
		end
		A_WANT: if (grant && !bsy) begin
			i_sel    <= 1'b1;
			a        <= A_SEL;
			ci       <= 4'd0;
			tptr     <= 13'd0;
			bra      <= 10'd0;
			stat_b   <= 8'h00;
			cdb_op   <= 8'h00;
			dout_rem <= 16'd0;
		end
		A_SEL: begin
			if (sel_fail) begin a <= A_END; stat_b <= 8'h02; end
			else if (sel_done) a <= A_RUN;
		end
		A_RUN: begin
			if (!bsy && !req) a <= A_END;
			else if (req && !ack) begin
				case (phase)
					P_CMD: begin
						logic [9:0] cmd_wa;
						logic [7:0] cb;
						cmd_wa = {8'd0, ci[3:2]};
						cb     = brq[{ci[1:0], 3'b000} +: 8];
						bra    <= cmd_wa;
						idata  <= cb;
						if (bra == cmd_wa && bra_q == cmd_wa) begin
							ack <= 1'b1;
							ci  <= ci + 4'd1;
							if (ci == 4'd0) cdb_op <= cb;
							if (ci == 4'd4 && cdb_op == 8'h15) dout_rem <= {8'd0, cb};
							if (ci == 4'd7 && cdb_op == 8'h55) dout_rem[15:8] <= cb;
							if (ci == 4'd8 && cdb_op == 8'h55) dout_rem[7:0]  <= cb;
						end
					end
					P_DIN: begin
						acc[{tptr[1:0], 3'b000} +: 8] <= tdata;
						bwe <= 1'b1;
						bwa <= tptr[11:2];
						bwd <= acc;
						bwd[{tptr[1:0], 3'b000} +: 8] <= tdata;
						tptr <= tptr + 13'd1;
						ack  <= 1'b1;
						if (tptr + 13'd1 >= lim_e) begin
							a       <= A_HOST;
							out_dir <= 1'b0;
						end
					end
					P_DOUT: begin
						if (!out_dir) begin
							if (lat_ok) begin
								logic [12:0] req_n;
								req_n    = (dout_rem != 16'd0 && dout_rem < {3'd0, lim_e}) ? dout_rem[12:0] : lim_e;
								out_dir  <= 1'b1;
								a        <= A_HOST;
								drq      <= 1'b1;
								hptr     <= 13'd0;
								tptr     <= 13'd0;
								hlen     <= req_n;
								bcl      <= req_n[7:0];
								bch      <= {3'd0, req_n[12:8]};
								ireason  <= 8'h00;
								bsy_s    <= 1'b0;
								ipend    <= 1'b1;
								dout_rem <= (dout_rem >= {3'd0, req_n}) ? (dout_rem - {3'd0, req_n}) : 16'd0;
							end
						end else begin
							bra   <= tptr[11:2];
							idata <= brq[{tptr[1:0], 3'b000} +: 8];
							if (bra == tptr[11:2] && bra_q == tptr[11:2]) begin
								ack  <= 1'b1;
								tptr <= tptr + 13'd1;
								if (tptr + 13'd1 >= hlen) begin
									tptr    <= 13'd0;
									out_dir <= 1'b0;
									lat_cnt <= LAT_CYC;
								end
							end
						end
					end
					P_STAT: begin
						stat_b <= tdata;
						ack    <= 1'b1;
					end
					default: ack <= 1'b1;
				endcase
				if (phase != P_DIN && tptr != 13'd0 && !out_dir) a <= A_HOST;
			end
		end
		A_HOST: begin
			if (pkt && !drq && !out_dir && tptr != 13'd0 && lat_ok) begin
				if (tptr[1:0] != 2'd0) begin
					bwe <= 1'b1;
					bwa <= tptr[11:2];
					bwd <= acc;
				end
				drq     <= 1'b1;
				hptr    <= 13'd0;
				hlen    <= tptr;
				bcl     <= tptr[7:0];
				bch     <= {3'd0, tptr[12:8]};
				ireason <= 8'h02;
				bsy_s   <= 1'b0;
				ipend   <= 1'b1;
				tptr    <= 13'd0;
			end
		end
		A_FILL: begin
			bsy_s <= 1'b1;
			a     <= A_RUN;
		end
		A_END: if (lat_ok) begin
			bsy_s   <= 1'b0;
			drdy    <= 1'b1;
			drq     <= 1'b0;
			pkt     <= 1'b0;
			ireason <= 8'h03;
			errb    <= (stat_b != 8'h00);
			err     <= (stat_b != 8'h00) ? 8'h54 : 8'h00;
			ipend   <= 1'b1;
			a       <= A_IDLE;
		end
		A_ABORT: begin
			if (abort_sel) begin
				if (sel_fail) begin
					abort_sel <= 1'b0;
					pkt       <= 1'b0;
					bsy_s     <= 1'b0;
					ipend     <= abort_irq & ~srst;
					abort_irq <= 1'b0;
					a         <= A_IDLE;
				end else if (sel_done || bsy) begin
					abort_sel <= 1'b0;
				end
			end else if (!bsy && !req) begin
				pkt       <= 1'b0;
				bsy_s     <= 1'b0;
				ipend     <= abort_irq & ~srst;
				abort_irq <= 1'b0;
				a         <= A_IDLE;
			end else if (req && !ack) begin
				idata <= 8'h00;
				ack   <= 1'b1;
			end
		end
		default: ;
	endcase

	if (reset || !en) begin
		a <= A_IDLE; pkt <= 1'b0; drq <= 1'b0; bsy_s <= 1'b0; drdy <= 1'b1; errb <= 1'b0; err <= 8'h01;
		features <= 8'h00; scnt <= 8'h01; sect <= 8'h01; ireason <= 8'h01; bcl <= 8'h14; bch <= 8'hEB;
		ipend <= 1'b0; out_dir <= 1'b0; abort_irq <= 1'b0; abort_sel <= 1'b0;
		limit <= 16'd0; hptr <= 13'd0; hlen <= 13'd0; tptr <= 13'd0; acc <= 32'd0;
		ci <= 4'd0; cdb_op <= 8'h00; dout_rem <= 16'd0; stat_b <= 8'h00; idw <= 8'd0;
		drv <= 8'h00; nien <= 1'b0; srst <= 1'b0; lat_cnt <= 32'd0; bra <= 10'd0; idata <= 8'h00;
	end
end

assign want     = pkt || (a == A_ABORT);
assign i_sel_id = CD_ID;

wire [1:0] db0 = dbase;
wire [1:0] db1 = dbase + 2'd1;

always_ff @(posedge clk) if (sel) begin
	logic [7:0] v;
	if (!en || dev1) v = 8'h00;
	else if (cs1) v = status;
	else case (reg_a)
		3'd1:    v = err;
		3'd2:    v = ireason;
		3'd3:    v = sect;
		3'd4:    v = bcl;
		3'd5:    v = bch;
		3'd6:    v = drv | 8'hA0;
		default: v = status;
	endcase
	if (en && !dev1 && !cs1 && reg_a == 3'd0)
		rdata <= {brq[{db0, 3'b000} +: 8], brq[{db1, 3'b000} +: 8], brq[23:16], brq[31:24]};
	else
		rdata <= {4{v}};
end

endmodule
`default_nettype wire
