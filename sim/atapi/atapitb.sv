`default_nettype none
// ATAPI CD-ROM unit bench top: IBMRS6K7248_atapi driving IBMRS6K7248_scsitgt
module atapitb (
	input  logic        clk,
	input  logic        clk_h,
	input  logic        rst,
	input  logic        sel,
	input  logic        cs1,
	input  logic        we,
	input  logic [2:0]  reg_a,
	input  logic [3:0]  be,
	input  logic [31:0] wdata,
	output logic [31:0] rdata,
	output logic        irq,
	output logic        sb_bsy_mon,
	output logic [31:0] sd_lba [3],
	output logic [5:0]  sd_blk_cnt [3],
	output logic [2:0]  sd_rd,
	output logic [2:0]  sd_wr,
	input  logic [2:0]  sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic [7:0]  sd_buff_dout,
	input  logic        sd_buff_wr,
	input  logic [31:0] img_blocks [3]
);

logic       i_sel, sel_done, sel_fail, bsy, req, ack, want, act;
logic [2:0] sel_id, phase;
logic [7:0] tdata, idata;
logic [7:0] din [3];
logic signed [15:0] cd_l, cd_r;
wire        unused_ok = &{1'b0, want, act, din[0], din[1], din[2]};

assign sb_bsy_mon = bsy;

IBMRS6K7248_atapi #(.CLK_HZ(1_000_000)) atapi (
	.clk(clk), .reset(rst), .en(1'b1),
	.sel(sel), .cs1(cs1), .we(we), .reg_a(reg_a), .be(be), .wd8(wdata[31:24]), .wdata(wdata),
	.rdata(rdata), .irq(irq),
	.want(want), .grant(1'b1), .i_sel(i_sel), .i_sel_id(sel_id),
	.sel_done(sel_done), .sel_fail(sel_fail), .bsy(bsy), .req(req),
	.phase(phase), .tdata(tdata), .ack(ack), .idata(idata)
);

IBMRS6K7248_scsitgt scsi (
	.clk(clk), .rst(rst), .clk_h(clk_h),
	.sel(i_sel), .sel_id(sel_id), .sel_atn(1'b0),
	.sel_done(sel_done), .sel_fail(sel_fail), .bsy(bsy), .req(req),
	.phase(phase), .tdata(tdata), .ack(ack), .idata(idata),
	.ackhold(1'b0), .atn(1'b0), .brst(1'b0),
	.img_present(3'b111), .img_blocks(img_blocks),
	.sd_lba(sd_lba), .sd_blk_cnt(sd_blk_cnt), .sd_rd(sd_rd), .sd_wr(sd_wr), .sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr), .sd_buff_dout(sd_buff_dout), .sd_buff_din(din), .sd_buff_wr(sd_buff_wr),
	.cd_change(1'b0), .cd_l(cd_l), .cd_r(cd_r), .activity(act)
);

wire unused_cd = &{1'b0, cd_l, cd_r};

endmodule
`default_nettype wire
