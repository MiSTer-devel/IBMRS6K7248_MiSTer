`default_nettype none
// IDE hard disk + ATAPI + Fire Coral + machine IDE bus bench top:
//   - Channel 0 (idehd UNIT=1 beside atapi UNIT=0) for shared-cable master/slave tests
//   - IBMRS6K7248_firecoral PCI config + BAR0 index/data M10K tests
//   - Machine-level 16-bit taskfile byte-lane split & shared edge-triggered IRQ 13 (8259 PIC) test via IBMRS6K7248_machine
module idehdtb (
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

	// Fire Coral unit test port
	input  logic        fc_cfg_sel,
	input  logic        fc_cfg_we,
	input  logic [7:2]  fc_cfg_reg,
	input  logic [3:0]  fc_cfg_be,
	input  logic [31:0] fc_cfg_wdata,
	output logic [31:0] fc_cfg_rdata,
	output logic        fc_io_on,
	output logic [31:3] fc_io_base,
	input  logic        fc_io_sel,
	input  logic        fc_io_we,
	input  logic [2:0]  fc_io_off,
	input  logic [7:0]  fc_io_wdata,
	output logic [7:0]  fc_io_rdata,

	// Full IBMRS6K7248_machine CPU-bus port (planar_id = 0xF1 Power Series 850)
	input  logic        mc_req,
	input  logic        mc_we,
	input  logic [31:2] mc_addr,
	input  logic [3:0]  mc_be,
	input  logic [31:0] mc_wdata,
	output logic        mc_ack,
	output logic [31:0] mc_rdata,
	output logic        mc_ext_irq,

	// Unit scsitgt hps_io block interface
	output logic [31:0] sd_lba [3],
	output logic [5:0]  sd_blk_cnt [3],
	output logic [2:0]  sd_rd,
	output logic [2:0]  sd_wr,
	input  logic [2:0]  sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic [7:0]  sd_buff_dout,
	input  logic        sd_buff_wr,
	output logic [7:0]  sd_buff_din [3],
	input  logic [31:0] img_blocks [3],

	// Machine scsitgt hps_io block interface
	output logic [31:0] m_sd_lba [3],
	output logic [5:0]  m_sd_blk_cnt [3],
	output logic [2:0]  m_sd_rd,
	output logic [2:0]  m_sd_wr,
	input  logic [2:0]  m_sd_ack,
	input  logic [13:0] m_sd_buff_addr,
	input  logic [7:0]  m_sd_buff_dout,
	input  logic        m_sd_buff_wr,
	output logic [7:0]  m_sd_buff_din [3]
);

logic sb_sel, sel_done, sel_fail, bsy, req, sb_ack;
logic [2:0] sb_sel_id, phase;
logic [7:0] tdata, sb_idata;
logic at_want, at_sel, at_ack, at_own, hd_want, hd_sel, hd_ack, hd_own, hd_irq, at_irq, hd_selected;
logic [2:0] at_sel_id, hd_sel_id;
logic [7:0] at_idata, hd_idata;
logic [31:0] at_q, hd_q;
logic signed [15:0] cd_l, cd_r;

assign sb_bsy_mon = bsy;

always_ff @(posedge clk) begin
	if (!at_own && !hd_own && at_want && !bsy) at_own <= 1'b1;
	else if (at_own && !at_want && !bsy) at_own <= 1'b0;
	if (!at_own && !hd_own && !at_want && hd_want && !bsy) hd_own <= 1'b1;
	else if (hd_own && !hd_want && !bsy) hd_own <= 1'b0;
	if (rst) begin at_own <= 1'b0; hd_own <= 1'b0; end
end

IBMRS6K7248_atapi #(.CLK_HZ(1_000_000)) atapi (
	.clk(clk), .reset(rst), .en(1'b1),
	.sel(sel), .cs1(cs1), .we(we), .reg_a(reg_a), .be(be), .wd8(wdata[31:24]), .wdata(wdata),
	.rdata(at_q), .irq(at_irq),
	.want(at_want), .grant(at_own), .i_sel(at_sel), .i_sel_id(at_sel_id),
	.sel_done(at_own & sel_done), .sel_fail(at_own & sel_fail),
	.bsy(at_own & bsy), .req(at_own & req), .phase(phase), .tdata(tdata), .ack(at_ack), .idata(at_idata)
);

IBMRS6K7248_idehd #(.CLK_HZ(1_000_000), .UNIT(1'b1)) hd (
	.clk(clk), .reset(rst), .en(1'b1),
	.sel(sel), .cs1(cs1), .we(we), .reg_a(reg_a), .be(be), .wd8(wdata[31:24]), .wdata(wdata),
	.rdata(hd_q), .irq(hd_irq), .selected(hd_selected), .blocks(img_blocks[0]),
	.want(hd_want), .grant(hd_own), .i_sel(hd_sel), .i_sel_id(hd_sel_id),
	.sel_done(hd_own & sel_done), .sel_fail(hd_own & sel_fail),
	.bsy(hd_own & bsy), .req(hd_own & req), .phase(phase), .tdata(tdata), .ack(hd_ack), .idata(hd_idata)
);

assign sb_sel    = at_own ? at_sel    : hd_sel;
assign sb_sel_id = at_own ? at_sel_id : hd_sel_id;
assign sb_ack    = at_own ? at_ack    : hd_ack;
assign sb_idata  = at_own ? at_idata  : hd_idata;
assign rdata     = at_q | hd_q;
assign irq       = at_irq | hd_irq;

IBMRS6K7248_scsitgt scsi (
	.clk(clk), .rst(rst), .clk_h(clk_h),
	.sel(sb_sel), .sel_id(sb_sel_id), .sel_atn(1'b0),
	.sel_done(sel_done), .sel_fail(sel_fail), .bsy(bsy), .req(req),
	.phase(phase), .tdata(tdata), .ack(sb_ack), .idata(sb_idata),
	.ackhold(1'b0), .atn(1'b0), .brst(1'b0),
	.img_present(3'b111), .img_blocks(img_blocks),
	.sd_lba(sd_lba), .sd_blk_cnt(sd_blk_cnt), .sd_rd(sd_rd), .sd_wr(sd_wr), .sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr), .sd_buff_dout(sd_buff_dout), .sd_buff_din(sd_buff_din), .sd_buff_wr(sd_buff_wr),
	.cd_change(1'b0), .cd_l(cd_l), .cd_r(cd_r), .activity()
);

IBMRS6K7248_firecoral fc (
	.clk(clk), .reset(rst),
	.sel(fc_cfg_sel), .we(fc_cfg_we), .reg_n(fc_cfg_reg), .be(fc_cfg_be), .wdata(fc_cfg_wdata), .rdata(fc_cfg_rdata),
	.io_on(fc_io_on), .io_base(fc_io_base),
	.io_sel(fc_io_sel), .io_we(fc_io_we), .io_off(fc_io_off), .io_wdata(fc_io_wdata), .io_rdata(fc_io_rdata)
);

// Real IBMRS6K7248_machine under Power Series 850 (planar_id = 8'hF1) driving a second IBMRS6K7248_scsitgt
logic         msb_sel, msb_sel_atn, msb_sel_done, msb_sel_fail, msb_bsy, msb_req, msb_ack, msb_ackhold, msb_atn, msb_rst;
logic [2:0]   msb_sel_id, msb_phase;
logic [7:0]   msb_tdata, msb_idata;
logic [255:0] mc_rdata_full;
logic         mdma_req, v_req;
logic signed [15:0] mcd_l, mcd_r;

assign mc_rdata = mc_rdata_full[31:0];

IBMRS6K7248_machine #(
	.CPU_HZ(1_000_000),
	.TB_HZ(250_000),
	.LE_MODE(1),
	.UART_FAST(1),
	.RTC_FAST(1),
	.STO_UNIT(4)
) mach (
	.clk(clk), .reset(rst),
	.simm_cfg(9'o003), .rom_512k(1'b1), .planar_id(8'hF1),
	.bank_en_o(), .bank_start_o(), .bank_end_o(), .bk_dram_o(), .bk_big_o(), .bk_huge_o(), .bk_base_o(),
	.fb_we(1'b0), .fb_wdata(32'd0),
	.c_req(mc_req), .c_we(mc_we), .c_line(1'b0), .c_addr(mc_addr), .c_be(mc_be),
	.c_wdata({224'd0, mc_wdata}), .c_ack(mc_ack), .c_rdata(mc_rdata_full),
	.dma_req(mdma_req), .dma_we(), .dma_le(), .dma_addr(), .dma_be(), .dma_wdata(),
	.dma_ack(mdma_req), .dma_rdata(64'd0), .dma_err(1'b0),
	.sb_sel(msb_sel), .sb_sel_id(msb_sel_id), .sb_sel_atn(msb_sel_atn),
	.sb_sel_done(msb_sel_done), .sb_sel_fail(msb_sel_fail),
	.sb_bsy(msb_bsy), .sb_req(msb_req), .sb_phase(msb_phase), .sb_tdata(msb_tdata),
	.sb_ack(msb_ack), .sb_idata(msb_idata), .sb_ackhold(msb_ackhold), .sb_atn(msb_atn), .sb_rst(msb_rst),
	.ext_irq(mc_ext_irq), .tb_tick(), .kbc_reset(), .speaker(), .aud_l(), .aud_r(),
	.fm_cs(), .fm_we(), .fm_a(), .fm_wdata(), .fm_rdata(8'h00), .fm_vol(),
	.joy1(6'd0), .joy2(6'd0), .ana1(16'd0), .ana2(16'd0),
	.midi_tx(), .midi_rx(1'b1),
	.fd_in(1'b0), .fd_ro(1'b0), .fd_blocks(13'd0), .fd_mounted(1'b0),
	.hd_present(1'b1), .hd_blocks(img_blocks[0]),
	.fd_req(), .fd_we(), .fd_lba(), .fd_ack(1'b0), .fd_buf_a(), .fd_buf_q(8'd0), .fd_buf_we(), .fd_buf_d(),
	.ps2_key(11'd0), .ps2_mouse(25'd0), .rtc_set(1'b0), .rtc_time(56'd0),
	.nv_m_addr(13'd0), .nv_m_we(1'b0), .nv_m_wdata(8'd0), .nv_m_q(), .nv_m_ok(), .nv_wr_seq(),
	.com1_txd(), .com1_rxd(1'b1), .com1_cts_n(1'b0), .com1_rts_n(),
	.v_req(v_req), .v_we(), .v_addr(), .v_be(), .v_wdata(), .v_ack(v_req), .v_rdata(32'd0),
	.clk_v(clk_h), .h_total(), .h_disp(), .h_ss(), .h_sl(), .v_total(), .v_disp(), .v_ss(), .v_sl(),
	.v_depth(), .v_start(), .v_pitch(), .v_screen_on(), .v_pix_mask(), .v_pll_m(), .v_pll_n(),
	.v_cur_on(), .v_cur_x(), .v_cur_y(), .v_cur_base(), .v_cur_x11(), .v_cur_fg(), .v_cur_bg(),
	.pal_vaddr(8'd0), .pal_vq(), .v_txt(), .font_vaddr(13'd0), .font_vq(), .vretrace_v(1'b0), .disp_en_v(1'b0),
	.en_tx_pend(), .en_tx_len(), .en_tx_a(11'd0), .en_tx_q(), .en_tx_done(1'b0),
	.en_rx_free(), .en_rx_we(1'b0), .en_rx_a(11'd0), .en_rx_d(8'd0), .en_rx_post(1'b0),
	.en_rx_len(11'd0), .en_rx_hash(6'd0), .en_aprom_mac(48'd0), .en_padr(), .en_padr_ok(), .en_dbg(),
	.io_ev(), .io_we(), .io_stub(), .io_ncr(), .io_addr(), .io_be(), .io_wdata(), .io_rdata()
);

IBMRS6K7248_scsitgt #(.CLK_HZ(1_000_000)) m_scsi (
	.clk(clk), .rst(rst), .clk_h(clk_h),
	.sel(msb_sel), .sel_id(msb_sel_id), .sel_atn(msb_sel_atn),
	.sel_done(msb_sel_done), .sel_fail(msb_sel_fail), .bsy(msb_bsy), .req(msb_req),
	.phase(msb_phase), .tdata(msb_tdata), .ack(msb_ack), .idata(msb_idata),
	.ackhold(msb_ackhold), .atn(msb_atn), .brst(msb_rst),
	.img_present(3'b111), .img_blocks(img_blocks),
	.sd_lba(m_sd_lba), .sd_blk_cnt(m_sd_blk_cnt), .sd_rd(m_sd_rd), .sd_wr(m_sd_wr), .sd_ack(m_sd_ack),
	.sd_buff_addr(m_sd_buff_addr), .sd_buff_dout(m_sd_buff_dout), .sd_buff_din(m_sd_buff_din), .sd_buff_wr(m_sd_buff_wr),
	.cd_change(1'b0), .cd_l(mcd_l), .cd_r(mcd_r), .activity()
);

wire unused_ok = &{1'b0, hd_selected, cd_l, cd_r, mcd_l, mcd_r, mc_rdata_full[255:32]};

endmodule
`default_nettype wire
