//============================================================================
//
//  IBMRS6K7248 - the IBM RS/6000 43P model 7248 for MiSTer
//  The top: the framework's ports, the clocks, the ROM upload, the SDRAM,
//  the machine (IBMRS6K7248_system), COM1 on the MiSTer's UART
//
//  Clocks from one 1200.0 MHz VCO PLL (rtl/pll.v):
//    clk_bus   60.0 MHz   planar peripherals, SCSI target, OPL2, invariant 16.67 MHz timebase
//    clk_cpu  109.1 MHz   ppc604_core (604/604e) & 128 KB L2 cache (default C1=11; live AN-661 66.7..133.3 MHz)
//    clk_mem  100.0 MHz   4-port HPS DDR3 arbiter (up to 192 MB RAM + ROM + S3 VRAM + PCnet), hps_io, S3 video scanout
//
//  The picture is the S3 Vision864's (IBMRS6K7248_s3video: its VRAM in the
//  HPS's DDR3); the firmware's serial console is COM1, the MiSTer's UART.
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

`ifdef IBMRS6K7248_DSPPC604
localparam bit USE_PPC604_V2 = 1'b0;
`else
localparam bit USE_PPC604_V2 = 1'b1;
`endif

`ifdef IBMRS6K7248_CPU133
localparam int CPU_DIV = 9;                 // 133.33 MHz
`elsif IBMRS6K7248_CPU120
localparam int CPU_DIV = 10;                // 120.00 MHz
`elsif IBMRS6K7248_CPU109
localparam int CPU_DIV = 11;                // 109.09 MHz
`elsif IBMRS6K7248_CPU100
localparam int CPU_DIV = 12;                // 100.00 MHz
`elsif IBMRS6K7248_CPU80
localparam int CPU_DIV = 15;                // 80.00 MHz
`elsif IBMRS6K7248_CPU67
localparam int CPU_DIV = 18;                // 66.67 MHz
`else
localparam int CPU_DIV = USE_PPC604_V2 ? 11 : 15; // 80.00 MHz default for legacy DSPPC604; 109.09 MHz for V2
`endif
localparam int BUS_HZ  = 60_000_000;        // fixed 60.0 MHz Carolina planar bus clock
localparam int TB_HZ   = 16_666_667;        // 604 timebase: 1/4 of 66.67 MHz bus

///////// Default values for ports not used in this core /////////

assign ADC_BUS  = 'Z;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_SL = 0;
assign VGA_F1 = 0;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S = 1;
wire   speaker;                         // 8254 counter 2 through port 61, in clk_bus
wire [15:0] aud_l, aud_r;                // CS4232 codec and Sound Blaster, signed, in clk_bus
wire [15:0] fm_snd;                      // its FM chip (IBMRS6K7248_opl, below)
wire  [7:0] fm_vol;                      // ... at the SB mixer's FM volume (left 7:4, right 3:0)
wire [15:0] mt32_i2s_l, mt32_i2s_r;      // an MT32-pi's synth (CLK_AUDIO)
wire        mt32_use;
// the mix, in the audio clock: the codec and Sound Blaster, the FM chip, the speaker (as the planar's
// amplifier mixes it), the MT32-pi; clipped
reg  [15:0] a_cs_l, a_cs_r, a_fm, a_cs_l2, a_cs_r2, a_fm2;
reg   [7:0] a_fv, a_fv2;
reg         a_spk, a_spk2;
always @(posedge CLK_AUDIO) begin
	{a_cs_l, a_cs_l2} <= {a_cs_l2, aud_l};
	{a_cs_r, a_cs_r2} <= {a_cs_r2, aud_r};
	{a_fm, a_fm2}     <= {a_fm2, fm_snd};
	{a_fv, a_fv2}     <= {a_fv2, fm_vol};
	{a_spk, a_spk2}   <= {a_spk2, speaker};
end
wire signed [15:0] fm_l = 16'(($signed(a_fm) * $signed({1'b0, a_fv[7:4], 4'h0})) >>> 8);
wire signed [15:0] fm_r = 16'(($signed(a_fm) * $signed({1'b0, a_fv[3:0], 4'h0})) >>> 8);
wire signed [17:0] mix_l = $signed(a_cs_l) + fm_l + (a_spk ? 18'sh00800 : 18'sh0) + (mt32_use ? $signed(mt32_i2s_l) : 18'sh0);
wire signed [17:0] mix_r = $signed(a_cs_r) + fm_r + (a_spk ? 18'sh00800 : 18'sh0) + (mt32_use ? $signed(mt32_i2s_r) : 18'sh0);
reg  [15:0] out_l, out_r;
always @(posedge CLK_AUDIO) begin
	out_l <= mix_l > 18'sd32767 ? 16'h7FFF : mix_l < -18'sd32768 ? 16'h8000 : mix_l[15:0];
	out_r <= mix_r > 18'sd32767 ? 16'h7FFF : mix_r < -18'sd32768 ? 16'h8000 : mix_r[15:0];
end
assign AUDIO_L = out_l;
assign AUDIO_R = out_r;
assign AUDIO_MIX = 0;

assign LED_POWER = 0;
assign BUTTONS = 0;

//////////////////////////////////////////////////////////////////


`include "build_id.v"
// The OSD as the computer cores' standard has it (hp9000-715_MiSTer docs/osd-standard.md): the media and
// Load ROM, Memory, the submenus by their fixed pages (P2 Video, P3 Input, P4 Audio, P5 Advanced),
// "Changes pending" and Apply and reset. Media and Input act at once; the rest waits for
// a reset. The status bits are the earlier OSD's, so saved settings carry over.
localparam CONF_STR = {
	"IBMRS6K7248;UART115200:57600:38400:19200:9600;",
	"-;",
	// (SC: the Main remembers each image and mounts it again at the next core load)
	"SC0,IMGHDAVHD,Pri. disk (ID 0);",
	"SC1,IMGHDAVHD,Disk (ID 1);",
	"SC2,ISOBINCUECHD,CD-ROM (ID 3);",
	"SC4,IMGIMAVFD,Floppy;",
	"F1,ROMBINIMG,Load ROM;",
	"-;",
	// Main RAM in HPS DDR3 (0x3000_0000..0x3FFF_FFFF): Carolina SIMM pairs up to 192 MB on every MiSTer
	"O[3:1],Memory,64MB,128MB,192MB,32MB,48MB,96MB,160MB,16MB;",
	// the Main's Ethernet bridge reads it itself (support/ibmrs6k: "[8:6]"), so it acts at once
	"O[8:6],Network interface,eth0,None,eth1,macvlan,tap0;",
	"-;",
	"P2,Video;",
	"P3,Input;",
	"P4,Audio;",
	"P5,Advanced;",
	"-;",
	"h0-,Changes pending;",
	"R[0],Apply and reset;",

	"P2O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P2O[124:123],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",

	"P3O[5],Swap Alt/Win keys,No,Yes;",

	// the MPU-401's MIDI to an MT32-pi on the user port (sys/mt32pi.sv; these act at once)
	"P4O[9],Use MT32-pi,Yes,No;",
	"P4O[10],Synth,Munt,FluidSynth;",
	"P4H1O[12:11],Munt ROM,MT-32 v1,MT-32 v2,CM-32L;",
	"P4h1O[15:13],SoundFont,0,1,2,3,4,5,6,7;",

	"P5SC3,NVR,NVRAM image;",
	// Planar ID (port 0852): 0=7248-100 (0xF5), 1=Power Series 850 (0xF1), 2=7248-120 (0xF4), 3=7248-133 (0xF7)
	"P5O[17:16],Model,7248-100,Power Series 850,7248-120,7248-133;",
	// Live AN-661 pll_cfg C1 speed selection
`ifdef IBMRS6K7248_DSPPC604
	"P5O[20:18],CPU Speed,80MHz,100MHz,109.1MHz,120MHz,133.3MHz,66.7MHz;",
`else
	"P5O[20:18],CPU Speed,109.1MHz,120MHz,133.3MHz,100MHz,80MHz,66.7MHz;",
`endif

	"v,0;",
	"V,v",`BUILD_DATE
};

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_bus, clk_cpu, clk_mem, pll_locked;
wire [63:0] reconfig_to_pll, reconfig_from_pll;
pll #(.CPU_DIV(CPU_DIV)) pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_bus),
	.outclk_1(clk_cpu),
	.outclk_2(clk_mem),
	.locked(pll_locked),
	.reconfig_to_pll,
	.reconfig_from_pll
);

// Short power-on reset in CLK_50M so IBMRS6K7248_pll_ctrl initializes active_div = CPU_DIV
reg [3:0] pll_por = 4'd0;
always @(posedge CLK_50M) if (!pll_por[3]) pll_por <= pll_por + 4'd1;
wire pll_ctrl_rst = ~pll_por[3];

wire        mgmt_waitrequest, mgmt_read, mgmt_write;
wire  [5:0] mgmt_address;
wire [31:0] mgmt_writedata;
wire        pll_pause_req, pll_pause_ack;
wire  [3:0] hid1_pll_cfg;

// Map OSD CPU Speed menu choice onto IBMRS6K7248_pll_ctrl speed_sel encoding:
//   pll_ctrl: 0=109.1MHz(11), 1=120MHz(10), 2=133.3MHz(9), 3=100MHz(12), 4=80MHz(15), 5=66.7MHz(18)
reg [2:0] pll_speed_sel;
always @(*) begin
	if (USE_PPC604_V2) begin
		case (status[20:18])
			3'd0:    pll_speed_sel = 3'd0; // 109.1 MHz
			3'd1:    pll_speed_sel = 3'd1; // 120.0 MHz
			3'd2:    pll_speed_sel = 3'd2; // 133.3 MHz
			3'd3:    pll_speed_sel = 3'd3; // 100.0 MHz
			3'd4:    pll_speed_sel = 3'd4; // 80.0 MHz
			3'd5:    pll_speed_sel = 3'd5; // 66.7 MHz
			default: pll_speed_sel = 3'd0;
		endcase
	end else begin
		case (status[20:18])
			3'd0:    pll_speed_sel = 3'd4; // 80.0 MHz
			3'd1:    pll_speed_sel = 3'd3; // 100.0 MHz
			3'd2:    pll_speed_sel = 3'd0; // 109.1 MHz
			3'd3:    pll_speed_sel = 3'd1; // 120.0 MHz
			3'd4:    pll_speed_sel = 3'd2; // 133.3 MHz
			3'd5:    pll_speed_sel = 3'd5; // 66.7 MHz
			default: pll_speed_sel = 3'd4;
		endcase
	end
end

IBMRS6K7248_pll_ctrl #(.INIT_DIV(CPU_DIV)) pll_ctrl
(
	.mgmt_clk(CLK_50M),
	.mgmt_reset(pll_ctrl_rst),
	.pll_locked(pll_locked),
	.speed_sel(pll_speed_sel),
	.pause_req(pll_pause_req),
	.pause_ack(pll_pause_ack),
	.busy(),
	.active_div(),
	.hid1_pll_cfg(hid1_pll_cfg),
	.mgmt_waitrequest,
	.mgmt_read,
	.mgmt_write,
	.mgmt_address,
	.mgmt_writedata
);

pll_cfg pll_cfg
(
	.mgmt_clk(CLK_50M),
	.mgmt_reset(0),
	.mgmt_waitrequest,
	.mgmt_read,
	.mgmt_readdata(),
	.mgmt_write,
	.mgmt_address,
	.mgmt_writedata,
	.reconfig_to_pll,
	.reconfig_from_pll
);

wire clk_sys = clk_mem;

///////////////////////   HPS   ///////////////////////////////

wire        forced_scandoubler;
wire  [1:0] buttons;
wire [127:0] status;
wire   [7:0] uart_mode;                  // the System page's UART mode: 0 None, 1 PPP, 2 Console, 3 MIDI, 4 Modem
// the settings the machine runs with (taken at reset: below), and "Changes pending"
reg  [127:0] cfg = 128'd0;
// (status bit 4 was the UART's source: now the System page's UART mode, below)
wire         pending = {status[17:16], status[3:1], status[122:121]} != {cfg[17:16], cfg[3:1], cfg[122:121]};

wire [1:0] ar = cfg[122:121];
// (the ratio is the framework's video_freak's input, beside the picture below)
wire        ioctl_download;
wire [15:0] ioctl_index;
wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire  [7:0] ioctl_dout;
wire        ioctl_wait;
wire [15:0] sdram_sz;
wire [31:0] joystick_0, joystick_1;   // the CS4232's joystick port's sticks
wire [15:0] joystick_l_analog_0, joystick_l_analog_1;
wire [10:0] ps2_key;                  // {toggle, pressed, extended, set 2 code}, from the Main
wire [10:0] ps2_key_m;                // ... to the machine: Swap Alt/Win keys applied
wire [24:0] ps2_mouse;
wire [64:0] rtc;                      // BCD: seconds, minutes, hours, date, month, year, weekday; [64] toggles

// hps_io's block devices (8-bit, 512-byte blocks): 0-2 the SCSI devices' images, 3 the NVRAM file, 4 the floppy
wire  [4:0] img_mounted;
wire        img_readonly;
wire [63:0] img_size;
wire [31:0] sd_lba[5];
wire  [5:0] sd_blk_cnt[5];
wire  [4:0] sd_rd, sd_wr, sd_ack;
wire [13:0] sd_buff_addr;
wire  [7:0] sd_buff_dout;
wire  [7:0] sd_buff_din[5];
wire        sd_buff_wr;
// the RTC's maintenance port, to the NVRAM file's keeper (IBMRS6K7248_nvsave, below)
wire [12:0] nv_m_addr;
wire        nv_m_we, nv_m_ok;
wire  [7:0] nv_m_wdata, nv_m_q, nv_wr_seq;
// the SCSI's three (the machine's)
wire [31:0] scsi_lba[3];
wire  [5:0] scsi_blk_cnt[3];
wire  [7:0] scsi_buff_din[3];
genvar gi;
generate for (gi = 0; gi < 3; gi++) begin : sd_scsi
	assign sd_lba[gi]      = scsi_lba[gi];
	assign sd_blk_cnt[gi]  = scsi_blk_cnt[gi];
	assign sd_buff_din[gi] = scsi_buff_din[gi];
end endgenerate

// F12KEYMOD: F12 goes to the machine (CDE and others use it); Win+F12 opens the MiSTer's menu (issue #1)
hps_io #(.CONF_STR(CONF_STR), .VDNUM(5), .BLKSZ(2), .F12KEYMOD(1)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(),

	.forced_scandoubler(forced_scandoubler),
	.buttons(buttons),
	.status(status),
	.uart_mode(uart_mode),
	.status_menumask({14'd0, status[10], pending}),   // bit 0: "Changes pending"; bit 1: FluidSynth (SoundFont, not Munt ROM)
	.joystick_0, .joystick_1, .joystick_l_analog_0, .joystick_l_analog_1,
	.sdram_sz(sdram_sz),
	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse),
	.RTC(rtc),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba(sd_lba),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr)
);

wire        scsi_act;
assign LED_DISK = {1'b1, scsi_act};      // the core drives the disk LED: SCSI busy

// each slot's image: there or not, its size in 512-byte blocks (quasi-static for the
// machine: set as an image is mounted); a CD change stretched for the CPU's clock
reg   [2:0] img_present = 3'd0;
reg  [31:0] img_blocks[3];
reg   [5:0] cd_change_s = 6'd0;
always @(posedge clk_mem) begin
	cd_change_s <= {cd_change_s[4:0], 1'b0};
	for (int n = 0; n < 3; n++)
		if (img_mounted[n]) begin
			img_present[n] <= img_size != 64'd0;
			img_blocks[n]  <= img_size[40:9];
			if (n == 2) cd_change_s <= 6'h3F;
		end
end

///////////////////////   OPTIONS, ROM AND RESET (memory clock)   ///////////////////////////////

// Main RAM SIMM pairs in HPS DDR3 (3 bits per pair, pair 0 lowest: 1=8MB, 2=16MB, 3=32MB, 4=64MB)
localparam [8:0] SIMM_16  = 9'o002, SIMM_32  = 9'o003, SIMM_48  = 9'o023, SIMM_64  = 9'o004,
                 SIMM_96  = 9'o034, SIMM_128 = 9'o044, SIMM_160 = 9'o344, SIMM_192 = 9'o444;
reg [8:0] simm_opt;
always @(posedge clk_mem) begin
	case (status[3:1])
		3'd0:    simm_opt <= SIMM_64;
		3'd1:    simm_opt <= SIMM_128;
		3'd2:    simm_opt <= SIMM_192;
		3'd3:    simm_opt <= SIMM_32;
		3'd4:    simm_opt <= SIMM_48;
		3'd5:    simm_opt <= SIMM_96;
		3'd6:    simm_opt <= SIMM_160;
		default: simm_opt <= SIMM_16;
	endcase
end

// System ROM upload into HPS DDR3 0x2440_0000 (29'h0488_0000): index 0 autoloads boot.rom, index 1 from OSD.
// A 16-clock memory-reset pulse precedes live OSD ROM reloads so any in-flight DDR3 burst drains before upload.
wire rom_index = ioctl_index[7:0] == 8'd0 || ioctl_index[7:0] == 8'd1;
wire rom_wr    = ioctl_download & rom_index & ioctl_wr;
reg  rom_loaded = 0, dl_q = 0, rom_dl = 0;
reg  rom_big = 0;                           // a byte beyond 512 KB came
reg  [3:0] rom_rst_cnt = 4'd0;
always @(posedge clk_mem) begin
	dl_q <= ioctl_download;
	if (rom_rst_cnt != 4'd0) rom_rst_cnt <= rom_rst_cnt - 4'd1;
	if (ioctl_download & ~dl_q & rom_index) begin
		rom_dl      <= 1;
		rom_loaded  <= 0;
		rom_big     <= 0;
		rom_rst_cnt <= 4'hF;
	end
	if (rom_wr && ioctl_addr[26:19] != 8'd0) rom_big <= 1;
	if (~ioctl_download & dl_q & rom_dl) begin rom_dl <= 0; rom_loaded <= 1; end
end
wire rom_up_busy;

reg  [1:0] locked_m = 0;
always @(posedge clk_mem) locked_m <= {locked_m[0], pll_locked};

reg  [2:0] reset_in;
// 8042 reset line (pulse in clk_bus) held for 256 bus clocks then synced to clk_mem
wire       kbc_reset;
reg  [7:0] kbc_rst_hold = 0;
always @(posedge clk_bus) begin
	if (kbc_reset) kbc_rst_hold <= 8'hFF;
	else if (kbc_rst_hold != 0) kbc_rst_hold <= kbc_rst_hold - 1'd1;
end
reg  [1:0] kbc_rst_s;
always @(posedge clk_mem) kbc_rst_s <= {kbc_rst_s[0], kbc_rst_hold != 0};
always @(posedge clk_mem) reset_in <= {reset_in[1:0], RESET | status[0] | buttons[1] | kbc_rst_s[1]};

reg cpu_reset_m = 1;
reg mem_reset_m = 1;
always @(posedge clk_mem) begin
	cpu_reset_m <= reset_in[2] | ~locked_m[1] | rom_dl | ~rom_loaded;
	mem_reset_m <= ~locked_m[1] | (reset_in[2] & ~rom_dl) | (rom_rst_cnt != 4'd0);
end
// Never assert ioctl_wait (HPS_BUS[37]) before rom_dl starts: Main_MiSTer holds RESET=1
// during core init/CONF_STR/ioctl setup, so gating ioctl_wait on bare mem_reset_m deadlocks HPS.
assign ioctl_wait = rom_up_busy | (rom_rst_cnt != 4'd0) | (rom_dl & mem_reset_m);

// the settings the machine runs with: the OSD's, taken while the machine is in reset (Apply and
// reset, the board's reset, a core load, a ROM load). "Changes pending" while an OSD setting differs:
// Memory, Aspect ratio (not Swap Alt/Win keys, an Input setting: it acts at once)
always @(posedge clk_mem) if (cpu_reset_m) cfg <= status;

// Swap Alt/Win keys (live): left Alt (11) and left Win (E0 1F), right Alt (E0 11) and right Win (E0 27)
wire       alt_l = ps2_key[8:0] == 9'h011, win_l = ps2_key[8:0] == 9'h11F;
wire       alt_r = ps2_key[8:0] == 9'h111, win_r = ps2_key[8:0] == 9'h127;
assign ps2_key_m = !status[5] ? ps2_key :
                   alt_l ? {ps2_key[10:9], 9'h11F} : win_l ? {ps2_key[10:9], 9'h011} :
                   alt_r ? {ps2_key[10:9], 9'h127} : win_r ? {ps2_key[10:9], 9'h111} : ps2_key;

// the options taken under reset
reg [8:0] simm_cfg = SIMM_16;
reg       rom_512k = 1;
reg [7:0] planar = 8'hF5;
always @(posedge clk_mem) if (cpu_reset_m) begin
	simm_cfg <= simm_opt;
	rom_512k <= ~rom_big;
	case (status[17:16])
		2'd0:    planar <= 8'hF5; // 7248-100
		2'd1:    planar <= 8'hF1; // Power Series 850
		2'd2:    planar <= 8'hF4; // 7248-120
		default: planar <= 8'hF7; // 7248-133 (with audio)
	endcase
end

// Sync reset to clk_cpu, and reset + quasi-static planar options to clk_bus
reg [2:0] cpu_reset_s = 3'b111;
always @(posedge clk_cpu) cpu_reset_s <= {cpu_reset_s[1:0], cpu_reset_m};
wire cpu_reset = cpu_reset_s[2];

reg [2:0] bus_reset_s = 3'b111;
reg [8:0] simm_b [2];
reg [1:0] rom_512k_b;
reg [7:0] planar_b [2];
always @(posedge clk_bus) begin
	bus_reset_s <= {bus_reset_s[1:0], cpu_reset_m};
	simm_b[0]   <= simm_cfg;
	simm_b[1]   <= simm_b[0];
	rom_512k_b  <= {rom_512k_b[0], rom_512k};
	planar_b[0] <= planar;
	planar_b[1] <= planar_b[0];
end
wire bus_reset = bus_reset_s[2];

// RTC update toggle crossed from hps_io into clk_bus
reg [2:0] rtc_tog_s;
reg       rtc_set_b = 0;
always @(posedge clk_bus) begin
	rtc_tog_s <= {rtc_tog_s[1:0], rtc[64]};
	rtc_set_b <= rtc_tog_s[2] != rtc_tog_s[1];
end

///////////////////////   THE MACHINE   ///////////////////////////////

wire         trace_valid, trace_last;
wire        com1_txd;
wire         vid_ce, vid_hs, vid_vs, vid_hblank, vid_vblank;
wire   [7:0] vid_r, vid_g, vid_b;
assign DDRAM_CLK = clk_mem;

IBMRS6K7248_system #(.USE_PPC604_V2(USE_PPC604_V2), .BUS_HZ(BUS_HZ), .TB_HZ(TB_HZ)) system
(
	.clk(clk_cpu),
	.reset(cpu_reset),
	.clk_bus(clk_bus),
	.reset_bus(bus_reset),
	.pll_pause_req(pll_pause_req),
	.pll_pause_ack(pll_pause_ack),
	.hid1_pll_cfg(hid1_pll_cfg),
	.reset_pc(32'hFFF00100),
	.simm_cfg(simm_b[1]),
	.rom_512k(rom_512k_b[1]),
	.planar_id(planar_b[1]),

	.clk_b(clk_mem),
	.reset_b(cpu_reset_m),
	.reset_mem(mem_reset_m),
	.up_wr(rom_wr & (rom_rst_cnt == 4'd0) & ~mem_reset_m),
	.up_addr(ioctl_addr),
	.up_data(ioctl_dout),
	.up_busy(rom_up_busy),

	.ps2_key(ps2_key_m), .ps2_mouse,
	.rtc_set(rtc_set_b),
	.rtc_time(rtc[55:0]),
	.speaker, .aud_l, .aud_r, .kbc_reset,
	.fm_cs, .fm_we, .fm_a, .fm_wdata, .fm_rdata, .fm_vol,
	.joy1(joystick_0[5:0]), .joy2(joystick_1[5:0]), .ana1(joystick_l_analog_0), .ana2(joystick_l_analog_1),
	.midi_tx, .midi_rx,
	.fd_in, .fd_ro, .fd_blocks, .fd_mounted, .fd_req, .fd_we, .fd_lba, .fd_ack, .fd_buf_a, .fd_buf_q, .fd_buf_we, .fd_buf_d,

	// the S3's VRAM in DDR3 and its picture, in the memory clock
	.net_on(status[8:6] != 3'd1),
	.ddr_busy(DDRAM_BUSY), .ddr_burstcnt(DDRAM_BURSTCNT), .ddr_addr(DDRAM_ADDR), .ddr_dout(DDRAM_DOUT),
	.ddr_dout_ready(DDRAM_DOUT_READY), .ddr_rd(DDRAM_RD), .ddr_din(DDRAM_DIN), .ddr_be(DDRAM_BE), .ddr_we(DDRAM_WE),
	.vid_ce, .vid_r, .vid_g, .vid_b, .vid_hs, .vid_vs, .vid_hblank, .vid_vblank,

	.com1_txd(com1_txd),
	.com1_rxd(UART_RXD),
	.com1_cts_n(~UART_CTS),
	.com1_rts_n(),

	.img_present, .img_blocks, .sd_lba(scsi_lba), .sd_blk_cnt(scsi_blk_cnt), .sd_rd(sd_rd[2:0]), .sd_wr(sd_wr[2:0]),
	.sd_ack(sd_ack[2:0]), .sd_buff_addr, .sd_buff_dout, .sd_buff_din(scsi_buff_din), .sd_buff_wr,
	.nv_m_addr, .nv_m_we, .nv_m_wdata, .nv_m_q, .nv_m_ok, .nv_wr_seq,
	.cd_change(|cd_change_s), .scsi_activity(scsi_act),

	.io_ev(), .io_we(), .io_stub(), .io_ncr(), .io_addr(), .io_be(), .io_wdata(), .io_rdata(),
	.trace_valid, .trace_last, .trace_pc(), .trace_insn(), .trace_msr(), .trace_lr(), .trace_ctr(),
	.trace_reg_we(), .trace_reg_idx(), .trace_reg_val(),
	.trace_dreq(), .trace_dwe(), .trace_daddr()
);
assign UART_RTS = 0;
assign UART_DTR = UART_DSR;

// CS4232 FM synth (JTOPL2 behind OPL3 ports), clocked on 60 MHz clk_bus
wire        fm_cs, fm_we;
wire  [1:0] fm_a;
wire  [7:0] fm_wdata, fm_rdata;
`ifndef IBMRS6K7248_LITE
IBMRS6K7248_opl #(.CLK_HZ(BUS_HZ)) opl (
	.clk(clk_bus), .reset(bus_reset), .cs(fm_cs), .we(fm_we), .a(fm_a), .wdata(fm_wdata), .rdata(fm_rdata), .snd(fm_snd)
);
`else
assign fm_rdata = 8'hFF;
assign fm_snd   = '0;
`endif

// the MPU-401's MIDI to an MT32-pi on the user port (the framework's sys/mt32pi.sv), its synth back
wire        midi_tx, midi_rx, mt32_available;
assign      mt32_use = mt32_available & ~status[9];
mt32pi mt32pi (
	.CLK_AUDIO(CLK_AUDIO), .CLK_VIDEO(clk_mem), .CE_PIXEL(vid_ce), .VGA_VS(vid_vs), .VGA_DE(~(vid_hblank | vid_vblank)),
	.USER_IN(USER_IN), .USER_OUT(USER_OUT),
	.reset(cpu_reset_m), .midi_tx(midi_tx | ~mt32_use), .midi_rx(midi_rx),
	.mt32_i2s_r(mt32_i2s_r), .mt32_i2s_l(mt32_i2s_l), .mt32_available(mt32_available),
	.mt32_mode_req(status[10]), .mt32_rom_req(status[12:11]), .mt32_sf_req({5'd0, status[15:13]}),
	.mt32_mode(), .mt32_rom(), .mt32_sf(), .mt32_newmode(), .mt32_lcd_en(), .mt32_lcd_pix(), .mt32_lcd_update()
);

// the floppy image (block device 4): sectors for the floppy controller
wire        fd_in, fd_ro, fd_mounted, fd_req, fd_we, fd_ack, fd_buf_we;
wire [12:0] fd_blocks, fd_lba;
wire  [8:0] fd_buf_a;
wire  [7:0] fd_buf_q, fd_buf_d;
IBMRS6K7248_fdimg fdimg (
	.clk_s(clk_sys), .clk_c(clk_bus),
	.img_mounted(img_mounted[4]), .img_readonly, .img_size,
	.sd_lba(sd_lba[4]), .sd_blk_cnt(sd_blk_cnt[4]), .sd_rd(sd_rd[4]), .sd_wr(sd_wr[4]), .sd_ack(sd_ack[4]),
	.sd_buff_addr, .sd_buff_dout, .sd_buff_wr, .sd_buff_din(sd_buff_din[4]),
	.img_in(fd_in), .img_ro(fd_ro), .img_blocks(fd_blocks), .mounted(fd_mounted),
	.sec_req(fd_req), .sec_we(fd_we), .sec_lba(fd_lba), .sec_ack(fd_ack),
	.buf_a(fd_buf_a), .buf_q(fd_buf_q), .buf_we(fd_buf_we), .buf_d(fd_buf_d)
);

// the NVRAM and CMOS kept in the NVRAM file (block device 3)
IBMRS6K7248_nvsave nvsave (
	.clk_s(clk_sys), .clk_c(clk_bus),
	.img_mounted(img_mounted[3]), .img_readonly, .img_size,
	.sd_lba(sd_lba[3]), .sd_blk_cnt(sd_blk_cnt[3]), .sd_rd(sd_rd[3]), .sd_wr(sd_wr[3]), .sd_ack(sd_ack[3]),
	.sd_buff_addr, .sd_buff_dout, .sd_buff_wr, .sd_buff_din(sd_buff_din[3]),
	.m_addr(nv_m_addr), .m_we(nv_m_we), .m_wdata(nv_m_wdata), .m_q(nv_m_q), .m_ok(nv_m_ok), .wr_seq(nv_wr_seq)
);

///////////////////////   THE SERIAL PORT   ///////////////////////////////

// the MiSTer's UART is the machine's COM1 (the System page's UART mode: PPP, Console, MIDI or Modem connect
// the MiSTer's Linux to it; read it with picocom -b 9600 /dev/ttyS1)
assign UART_TXD = com1_txd;

///////////////////////   THE LED   ///////////////////////////////

// the CPU's heartbeat: it toggles every 2^20 instructions retired
reg [20:0] retired = 0;
always @(posedge clk_cpu) begin
	if (trace_valid & trace_last) retired <= retired + 1'd1;
	if (cpu_reset) retired <= 0;
end
assign LED_USER = retired[20];

///////////////////////   THE PICTURE   ///////////////////////////////

// the S3's scan-out (IBMRS6K7248_s3video), in the memory clock; the framework's scaler takes it
assign CLK_VIDEO = clk_mem;
assign CE_PIXEL  = vid_ce;
// the framework's integer scaling (the Video page's Scale, at once): video_freak measures the mode and
// sets the ratio and the active area
video_freak video_freak
(
	.CLK_VIDEO, .CE_PIXEL, .VGA_VS, .HDMI_WIDTH, .HDMI_HEIGHT, .VGA_DE, .VIDEO_ARX, .VIDEO_ARY,
	.VGA_DE_IN(~(vid_hblank | vid_vblank)),
	.ARX((!ar) ? 12'd4 : 12'(ar - 1'd1)), .ARY((!ar) ? 12'd3 : 12'd0),
	.CROP_SIZE(12'd0), .CROP_OFF(5'd0), .SCALE({1'b0, status[124:123]})
);
assign VGA_HS    = vid_hs;
assign VGA_VS    = vid_vs;
assign VGA_R     = vid_r;
assign VGA_G     = vid_g;
assign VGA_B     = vid_b;

endmodule
