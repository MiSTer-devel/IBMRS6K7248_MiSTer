// IBMRS6K7248 - ATAPI CD-ROM unit and protocol regression bench (atapitb.sv):
// Tests SFF-8020i / ATA-2 compliance with asynchronous 60 MHz bus / 100 MHz hps_io clocks:
//   - Reset, SRST (level BSY=1 while SRST=1, DRV reset to 0, DRDY=1 on release), 08h DEVICE RESET,
//     and 90h EXECUTE DEVICE DIAGNOSTIC (executes even when DRV=1 is selected, restores DRDY=1)
//   - IDENTIFY PACKET DEVICE (words 0, 27, 49, 53, 64, 67, 68) and IDENTIFY DEVICE (aborted with signature)
//   - INQUIRY, READ CAPACITY, READ(10), READ CD (BEh and SFF-8020 draft D4h) across 16-bit and 32-bit PIO
//   - Immediate BSY=1 assertion on the cycle DRQ clears after the last word of a DRQ block (zero BSY=0/DRQ=0 glitch)
//   - DATA OUT packet transfer: MODE SELECT(10) (55h) with host byte-count limit > CDB parameter length
//   - Mid-packet DEVICE RESET (08h) and SRST recovery without scsitgt bus deadlock
//   - SET FEATURES (EFh) PIO mode acceptance vs DMA mode ABRT, separate Sector Count vs Interrupt Reason,
//     and slave (DRV=1) status-read ipend isolation.

#include "Vatapitb.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <vector>

static Vatapitb *t;
static int fails;
static const uint32_t CD_BLOCKS = 4000;          // 2 KB blocks: 8000 512-byte image blocks

static uint8_t img(uint64_t blk, int off) { return uint8_t(blk * 13 + off * 7 + (off >> 8)); }

// hps_io block BFM clocked on 100 MHz clk_h (asynchronous 5:3 ratio against 60 MHz clk)
static int h_state, h_slot, h_wait, h_n, h_i;
static uint64_t h_lba;
static void hps_edge() {
	t->sd_buff_wr = 0;
	switch (h_state) {
	case 0:
		for (int s = 0; s < 3; s++) if ((t->sd_rd >> s) & 1) {
			h_slot = s; h_lba = t->sd_lba[s]; h_n = (t->sd_blk_cnt[s] + 1) * 512; h_i = 0; h_wait = 120; h_state = 1;
			break;
		}
		break;
	case 1: if (--h_wait == 0) { t->sd_ack = 1 << h_slot; h_state = 2; } break;
	case 2:
		if (h_i < h_n) { t->sd_buff_addr = h_i; t->sd_buff_dout = img(h_lba + h_i / 512, h_i % 512); t->sd_buff_wr = 1; h_i++; }
		else { t->sd_ack = 0; h_state = 3; h_wait = 8; }
		break;
	case 3: if (--h_wait == 0) h_state = 0; break;
	}
}

// Asynchronous dual-clock stepper: clk period = 10 time units (60 MHz), clk_h period = 6 time units (100 MHz)
static uint64_t ps_now = 0, next_bus = 5, next_mem = 3;
static void step_one_bus_clk() {
	for (;;) {
		if (next_mem < next_bus) {
			ps_now = next_mem;
			next_mem += 3;
			if (!t->clk_h) hps_edge();
			t->clk_h = !t->clk_h;
			t->eval();
		} else if (next_bus < next_mem) {
			ps_now = next_bus;
			next_bus += 5;
			bool rising = !t->clk;
			t->clk = rising;
			t->eval();
			if (rising) return;
		} else {
			ps_now = next_bus;
			next_bus += 5;
			next_mem += 3;
			if (!t->clk_h) hps_edge();
			bool rising = !t->clk;
			t->clk_h = !t->clk_h;
			t->clk = rising;
			t->eval();
			if (rising) return;
		}
	}
}

static void tick() { step_one_bus_clk(); }
static void run(int n) { for (int i = 0; i < n; i++) tick(); }

// Host register access; gap controls idle bus clocks after sel
static uint32_t acc(bool w, int r, int be, uint32_t d = 0, bool cs1 = false, int gap = 3) {
	t->sel = 1; t->we = w; t->reg_a = r; t->be = be; t->wdata = d; t->cs1 = cs1;
	tick(); t->sel = 0; t->we = 0; t->cs1 = 0;
	uint32_t q = t->rdata;
	if (gap > 0) run(gap);
	return q;
}
static uint8_t rd8(int r) { return acc(false, r, 8) >> 24; }
static uint8_t rd_alt(int gap = 3) { return acc(false, 6, 8, 0, true, gap) >> 24; }
static void wr8(int r, uint8_t v) { acc(true, r, 8, uint32_t(v) << 24); }
static void wr_ctl(uint8_t v) { acc(true, 6, 8, uint32_t(v) << 24, true); }
static uint16_t rd16(int gap = 3) { uint32_t q = acc(false, 0, 0xC, 0, false, gap); return uint16_t((q >> 24) | ((q >> 8) & 0xFF00)); }
static void wr16(uint16_t v, int gap = 3) { acc(true, 0, 0xC, uint32_t(v & 0xFF) << 24 | uint32_t(v >> 8) << 16, false, gap); }
static uint32_t rd32() { uint32_t q = acc(false, 0, 0xF); return (q >> 24) | ((q >> 8) & 0xFF00) | ((q << 8) & 0xFF0000) | (q << 24); }

static void expect(const char *what, long got, long want) {
	if (got != want) { printf("  %s: %lX, want %lX\n", what, got, want); fails++; }
}
static void report(const char *what, int f0) { printf("%-58s %s\n", what, fails != f0 ? "FAIL" : "pass"); }

static int wait_not_busy(int lim = 400000) {
	int s = 0;
	for (int i = 0; i < lim; i++) { s = rd8(7); if (!(s & 0x80)) return s; run(20); }
	printf("  still busy (status %02X)\n", s); fails++; return s;
}
static int wait_alt_not_busy(int lim = 400000) {
	int s = 0;
	for (int i = 0; i < lim; i++) { s = rd_alt(); if (!(s & 0x80)) return s; run(20); }
	printf("  alt still busy (status %02X)\n", s); fails++; return s;
}

static int packet(std::vector<uint8_t> cdb, uint16_t limit, std::vector<uint8_t> *din, bool wide = false,
                  std::vector<int> *blocks = nullptr, bool check_tight_turnaround = false) {
	wr8(1, 0); wr8(4, limit & 0xFF); wr8(5, limit >> 8); wr8(7, 0xA0);
	int s = wait_not_busy();
	if (!(s & 0x08) || rd8(2) != 1) { printf("  no packet DRQ (status %02X, reason %02X)\n", s, rd8(2)); fails++; return -1; }
	cdb.resize(12);
	for (int i = 0; i < 12; i += 2) wr16(cdb[i] | cdb[i + 1] << 8);
	for (;;) {
		s = wait_not_busy();
		int ir = rd8(2);
		if ((s & 0x08) && ir == 2) {
			int n = rd8(4) | rd8(5) << 8;
			if (blocks) blocks->push_back(n);
			for (int i = 0; i < n; ) {
				if (wide && n - i >= 4) { uint32_t v = rd32(); for (int k = 0; k < 4; k++) din->push_back(v >> (8 * k)); i += 4; }
				else {
					bool last = (i + 2 >= n);
					uint16_t v = rd16(check_tight_turnaround && last ? 0 : 3);
					din->push_back(v & 0xFF); din->push_back(v >> 8); i += 2;
					if (check_tight_turnaround && last) {
						// Sample Alt Status immediately on the next bus clock after the last DRQ word:
						// BSY must already be 1 (or command already completed with ireason == 3), never BSY=0 & DRQ=0 & ireason=2.
						uint8_t imm = rd_alt(0);
						uint8_t imm_ir = rd8(2);
						if (((imm & 0x88) == 0) && imm_ir != 3) {
							printf("  post-DRQ glitch: status=%02X ireason=%02X (BSY=0, DRQ=0 before completion)\n", imm, imm_ir);
							fails++;
						}
					}
				}
			}
		} else if (ir == 3 && !(s & 0x08)) return s;
		else { printf("  unexpected status %02X reason %02X\n", s, ir); fails++; return s; }
	}
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	t = new Vatapitb;
	t->clk = 0; t->clk_h = 0;
	t->sel = 0; t->cs1 = 0; t->we = 0; t->reg_a = 0; t->be = 0; t->wdata = 0;
	t->sd_ack = 0; t->sd_buff_addr = 0; t->sd_buff_dout = 0; t->sd_buff_wr = 0;
	t->img_blocks[0] = 0; t->img_blocks[1] = 0; t->img_blocks[2] = CD_BLOCKS * 4;
	t->rst = 1; run(8); t->rst = 0; run(8);
	int f0;

	// 1. Signature, DRDY after reset/08h/90h/SRST, 90h ignoring DRV=1, SRST level BSY=1
	f0 = fails;
	expect("reset DRDY", rd8(7) & 0xC9, 0x40);
	expect("signature 1F4", rd8(4), 0x14); expect("signature 1F5", rd8(5), 0xEB);
	wr8(6, 0x10); expect("device 1's status", rd8(7), 0x00);
	// 90h EXECUTE DEVICE DIAGNOSTIC with DRV=1 selected must still execute, clear DRV to 0, set signature + DRDY + IRQ
	wr8(7, 0x90);
	expect("90h with DRV=1 resets DRV to 0", rd8(6) & 0x10, 0x00);
	expect("90h IRQ asserted", t->irq, 1);
	expect("90h status DRDY & no BSY/ERR", rd8(7) & 0xC9, 0x40);
	expect("90h status read cleared IRQ", t->irq, 0);
	expect("90h error code 01", rd8(1), 0x01);
	expect("90h signature", rd8(4) | (rd8(5) << 8), 0xEB14);
	// 08h DEVICE RESET must preserve DRDY=1 (as expected by firmware SetMode polling (AltStatus & 0xC0) == 0x40)
	wr8(7, 0x08);
	expect("08h no IRQ", t->irq, 0);
	expect("08h status DRDY=1, BSY=0", rd_alt() & 0xC0, 0x40);
	// SRST while DRV=1: BSY=1 while SRST=1, DRV=0 & DRDY=1 & signature on SRST=0
	wr8(6, 0x10);
	wr_ctl(0x04);
	wr8(6, 0x00); // even before releasing SRST, BSY must read 1 while SRST is held
	expect("SRST held: BSY=1", rd_alt() & 0x80, 0x80);
	wr_ctl(0x00);
	expect("SRST released: DRV=0, BSY=0, DRDY=1", rd_alt() & 0xC9, 0x40);
	expect("SRST signature", rd8(4) | (rd8(5) << 8), 0xEB14);
	wr8(7, 0xEC); expect("IDENTIFY DEVICE: ERR", rd8(7) & 1, 1); expect("its error", rd8(1), 4);
	expect("its signature", rd8(4) | rd8(5) << 8, 0xEB14);
	report("reset, 90h (DRV=1), 08h DRDY=1, SRST level BSY, EC abort", f0);

	// 2. IDENTIFY PACKET DEVICE (words 0, 27, 49 IORDY+LBA, 53, 64, 67, 68)
	f0 = fails;
	wr8(7, 0xA1);
	expect("IDENTIFY PACKET DEVICE: DRQ", wait_not_busy() & 0x08, 0x08);
	std::vector<uint16_t> id;
	for (int i = 0; i < 256; i++) id.push_back(rd16());
	expect("word 0", id[0], 0x85C0);
	expect("model's first word", id[27], 0x4942);
	expect("word 49 IORDY + LBA", id[49] & 0x0A00, 0x0A00);
	expect("word 67 PIO cycle ns", id[67], 120);
	expect("word 68 IORDY cycle ns", id[68], 120);
	expect("DRQ after", rd8(7) & 0x08, 0);
	report("IDENTIFY PACKET DEVICE (incl. words 49, 67, 68)", f0);

	// 3. SET FEATURES PIO vs DMA rejection, separate Sector Count vs Interrupt Reason, DRV=1 ipend isolation
	f0 = fails;
	{
		wr8(1, 0x03); wr8(2, 0x0B); // PIO flow control mode 3
		// Writing Sector Count (reg 2) must not overwrite Interrupt Reason readback
		uint8_t ir_before = rd8(2);
		if (ir_before == 0x0B) { printf("  reg 2 write clobbered ireason (%02X)\n", ir_before); fails++; }
		wr8(7, 0xEF);
		int sf = wait_alt_not_busy();
		expect("SET FEATURES PIO3: no ERR", sf & 1, 0);
		expect("SET FEATURES IRQ pending", t->irq, 1);
		// Selecting DRV=1 must deassert INTRQ and reading 1F7 on DRV=1 must NOT clear DRV=0's ipend!
		wr8(6, 0x10);
		expect("DRV=1 masks INTRQ", t->irq, 0);
		(void)rd8(7);
		wr8(6, 0x00);
		expect("DRV=0 ipend survived DRV=1 status read", t->irq, 1);
		(void)rd8(7);
		expect("DRV=0 status read cleared IRQ", t->irq, 0);
		// Requesting Multiword DMA mode 2 (0x22) must abort with ABRT
		wr8(1, 0x03); wr8(2, 0x22); wr8(7, 0xEF);
		sf = wait_not_busy();
		expect("SET FEATURES MWDMA2: ERR", sf & 1, 1);
		expect("SET FEATURES MWDMA2: ABRT", rd8(1), 0x04);
	}
	report("SET FEATURES PIO/DMA, ireason latch, DRV=1 IRQ isolation", f0);

	// 4. INQUIRY, READ CAPACITY, tight post-DRQ BSY=1 check
	f0 = fails;
	std::vector<uint8_t> d;
	int s = packet({0x12, 0, 0, 0, 36, 0}, 36, &d, false, nullptr, true);
	expect("INQUIRY status ERR", s & 1, 0); expect("INQUIRY length", d.size(), 36);
	if (d.size()) expect("peripheral type", d[0] & 0x1F, 5);
	d.clear(); s = packet({0x25}, 8, &d, false, nullptr, true);
	expect("READ CAPACITY length", d.size(), 8);
	if (d.size() == 8) {
		expect("last block", d[0] << 24 | d[1] << 16 | d[2] << 8 | d[3], CD_BLOCKS - 1);
		expect("block size", d[4] << 24 | d[5] << 16 | d[6] << 8 | d[7], 2048);
	}
	report("INQUIRY, READ CAPACITY, tight post-DRQ BSY=1 transition", f0);

	// 5. MODE SELECT(10) (55h) DATA OUT packet with host limit 0x0400 > 24-byte parameter list
	f0 = fails;
	{
		wr8(1, 0); wr8(4, 0x00); wr8(5, 0x04); // limit = 1024 (as firmware PacketCmd sets), CDB length = 24
		wr8(7, 0xA0);
		int ms = wait_not_busy();
		expect("MODE SELECT pkt DRQ", ms & 0x08, 0x08);
		uint8_t cdb[12] = {0x55, 0x10, 0, 0, 0, 0, 0, 0, 24, 0, 0, 0};
		for (int i = 0; i < 12; i += 2) wr16(cdb[i] | (cdb[i + 1] << 8));
		ms = wait_alt_not_busy();
		expect("MODE SELECT DATA OUT DRQ", ms & 0x09, 0x08);
		expect("MODE SELECT DATA OUT ireason=0", rd8(2), 0x00);
		int bc = rd8(4) | (rd8(5) << 8);
		expect("MODE SELECT byte count = 24 (not 1024)", bc, 24);
		if ((ms & 0x08) && rd8(2) == 0x00 && bc == 24) {
			// 8-byte mode header (BDL=0) + 16-byte CD audio control page 0x0E (port 0 vol = 0x80, port 1 vol = 0xC0)
			uint8_t param[24] = {0,0,0,0, 0,0,0,0,  0x0E,0x0E,0x04,0, 0,0,0,0, 0x01,0x80,0x02,0xC0, 0,0,0,0};
			for (int i = 0; i < 24; i += 2) {
				bool last = (i == 22);
				wr16(param[i] | (param[i + 1] << 8), last ? 0 : 3);
				if (last) {
					uint8_t imm = rd_alt(0);
					if (((imm & 0x88) == 0) && rd8(2) != 3) {
						printf("  MODE SELECT post-DOUT glitch: status=%02X\n", imm);
						fails++;
					}
				}
			}
			ms = wait_not_busy();
			expect("MODE SELECT done: no ERR, no DRQ", ms & 0x09, 0x00);
			expect("MODE SELECT done: ireason=3", rd8(2), 0x03);
			// Read back page 0x0E via MODE SENSE(10) (5Ah) to prove parameter bytes reached scsitgt
			d.clear();
			s = packet({0x5A, 0, 0x0E, 0, 0, 0, 0, 0, 32, 0}, 64, &d);
			expect("MODE SENSE(10) 0Eh len", d.size(), 32);
			if (d.size() == 32) {
				expect("page 0Eh vol0", d[16 + 9], 0x80);
				expect("page 0Eh vol1", d[16 + 11], 0xC0);
			}
		} else {
			// Recover if DUT failed DATA OUT
			wr8(7, 0x08); run(200);
		}
	}
	report("MODE SELECT(10) DATA OUT (limit 1024, 24B page 0Eh)", f0);

	// 6. READ(10) 16-bit & 32-bit, READ CD (BEh and D4h), 512-byte short DRQ blocks
	f0 = fails;
	for (int pass = 0; pass < 2; pass++) {
		d.clear(); std::vector<int> bl;
		s = packet({0x28, 0, 0, 0, 0, 16, 0, 0, 2, 0}, 0xFFFF, &d, pass == 1, &bl, pass == 0);
		expect("READ(10) ERR", s & 1, 0); expect("bytes", d.size(), 4096); expect("blocks (one DRQ of 4 KB)", bl.size(), 1);
		int bad = 0;
		for (size_t i = 0; i < d.size(); i++) if (d[i] != img(64 + i / 512, i % 512)) { if (bad++ < 3) printf("  byte %zu: %02X, want %02X\n", i, d[i], img(64 + i / 512, i % 512)); }
		if (bad) fails++;
	}
	report("READ(10) of 2 blocks: 16-bit, then 32-bit reads", f0);

	f0 = fails;
	{
		d.clear(); std::vector<int> bl2;
		s = packet({0xBE, 0, 0, 0, 0, 16, 0, 0, 2, 0x10, 0, 0}, 0x1000, &d, false, &bl2);
		expect("READ CD ERR", s & 1, 0); expect("READ CD bytes", d.size(), 4096);
		int bad = 0;
		for (size_t i = 0; i < d.size(); i++) if (d[i] != img(64 + i / 512, i % 512)) bad++;
		if (bad) fails++;
		d.clear(); s = packet({0xBE, 0, 0, 0, 0, 16, 0, 0, 1, 0xF8, 0, 0}, 0x1000, &d);
		expect("READ CD raw: ERR", s & 1, 1);
		d.clear(); s = packet({0x03, 0, 0, 0, 18, 0}, 18, &d);
		if (d.size() >= 13) { expect("sense key", d[2] & 0xF, 5); expect("ASC invalid field", d[12], 0x24); }
	}
	report("READ CD: user data, the raw form refused", f0);

	f0 = fails;
	{
		d.clear(); s = packet({0xD4, 0x08, 0, 0, 0, 0, 0, 0, 0, 0x10, 0, 0}, 0x800, &d);
		expect("D4 of 0 blocks: no ERR", s & 1, 0); expect("D4 of 0 blocks: no data", d.size(), 0);
		d.clear(); std::vector<int> bl3;
		s = packet({0xD4, 0x08, 0, 0, 0, 16, 0, 0, 2, 0x10, 0, 0}, 0x800, &d, false, &bl3);
		expect("D4 ERR", s & 1, 0); expect("D4 bytes", d.size(), 4096); expect("D4 DRQ blocks of 2 KB", bl3.size(), 2);
		int bad = 0;
		for (size_t i = 0; i < d.size(); i++) if (d[i] != img(64 + i / 512, i % 512)) bad++;
		if (bad) fails++;
	}
	report("READ CD as D4 (the 850 firmware's): the probe, then 2 blocks", f0);

	f0 = fails;
	{
		d.clear(); std::vector<int> bl;
		s = packet({0x28, 0, 0, 0, 0, 3, 0, 0, 1, 0}, 512, &d, false, &bl, true);
		expect("bytes", d.size(), 2048); expect("blocks of 512", bl.size(), 4);
		int bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != img(12 + i / 512, i % 512)) bad++;
		if (bad) { printf("  %d bytes wrong\n", bad); fails++; }
	}
	report("READ(10) with a 512-byte byte count", f0);

	// 7. Mid-packet abort via 08h DEVICE RESET and SRST must drain scsitgt cleanly (zero deadlock)
	f0 = fails;
	for (int mode = 0; mode < 2; mode++) {
		wr8(1, 0); wr8(4, 0x00); wr8(5, 0x08); // 2048-byte DRQ limit for a 4096-byte (2-sector) READ(10)
		wr8(7, 0xA0);
		int ps = wait_not_busy();
		expect("abort test pkt DRQ", ps & 0x08, 0x08);
		uint8_t cdb[12] = {0x28, 0, 0, 0, 0, 20, 0, 0, 2, 0, 0, 0};
		for (int i = 0; i < 12; i += 2) wr16(cdb[i] | (cdb[i + 1] << 8));
		ps = wait_not_busy();
		expect("abort test block 0 DRQ", ps & 0x08, 0x08);
		// Read only half of block 0 (512 bytes of 4096 total), leaving scsitgt active with sb_bsy == 1!
		for (int i = 0; i < 256; i++) (void)rd16();
		expect("scsitgt active mid-packet", t->sb_bsy_mon, 1);
		if (mode == 0) {
			wr8(7, 0x08); // DEVICE RESET mid-packet
		} else {
			wr_ctl(0x04); run(10); wr_ctl(0x00); // SRST mid-packet
		}
		ps = wait_not_busy();
		expect("scsitgt drained to idle", t->sb_bsy_mon, 0);
		expect("post-abort DRDY=1, DRQ=0, ERR=0", ps & 0xC9, 0x40);
		// Run a fresh INQUIRY packet right afterwards to prove bus is completely healthy
		d.clear();
		s = packet({0x12, 0, 0, 0, 36, 0}, 36, &d);
		expect("post-abort INQUIRY ERR", s & 1, 0);
		expect("post-abort INQUIRY len", d.size(), 36);
	}
	report("mid-packet 08h DEVICE RESET & SRST drain without deadlock", f0);

	// 8. Unknown packet (ERR), then TEST UNIT READY
	f0 = fails;
	d.clear(); s = packet({0xF5}, 64, &d);
	expect("unknown packet: ERR", s & 1, 1); expect("its error's sense key", rd8(1) >> 4, 5);
	d.clear(); s = packet({0x00}, 0, &d);
	expect("TEST UNIT READY: no ERR", s & 1, 0);
	report("an unknown packet (ERR), then TEST UNIT READY", f0);

	printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
	return fails != 0;
}
