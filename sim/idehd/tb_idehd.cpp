// IBMRS6K7248 - IDE hard disk, Fire Coral, and Power Series 850 machine-wiring regression bench:
//   - ATA-2 (ANSI X3.221) primary/slave signature, SRST level BSY=1 & DRV/mult/geometry reset, 90h diagnostic
//   - Unread IDENTIFY DEVICE (ECh, as firmware InitialScan performs) followed by new commands (DRQ must clear)
//   - IDENTIFY DEVICE exact cylinder division (blocks / 1008, not blocks >> 10), post-verify completion (no
//     spurious IRQ or stale stat_b UNC error), and Words 49, 51, 54-59, 60-61, 64, 67, 68
//   - INITIALIZE DEVICE PARAMETERS (91h) custom CHS translation + invalid CHS bounds (snum=0, >spt, >=heads -> IDNF)
//   - READ/WRITE SECTORS (20h/30h), WRITE VERIFY (3Ch), READ/WRITE MULTIPLE (C4h/C5h), SET MULTIPLE (C6h power-of-2
//     validation and scnt=0 disable), SET FEATURES (EFh PIO vs DMA ABRT), and end-of-disk span IDNF
//   - Inter-block BSY=1, DRQ=0 turnaround and deferred INTRQ per ATA-2 9.4/9.5
//   - Fire Coral (1014:000A) PCI config + BAR0 index/data M10K read/write
//   - Full IBMRS6K7248_machine (Model 0xF1) 16-bit taskfile byte-lane split (out16 0x0174 / 0x01F2, BE & LE),
//     discontiguous I/O map (0850), 53C810 sb_rst guard, and shared edge-triggered IRQ 13 (0838 + 8259 PIC).

#include "Videhdtb.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <vector>
#include <map>

static Videhdtb *t;
static int fails;
static const uint32_t HD_BLOCKS = 32256;         // 32 * 16 * 63 = exact 32 cylinders (blocks >> 10 would give 31!)
static const uint32_t CD_BLOCKS = 4000;          // 2 KB blocks

static std::map<uint64_t, uint8_t> written[2];
static uint8_t img(int bus, int slot, uint64_t blk, int off) {
	if (slot == 0) {
		auto it = written[bus].find(blk * 512 + off);
		if (it != written[bus].end()) return it->second;
	}
	return uint8_t(blk * 13 + off * 7 + (off >> 8) + slot * 101);
}

struct HpsBfm {
	int state = 0, slot = 0, wait = 0, n = 0, i = 0, wr = 0;
};
static HpsBfm h0, hm;
static uint64_t h0_lba, hm_lba;

static void step_hps_unit() {
	t->sd_buff_wr = 0;
	switch (h0.state) {
	case 0:
		for (int s = 0; s < 3; s++) if (((t->sd_rd | t->sd_wr) >> s) & 1) {
			h0.slot = s; h0.wr = (t->sd_wr >> s) & 1; h0_lba = t->sd_lba[s];
			h0.n = (t->sd_blk_cnt[s] + 1) * 512; h0.i = -1; h0.wait = 100; h0.state = 1;
			break;
		}
		break;
	case 1: if (--h0.wait == 0) { t->sd_ack = 1 << h0.slot; h0.state = 2; } break;
	case 2:
		if (!h0.wr) {
			if (h0.i < 0) h0.i = 0;
			if (h0.i < h0.n) {
				t->sd_buff_addr = h0.i;
				t->sd_buff_dout = img(0, h0.slot, h0_lba + h0.i / 512, h0.i % 512);
				t->sd_buff_wr = 1; h0.i++;
			} else { t->sd_ack = 0; h0.state = 3; h0.wait = 6; }
		} else {
			if (h0.i >= 0 && h0.i < h0.n)
				written[0][(h0_lba + h0.i / 512) * 512 + h0.i % 512] = t->sd_buff_din[h0.slot];
			h0.i++;
			if (h0.i < h0.n) t->sd_buff_addr = h0.i;
			else if (h0.i > h0.n) { t->sd_ack = 0; h0.state = 3; h0.wait = 6; }
		}
		break;
	case 3: if (--h0.wait == 0) h0.state = 0; break;
	}
}

static void step_hps_mach() {
	t->m_sd_buff_wr = 0;
	switch (hm.state) {
	case 0:
		for (int s = 0; s < 3; s++) if (((t->m_sd_rd | t->m_sd_wr) >> s) & 1) {
			hm.slot = s; hm.wr = (t->m_sd_wr >> s) & 1; hm_lba = t->m_sd_lba[s];
			hm.n = (t->m_sd_blk_cnt[s] + 1) * 512; hm.i = -1; hm.wait = 100; hm.state = 1;
			break;
		}
		break;
	case 1: if (--hm.wait == 0) { t->m_sd_ack = 1 << hm.slot; hm.state = 2; } break;
	case 2:
		if (!hm.wr) {
			if (hm.i < 0) hm.i = 0;
			if (hm.i < hm.n) {
				t->m_sd_buff_addr = hm.i;
				t->m_sd_buff_dout = img(1, hm.slot, hm_lba + hm.i / 512, hm.i % 512);
				t->m_sd_buff_wr = 1; hm.i++;
			} else { t->m_sd_ack = 0; hm.state = 3; hm.wait = 6; }
		} else {
			if (hm.i >= 0 && hm.i < hm.n)
				written[1][(hm_lba + hm.i / 512) * 512 + hm.i % 512] = t->m_sd_buff_din[hm.slot];
			hm.i++;
			if (hm.i < hm.n) t->m_sd_buff_addr = hm.i;
			else if (hm.i > hm.n) { t->m_sd_ack = 0; hm.state = 3; hm.wait = 6; }
		}
		break;
	case 3: if (--hm.wait == 0) hm.state = 0; break;
	}
}

// Asynchronous 60 MHz clk (period 10) vs 100 MHz clk_h (period 6)
static uint64_t next_bus = 5, next_mem = 3;
static void tick() {
	for (;;) {
		if (next_mem < next_bus) {
			next_mem += 3;
			if (!t->clk_h) { step_hps_unit(); step_hps_mach(); }
			t->clk_h = !t->clk_h;
			t->eval();
		} else if (next_bus < next_mem) {
			next_bus += 5;
			bool rising = !t->clk;
			t->clk = rising;
			t->eval();
			if (rising) return;
		} else {
			next_bus += 5;
			next_mem += 3;
			if (!t->clk_h) { step_hps_unit(); step_hps_mach(); }
			bool rising = !t->clk;
			t->clk_h = !t->clk_h;
			t->clk = rising;
			t->eval();
			if (rising) return;
		}
	}
}
static void run(int n) { for (int i = 0; i < n; i++) tick(); }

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
static void wr32(uint32_t v) { acc(true, 0, 0xF, (v & 0xFF) << 24 | ((v >> 8) & 0xFF) << 16 | ((v >> 16) & 0xFF) << 8 | (v >> 24)); }

// Machine CPU-bus helpers (Big-Endian bus transactions at 0x8000_0000 + port)
static uint32_t m_bus(bool we, uint32_t byte_addr, uint8_t be, uint32_t wdata = 0) {
	t->mc_req = 1; t->mc_we = we; t->mc_addr = byte_addr >> 2; t->mc_be = be; t->mc_wdata = wdata;
	int guard = 0;
	for (;;) {
		tick();
		if (t->mc_ack) {
			uint32_t r = t->mc_rdata;
			t->mc_req = 0; t->mc_we = 0;
			tick();
			return r;
		}
		if (++guard > 10000) { printf("  machine bus timeout @ %08X\n", byte_addr); fails++; t->mc_req = 0; tick(); return 0; }
	}
}
static uint8_t m_in8(uint16_t port) {
	int lane = port & 3;
	uint32_t r = m_bus(false, 0x80000000u | (port & ~3u), 8 >> lane);
	return uint8_t(r >> (24 - 8 * lane));
}
static void m_out8(uint16_t port, uint8_t v) {
	int lane = port & 3;
	m_bus(true, 0x80000000u | (port & ~3u), 8 >> lane, uint32_t(v) << (24 - 8 * lane));
}
// Big-endian CPU 16-bit halfword store/load at aligned port (e.g. out16(0x0174, 0x0008) puts 0x00 at 0x174, 0x08 at 0x175)
static void m_out16_be(uint16_t port, uint16_t v) {
	int lane = port & 2;
	m_bus(true, 0x80000000u | (port & ~3u), 0xC >> lane, uint32_t(v) << (16 - 8 * lane));
}
static uint16_t m_in16_be(uint16_t port) {
	int lane = port & 2;
	uint32_t r = m_bus(false, 0x80000000u | (port & ~3u), 0xC >> lane);
	return uint16_t(r >> (16 - 8 * lane));
}
// Little-endian CPU (after port 92 bit 1 = 1) 16-bit halfword store/load (CPU munges EA by XOR 6)
static void m_out16_le(uint16_t port, uint16_t v) {
	uint32_t ea = (0x80000000u | port) ^ 6u;
	int lane = ea & 2;
	m_bus(true, ea & ~3u, 0xC >> lane, uint32_t(v) << (16 - 8 * lane));
}
static uint16_t m_in16_le(uint16_t port) {
	uint32_t ea = (0x80000000u | port) ^ 6u;
	int lane = ea & 2;
	uint32_t r = m_bus(false, ea & ~3u, 0xC >> lane);
	return uint16_t(r >> (16 - 8 * lane));
}

static void expect(const char *what, long got, long want) {
	if (got != want) { printf("  %s: %lX, want %lX\n", what, got, want); fails++; }
}
static void report(const char *what, int f0) { printf("%-60s %s\n", what, fails != f0 ? "FAIL" : "pass"); }
static int wait_not_busy(int lim = 400000) {
	int s = 0;
	for (int i = 0; i < lim; i++) { s = rd8(7); if (!(s & 0x80)) return s; run(20); }
	printf("  still busy (status %02X)\n", s); fails++; return s;
}
static int wait_irq(int lim = 400000) {
	for (int i = 0; i < lim; i++) { if (t->irq) return 1; run(10); }
	printf("  no interrupt\n"); fails++; return 0;
}

static int read_cmd(uint8_t cmd, uint32_t lba, int n, std::vector<uint8_t> *d, bool wide = false, int blk = 1,
                    bool chs = false, int heads = 16, int spt = 63) {
	wr8(2, n & 0xFF);
	if (chs) {
		uint32_t c = lba / (heads * spt), h = (lba / spt) % heads, s = lba % spt + 1;
		wr8(3, s); wr8(4, c); wr8(5, c >> 8); wr8(6, 0x10 | h);
	} else {
		wr8(3, lba); wr8(4, lba >> 8); wr8(5, lba >> 16); wr8(6, 0xF0 | ((lba >> 24) & 0xF));
	}
	wr8(7, cmd);
	int st = 0, blocks = 0;
	for (int left = n; left > 0; ) {
		if (!wait_irq()) { printf("  (read block %d of %d: status %02X, error %02X)\n", blocks, n, rd8(7), rd8(1)); return -1; }
		st = wait_not_busy();
		if (st & 1) { printf("  (read block %d: ERR, error %02X)\n", blocks, rd8(1)); return st; }
		if (!(st & 0x08)) { printf("  no DRQ (status %02X)\n", st); fails++; return st; }
		int k = left < blk ? left : blk;
		for (int i = 0; i < k * 512; ) {
			if (wide) { uint32_t v = rd32(); for (int j = 0; j < 4; j++) d->push_back(v >> (8 * j)); i += 4; }
			else { uint16_t v = rd16(); d->push_back(v & 0xFF); d->push_back(v >> 8); i += 2; }
		}
		left -= k; blocks++;
	}
	st = wait_not_busy();
	expect("read: DRQ clear at the end", st & 0x08, 0);
	return st;
}

static int write_cmd(uint8_t cmd, uint32_t lba, int n, const std::vector<uint8_t> &d, int blk = 1,
                     bool chs = false, int heads = 16, int spt = 63, bool check_interblock_bsy = false) {
	wr8(2, n & 0xFF);
	if (chs) {
		uint32_t c = lba / (heads * spt), h = (lba / spt) % heads, s = lba % spt + 1;
		wr8(3, s); wr8(4, c); wr8(5, c >> 8); wr8(6, 0x10 | h);
	} else {
		wr8(3, lba); wr8(4, lba >> 8); wr8(5, lba >> 16); wr8(6, 0xF0 | ((lba >> 24) & 0xF));
	}
	wr8(7, cmd);
	size_t p = 0;
	for (int left = n; left > 0; ) {
		int st = wait_not_busy();
		if (st & 1) return st;
		if (!(st & 0x08)) { printf("  write: no DRQ (status %02X)\n", st); fails++; return st; }
		int k = left < blk ? left : blk;
		for (int i = 0; i < k * 512; i += 2) {
			bool last_word_of_nonfinal = check_interblock_bsy && (left > k) && (i + 2 == k * 512);
			wr16(d[p] | (d[p + 1] << 8), last_word_of_nonfinal ? 0 : 3);
			p += 2;
			if (last_word_of_nonfinal) {
				// Per ATA-2 9.5 & OS/2 dd_ide requirement: right after last word of block, BSY=1, DRQ=0, irq=0
				uint8_t imm = rd_alt(0);
				if ((imm & 0x88) != 0x80 || t->irq != 0) {
					printf("  inter-block turnaround missing: alt=%02X irq=%d (want BSY=1, DRQ=0, irq=0)\n", imm, t->irq);
					fails++;
				}
			}
		}
		left -= k;
		if (!wait_irq()) return -1;
	}
	return wait_not_busy();
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	t = new Videhdtb;
	t->clk = 0; t->clk_h = 0;
	t->sel = 0; t->cs1 = 0; t->we = 0; t->reg_a = 0; t->be = 0; t->wdata = 0;
	t->fc_cfg_sel = 0; t->fc_cfg_we = 0; t->fc_cfg_reg = 0; t->fc_cfg_be = 0; t->fc_cfg_wdata = 0;
	t->fc_io_sel = 0; t->fc_io_we = 0; t->fc_io_off = 0; t->fc_io_wdata = 0;
	t->mc_req = 0; t->mc_we = 0; t->mc_addr = 0; t->mc_be = 0; t->mc_wdata = 0;
	t->sd_ack = 0; t->sd_buff_addr = 0; t->sd_buff_dout = 0; t->sd_buff_wr = 0;
	t->m_sd_ack = 0; t->m_sd_buff_addr = 0; t->m_sd_buff_dout = 0; t->m_sd_buff_wr = 0;
	t->img_blocks[0] = HD_BLOCKS; t->img_blocks[1] = 0; t->img_blocks[2] = CD_BLOCKS * 4;
	t->rst = 1; run(10); t->rst = 0; run(40);
	int f0;

	// 1. Reset signature, unread IDENTIFY DEVICE (firmware InitialScan) followed by new command
	f0 = fails;
	wr8(6, 0x10);
	expect("device 1 status DRDY", rd8(7) & 0xC8, 0x40);
	expect("signature 1F3", rd8(3), 0x01); expect("signature 1F4", rd8(4), 0x00); expect("signature 1F5", rd8(5), 0x00);
	wr8(6, 0x00); expect("device 0 (CD) signature 1F4", rd8(4), 0x14); expect("device 0 signature 1F5", rd8(5), 0xEB);
	// Reproduce firmware InitialScan: send ECh to idehd, wait DRQ=1, do NOT read 0x1F0, then send RECALIBRATE (10h)
	wr8(6, 0x10); wr8(7, 0xEC);
	wait_irq(); expect("InitialScan ECh DRQ=1", wait_not_busy() & 0x08, 0x08);
	wr8(7, 0x10); // RECALIBRATE without draining ECh buffer
	wait_irq();
	expect("RECALIBRATE after unread ECh cleared DRQ", wait_not_busy() & 0xC9, 0x40);
	report("reset signatures + unread ECh cleared by subsequent cmd", f0);

	// 2. IDENTIFY DEVICE exact cylinder division (32256 / 1008 = 32, not 31), post-verify/error safety
	f0 = fails;
	// First run READ VERIFY (sets verify=1) and an invalid command (sets ERR), then IDENTIFY DEVICE
	wr8(2, 2); wr8(3, 10); wr8(4, 0); wr8(5, 0); wr8(6, 0xF0); wr8(7, 0x40);
	wait_irq(); expect("pre-ID verify ok", wait_not_busy() & 0x09, 0);
	wr8(7, 0xEC);
	wait_irq(); int s = wait_not_busy();
	expect("IDENTIFY DEVICE: DRQ", s & 0x08, 0x08);
	std::vector<uint16_t> id;
	for (int i = 0; i < 256; i++) id.push_back(rd16(i == 255 ? 0 : 3));
	// Immediately on the next cycle after word 255: BSY=0, DRQ=0, ERR=0, and NO spurious extra completion IRQ!
	uint8_t post_id_alt = rd_alt(0);
	expect("post-IDENTIFY immediate BSY=0, DRQ=0, ERR=0", post_id_alt & 0x89, 0x00);
	run(20);
	expect("post-IDENTIFY no spurious completion IRQ", t->irq, 0);
	expect("word 0: fixed disk", id[0], 0x0040);
	expect("word 1 exact cylinders (blocks / 1008)", id[1], HD_BLOCKS / (16 * 63));
	expect("heads", id[3], 16); expect("sectors", id[6], 63);
	expect("word 49 IORDY + LBA", id[49] & 0x0A00, 0x0A00);
	expect("word 54 current cyls", id[54], HD_BLOCKS / (16 * 63));
	expect("word 57-58 current cap", uint32_t(id[57]) | (uint32_t(id[58]) << 16), (HD_BLOCKS / 1008) * 1008);
	expect("LBA sectors low", id[60], HD_BLOCKS & 0xFFFF); expect("LBA sectors high", id[61], HD_BLOCKS >> 16);
	expect("word 67 PIO cycle ns", id[67], 120); expect("word 68 IORDY cycle ns", id[68], 120);
	expect("model's first word", id[27], 0x4942);
	report("IDENTIFY DEVICE (exact cyls/1008, no post-verify IRQ/ERR)", f0);

	// 3. READ SECTORS 16-bit & 32-bit, WRITE SECTORS + inter-block BSY=1 turnaround, WRITE VERIFY (3Ch)
	f0 = fails;
	for (int pass = 0; pass < 2; pass++) {
		std::vector<uint8_t> d;
		s = read_cmd(0x20, 100, 3, &d, pass == 1);
		expect("READ SECTORS ERR", s & 1, 0); expect("bytes", d.size(), 1536);
		expect("READ SECTORS scnt=0 at completion", rd8(2), 0x00);
		int bad = 0;
		for (size_t i = 0; i < d.size(); i++)
			if (d[i] != img(0, 0, 100 + i / 512, i % 512))
				if (bad++ < 3) printf("  byte %zu: %02X, want %02X\n", i, d[i], img(0, 0, 100 + i / 512, i % 512));
		if (bad) fails++;
	}
	{
		std::vector<uint8_t> w;
		for (int i = 0; i < 2 * 512; i++) w.push_back(uint8_t(i * 3 + 1));
		s = write_cmd(0x30, 300, 2, w, 1, false, 16, 63, true);
		expect("WRITE SECTORS ERR", s & 1, 0);
		expect("WRITE SECTORS scnt=0 at completion", rd8(2), 0x00);
		std::vector<uint8_t> d; s = read_cmd(0x20, 300, 2, &d);
		int bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != w[i]) bad++;
		if (bad || d.size() != 1024) { printf("  read back: %d wrong of %zu\n", bad, d.size()); fails++; }
		// WRITE VERIFY (3Ch)
		for (int i = 0; i < 2 * 512; i++) w[i] = uint8_t(i * 7 + 9);
		s = write_cmd(0x3C, 310, 2, w);
		expect("WRITE VERIFY (3Ch) ERR", s & 1, 0);
		d.clear(); s = read_cmd(0x20, 310, 2, &d);
		bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != w[i]) bad++;
		if (bad || d.size() != 1024) { printf("  3Ch read back: %d wrong of %zu\n", bad, d.size()); fails++; }
	}
	report("READ/WRITE SECTORS, inter-block BSY=1, WRITE VERIFY (3Ch)", f0);

	// 4. INITIALIZE DEVICE PARAMETERS (91h) custom CHS (8 heads x 32 spt) + CHS bounds IDNF + SRST reset
	f0 = fails;
	{
		wr8(2, 32); wr8(6, 0x10 | 7); // UNIT=1, max head = 7 (8 heads), 32 sectors/track
		wr8(7, 0x91);
		wait_irq(); s = wait_not_busy();
		expect("INIT DEV PARAMS (8x32) no ERR", s & 1, 0);
		// Verify IDENTIFY words 54..58 updated to 8 heads x 32 spt
		wr8(7, 0xEC); wait_irq(); wait_not_busy();
		std::vector<uint16_t> id2;
		for (int i = 0; i < 256; i++) id2.push_back(rd16());
		expect("word 54 custom cyls", id2[54], HD_BLOCKS / (8 * 32));
		expect("word 55 custom heads", id2[55], 8);
		expect("word 56 custom spt", id2[56], 32);
		expect("word 57-58 custom cap", uint32_t(id2[57]) | (uint32_t(id2[58]) << 16), (HD_BLOCKS / 256) * 256);
		// Write 2 sectors at LBA 1234 via 8x32 CHS, then read back via LBA 1234!
		std::vector<uint8_t> w;
		for (int i = 0; i < 1024; i++) w.push_back(uint8_t(0xA5 ^ i));
		s = write_cmd(0x30, 1234, 2, w, 1, true, 8, 32);
		expect("CHS 8x32 write no ERR", s & 1, 0);
		std::vector<uint8_t> d;
		s = read_cmd(0x20, 1234, 2, &d, false, 1, false);
		int bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != w[i]) bad++;
		if (bad || d.size() != 1024) { printf("  CHS 8x32 -> LBA mismatch: %d\n", bad); fails++; }
		// Invalid CHS coordinates must abort with IDNF (0x10): snum=0, snum=33 (>32), head=8 (>=8)
		wr8(2, 1); wr8(3, 0); wr8(4, 0); wr8(5, 0); wr8(6, 0x10); wr8(7, 0x20);
		wait_irq(); expect("CHS snum=0 ERR", wait_not_busy() & 1, 1); expect("CHS snum=0 IDNF", rd8(1), 0x10);
		wr8(2, 1); wr8(3, 33); wr8(4, 0); wr8(5, 0); wr8(6, 0x10); wr8(7, 0x20);
		wait_irq(); expect("CHS snum=33 ERR", wait_not_busy() & 1, 1); expect("CHS snum=33 IDNF", rd8(1), 0x10);
		wr8(2, 1); wr8(3, 1); wr8(4, 0); wr8(5, 0); wr8(6, 0x10 | 8); wr8(7, 0x20);
		wait_irq(); expect("CHS head=8 ERR", wait_not_busy() & 1, 1); expect("CHS head=8 IDNF", rd8(1), 0x10);
		// SRST must restore default 16x63 geometry, reset DRV to 0, and hold BSY=1 while SRST=1
		wr_ctl(0x04);
		wr8(6, 0x10);
		expect("idehd SRST held: BSY=1", rd_alt() & 0x80, 0x80);
		wr_ctl(0x00);
		// After SRST release, DRV=0 (ATAPI master) is selected, not idehd UNIT=1
		expect("SRST selected DRV=0 (ATAPI sig)", rd8(4) | (rd8(5) << 8), 0xEB14);
		wr8(6, 0x10);
		expect("idehd post-SRST DRDY=1", rd8(7) & 0xC9, 0x40);
		// Read LBA 5000 by default 16x63 CHS
		d.clear();
		s = read_cmd(0x20, 5000, 2, &d, false, 1, true, 16, 63);
		expect("post-SRST 16x63 CHS ERR", s & 1, 0);
		bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != img(0, 0, 5000 + i / 512, i % 512)) bad++;
		if (bad) fails++;
	}
	report("INIT DEV PARAMS (91h 8x32), CHS bounds IDNF, SRST reset", f0);

	// 5. SET MULTIPLE power-of-2 & scnt=0 disable, READ/WRITE MULTIPLE, 256-sector chunking, span IDNF, SET FEATURES
	f0 = fails;
	{
		// Non-power-of-2 scnt=6 must abort with ABRT
		wr8(2, 6); wr8(7, 0xC6); wait_irq(); s = wait_not_busy();
		expect("SET MULTIPLE 6: ERR", s & 1, 1); expect("SET MULTIPLE 6: ABRT", rd8(1), 0x04);
		// Power-of-2 scnt=8 must succeed
		wr8(2, 8); wr8(7, 0xC6); wait_irq(); s = wait_not_busy(); expect("SET MULTIPLE 8: no ERR", s & 1, 0);
		std::vector<uint8_t> d;
		s = read_cmd(0xC4, 1000, 19, &d, true, 8);
		expect("READ MULTIPLE ERR", s & 1, 0); expect("bytes", d.size(), 19 * 512);
		int bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != img(0, 0, 1000 + i / 512, i % 512)) bad++;
		if (bad) fails++;
		std::vector<uint8_t> w; for (int i = 0; i < 10 * 512; i++) w.push_back(uint8_t(i ^ (i >> 7)));
		s = write_cmd(0xC5, 2000, 10, w, 8, false, 16, 63, true);
		expect("WRITE MULTIPLE ERR", s & 1, 0);
		// READ MULTIPLE past disk end when mult != 0 must report IDNF (0x10), not ABRT (0x04)!
		wr8(2, 8); wr8(3, HD_BLOCKS & 0xFF); wr8(4, HD_BLOCKS >> 8); wr8(5, HD_BLOCKS >> 16); wr8(6, 0xF0); wr8(7, 0xC4);
		wait_irq(); s = wait_not_busy();
		expect("READ MULTIPLE OOB: ERR", s & 1, 1); expect("READ MULTIPLE OOB: IDNF (not ABRT)", rd8(1), 0x10);
		// Multi-sector READ crossing HD_BLOCKS (start valid, end > HD_BLOCKS) must fail upfront with IDNF (0x10)!
		uint32_t near_end = HD_BLOCKS - 2;
		wr8(2, 4); wr8(3, near_end & 0xFF); wr8(4, near_end >> 8); wr8(5, near_end >> 16); wr8(6, 0xF0); wr8(7, 0x20);
		wait_irq(); s = wait_not_busy();
		expect("READ crossing end: ERR", s & 1, 1); expect("READ crossing end: IDNF (not UNC)", rd8(1), 0x10);
		// 256-sector write (scnt=0) + 40-sector READ MULTIPLE across 32-sector chunk edge
		w.clear(); for (int i = 0; i < 256 * 512; i++) w.push_back(uint8_t(i * 5 + (i >> 9)));
		s = write_cmd(0x30, 8000, 256, w);
		expect("WRITE SECTORS 256 ERR", s & 1, 0);
		d.clear(); s = read_cmd(0xC4, 8000, 40, &d, false, 8);
		bad = 0; for (size_t i = 0; i < d.size(); i++) if (d[i] != w[i]) bad++;
		if (bad || d.size() != 40 * 512) fails++;
		// SET MULTIPLE with scnt=0 must succeed (ERR=0) and disable Multiple Mode!
		wr8(2, 0); wr8(7, 0xC6); wait_irq(); s = wait_not_busy();
		expect("SET MULTIPLE 0 (disable): no ERR", s & 1, 0);
		wr8(2, 1); wr8(3, 0); wr8(4, 0); wr8(5, 0); wr8(6, 0xF0); wr8(7, 0xC4);
		wait_irq(); s = wait_not_busy();
		expect("READ MULTIPLE after disable: ERR", s & 1, 1); expect("its error ABRT", rd8(1), 0x04);
		// SET FEATURES: PIO mode ok, DMA mode -> ABRT
		wr8(1, 0x03); wr8(2, 0x0C); wr8(7, 0xEF); wait_irq(); expect("SET FEATURES PIO4 ok", wait_not_busy() & 1, 0);
		wr8(1, 0x03); wr8(2, 0x22); wr8(7, 0xEF); wait_irq(); expect("SET FEATURES DMA ERR", wait_not_busy() & 1, 1);
		expect("SET FEATURES DMA ABRT", rd8(1), 0x04);
	}
	report("MULTIPLE (pow2 & disable), 256-sec, span IDNF, SET FEATURES", f0);

	// 6. Fire Coral (1014:000A) PCI config + BAR0 index/data M10K read/write
	f0 = fails;
	{
		t->fc_cfg_sel = 1; t->fc_cfg_we = 0; t->fc_cfg_reg = 0; tick(); t->fc_cfg_sel = 0;
		expect("Fire Coral VID/DID", t->fc_cfg_rdata, 0x000A1014);
		// Enable I/O space (reg 0x04 -> word 1 = 0x0007) and BAR0 = 0x1000 (word 4)
		t->fc_cfg_sel = 1; t->fc_cfg_we = 1; t->fc_cfg_reg = 1; t->fc_cfg_be = 0xF; t->fc_cfg_wdata = 0x00000007; tick();
		t->fc_cfg_reg = 4; t->fc_cfg_wdata = 0x00001000; tick(); t->fc_cfg_sel = 0; t->fc_cfg_we = 0; tick();
		expect("Fire Coral io_on", t->fc_io_on, 1);
		expect("Fire Coral io_base", t->fc_io_base << 3, 0x1000);
		// Unwritten internal register must read deterministic 0x00 (even under --silicon-strict)
		t->fc_io_sel = 1; t->fc_io_we = 1; t->fc_io_off = 0; t->fc_io_wdata = 0x5A; tick();
		t->fc_io_we = 0; t->fc_io_off = 4; tick(); t->fc_io_sel = 0;
		expect("Fire Coral unwritten ireg[0x5A] == 0", t->fc_io_rdata, 0x00);
		// Back-to-back write ireg[0x24] = 0x73 and immediate next-cycle readback
		t->fc_io_sel = 1; t->fc_io_we = 1; t->fc_io_off = 0; t->fc_io_wdata = 0x24; tick();
		t->fc_io_off = 4; t->fc_io_wdata = 0x73; tick();
		t->fc_io_we = 0; t->fc_io_off = 4; tick(); t->fc_io_sel = 0;
		expect("Fire Coral back-to-back ireg[0x24] == 0x73", t->fc_io_rdata, 0x73);
	}
	report("Fire Coral PCI config + deterministic M10K iregs", f0);

	// 7. Full IBMRS6K7248_machine (Model 0xF1 Power Series 850):
	//    - 16-bit taskfile out16(0x0174, 0x0008) byte-lane split (reproducing ROM WritePacketBytes -> ATAPIreadRBA)
	//    - Little-endian mode (port 92 bit 1 = 1) 16-bit taskfile & 16-bit PIO data port
	//    - Shared edge-triggered IRQ 13 (0838 + 8259 PIC): overlapping Primary + Secondary IDE interrupts
	f0 = fails;
	{
		// Program master & slave 8259 PICs in IBMRS6K7248_machine (master base 0x20, slave base 0x28, unmask IRQ2 & IRQ13)
		m_out8(0x0020, 0x11); m_out8(0x0021, 0x20); m_out8(0x0021, 0x04); m_out8(0x0021, 0x01); m_out8(0x0021, 0xFB);
		m_out8(0x00A0, 0x11); m_out8(0x00A1, 0x28); m_out8(0x00A1, 0x02); m_out8(0x00A1, 0x01); m_out8(0x00A1, 0xDF);

		auto m_wait_nb = [&](uint16_t alt_port) -> uint8_t {
			uint8_t s0 = 0;
			for (int i = 0; i < 50000; i++) { s0 = m_in8(alt_port); if (!(s0 & 0x80)) return s0; run(20); }
			printf("  machine IDE busy timeout @ %04X (%02X)\n", alt_port, s0); fails++; return s0;
		};

		// First run an 8-byte READ CAPACITY on Secondary ATAPI (0x170) so bch becomes 0x00, bcl becomes 0x08
		m_out8(0x0176, 0xA0);
		m_out8(0x0174, 0x08); m_out8(0x0175, 0x00);
		m_out8(0x0177, 0xA0);
		m_wait_nb(0x0376);
		uint8_t cap_cdb[12] = {0x25,0,0,0,0,0,0,0,0,0,0,0};
		for (int i = 0; i < 12; i += 2) m_out16_be(0x0170, (cap_cdb[i] << 8) | cap_cdb[i + 1]);
		m_wait_nb(0x0376);
		(void)m_in8(0x0177);
		for (int i = 0; i < 4; i++) (void)m_in16_be(0x0170);
		for (int i = 0; i < 50000; i++) {
			if (!(m_in8(0x0376) & 0x80) && m_in8(0x0172) == 3) break;
			run(20);
		}
		(void)m_in8(0x0177);
		// Ack any pending 8259 vector
		if (t->mc_ext_irq) { (void)m_bus(false, 0xBFFFFFF0u, 8); m_out8(0x00A0, 0x20); m_out8(0x0020, 0x20); }

		// NOW reproduce exact IBM 850 ROM ATAPIreadRBA -> WritePacketBytes:
		// Single 16-bit write out16(0x0174, 0x0008) -> must write bcl=0x00 AND bch=0x08 (2048-byte limit, NOT 0x0000->4096)!
		m_out16_be(0x0174, 0x0008);
		expect("machine 16-bit taskfile split: 0x174 bcl==0x00", m_in8(0x0174), 0x00);
		expect("machine 16-bit taskfile split: 0x175 bch==0x08", m_in8(0x0175), 0x08);
		uint16_t bc_be = m_in16_be(0x0174);
		expect("machine 16-bit taskfile readback 0x174..0x175", bc_be, 0x0008);

		m_out8(0x0177, 0xA0);
		m_wait_nb(0x0376);
		// 2-sector READ CD (D4h, 4096 bytes) MUST split into TWO 2048-byte DRQ blocks (not one 4096-byte block!)
		uint8_t d4_cdb[12] = {0xD4, 0x08, 0, 0, 0, 16, 0, 0, 2, 0x10, 0, 0};
		for (int i = 0; i < 12; i += 2) m_out16_be(0x0170, (d4_cdb[i] << 8) | d4_cdb[i + 1]);
		m_wait_nb(0x0376);
		uint16_t drq_bc = uint16_t(m_in8(0x0174)) | (uint16_t(m_in8(0x0175)) << 8);
		expect("ROM D4 2-sector read first DRQ byte count == 2048", drq_bc, 0x0800);

		// While ATAPI Secondary IRQ (r838 bit 1) is STILL HIGH, trigger Primary IDE IRQ (r838 bit 0 via SET MULTIPLE 8)!
		// First acknowledge the 8259 INTA for Secondary IDE (as CPU enters lide_intr before reading 0x177):
		expect("8259 ext_irq asserted for ATAPI DRQ", t->mc_ext_irq, 1);
		uint8_t vec1 = m_bus(false, 0xBFFFFFF0u, 8) >> 24;
		expect("8259 IRQ 13 vector 0x2D", vec1, 0x2D);
		// Trigger Primary IDE completion IRQ while ATAPI IRQ is still active:
		m_out8(0x01F6, 0xA0); m_out8(0x01F2, 0x08); m_out8(0x01F7, 0xC6);
		expect("0838 shows both Secondary and Primary IDE IRQs (0x03)", m_in8(0x0838), 0x03);
		// Service ONLY Secondary IDE (clear 0x177, drain 2 blocks, EOI 8259): Primary IDE IRQ MUST re-trigger 8259!
		(void)m_in8(0x0177);
		for (int i = 0; i < (drq_bc / 2); i++) (void)m_in16_be(0x0170);
		m_out8(0x00A0, 0x20); m_out8(0x0020, 0x20); // EOI after servicing Secondary
		run(20);
		expect("0838 still has Primary IDE IRQ (bit 0)", m_in8(0x0838) & 1, 1);
		expect("8259 ext_irq re-triggered for overlapping Primary IDE IRQ!", t->mc_ext_irq, 1);
		if (t->mc_ext_irq) {
			uint8_t vec2 = m_bus(false, 0xBFFFFFF0u, 8) >> 24;
			expect("8259 second IRQ 13 vector 0x2D", vec2, 0x2D);
			(void)m_in8(0x01F7);
			m_out8(0x00A0, 0x20); m_out8(0x0020, 0x20);
		} else {
			(void)m_in8(0x01F7);
		}
		// Drain remaining ATAPI block(s) and completion status
		for (int blk_guard = 0; blk_guard < 16; blk_guard++) {
			m_wait_nb(0x0376);
			uint8_t ir = m_in8(0x0172);
			uint8_t st = m_in8(0x0177);
			if ((st & 0x08) && ir == 2) {
				int n = m_in8(0x0174) | (m_in8(0x0175) << 8);
				if (n <= 0 || n > 4096) break;
				for (int i = 0; i < n / 2; i++) (void)m_in16_be(0x0170);
			} else break;
		}
		if (t->mc_ext_irq) { (void)m_bus(false, 0xBFFFFFF0u, 8); (void)m_in8(0x0177); m_out8(0x00A0, 0x20); m_out8(0x0020, 0x20); }

		// Verify 53C810 SCNTL1.RST (sb_rst) asserted mid-IDE disk read cannot corrupt or deadlock Primary IDE!
		// Enable 53C810 (PCI dev 16) I/O BAR0 at PCI I/O offset 0x01002000 (CPU PA 0x81002000):
		m_bus(true, 0x80000CF8u, 0xF, 0x04800080u); // LE 0x80008004 (dev 16, reg 0x04)
		m_bus(true, 0x80000CFCu, 0xF, 0x01000000u); // LE 0x00000001 (I/O space enable)
		m_bus(true, 0x80000CF8u, 0xF, 0x10800080u); // LE 0x80008010 (dev 16, BAR0)
		m_bus(true, 0x80000CFCu, 0xF, 0x00200001u); // LE 0x01002000 (BAR0 = 0x01002000)
		// Issue Primary IDE READ SECTORS (1 sector at LBA 42), then pulse 53C810 SCNTL1.RST while m_scsi is reading!
		m_out8(0x01F6, 0xE0); m_out8(0x01F2, 1); m_out8(0x01F3, 42); m_out8(0x01F4, 0); m_out8(0x01F5, 0);
		m_out8(0x01F7, 0x20);
		for (int i = 0; i < 4000 && !t->m_sd_rd; i++) tick();
		// Pulse 53C810 SCNTL1 (BAR0 + 0x01, lane 1) bit 3 (RST) while idehd owns scsitgt:
		m_bus(true, 0x81002000u, 0x4, 0x00080000u);
		run(8);
		m_bus(true, 0x81002000u, 0x4, 0x00000000u);
		(void)m_bus(false, 0x81002040u, 0xF); // clear 53C810 SIST0/1
		m_wait_nb(0x03F6);
		(void)m_in8(0x01F7);
		int rst_bad = 0;
		for (int i = 0; i < 256; i++) {
			uint16_t wv = m_in16_be(0x01F0);
			uint8_t b0 = wv >> 8, b1 = wv & 0xFF;
			if (b0 != img(1, 0, 42, 2 * i) || b1 != img(1, 0, 42, 2 * i + 1)) rst_bad++;
		}
		expect("53C810 SCNTL1.RST mid-IDE read caused 0 corrupted bytes", rst_bad, 0);
		if (t->mc_ext_irq) { (void)m_bus(false, 0xBFFFFFF0u, 8); m_out8(0x00A0, 0x20); m_out8(0x0020, 0x20); }

		// Switch machine bus to Little-Endian mode (port 0x0092 bit 1 = 1) and test 16-bit LE taskfile + 16-bit LE PIO read!
		m_out8(0x0092, 0x02);
		m_out16_le(0x01F2, 0x4201); // scnt (0x1F2) = 0x01, snum (0x1F3) = 0x42
		m_out16_le(0x01F4, 0x0000); // cyl_l = 0, cyl_h = 0
		expect("LE 16-bit taskfile readback 0x1F2..0x1F3", m_in16_le(0x01F2), 0x4201);
		// In LE mode CPU munges 8-bit EA by XOR 7; test LE 16-bit PIO data on IDENTIFY DEVICE:
		m_bus(true, (0x800001F6u ^ 7u) & ~3u, 8 >> ((0x800001F6u ^ 7u) & 3u), 0xE0u << (24 - 8 * ((0x800001F6u ^ 7u) & 3u)));
		m_bus(true, (0x800001F7u ^ 7u) & ~3u, 8 >> ((0x800001F7u ^ 7u) & 3u), 0xECu << (24 - 8 * ((0x800001F7u ^ 7u) & 3u)));
		for (int i = 0; i < 40000; i++) {
			uint32_t ea = 0x800003F6u ^ 7u;
			uint8_t st = m_bus(false, ea & ~3u, 8 >> (ea & 3u)) >> (24 - 8 * (ea & 3u));
			if (!(st & 0x80) && (st & 0x08)) break;
			run(20);
		}
		std::vector<uint16_t> leid;
		for (int i = 0; i < 256; i++) leid.push_back(m_in16_le(0x01F0));
		expect("LE 16-bit PIO IDENTIFY word 0 == 0x0040", leid[0], 0x0040);
		expect("LE 16-bit PIO IDENTIFY word 27 == 0x4942", leid[27], 0x4942);
		expect("LE 16-bit PIO IDENTIFY word 47 == 0x8008", leid[47], 0x8008);
	}
	report("machine (0xF1): 16-bit taskfile split, LE PIO, shared IRQ 13", f0);

	// 8. CD-ROM still answering as device 0 on shared unit cable
	f0 = fails;
	wr8(6, 0x00); wr8(7, 0xA1);
	expect("device 0 IDENTIFY PACKET DEVICE: DRQ", wait_not_busy() & 0x08, 0x08);
	std::vector<uint16_t> cid; for (int i = 0; i < 256; i++) cid.push_back(rd16());
	expect("the CD's word 0", cid[0], 0x85C0);
	wr8(6, 0x10); expect("device 1 again: DRDY, no DRQ", rd8(7) & 0x48, 0x40);
	report("the CD-ROM still device 0", f0);

	printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
	return fails != 0;
}
