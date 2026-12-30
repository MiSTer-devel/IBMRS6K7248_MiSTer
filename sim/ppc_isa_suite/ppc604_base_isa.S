# Bare-metal self-checking PowerPC 604/604e Base ISA test ROM (512 KB @ 0xFFF00000).
# Tests: ALU/carry/overflow, rotates/shifts, mul/div (incl. PPC604 undefined cases),
# lmw/stmw/lswi/stswi/lwzu, lwarx/stwcx., branch folding loops, 64-bit FPU + FPSCR[NI],
# BAT + 2-way hashed PTEG MMU walk (primary/secondary + R/C + tlbie), L1I/L1D cache ops,
# and dynamic MSR[LE] endian switching.

#include "ppc604_common.inc"

	.text
	.globl	_start
_start:
	.org	0x100
	b	main

	exc_vec	0x300
	exc_vec	0x400
	exc_vec	0x600
	exc_vec	0x700
	exc_vec	0x900
	.org	0xC00
	b	vec_sc
	exc_vec	0xD00
	exc_vec	0xF00
	exc_vec	0x1300

	.org	0x1400
	emit_hex32_fn
	emit_puts_fn
	emit_fail_fn

main:
	mpc105_init
	li32	r3, MSR_ME | MSR_IP | MSR_FP
	mtmsr	r3
	isync

	# ------------------------------------------------------------------
	# 0x01: Integer ALU, carry, overflow, logicals, cntlzw, ext*
	# ------------------------------------------------------------------
	post	0x01
	li32	r3, 0xFFFFFFFF
	li	r4, 1
	addc	r5, r3, r4
	check_eq 0x0101, r5, 0x00000000
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 3, 31, 31		# CA bit (bit 2 -> LSB)
	check_eq 0x0102, r6, 1
	li	r3, 10
	li	r4, 20
	adde	r5, r3, r4
	check_eq 0x0103, r5, 31
	# Signed overflow: 0x7FFFFFFF + 1
	li	r3, 0
	mtspr	SPR_XER, r3
	li32	r3, 0x7FFFFFFF
	li	r4, 1
	addo	r5, r3, r4
	check_eq 0x0104, r5, 0x80000000
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 2, 30, 31		# SO, OV
	check_eq 0x0105, r6, 3
	# subfc / subfe
	li32	r3, 0x00000010
	li32	r4, 0x00000005
	subfc	r5, r3, r4			# 5 - 16 = -11, CA=0
	check_eq 0x0106, r5, 0xFFFFFFF5
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 3, 31, 31
	check_eq 0x0107, r6, 0
	subfe	r5, r3, r4			# 5 + ~16 + 0 = -12
	check_eq 0x0108, r5, 0xFFFFFFF4
	# subfo overflow: 0x80000000 - 1
	li	r3, 0
	mtspr	SPR_XER, r3
	li	r3, 1
	li32	r4, 0x80000000
	subfo	r5, r3, r4			# 0x80000000 - 1 = 0x7FFFFFFF, OV=1
	check_eq 0x0109, r5, 0x7FFFFFFF
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 2, 31, 31
	check_eq 0x010A, r6, 1
	# Logical ops, cntlzw, extsb, extsh
	li32	r3, 0xF0F000FF
	li32	r4, 0x0FF0AA55
	nand	r5, r3, r4
	check_eq 0x010B, r5, 0xFF0FFFAA
	nor	r5, r3, r4
	check_eq 0x010C, r5, 0x000F5500
	eqv	r5, r3, r4
	check_eq 0x010D, r5, 0x00FF5555
	andc	r5, r3, r4
	check_eq 0x010E, r5, 0xF00000AA
	orc	r5, r3, r4
	check_eq 0x010F, r5, 0xF0FF55FF
	li32	r3, 0x00018000
	cntlzw	r5, r3
	check_eq 0x0110, r5, 15
	li32	r3, 0x00000000
	cntlzw	r5, r3
	check_eq 0x0111, r5, 32
	li32	r3, 0x12340081
	extsb	r5, r3
	check_eq 0x0112, r5, 0xFFFFFF81
	li32	r3, 0x12348002
	extsh	r5, r3
	check_eq 0x0113, r5, 0xFFFF8002

	# ------------------------------------------------------------------
	# 0x02: Wrap & non-wrap rotates and shifts
	# ------------------------------------------------------------------
	post	0x02
	li32	r3, 0x12345678
	rlwinm	r5, r3, 8, 8, 23		# non-wrap: 0x00567800
	check_eq 0x0201, r5, 0x00567800
	rlwinm	r5, r3, 4, 28, 3		# wrap mask 0xF000000F on 0x23456781
	check_eq 0x0202, r5, 0x20000001
	li32	r5, 0xAAAAAAAA
	rlwimi	r5, r3, 0, 8, 15		# non-wrap insert 0x34
	check_eq 0x0203, r5, 0xAA34AAAA
	li32	r5, 0x55555555
	rlwimi	r5, r3, 16, 24, 7		# wrap insert from 0x56781234 -> 0x56555534
	check_eq 0x0204, r5, 0x56555534
	li	r4, 12
	rlwnm	r5, r3, r4, 16, 31
	check_eq 0x0205, r5, 0x00008123
	li32	r3, 0x80000003
	srawi	r5, r3, 2
	check_eq 0x0206, r5, 0xE0000000
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 3, 31, 31		# CA=1 (shifted out 1s from negative)
	check_eq 0x0207, r6, 1
	li32	r3, 0x80000004
	srawi	r5, r3, 2
	check_eq 0x0208, r5, 0xE0000001
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 3, 31, 31		# CA=0 (shifted out 0s)
	check_eq 0x0209, r6, 0
	li	r4, 33
	slw	r5, r3, r4			# >= 32 -> 0
	check_eq 0x020A, r5, 0
	srw	r5, r3, r4
	check_eq 0x020B, r5, 0
	sraw	r5, r3, r4			# >= 32 -> sign fill
	check_eq 0x020C, r5, 0xFFFFFFFF

	# ------------------------------------------------------------------
	# 0x03: Multiply & Divide (including PPC604 undefined results)
	# ------------------------------------------------------------------
	post	0x03
	li32	r3, 0x70000000
	li32	r4, 0x00000010
	mullw	r5, r3, r4
	check_eq 0x0301, r5, 0x00000000
	mulhw	r5, r3, r4
	check_eq 0x0302, r5, 0x00000007
	li32	r3, 0xF0000000
	li32	r4, 0x00000002
	mulhwu	r5, r3, r4
	check_eq 0x0303, r5, 0x00000001
	mulhw	r5, r3, r4
	check_eq 0x0304, r5, 0xFFFFFFFF
	# Normal divw / divwu
	li	r3, -100
	li	r4, 7
	divw	r5, r3, r4
	check_eq 0x0305, r5, -14
	li32	r3, 0xFFFFFFF0
	li	r4, 16
	divwu	r5, r3, r4
	check_eq 0x0306, r5, 0x0FFFFFFF
	# PPC604 undefined divw/divwu: x/0, 0/0, 0x80000000/-1
	li	r3, 0
	mtspr	SPR_XER, r3
	li32	r3, 0x12345678
	li	r4, 0
	divwo	r5, r3, r4			# pos / 0 -> (a<<4) | 0xF, OV=1
	check_eq 0x0307, r5, 0x2345678F
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 2, 31, 31
	check_eq 0x0308, r6, 1
	li	r3, 0
	mtspr	SPR_XER, r3
	li32	r3, 0xEDCBA988			# negative signed / 0 -> (a<<4) | 0x0, OV=1
	li	r4, 0
	divwo	r5, r3, r4
	check_eq 0x0309, r5, 0xDCBA9880
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 2, 31, 31
	check_eq 0x030A, r6, 1
	li	r3, 0
	mtspr	SPR_XER, r3
	li	r3, 0
	li	r4, 0
	divwuo	r5, r3, r4			# 0 / 0 unsigned -> 0xF, OV=1
	check_eq 0x030B, r5, 0x0000000F
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 2, 31, 31
	check_eq 0x030C, r6, 1
	li	r3, 0
	mtspr	SPR_XER, r3
	li32	r3, 0x80000000
	li	r4, -1
	divwo	r5, r3, r4			# 0x80000000 / -1 -> 1, OV=1
	check_eq 0x030D, r5, 0x00000001
	mfspr	r6, SPR_XER
	rlwinm	r6, r6, 2, 31, 31
	check_eq 0x030E, r6, 1

	# ------------------------------------------------------------------
	# 0x04: lmw / stmw, lswi / stswi, lwzu / stwu
	# ------------------------------------------------------------------
	post	0x04
	li32	r10, SCRATCH
	li32	r14, 0x11111111
	li32	r15, 0x22222222
	li32	r16, 0x33333333
	li32	r17, 0x44444444
	stmw	r14, 0(r10)
	li	r14, 0
	li	r15, 0
	li	r16, 0
	li	r17, 0
	lmw	r14, 0(r10)
	check_eq 0x0401, r14, 0x11111111
	check_eq 0x0402, r15, 0x22222222
	check_eq 0x0403, r16, 0x33333333
	check_eq 0x0404, r17, 0x44444444
	# stswi / lswi (6 bytes across 2 regs)
	li32	r14, 0xA1B2C3D4
	li32	r15, 0xE5F60708
	stswi	r14, r10, 6
	li	r16, 0
	li	r17, 0
	lswi	r16, r10, 6
	check_eq 0x0405, r16, 0xA1B2C3D4
	check_eq 0x0406, r17, 0xE5F60000
	# stwu / lwzu
	li32	r10, SCRATCH + 0x40
	li32	r3, 0xCAFEBABE
	stwu	r3, 8(r10)
	check_eq 0x0407, r10, SCRATCH + 0x48
	li	r4, 0
	lwzu	r4, -8(r10)
	check_eq 0x0408, r10, SCRATCH + 0x40
	lwz	r4, 8(r10)
	check_eq 0x0409, r4, 0xCAFEBABE

	# ------------------------------------------------------------------
	# 0x05: lwarx / stwcx.
	# ------------------------------------------------------------------
	post	0x05
	li32	r10, SCRATCH + 0x80
	li32	r3, 0x1234ABCD
	stw	r3, 0(r10)
	lwarx	r4, 0, r10
	check_eq 0x0501, r4, 0x1234ABCD
	li32	r5, 0x5678DCBA
	stwcx.	r5, 0, r10
	li	r28, 0x0502
	bne	fail_sub			# CR0[EQ] must be 1
	lwz	r4, 0(r10)
	check_eq 0x0503, r4, 0x5678DCBA
	# Second stwcx. without lwarx must fail (CR0[EQ]=0) and leave memory intact
	li32	r5, 0xDEAD0000
	stwcx.	r5, 0, r10
	li	r28, 0x0504
	beq	fail_sub
	lwz	r4, 0(r10)
	check_eq 0x0505, r4, 0x5678DCBA

	# ------------------------------------------------------------------
	# 0x06: Branch folding loops (b, bc, bclr, bcctr)
	# ------------------------------------------------------------------
	post	0x06
	li	r3, 0
	li	r4, 16
	mtctr	r4
1:	addi	r3, r3, 3
	b	2f
2:	bdnz	1b
	check_eq 0x0601, r3, 48
	# bclr loop helper
	li	r3, 0
	li	r4, 8
3:	bl	inc_lr
	addic.	r4, r4, -1
	bne	3b
	check_eq 0x0602, r3, 16
	# bcctr indirect jump
	li32	r5, ROM_BASE + (ctr_target - _start)
	mtctr	r5
	li	r6, 0
	bctr
	li	r6, 99
ctr_target:
	addi	r6, r6, 7
	check_eq 0x0603, r6, 7
	b	fpu_tests
inc_lr:
	addi	r3, r3, 2
	blr

	# ------------------------------------------------------------------
	# 0x07: 64-bit FPU (fadd, fmul, fmadd, fdiv, fres, frsqrte, lfs/stfs, NI)
	# ------------------------------------------------------------------
fpu_tests:
	post	0x07
	li	r3, 0
	mtfsf	0xFF, f0			# zero FPSCR via f0? load 0 first
	li32	r10, SCRATCH + 0x100
	# Store IEEE doubles: 1.5, 2.5, 4.0, 0.5, 1.0e-310 (subnormal)
	li32	r3, 0x3FF80000			# 1.5
	stw	r3, 0(r10)
	li	r3, 0
	stw	r3, 4(r10)
	li32	r3, 0x40040000			# 2.5
	stw	r3, 8(r10)
	li	r3, 0
	stw	r3, 12(r10)
	li32	r3, 0x40100000			# 4.0
	stw	r3, 16(r10)
	li	r3, 0
	stw	r3, 20(r10)
	li32	r3, 0x3FE00000			# 0.5
	stw	r3, 24(r10)
	li	r3, 0
	stw	r3, 28(r10)
	li	r3, 0				# 0.0
	stw	r3, 32(r10)
	stw	r3, 36(r10)
	li32	r3, 0x00080000			# double subnormal (~1.1e-308)
	stw	r3, 40(r10)
	li	r3, 0
	stw	r3, 44(r10)
	li32	r3, 0x00400000			# single subnormal (2^-127)
	stw	r3, 48(r10)

	lfd	f0, 32(r10)			# 0.0
	mtfsf	0xFF, f0			# clear FPSCR
	lfd	f1, 0(r10)			# 1.5
	lfd	f2, 8(r10)			# 2.5
	lfd	f3, 16(r10)			# 4.0
	lfd	f4, 24(r10)			# 0.5
	# fadd: 1.5 + 2.5 = 4.0 (0x4010000000000000)
	fadd	f5, f1, f2
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0701, r3, 0x40100000
	# fmul: 1.5 * 4.0 = 6.0 (0x4018000000000000)
	fmul	f5, f1, f3
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0702, r3, 0x40180000
	# fmadd: 2.5 * 4.0 + 1.5 = 11.5 (0x4027000000000000)
	fmadd	f5, f2, f3, f1
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0703, r3, 0x40270000
	# fdiv: 1.5 / 0.5 = 3.0 (0x4008000000000000)
	fdiv	f5, f1, f4
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0704, r3, 0x40080000
	# fres(4.0) ~= 0.25 (exact for power-of-2: 0x3FD00000)
	fres	f5, f3
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0705, r3, 0x3FD00000
	# frsqrte(4.0) ~= 0.5 within PowerPC 1/32 accuracy (0x3FDE0000..0x3FE20000)
	frsqrte	f5, f3
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	li	r28, 0x0706
	mr	r29, r3
	li32	r30, 0x3FDE0000
	cmplw	r3, r30
	blt	fail_sub
	li32	r30, 0x3FE20000
	cmplw	r3, r30
	bgt	fail_sub
	# lfs denormal: 2^-127 -> double 0x3800000000000000
	lfs	f5, 48(r10)
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0707, r3, 0x38000000
	# stfs roundtrip: 2.5 -> 0x40200000
	stfs	f2, 72(r10)
	lwz	r3, 72(r10)
	check_eq 0x0708, r3, 0x40200000
	# FPSCR[NI] (bit 29 = 0x04): subnormal + 0.0 flushes to +0.0
	mtfsb1	29
	lfd	f6, 40(r10)
	fadd	f5, f6, f0
	stfd	f5, 64(r10)
	lwz	r3, 64(r10)
	check_eq 0x0709, r3, 0x00000000
	mtfsb0	29

	# ------------------------------------------------------------------
	# 0x08: BAT + 2-way hashed PTEG MMU walk (primary, secondary, R/C, tlbie)
	# ------------------------------------------------------------------
	post	0x08
	# Clear 64 KB HTAB at 0x00080000
	li32	r10, HTAB_BASE
	li	r4, 0x4000
	mtctr	r4
	li	r3, 0
1:	stw	r3, 0(r10)
	addi	r10, r10, 4
	bdnz	1b
	# Sentinel data in physical pages 0x30000, 0x31000, 0x32000
	li32	r10, 0x00030000
	li32	r3, 0xA0A00030
	stw	r3, 0(r10)
	li32	r10, 0x00031000
	li32	r3, 0xB0B00031
	stw	r3, 0(r10)
	li32	r10, 0x00032000
	li32	r3, 0xC0C00032
	stw	r3, 0(r10)
	# SR0: T=0, Ks=0, Kp=0, N=0, VSID=0x000123
	li32	r3, 0x00000123
	mtsr	0, r3
	# SDR1 = HTAB_BASE (HTABMASK=0 -> 64 KB, 1024 PTEGs)
	li32	r3, HTAB_BASE
	mtspr	SPR_SDR1, r3
	# Primary PTE for VA 0x00300000 -> PA 0x00030000 (slot 2)
	# hash1 = (0x123 ^ 0x300) & 0x3FF = 0x223 -> offset 0x88C0
	li32	r10, HTAB_BASE + 0x88C0 + 16
	li32	r3, 0x80009180			# V=1, VSID=0x123 (<<7 = 0x9180), H=0, API=0
	stw	r3, 0(r10)
	li32	r3, 0x00030002			# RPN=0x30000, R=0, C=0, WIMG=0, PP=10 (RW)
	stw	r3, 4(r10)
	# Secondary PTE for VA 0x00310000 -> PA 0x00031000 (slot 5)
	# hash1 = (0x123 ^ 0x310) & 0x3FF = 0x233 -> hash2 = 0x1CC -> offset 0x7300
	li32	r11, HTAB_BASE + 0x7300 + 40
	li32	r3, 0x800091C0			# V=1, VSID=0x123, H=1 (bit 25 = 0x40), API=0
	stw	r3, 0(r11)
	li32	r3, 0x00031002
	stw	r3, 4(r11)
	# DBAT0 covers 0x00000000..0x0001FFFF (128 KB, EXC_VEC + SCRATCH)
	li32	r3, 0x00000002			# BL=0 (128 KB), Vs=1, Vp=0
	mtspr	SPR_DBAT0U, r3
	li32	r3, 0x00000002			# R/W, cacheable
	mtspr	SPR_DBAT0L, r3
	# DBAT1 covers I/O 0x80000000..0x8FFFFFFF (I, G, RW)
	li32	r3, 0x80001FFE
	mtspr	SPR_DBAT1U, r3
	li32	r3, 0x8000002A
	mtspr	SPR_DBAT1L, r3
	sync
	isync
	# Enable DR=1
	li32	r3, MSR_ME | MSR_IP | MSR_FP | MSR_DR
	mtmsr	r3
	isync
	# Read VA 0x00300000 (primary PTEG walk)
	li32	r12, 0x00300000
	lwz	r4, 0(r12)
	check_eq 0x0801, r4, 0xA0A00030
	# Store to VA 0x00300000 (sets C bit)
	li32	r4, 0x55AA0030
	stw	r4, 0(r12)
	sync
	# Read VA 0x00310000 (secondary PTEG walk)
	li32	r13, 0x00310000
	lwz	r4, 0(r13)
	check_eq 0x0802, r4, 0xB0B00031
	# Disable DR=0 and inspect R/C bits updated by hardware walker
	li32	r3, MSR_ME | MSR_IP | MSR_FP
	mtmsr	r3
	isync
	lwz	r4, 4(r10)
	rlwinm	r4, r4, 0, 23, 24		# R (0x100) and C (0x080)
	check_eq 0x0803, r4, 0x00000180
	# Remap VA 0x00300000 -> PA 0x00032000, tlbie, re-read with DR=1
	li32	r3, 0x00032002
	stw	r3, 4(r10)
	sync
	tlbie	r12
	eieio
	tlbsync
	sync
	li32	r3, MSR_ME | MSR_IP | MSR_FP | MSR_DR
	mtmsr	r3
	isync
	lwz	r4, 0(r12)
	check_eq 0x0804, r4, 0xC0C00032
	# Turn DR off cleanly
	li32	r3, MSR_ME | MSR_IP | MSR_FP
	mtmsr	r3
	isync

	# ------------------------------------------------------------------
	# 0x09: L1I / L1D cache ops (HID0, dcbz, dcbf, icbi self-mod code)
	# ------------------------------------------------------------------
	post	0x09
	# Set DBAT0 to cover 0x00000000..0x0FFFFFFF, DBAT1 covers I/O
	li32	r3, 0x00001FFE
	mtspr	SPR_DBAT0U, r3
	li32	r3, 0x00000002
	mtspr	SPR_DBAT0L, r3
	isync
	li32	r3, MSR_ME | MSR_IP | MSR_FP | MSR_DR
	mtmsr	r3
	isync
	# Invalidate & enable I-cache + D-cache
	mfspr	r3, SPR_HID0
	ori	r3, r3, 0xCC00			# ICE, DCE, ICFI, DCFI
	mtspr	SPR_HID0, r3
	isync
	rlwinm	r3, r3, 0, 22, 19		# clear ICFI, DCFI
	mtspr	SPR_HID0, r3
	isync
	# Fill a 32-byte line with 0xFF, then dcbz it and verify zeroes
	li32	r10, SCRATCH + 0x200
	li	r3, -1
	stw	r3, 0(r10)
	stw	r3, 12(r10)
	stw	r3, 28(r10)
	dcbz	0, r10
	sync
	lwz	r4, 0(r10)
	check_eq 0x0901, r4, 0
	lwz	r4, 12(r10)
	check_eq 0x0902, r4, 0
	lwz	r4, 28(r10)
	check_eq 0x0903, r4, 0
	# icbi self-modifying code test in RAM (0x00010300)
	li32	r10, SCRATCH + 0x300
	li32	r3, 0x38600011			# li r3, 0x11
	stw	r3, 0(r10)
	li32	r3, 0x4E800020			# blr
	stw	r3, 4(r10)
	dcbst	0, r10
	sync
	icbi	0, r10
	sync
	isync
	mtctr	r10
	bctrl
	check_eq 0x0904, r3, 0x11
	# Patch code to return 0x42
	li32	r3, 0x38600042			# li r3, 0x42
	stw	r3, 0(r10)
	dcbst	0, r10
	dcbf	0, r10
	sync
	icbi	0, r10
	sync
	isync
	mtctr	r10
	bctrl
	check_eq 0x0905, r3, 0x42

	# ------------------------------------------------------------------
	# 0x0A: Dynamic MSR[LE] endian switching (RAM copy + port 0x92 + rfi/sc)
	# ------------------------------------------------------------------
	post	0x0A
	# Disable D-cache (flush dirty first via DCFI off after disabling DR)
	# Invalidate & disable DCE while DR=0 so ROM literal reads need no DBAT2
	sync
	mfspr	r3, SPR_HID0
	rlwinm	r3, r3, 0, 18, 16		# clear DCE
	mtspr	SPR_HID0, r3
	isync
	li32	r3, MSR_ME | MSR_IP | MSR_FP
	mtmsr	r3
	isync
	# Write test pattern 0x11223344 0x55667788 at 0x00011000
	li32	r10, 0x00011000
	li32	r3, 0x11223344
	stw	r3, 0(r10)
	li32	r3, 0x55667788
	stw	r3, 4(r10)
	# Copy LE snippet (doubleword-reversed words) to 0x00012000
	li32	r5, ROM_BASE + (le_block - _start)
	li32	r6, 0x00012000
	li	r7, (le_block_end - le_block) / 4
	mtctr	r7
1:	lwz	r3, 0(r5)
	stw	r3, 0(r6)
	addi	r5, r5, 4
	addi	r6, r6, 4
	bdnz	1b
	sync
	# Invalidate I-cache so 0x00012000 fetches cleanly with ICE=1
	mfspr	r3, SPR_HID0
	ori	r3, r3, 0x8800			# ICE, ICFI
	mtspr	SPR_HID0, r3
	isync
	rlwinm	r3, r3, 0, 22, 20		# clear ICFI
	mtspr	SPR_HID0, r3
	isync
	li32	r3, 0x00012000
	mtsrr0	r3
	li32	r3, MSR_ME | MSR_IP | MSR_FP | MSR_LE
	mtsrr1	r3
	li32	r13, PORT92
	li	r5, 2
	sync
	stb	r5, 0(r13)
	sync
	li	r8, 64
	mtctr	r8
2:	bdnz	2b
	rfi

vec_sc:
	# Returned from LE mode in BE mode (PORT92 already cleared before sc)
	# Check results left by LE code (word-munged by XOR 4 in BE view)
	li32	r10, 0x00011010
	lwz	r4, 4(r10)			# LE stw @0x10 -> BE @0x14 (lbz 0x88)
	check_eq 0x0A01, r4, 0x00000088
	lwz	r4, 0(r10)			# LE stw @0x14 -> BE @0x10 (lhz 0x7788)
	check_eq 0x0A02, r4, 0x00007788
	lwz	r4, 12(r10)			# LE stw @0x18 -> BE @0x1C (lwz 0x55667788)
	check_eq 0x0A03, r4, 0x55667788

	# ------------------------------------------------------------------
	# All tests passed!
	# ------------------------------------------------------------------
	post	0xAA
	li32	r3, ROM_BASE + (msg_pass - _start)
	bl	puts
	b	.

msg_pass:
	.asciz	"BASE_ISA PASS (10/10)\n"

	# Little-endian code stored with each doubleword's two words swapped:
	#   +0x00: lis   r10, 0x0001
	#   +0x04: ori   r10, r10, 0x1000
	#   +0x08: lbz   r4, 0(r10)         -> 0x88
	#   +0x0C: stw   r4, 0x10(r10)
	#   +0x10: lhz   r4, 0(r10)         -> 0x7788
	#   +0x14: stw   r4, 0x14(r10)
	#   +0x18: lwz   r4, 0(r10)         -> 0x55667788
	#   +0x1C: stw   r4, 0x18(r10)
	#   +0x20: lis   r13, 0x8000
	#   +0x24: ori   r13, r13, 0x0092
	#   +0x28: li    r5, 0
	#   +0x2C: stb   r5, 0(r13)         (clear PORT92 bit 1 while LE)
	#   +0x30: sync
	#   +0x34: sc
	#   +0x38: b .
	#   +0x3C: nop
	.balign	32
le_block:
	.long	0x614A1000		# +4: ori r10, r10, 0x1000
	.long	0x3D400001		# +0: lis r10, 0x0001
	.long	0x908A0010		# +C: stw r4, 0x10(r10)
	.long	0x888A0000		# +8: lbz r4, 0(r10)
	.long	0x908A0014		# +14: stw r4, 0x14(r10)
	.long	0xA08A0000		# +10: lhz r4, 0(r10)
	.long	0x908A0018		# +1C: stw r4, 0x18(r10)
	.long	0x808A0000		# +18: lwz r4, 0(r10)
	.long	0x61AD0092		# +24: ori r13, r13, 0x0092
	.long	0x3DA08000		# +20: lis r13, 0x8000
	.long	0x98AD0000		# +2C: stb r5, 0(r13)
	.long	0x38A00000		# +28: li r5, 0
	.long	0x44000002		# +34: sc
	.long	0x7C0004AC		# +30: sync
	.long	0x60000000		# +3C: nop
	.long	0x48000000		# +38: b .
	.balign	32
le_block_end:
