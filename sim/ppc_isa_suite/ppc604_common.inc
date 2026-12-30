# Shared definitions and macros for bare-metal PowerPC 604/604e test ROMs.
# Mapped at 0xFFF00000 (512 KB flash, MSR[IP]=1 vectors at 0xFFF0xxxx).

#ifdef __clang__
#define r0 0
#define r1 1
#define r2 2
#define r3 3
#define r4 4
#define r5 5
#define r6 6
#define r7 7
#define r8 8
#define r9 9
#define r10 10
#define r11 11
#define r12 12
#define r13 13
#define r14 14
#define r15 15
#define r16 16
#define r17 17
#define r18 18
#define r19 19
#define r20 20
#define r21 21
#define r22 22
#define r23 23
#define r24 24
#define r25 25
#define r26 26
#define r27 27
#define r28 28
#define r29 29
#define r30 30
#define r31 31
#define f0 0
#define f1 1
#define f2 2
#define f3 3
#define f4 4
#define f5 5
#define f6 6
#define f7 7
#define cr0 0
#endif

	.set	ROM_BASE,   0xFFF00000
	.set	CF8,        0x80000CF8
	.set	CFC,        0x80000CFC
	.set	COM1_THR,   0x800003F8
	.set	COM1_LCR,   0x800003FB
	.set	PROG_PORT,  0x80000680
	.set	PORT92,     0x80000092

	# Shared RAM layout (bank 0: 0x00000000..0x007FFFFF)
	.set	EXC_VEC,    0x00000F00
	.set	EXC_SRR0,   0x00000F04
	.set	EXC_SRR1,   0x00000F08
	.set	EXC_DAR,    0x00000F0C
	.set	EXC_DSISR,  0x00000F10
	.set	EXC_CNT,    0x00000F14
	.set	EXC_ADV,    0x00000F18	# if non-zero, handler adds this to SRR0
	.set	EXC_CLR_M,  0x00000F1C	# mask cleared from SRR1 on return
	.set	SCRATCH,    0x00010000
	.set	HTAB_BASE,  0x00080000	# 64 KB aligned hashed page table (HTABMASK=0)

	# SPR numbers (MPC604UM / MPC604EUM)
	.set	SPR_XER,    1
	.set	SPR_LR,     8
	.set	SPR_CTR,    9
	.set	SPR_DSISR,  18
	.set	SPR_DAR,    19
	.set	SPR_SDR1,   25
	.set	SPR_SRR0,   26
	.set	SPR_SRR1,   27
	.set	SPR_PVR,    287
	.set	SPR_IBAT0U, 528
	.set	SPR_IBAT0L, 529
	.set	SPR_DBAT0U, 536
	.set	SPR_DBAT0L, 537
	.set	SPR_DBAT1U, 538
	.set	SPR_DBAT1L, 539
	.set	SPR_DBAT2U, 540
	.set	SPR_DBAT2L, 541
	.set	SPR_MMCR0,  952
	.set	SPR_PMC1,   953
	.set	SPR_PMC2,   954
	.set	SPR_SIA,    955
	.set	SPR_MMCR1,  956
	.set	SPR_PMC3,   957
	.set	SPR_PMC4,   958
	.set	SPR_SDA,    959
	.set	SPR_HID0,   1008
	.set	SPR_HID1,   1009
	.set	SPR_IABR,   1010
	.set	SPR_DABR,   1013

	# MSR bits (PowerPC bit numbering -> mask)
	.set	MSR_EE,     0x00008000
	.set	MSR_FP,     0x00002000
	.set	MSR_ME,     0x00001000
	.set	MSR_SE,     0x00000400
	.set	MSR_BE,     0x00000200
	.set	MSR_IP,     0x00000040
	.set	MSR_IR,     0x00000020
	.set	MSR_DR,     0x00000010
	.set	MSR_ILE,    0x00010000
	.set	MSR_LE,     0x00000001

	.macro	li32 r, v
	lis	\r, (\v)@h
	ori	\r, \r, (\v)@l
	.endm

	# MPC105 PCI config write (bus 0, dev 0) from r4
	.macro	cfgw reg
	li32	r20, CF8
	li32	r21, 0x80000000 + \reg
	stwbrx	r21, 0, r20
	li32	r20, CFC
	stwbrx	r4, 0, r20
	eieio
	.endm

	# Initialize MPC105 bank 0 (0..8 MB) and clear exception mailbox
	.macro	mpc105_init
	li	r4, 0
	cfgw	0x80
	cfgw	0x88
	cfgw	0x98
	li	r4, 0x07
	cfgw	0x90
	li	r4, 0x01
	cfgw	0xA0
	li32	r20, COM1_LCR
	li	r21, 0
	stb	r21, 0(r20)
	eieio
	li	r20, EXC_VEC
	li	r21, 0
	stw	r21, 0(r20)
	stw	r21, 4(r20)
	stw	r21, 8(r20)
	stw	r21, 12(r20)
	stw	r21, 16(r20)
	stw	r21, 20(r20)
	stw	r21, 24(r20)
	stw	r21, 28(r20)
	sync
	.endm

	# Progress code write to 0x80000680 (little-endian word: byte 0 holds code)
	.macro	post code
	li32	r22, PROG_PORT
	li32	r23, (0x00010000 | (\code))
	stwbrx	r23, 0, r22
	eieio
	.endm

	# Write single immediate byte to COM1 THR
	.macro	putc ch
	li32	r22, COM1_THR
	li	r23, \ch
	stb	r23, 0(r22)
	eieio
	.endm

	# Print 32-bit value in r3 as 8 uppercase hex digits to COM1
	.macro	emit_hex32_fn
puthex32:
	li32	r22, COM1_THR
	li	r24, 8
	mtctr	r24
	mr	r25, r3
1:	rlwinm	r23, r25, 4, 28, 31
	cmplwi	r23, 10
	blt	2f
	addi	r23, r23, 7
2:	addi	r23, r23, '0'
	stb	r23, 0(r22)
	eieio
	slwi	r25, r25, 4
	bdnz	1b
	blr
	.endm

	# Print null-terminated string at r3 to COM1
	.macro	emit_puts_fn
puts:
	li32	r22, COM1_THR
1:	lbz	r23, 0(r3)
	cmpwi	r23, 0
	beqlr
	stb	r23, 0(r22)
	eieio
	addi	r3, r3, 1
	b	1b
	.endm

	# Standard failure exit: r28=subtest id, r29=got, r30=expected
	.macro	emit_fail_fn
fail_sub:
	mr	r3, r28
	li32	r22, PROG_PORT
	li32	r23, 0x000100EE
	stwbrx	r23, 0, r22
	eieio
	putc	'F'
	putc	'A'
	putc	'I'
	putc	'L'
	putc	' '
	mr	r3, r28
	bl	puthex32
	putc	' '
	putc	'G'
	putc	':'
	mr	r3, r29
	bl	puthex32
	putc	' '
	putc	'E'
	putc	':'
	mr	r3, r30
	bl	puthex32
	putc	'\n'
	b	.
	.endm

	.macro	check_eq id, reg, exp
	li	r28, \id
	mr	r29, \reg
	li32	r30, \exp
	cmplw	r29, r30
	bne	fail_sub
	.endm

	# Exception stub: records vector, SRR0, SRR1, DAR, DSISR, increments EXC_CNT,
	# optionally advances SRR0 by EXC_ADV and clears EXC_CLR_M from SRR1.
	.macro	exc_vec vec
	.org	\vec
	mtspr	272, r20		# SPRG0
	mtspr	273, r21		# SPRG1
	li	r20, EXC_VEC
	li	r21, \vec
	stw	r21, 0(r20)
	mfspr	r21, SPR_SRR0
	stw	r21, 4(r20)
	mfspr	r21, SPR_SRR1
	stw	r21, 8(r20)
	mfspr	r21, SPR_DAR
	stw	r21, 12(r20)
	mfspr	r21, SPR_DSISR
	stw	r21, 16(r20)
	lwz	r21, 20(r20)
	addi	r21, r21, 1
	stw	r21, 20(r20)
	lwz	r21, 24(r20)		# EXC_ADV
	cmpwi	r21, 0
	beq	1f
	mfspr	r20, SPR_SRR0
	add	r20, r20, r21
	mtspr	SPR_SRR0, r20
	li	r20, EXC_VEC
1:	lwz	r21, 28(r20)		# EXC_CLR_M
	cmpwi	r21, 0
	beq	2f
	mfspr	r20, SPR_SRR1
	andc	r20, r20, r21
	mtspr	SPR_SRR1, r20
2:	mfspr	r21, 273
	mfspr	r20, 272
	rfi
	.endm
