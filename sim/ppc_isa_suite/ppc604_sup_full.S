# Bare-metal self-checking PowerPC 604/604e Supervisor & Debug test ROM (512 KB @ 0xFFF00000).
# Targets Phase 4 MPC604UM / MPC604EUM completions:
#   0x10: PVR identification (0x0004=604, 0x0009=604e)
#   0x11: 128-entry 2-way TLB congruence thrashing (3 VAs mapping to same set 0)
#   0x12: 32 KB 604e 4-KB virtual synonym coherence (VA1[12]=0, VA2[12]=1 -> same PA)
#   0x13: IABR (0x1300) instruction address breakpoint
#   0x14: DABR (0x0300, DSISR[9]=1 + DAR) data address watchpoint (DW & DR)
#   0x15: MSR[SE] & MSR[BE] (0x0D00) single-step and branch trace exceptions
#   0x16: MMCR0 + PMC1/PMC2 counting and 0x0F00 MSB overflow interrupt
#   0x17: 604e HID1 / MMCR1 / PMC3 / PMC4 (auto-skipped if PVR[0:15] == 0x0004)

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
	exc_vec	0xC00
	exc_vec	0xD00
	exc_vec	0xF00
	exc_vec	0x1300

	.org	0x1400
	emit_hex32_fn
	emit_puts_fn
	emit_fail_fn

# Helper: clear exception mailbox
clr_exc:
	li32	r20, EXC_VEC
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
	blr

main:
	mpc105_init
	li32	r3, MSR_ME | MSR_IP
	mtmsr	r3
	isync

	# ------------------------------------------------------------------
	# 0x10: PVR check
	# ------------------------------------------------------------------
	post	0x10
	mfspr	r31, SPR_PVR
	li32	r3, ROM_BASE + (msg_pvr - _start)
	bl	puts
	mr	r3, r31
	bl	puthex32
	putc	'\n'
	srwi	r3, r31, 16
	li	r28, 0x1001
	mr	r29, r3
	li	r30, 0x0004
	cmplw	r3, r30
	beq	1f
	li	r30, 0x0009
	cmplw	r3, r30
	bne	fail_sub
1:

	# ------------------------------------------------------------------
	# 0x11: 128-entry 2-way TLB congruence thrashing (set 0)
	#   VA0 = 0x00100000 -> PA 0x00040000 (hash1 = 0x100)
	#   VA1 = 0x00140000 -> PA 0x00041000 (hash1 = 0x140)
	#   VA2 = 0x00180000 -> PA 0x00042000 (hash1 = 0x180)
	#   All three have VA[17:12] == 0 (same 64-set TLB index 0).
	# ------------------------------------------------------------------
	post	0x11
	li32	r10, HTAB_BASE
	li	r4, 0x4000
	mtctr	r4
	li	r3, 0
1:	stw	r3, 0(r10)
	addi	r10, r10, 4
	bdnz	1b
	# Sentinel data in physical pages
	li32	r10, 0x00040000
	li32	r3, 0x11110040
	stw	r3, 0(r10)
	li32	r10, 0x00041000
	li32	r3, 0x22220041
	stw	r3, 0(r10)
	li32	r10, 0x00042000
	li32	r3, 0x33330042
	stw	r3, 0(r10)
	# SR0: VSID=0, T=0
	li	r3, 0
	mtsr	0, r3
	li32	r3, HTAB_BASE
	mtspr	SPR_SDR1, r3
	# PTE0: VA 0x00100000 -> PA 0x00040000 (slot 0 of PTEG 0x100)
	li32	r10, HTAB_BASE + (0x100 << 6)
	li32	r3, 0x80000000
	stw	r3, 0(r10)
	li32	r3, 0x00040002
	stw	r3, 4(r10)
	# PTE1: VA 0x00140000 -> PA 0x00041000 (slot 0 of PTEG 0x140)
	li32	r10, HTAB_BASE + (0x140 << 6)
	li32	r3, 0x80000000
	stw	r3, 0(r10)
	li32	r3, 0x00041002
	stw	r3, 4(r10)
	# PTE2: VA 0x00180000 -> PA 0x00042000 (slot 0 of PTEG 0x180)
	li32	r10, HTAB_BASE + (0x180 << 6)
	li32	r3, 0x80000000
	stw	r3, 0(r10)
	li32	r3, 0x00042002
	stw	r3, 4(r10)
	# DBAT0 covers 0x00000000..0x0001FFFF, DBAT1 covers I/O
	li32	r3, 0x00000002
	mtspr	SPR_DBAT0U, r3
	li32	r3, 0x00000002
	mtspr	SPR_DBAT0L, r3
	li32	r3, 0x80001FFE
	mtspr	SPR_DBAT1U, r3
	li32	r3, 0x8000002A
	mtspr	SPR_DBAT1L, r3
	sync
	isync
	li32	r3, MSR_ME | MSR_IP | MSR_DR
	mtmsr	r3
	isync
	li32	r11, 0x00100000
	li32	r12, 0x00140000
	li32	r13, 0x00180000
	lwz	r4, 0(r11)
	check_eq 0x1101, r4, 0x11110040
	lwz	r4, 0(r12)
	check_eq 0x1102, r4, 0x22220041
	lwz	r4, 0(r13)
	check_eq 0x1103, r4, 0x33330042
	# Re-access all three after initial fill, then verify 2-way MRU retention
	# by clearing PTE1 and PTE2 in RAM (no tlbie) and confirming zero DSI.
	lwz	r4, 0(r11)
	check_eq 0x1104, r4, 0x11110040
	lwz	r4, 0(r12)
	check_eq 0x1105, r4, 0x22220041
	lwz	r4, 0(r13)
	check_eq 0x1106, r4, 0x33330042
	li32	r3, MSR_ME | MSR_IP
	mtmsr	r3
	isync
	bl	clr_exc
	li32	r10, EXC_VEC
	li	r3, 4
	stw	r3, 24(r10)			# EXC_ADV = 4 if a 1-way TLB faults
	li	r3, 0
	li32	r10, HTAB_BASE + (0x140 << 6)
	stw	r3, 0(r10)
	li32	r10, HTAB_BASE + (0x180 << 6)
	stw	r3, 0(r10)
	sync
	li32	r3, MSR_ME | MSR_IP | MSR_DR
	mtmsr	r3
	isync
	lwz	r4, 0(r12)
	check_eq 0x1107, r4, 0x22220041
	lwz	r4, 0(r13)
	check_eq 0x1108, r4, 0x33330042
	li32	r3, MSR_ME | MSR_IP
	mtmsr	r3
	isync
	li32	r10, EXC_VEC
	lwz	r4, 20(r10)
	check_eq 0x1109, r4, 0

	# ------------------------------------------------------------------
	# 0x12: 32 KB 604e 4-KB virtual synonym test (VA1[12]=0, VA2[12]=1 -> same PA)
	# ------------------------------------------------------------------
	post	0x12
	# Enable ICE + DCE so L1D alias coherence is exercised
	mfspr	r3, SPR_HID0
	ori	r3, r3, 0xCC00
	mtspr	SPR_HID0, r3
	isync
	rlwinm	r3, r3, 0, 22, 19
	mtspr	SPR_HID0, r3
	isync
	# VA1 = 0x00200000 (hash1 = 0x200) -> PA 0x00020000
	# VA2 = 0x00201000 (hash1 = 0x201) -> PA 0x00020000
	li32	r10, HTAB_BASE + (0x200 << 6)
	li32	r3, 0x80000000
	stw	r3, 0(r10)
	li32	r3, 0x00020002
	stw	r3, 4(r10)
	li32	r10, HTAB_BASE + (0x201 << 6)
	li32	r3, 0x80000000
	stw	r3, 0(r10)
	li32	r3, 0x00020002
	stw	r3, 4(r10)
	sync
	li32	r3, MSR_ME | MSR_IP | MSR_DR
	mtmsr	r3
	isync
	li32	r11, 0x00200000
	li32	r12, 0x00201000
	li32	r3, 0xDEADBEEF
	stw	r3, 0(r11)
	lwz	r4, 0(r12)
	check_eq 0x1201, r4, 0xDEADBEEF
	li32	r3, 0xCAFE1234
	stw	r3, 0(r12)
	lwz	r4, 0(r11)
	check_eq 0x1202, r4, 0xCAFE1234
	# Flush & disable D-cache before leaving DR=1 (real-mode I/O is cacheable on 604)
	dcbf	0, r11
	dcbf	0, r12
	sync
	mfspr	r3, SPR_HID0
	rlwinm	r3, r3, 0, 18, 16		# clear DCE
	mtspr	SPR_HID0, r3
	isync
	li32	r3, MSR_ME | MSR_IP
	mtmsr	r3
	isync
	# Confirm flushed physical line holds 0xCAFE1234 in real mode
	li32	r10, 0x00020000
	lwz	r4, 0(r10)
	check_eq 0x1203, r4, 0xCAFE1234

	# ------------------------------------------------------------------
	# 0x13: IABR (0x1300) instruction address breakpoint
	# ------------------------------------------------------------------
	post	0x13
	bl	clr_exc
	li32	r10, EXC_VEC
	li	r3, 4
	stw	r3, 24(r10)			# EXC_ADV = 4 (skip trapped insn)
	li32	r3, ROM_BASE + (iabr_pc - _start)
	ori	r3, r3, 0x0002			# BE=1, TE=0 (real mode)
	mtspr	SPR_IABR, r3
	isync
iabr_pc:
	nop
	li	r3, 0
	mtspr	SPR_IABR, r3
	isync
	lwz	r4, 0(r10)
	check_eq 0x1301, r4, 0x1300
	lwz	r4, 4(r10)
	check_eq 0x1302, r4, ROM_BASE + (iabr_pc - _start)

	# ------------------------------------------------------------------
	# 0x14: DABR (0x0300, DSISR[9]=1 + DAR) data address watchpoint
	# ------------------------------------------------------------------
	post	0x14
	bl	clr_exc
	li32	r10, EXC_VEC
	li	r3, 4
	stw	r3, 24(r10)			# EXC_ADV = 4
	li32	r11, SCRATCH + 0x400
	# Write watchpoint in real mode (BT=0 matches MSR[DR]=0, DW=1, DR=0)
	ori	r3, r11, 0x0002
	mtspr	SPR_DABR, r3
	isync
	li32	r5, 0x11223344
	stw	r5, 0(r11)
	li	r3, 0
	mtspr	SPR_DABR, r3
	isync
	lwz	r4, 0(r10)
	check_eq 0x1401, r4, 0x0300
	lwz	r4, 12(r10)			# DAR
	check_eq 0x1402, r4, SCRATCH + 0x400
	lwz	r4, 16(r10)			# DSISR[9] = 0x00400000
	andis.	r4, r4, 0x0040
	check_eq 0x1403, r4, 0x00400000
	# Read watchpoint in real mode (BT=0, DW=0, DR=1)
	bl	clr_exc
	li	r3, 4
	stw	r3, 24(r10)
	ori	r3, r11, 0x0001
	mtspr	SPR_DABR, r3
	isync
	lwz	r5, 0(r11)
	li	r3, 0
	mtspr	SPR_DABR, r3
	isync
	lwz	r4, 0(r10)
	check_eq 0x1404, r4, 0x0300
	lwz	r4, 12(r10)
	check_eq 0x1405, r4, SCRATCH + 0x400

	# ------------------------------------------------------------------
	# 0x15: MSR[SE] single-step & MSR[BE] branch trace (0x0D00)
	# ------------------------------------------------------------------
	post	0x15
	bl	clr_exc
	li32	r10, EXC_VEC
	li32	r3, MSR_SE
	stw	r3, 28(r10)			# clear SE in SRR1 on return
	# Enter MSR[SE] via rfi (exempt from tracing; isync is not)
	li32	r3, ROM_BASE + (se_target - _start)
	mtsrr0	r3
	li32	r3, MSR_ME | MSR_IP | MSR_SE
	mtsrr1	r3
	rfi
se_target:
	nop					# SE fires after this instruction
se_after:
	lwz	r4, 0(r10)
	check_eq 0x1501, r4, 0x0D00
	lwz	r4, 20(r10)
	check_eq 0x1502, r4, 1
	lwz	r4, 4(r10)
	check_eq 0x1503, r4, ROM_BASE + (se_after - _start)
	# Branch trace: MSR[BE]
	bl	clr_exc
	li32	r3, MSR_BE
	stw	r3, 28(r10)
	li32	r3, ROM_BASE + (be_target - _start)
	mtsrr0	r3
	li32	r3, MSR_ME | MSR_IP | MSR_BE
	mtsrr1	r3
	rfi
be_target:
	nop
	nop
	b	be_landed			# BE fires after this branch
be_landed:
	lwz	r4, 0(r10)
	check_eq 0x1504, r4, 0x0D00
	lwz	r4, 20(r10)
	check_eq 0x1505, r4, 1
	lwz	r4, 4(r10)
	check_eq 0x1506, r4, ROM_BASE + (be_landed - _start)

	# ------------------------------------------------------------------
	# 0x16: MMCR0 + PMC1/PMC2 counting & 0x0F00 overflow interrupt
	# ------------------------------------------------------------------
	post	0x16
	bl	clr_exc
	li	r3, 0
	mtspr	SPR_PMC1, r3
	mtspr	SPR_PMC2, r3
	# PMC1SELECT=1 (cycles -> bits 19:25 = 0x0040), PMC2SELECT=2 (instructions -> bits 26:31 = 0x0002)
	li32	r3, 0x00000042
	mtspr	SPR_MMCR0, r3
	isync
	li	r4, 32
	mtctr	r4
1:	bdnz	1b
	li32	r3, 0x80000000			# FC=1 freeze counters
	mtspr	SPR_MMCR0, r3
	isync
	mfspr	r4, SPR_PMC1
	li	r28, 0x1601
	mr	r29, r4
	li	r30, 1
	cmplwi	r4, 0
	beq	fail_sub
	mfspr	r4, SPR_PMC2
	li	r28, 0x1602
	mr	r29, r4
	li	r30, 1
	cmplwi	r4, 0
	beq	fail_sub
	# Overflow interrupt: preload PMC1 = 0x7FFFFFF0, PMXE=1, PMC1CE=1, MSR[EE]=1
	li32	r10, EXC_VEC
	li32	r3, MSR_EE
	stw	r3, 28(r10)			# clear EE in SRR1 to prevent re-entry
	li32	r3, 0x7FFFFFF0
	mtspr	SPR_PMC1, r3
	li32	r3, 0x04008040			# PMXE | PMC1CE | PMC1SELECT=1 (cycles)
	mtspr	SPR_MMCR0, r3
	li32	r3, MSR_ME | MSR_IP | MSR_EE
	mtmsr	r3
	isync
	li	r4, 64
	mtctr	r4
2:	bdnz	2b
	li32	r3, MSR_ME | MSR_IP
	mtmsr	r3
	li32	r3, 0x80000000
	mtspr	SPR_MMCR0, r3
	isync
	lwz	r4, 0(r10)
	check_eq 0x1603, r4, 0x0F00
	lwz	r4, 20(r10)
	check_eq 0x1604, r4, 1

	# ------------------------------------------------------------------
	# 0x17: 604e extended SPRs (HID1, MMCR1, PMC3, PMC4)
	# ------------------------------------------------------------------
	post	0x17
	srwi	r3, r31, 16
	cmplwi	r3, 0x0004
	beq	skip_604e
	mfspr	r4, SPR_HID1
	li	r3, 0
	mtspr	SPR_MMCR1, r3
	mtspr	SPR_PMC3, r3
	mtspr	SPR_PMC4, r3
	li32	r3, 0x12345678
	mtspr	SPR_PMC3, r3
	mfspr	r4, SPR_PMC3
	check_eq 0x1701, r4, 0x12345678
	li32	r3, 0x9ABCDEF0
	mtspr	SPR_PMC4, r3
	mfspr	r4, SPR_PMC4
	check_eq 0x1702, r4, 0x9ABCDEF0
	b	sup_done
skip_604e:
	li32	r3, ROM_BASE + (msg_skip - _start)
	bl	puts

sup_done:
	post	0xAA
	li32	r3, ROM_BASE + (msg_pass - _start)
	bl	puts
	b	.

msg_pvr:
	.asciz	"PVR="
msg_skip:
	.asciz	"SKIP 604e\n"
msg_pass:
	.asciz	"SUP_FULL PASS\n"
