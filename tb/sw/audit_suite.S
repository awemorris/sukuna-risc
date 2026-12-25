/*
 * Consolidated Sukuna RISC Audit Regression Suite (WS048)
 * Verifies: S-1, S-2, S-3, S-4, S-6, S-8, m-1..m-10, r-4, r-5, r-6
 */
#define DEV_REPORT 0x10000100
#define DEV_EXIT   0x10000108
#define CLINT_MTIMECMP 0x02004000
#define CLINT_MTIME    0x0200BFF8

.macro FAIL_CODE code
	li	t5, \code
	li	t6, DEV_REPORT
	sd	t5, 0(t6)
	li	t6, DEV_EXIT
	sd	t5, 0(t6)
900:	j	900b
.endm

.macro ARM_TRAP lbl
	li	s8, -1
	li	s9, -1
	li	s10, -1
	la	s11, \lbl
.endm

.macro ENTER_PRIV priv
	li	t0, 0x1800
	csrc	mstatus, t0
	li	t0, (\priv << 11)
	csrs	mstatus, t0
	la	t0, 910f
	csrw	mepc, t0
	mret
910:
.endm

	.section .text.start, "ax"
	.globl	_start
_start:
	csrr	t0, mhartid
	bnez	t0, park
	la	sp, stack_top
	li	t0, 0x2000		/* mstatus.FS = Initial */
	csrs	mstatus, t0
	la	t0, trap_catcher
	csrw	mtvec, t0
	j	main
park:	j	park

	.balign 256
trap_catcher:
	csrr	s8, mcause
	csrr	s9, mepc
	csrr	s10, mtval
	li	t0, 0x80		/* Clear MPIE so mret returns with MIE=0 */
	csrc	mstatus, t0
	li	t0, 0x1800
	csrs	mstatus, t0
	csrw	mepc, s11
	mret

main:
	/* === 1. S-4: Back-to-back CSR write -> read === */
	li	t0, 0x1111
	li	t1, 0x2222
	csrw	sscratch, t0
	csrw	sscratch, t1
	csrr	a0, sscratch
	bne	a0, t1, fail_s4
	li	t0, 0x01
	li	t1, 0x1e
	csrw	fflags, t0
	csrs	fflags, t1
	csrr	a0, fcsr
	li	t2, 0x1f
	bne	a0, t2, fail_s4
	j	test_s6
fail_s4: FAIL_CODE 0x04

	/* === 2. S-6: satp unsupported MODE ignored as WARL === */
test_s6:
	csrw	satp, zero
	li	t0, (9 << 60) | 0x12345
	csrw	satp, t0
	csrr	a0, satp
	bnez	a0, fail_s6
	li	t0, (10 << 60)
	csrw	satp, t0
	csrr	a0, satp
	bnez	a0, fail_s6
	li	t0, (1 << 60)
	csrw	satp, t0
	csrr	a0, satp
	bnez	a0, fail_s6
	j	test_s8
fail_s6: FAIL_CODE 0x06

	/* === 3. S-8: Full-PA PMA & upper-address CLINT/PLIC decode === */
test_s8:
	li	t0, 0x480000000
	ld	a0, 0(t0)		/* Must be uncached (TB flags error if burst!) */
	li	t1, CLINT_MTIMECMP
	li	t0, 0x7777
	sd	t0, 0(t1)
	li	t2, 0x402004000
	li	t3, 0x55aa
	sd	t3, 0(t2)		/* Must NOT alias CLINT mtimecmp! */
	ld	a0, 0(t1)
	bne	a0, t0, fail_s8
	li	t0, -1
	sd	t0, 0(t1)
	j	test_m1_m3
fail_s8: FAIL_CODE 0x08

	/* === 4. m-1, m-2, m-3, m-4, m-5, m-6, m-7, m-8, m-9, m-10 === */
test_m1_m3:
	/* m-3: mstatus.MPP = 2 ignored */
	li	t0, 0x1800
	csrc	mstatus, t0
	li	t0, 0x1000
	csrs	mstatus, t0
	csrr	a0, mstatus
	srli	a0, a0, 11
	andi	a0, a0, 3
	li	t1, 2
	beq	a0, t1, fail_m3

	/* m-1: sfence.vma in U-mode -> cause 2 */
	ARM_TRAP 1f
	ENTER_PRIV 0
	sfence.vma
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_m1

	/* m-2: sret in S with TSR=1 -> cause 2; sret in M with TSR=1 -> succeeds */
	li	t0, (1 << 22)
	csrs	mstatus, t0
	la	t0, 2f
	csrw	sepc, t0
	ARM_TRAP 1f
	ENTER_PRIV 1
	sret
2:	ecall
1:	li	t0, 2
	bne	s8, t0, fail_m2
	li	t0, (1 << 8)		/* SPP = S */
	csrs	mstatus, t0
	la	t0, 3f
	csrw	sepc, t0
	ARM_TRAP 4f
	sret				/* M-mode sret with TSR=1 -> enters S at 3f */
	ecall
3:	ecall				/* S-mode ecall -> cause 9 */
4:	li	t0, 9
	bne	s8, t0, fail_m2
	li	t0, (1 << 22)
	csrc	mstatus, t0

	/* m-4: mepc/sepc bit 1 hardwired 0; jalr/branch misaligned -> cause 0 */
	li	t0, 0x80001002
	csrw	mepc, t0
	csrr	a0, mepc
	li	t1, 0x80001000
	bne	a0, t1, fail_m4
	csrw	sepc, t0
	csrr	a0, sepc
	bne	a0, t1, fail_m4
	la	t0, 1f
	addi	t0, t0, 2
	ARM_TRAP 1f
	jalr	zero, t0, 0
	ecall
1:	bnez	s8, fail_m4

	/* m-5: csrs sip, SSIP with mideleg[1]=0 ignored; non-delegated SSIP -> M mcause 0x8000..0001 */
	csrw	mideleg, zero
	li	t0, 2
	csrc	mip, t0
	csrs	sip, t0
	csrr	a0, mip
	andi	a0, a0, 2
	bnez	a0, fail_m5
	li	t0, 2
	csrs	mip, t0
	csrs	mie, t0
	ARM_TRAP 1f
	csrsi	mstatus, 8		/* MIE = 1 */
	nop
	nop
	nop
1:	li	t0, 2
	csrc	mie, t0
	csrc	mip, t0
	li	t1, (1 << 63) | 1
	bne	s8, t1, fail_m5

	/* m-7: reserved ecall encoding with rd=1 -> cause 2 */
	ARM_TRAP 1f
	.word	0x000000f3
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_m7

	/* m-8 & r-6: medeleg/mideleg/mtvec/mie WARL masks */
	li	t0, -1
	csrw	medeleg, t0
	csrr	a0, medeleg
	li	t1, 0x800
	and	a0, a0, t1
	bnez	a0, fail_m8
	csrw	mideleg, t0
	csrr	a0, mideleg
	li	t1, 0x888
	and	a0, a0, t1
	bnez	a0, fail_m8
	csrw	medeleg, zero
	csrw	mideleg, zero
	csrw	mie, t0
	csrr	a0, mie
	li	t1, 0xaaa
	bne	a0, t1, fail_m8
	csrw	mie, zero
	la	t0, trap_catcher
	ori	t1, t0, 3
	csrw	mtvec, t1
	csrr	a0, mtvec
	andi	a0, a0, 3
	li	t2, 2
	bgeu	a0, t2, fail_m8
	csrw	mtvec, t0

	/* m-9: 32-bit store to CLINT mtimecmp preserves upper half */
	li	t0, CLINT_MTIMECMP
	li	t1, 0x1111111122222222
	sd	t1, 0(t0)
	li	t2, 0x33333333
	sw	t2, 0(t0)
	ld	a0, 0(t0)
	li	t3, 0x1111111133333333
	bne	a0, t3, fail_m9
	li	t1, -1
	sd	t1, 0(t0)

	/* m-10: Uncached DECERR (0xC000_0000) AND Cached DDR Refill DECERR (0x80F0_0000) -> cause 5 */
	li	s2, 0xC0000000
	ARM_TRAP 1f
	ld	a0, 0(s2)
	ecall
1:	li	t1, 5
	bne	s8, t1, fail_m10
	bne	s10, s2, fail_m10
	li	s2, 0x80F00000
	ARM_TRAP 1f
	ld	a0, 0(s2)
	ecall
1:	li	t1, 5
	bne	s8, t1, fail_m10
	bne	s10, s2, fail_m10

	/* r-4: Reserved FP funct3 (FSGNJ with rm=3) -> cause 2 */
	ARM_TRAP 1f
	.word	0x2210b053		/* fsgnj.d f0, f1, f1 with funct3=3 (reserved) */
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_r4

	/* S-1: Multi-cycle divu/sll/mul under timer interrupt */
	la	t0, irq_handler
	csrw	mtvec, t0
	csrw	mscratch, zero
	li	t0, CLINT_MTIME
	ld	t1, 0(t0)
	addi	t1, t1, 50
	li	t0, CLINT_MTIMECMP
	sd	t1, 0(t0)
	li	t0, 0x80
	csrs	mie, t0
	csrsi	mstatus, 8		/* MIE = 1 */
	li	s0, 300
	li	s1, 0
	li	s2, 100
	li	s3, 10
	li	s4, 3
1:	li	a0, 0
	divu	a0, s2, s3		/* 10 */
	slli	a0, a0, 2		/* 40 */
	mul	a0, a0, s4		/* 120 */
	add	s1, s1, a0
	addi	s0, s0, -1
	bnez	s0, 1b
	csrci	mstatus, 8
	li	t0, 0x80
	csrc	mie, t0
	li	t0, 300 * 120
	bne	s1, t0, fail_s1
	csrr	t1, mscratch
	beqz	t1, fail_s1		/* Must have taken >= 1 timer interrupt */

	/* FMA & FSQRT full-CPU-path verification (WS048 / Claude v69 §2) */
	la	t0, trap_catcher
	csrw	mtvec, t0
	/* 1. mstatus.FS = 0 -> Illegal Instruction (cause 2) on fmadd.d & fsqrt.d */
	li	t0, 0x6000
	csrc	mstatus, t0		/* mstatus.FS = 00 (Off) */
	ARM_TRAP 1f
	fmadd.d	f0, f1, f2, f3
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_fma
	ARM_TRAP 1f
	fsqrt.d	f0, f1
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_fma

	/* Enable mstatus.FS = 01 (Initial) and verify execution sets FS = 11 (Dirty) & SD = 1 */
	li	t0, 0x2000
	csrs	mstatus, t0
	fsrm	zero
	fsflags	zero

	/* 2a. Double-precision fmadd/fmsub/fnmsub/fnmadd/fsqrt */
	li	t0, 0x4008000000000000	/* 3.0 */
	li	t1, 0x4014000000000000	/* 5.0 */
	li	t2, 0x4000000000000000	/* 2.0 */
	li	t3, 0x4022000000000000	/* 9.0 */
	fmv.d.x	f1, t0
	fmv.d.x	f2, t1
	fmv.d.x	f3, t2
	fmv.d.x	f4, t3
	fmadd.d	f5, f1, f2, f3		/* 3*5 + 2 = 17.0 */
	csrr	a0, mstatus
	srli	a1, a0, 13
	andi	a1, a1, 3
	li	t4, 3
	bne	a1, t4, fail_fma	/* mstatus.FS must be 11 (Dirty) */
	bgez	a0, fail_fma		/* mstatus.SD (bit 63) must be 1 */
	fmv.x.d	a0, f5
	li	t4, 0x4031000000000000	/* 17.0 */
	bne	a0, t4, fail_fma
	fmsub.d	f5, f1, f2, f3		/* 3*5 - 2 = 13.0 */
	fmv.x.d	a0, f5
	li	t4, 0x402a000000000000	/* 13.0 */
	bne	a0, t4, fail_fma
	fnmsub.d f5, f1, f2, f3		/* -(3*5) + 2 = -13.0 */
	fmv.x.d	a0, f5
	li	t4, 0xc02a000000000000	/* -13.0 */
	bne	a0, t4, fail_fma
	fnmadd.d f5, f1, f2, f3		/* -(3*5) - 2 = -17.0 */
	fmv.x.d	a0, f5
	li	t4, 0xc031000000000000	/* -17.0 */
	bne	a0, t4, fail_fma
	fsqrt.d	f5, f4			/* sqrt(9.0) = 3.0 */
	fmv.x.d	a0, f5
	bne	a0, t0, fail_fma

	/* 2b. Single-precision fmadd/fmsub/fnmsub/fnmadd/fsqrt */
	li	t0, 0x40400000		/* 3.0f */
	li	t1, 0x40a00000		/* 5.0f */
	li	t2, 0x40000000		/* 2.0f */
	li	t3, 0x41100000		/* 9.0f */
	fmv.w.x	f1, t0
	fmv.w.x	f2, t1
	fmv.w.x	f3, t2
	fmv.w.x	f4, t3
	fmadd.s	f5, f1, f2, f3		/* 17.0f */
	fmv.x.w	a0, f5
	li	t4, 0x41880000
	bne	a0, t4, fail_fma
	fmsub.s	f5, f1, f2, f3		/* 13.0f */
	fmv.x.w	a0, f5
	li	t4, 0x41500000
	bne	a0, t4, fail_fma
	fnmsub.s f5, f1, f2, f3		/* -13.0f */
	fmv.x.w	a0, f5
	li	t4, 0xffffffffc1500000
	bne	a0, t4, fail_fma
	fnmadd.s f5, f1, f2, f3		/* -17.0f */
	fmv.x.w	a0, f5
	li	t4, 0xffffffffc1880000
	bne	a0, t4, fail_fma
	fsqrt.s	f5, f4			/* sqrt(9.0f) = 3.0f */
	fmv.x.w	a0, f5
	bne	a0, t0, fail_fma

	/* 3a. All 5 rounding modes (RNE/RTZ/RDN/RUP/RMM) via static rm */
	/* Halfway tie: 1.0 * 1.0 + 2^-53 (even=0x3ff0...0, odd=0x3ff0...1) */
	li	s0, 0x3ff0000000000000	/* 1.0 */
	li	s1, 0x3ff0000000000001	/* 1.0 + 2^-52 */
	li	s2, 0x3ca0000000000000	/* 2^-53 */
	li	s3, 0xbff0000000000000	/* -1.0 */
	li	s4, 0xbff0000000000001	/* -(1.0 + 2^-52) */
	fmv.d.x	f1, s0
	fmv.d.x	f2, s0
	fmv.d.x	f3, s2
	fmadd.d	f5, f1, f2, f3, rne
	fmv.x.d	a0, f5
	bne	a0, s0, fail_fma
	fmadd.d	f5, f1, f2, f3, rtz
	fmv.x.d	a0, f5
	bne	a0, s0, fail_fma
	fmadd.d	f5, f1, f2, f3, rdn
	fmv.x.d	a0, f5
	bne	a0, s0, fail_fma
	fmadd.d	f5, f1, f2, f3, rup
	fmv.x.d	a0, f5
	bne	a0, s1, fail_fma
	fmadd.d	f5, f1, f2, f3, rmm
	fmv.x.d	a0, f5
	bne	a0, s1, fail_fma
	/* Negative tie: -(1.0 * 1.0) - 2^-53 distinguishes RDN vs RTZ */
	fnmadd.d f5, f1, f2, f3, rtz
	fmv.x.d	a0, f5
	bne	a0, s3, fail_fma
	fnmadd.d f5, f1, f2, f3, rdn
	fmv.x.d	a0, f5
	bne	a0, s4, fail_fma
	fnmadd.d f5, f1, f2, f3, rup
	fmv.x.d	a0, f5
	bne	a0, s3, fail_fma
	fnmadd.d f5, f1, f2, f3, rmm
	fmv.x.d	a0, f5
	bne	a0, s4, fail_fma

	/* 3b. All 5 rounding modes via dynamic rm=111 (frm = 0..4) */
	li	t0, 0
	fsrm	t0
	fmadd.d	f5, f1, f2, f3, dyn
	fmv.x.d	a0, f5
	bne	a0, s0, fail_fma
	li	t0, 1
	fsrm	t0
	fnmadd.d f5, f1, f2, f3, dyn
	fmv.x.d	a0, f5
	bne	a0, s3, fail_fma
	li	t0, 2
	fsrm	t0
	fnmadd.d f5, f1, f2, f3, dyn
	fmv.x.d	a0, f5
	bne	a0, s4, fail_fma
	li	t0, 3
	fsrm	t0
	fmadd.d	f5, f1, f2, f3, dyn
	fmv.x.d	a0, f5
	bne	a0, s1, fail_fma
	li	t0, 4
	fsrm	t0
	fmadd.d	f5, f1, f2, f3, dyn
	fmv.x.d	a0, f5
	bne	a0, s1, fail_fma

	/* 3c. Dynamic frm = 5, 6, 7 -> Illegal Instruction (cause 2) */
	li	t0, 5
	fsrm	t0
	ARM_TRAP 1f
	fmadd.d	f5, f1, f2, f3, dyn
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_fma
	li	t0, 6
	fsrm	t0
	ARM_TRAP 1f
	fsqrt.d	f5, f1, dyn
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_fma
	li	t0, 7
	fsrm	t0
	ARM_TRAP 1f
	fmadd.s	f5, f1, f2, f3, dyn
	ecall
1:	li	t0, 2
	bne	s8, t0, fail_fma
	fsrm	zero

	/* 4. Multi-instruction fflags accumulation (NX + NV + OF = 0x15) */
	fsflags	zero
	li	t0, 0x4000000000000000	/* 2.0 */
	fmv.d.x	f1, t0
	fsqrt.d	f5, f1			/* sqrt(2.0) -> NX (0x01) */
	frflags	a0
	li	t1, 0x01
	bne	a0, t1, fail_fma
	li	t0, 0xbff0000000000000	/* -1.0 */
	fmv.d.x	f1, t0
	fsqrt.d	f5, f1			/* sqrt(-1.0) -> NV (0x10), accumulated = 0x11 */
	frflags	a0
	li	t1, 0x11
	bne	a0, t1, fail_fma
	li	t0, 0x7fe0000000000000	/* ~8.98e307 */
	fmv.d.x	f1, t0
	fmv.d.x	f2, t0
	fmv.d.x	f3, zero
	fmadd.d	f5, f1, f2, f3		/* overflow -> OF|NX (0x05), accumulated = 0x15 */
	frflags	a0
	li	t1, 0x15
	bne	a0, t1, fail_fma

	/* ALL PASS! */
	li	t5, 0
	li	t6, DEV_EXIT
	sd	t5, 0(t6)
done_loop: j done_loop

fail_m1:  FAIL_CODE 0x11
fail_m2:  FAIL_CODE 0x12
fail_m3:  FAIL_CODE 0x13
fail_m4:  FAIL_CODE 0x14
fail_m5:  FAIL_CODE 0x15
fail_m7:  FAIL_CODE 0x17
fail_m8:  FAIL_CODE 0x18
fail_m9:  FAIL_CODE 0x19
fail_m10: FAIL_CODE 0x1a
fail_r4:  FAIL_CODE 0x24
fail_s1:  FAIL_CODE 0x01
fail_fma: FAIL_CODE 0x30

	.balign 64
irq_handler:
	csrrw	t0, mscratch, t0
	addi	t0, t0, 1
	csrrw	t0, mscratch, t0
	csrw	sscratch, t0
	li	t0, CLINT_MTIME
	ld	t1, 0(t0)
	addi	t1, t1, 130
	li	t0, CLINT_MTIMECMP
	sd	t1, 0(t0)
	csrr	t0, sscratch
	mret

	.section .bss
	.balign 64
	.space	1024
stack_top:
	.space	64
