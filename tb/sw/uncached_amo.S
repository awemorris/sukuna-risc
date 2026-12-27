/*
 * Uncached AMO / LR / SC Access Fault & Priority Regression Test
 *
 * Verifies:
 *   1. All uncached regions (CLINT mtimecmp, PLIC, external device, OCM, BootROM)
 *      raise precise Access Faults WITHOUT issuing any external AXI4 bus request:
 *      - lr.{w,d}  -> Load Access Fault (cause 5)
 *      - sc.{w,d} (with & without active reservation) & all amo*.{w,d}
 *                  -> Store/AMO Access Fault (cause 7)
 *      - mtval = original faulting address; rd and target memory unmodified.
 *   2. Exception priority: Address Misaligned (4/6) and Sv39 Page Fault (13/15)
 *      take priority ahead of uncached Access Fault (5/7).
 *   3. Cached DDR4 AMO / LR / SC continues to operate normally.
 */

#define DEV_EXIT    0x10000108
#define DEV_AXICNT  0x10000118

	.section .text.start, "ax"
	.globl _start
_start:
	csrr	t0, mhartid
	bnez	t0, park
	la	sp, stack_top
	la	t0, trap_catcher
	csrw	mtvec, t0
	j	main
park:
	j	park

	.balign 64
trap_catcher:
	csrr	s8, mcause
	csrr	s9, mepc
	csrr	s10, mtval
	li	t0, 0x1800
	csrs	mstatus, t0		/* return to M-mode */
	csrw	mepc, s11
	mret

.macro ARM lbl
	li	s8, -1
	li	s9, -1
	li	s10, -1
	la	s11, \lbl
.endm

.macro FAIL code
	li	t5, \code
	li	t6, DEV_EXIT
	sd	t5, 0(t6)
	j	.
.endm

/* Check that an instruction faults with expected cause, mtval==s2, rd(a0) unmodified, 0 external AXI reqs */
.macro CHK_FAULT cause, fail_code, insn:vararg
	li	t6, DEV_AXICNT
	ld	s3, 0(t6)
	li	a0, 0xdead
	li	t1, 0x77
	ARM	1f
	\insn
	ecall
1:	li	t0, \cause
	bne	s8, t0, 2f
	bne	s10, s2, 2f
	li	t0, 0xdead
	bne	a0, t0, 2f
	li	t6, DEV_AXICNT
	ld	s4, 0(t6)
	bne	s3, s4, 2f
	j	3f
2:	FAIL	\fail_code
3:
.endm

main:
	/* ----------------------------------------------------------------
	 * 1. CLINT mtimecmp (0x02004000): verify memory & rd untouched, 0 AXI
	 * ---------------------------------------------------------------- */
	li	s2, 0x02004000
	li	t1, 0x1234500
	sd	t1, 0(s2)
	CHK_FAULT 5, 0x11, lr.d a0, (s2)
	CHK_FAULT 5, 0x12, lr.w a0, (s2)
	CHK_FAULT 7, 0x13, sc.d a0, t1, (s2)
	CHK_FAULT 7, 0x14, sc.w a0, t1, (s2)
	CHK_FAULT 7, 0x15, amoadd.d a0, t1, (s2)
	CHK_FAULT 7, 0x16, amoswap.d a0, t1, (s2)
	ld	t0, 0(s2)
	li	t1, 0x1234500
	bne	t0, t1, fail_clint_mem

	/* ----------------------------------------------------------------
	 * 2. PLIC priority reg (0x0C000004): 32-bit word ops, mem untouched
	 * ---------------------------------------------------------------- */
	li	s2, 0x0C000004
	li	t1, 2
	sw	t1, 0(s2)
	CHK_FAULT 5, 0x21, lr.w a0, (s2)
	CHK_FAULT 7, 0x22, sc.w a0, t1, (s2)
	CHK_FAULT 7, 0x23, amoor.w a0, t1, (s2)
	CHK_FAULT 7, 0x24, amoswap.w a0, t1, (s2)
	lw	t0, 0(s2)
	li	t1, 2
	bne	t0, t1, fail_plic_mem

	/* ----------------------------------------------------------------
	 * 3. External device (0x10000300): ALL 9 AMO ops (.w & .d) + lr/sc
	 * ---------------------------------------------------------------- */
	li	s2, 0x10000300
	CHK_FAULT 5, 0x30, lr.w a0, (s2)
	CHK_FAULT 5, 0x31, lr.d a0, (s2)
	CHK_FAULT 7, 0x32, sc.w a0, t1, (s2)
	CHK_FAULT 7, 0x33, sc.d a0, t1, (s2)
	CHK_FAULT 7, 0x34, amoswap.w a0, t1, (s2)
	CHK_FAULT 7, 0x35, amoswap.d a0, t1, (s2)
	CHK_FAULT 7, 0x36, amoadd.w a0, t1, (s2)
	CHK_FAULT 7, 0x37, amoadd.d a0, t1, (s2)
	CHK_FAULT 7, 0x38, amoxor.w a0, t1, (s2)
	CHK_FAULT 7, 0x39, amoxor.d a0, t1, (s2)
	CHK_FAULT 7, 0x3a, amoand.w a0, t1, (s2)
	CHK_FAULT 7, 0x3b, amoand.d a0, t1, (s2)
	CHK_FAULT 7, 0x3c, amoor.w a0, t1, (s2)
	CHK_FAULT 7, 0x3d, amoor.d a0, t1, (s2)
	CHK_FAULT 7, 0x3e, amomin.w a0, t1, (s2)
	CHK_FAULT 7, 0x3f, amomin.d a0, t1, (s2)
	CHK_FAULT 7, 0x40, amomax.w a0, t1, (s2)
	CHK_FAULT 7, 0x41, amomax.d a0, t1, (s2)
	CHK_FAULT 7, 0x42, amominu.w a0, t1, (s2)
	CHK_FAULT 7, 0x43, amominu.d a0, t1, (s2)
	CHK_FAULT 7, 0x44, amomaxu.w a0, t1, (s2)
	CHK_FAULT 7, 0x45, amomaxu.d a0, t1, (s2)

	/* ----------------------------------------------------------------
	 * 4. OCM (0x00020000) & BootROM (0x00010000): 0 external AXI reqs
	 * ---------------------------------------------------------------- */
	li	s2, 0x00020000
	CHK_FAULT 5, 0x50, lr.w a0, (s2)
	CHK_FAULT 5, 0x51, lr.d a0, (s2)
	CHK_FAULT 7, 0x52, sc.w a0, t1, (s2)
	CHK_FAULT 7, 0x53, sc.d a0, t1, (s2)
	CHK_FAULT 7, 0x54, amoadd.d a0, t1, (s2)
	CHK_FAULT 7, 0x55, amoswap.w a0, t1, (s2)

	li	s2, 0x00010000
	CHK_FAULT 5, 0x56, lr.d a0, (s2)
	CHK_FAULT 7, 0x57, sc.d a0, t1, (s2)
	CHK_FAULT 7, 0x58, amoadd.d a0, t1, (s2)

	/* ----------------------------------------------------------------
	 * 5. sc.{w,d} WITH an active cached reservation -> still cause 7!
	 * ---------------------------------------------------------------- */
	li	s5, 0x80060000
	li	t0, 0x55
	sd	t0, 0(s5)
	lr.d	t2, (s5)		/* hold active reservation on DDR */
	li	s2, 0x10000300
	CHK_FAULT 7, 0x60, sc.d a0, t1, (s2)
	lr.w	t2, (s5)		/* hold active reservation on DDR */
	li	s2, 0x00020000
	CHK_FAULT 7, 0x61, sc.w a0, t1, (s2)

	/* ----------------------------------------------------------------
	 * 6. Alignment Fault Priority ahead of Uncached Access Fault
	 * ---------------------------------------------------------------- */
	li	s2, 0x10000304		/* 4-byte aligned, NOT 8-byte aligned */
	CHK_FAULT 4, 0x70, lr.d a0, (s2)
	CHK_FAULT 6, 0x71, sc.d a0, t1, (s2)
	CHK_FAULT 6, 0x72, amoadd.d a0, t1, (s2)
	li	s2, 0x10000302		/* 2-byte aligned, NOT 4-byte aligned */
	CHK_FAULT 4, 0x73, lr.w a0, (s2)
	CHK_FAULT 6, 0x74, sc.w a0, t1, (s2)
	CHK_FAULT 6, 0x75, amoadd.w a0, t1, (s2)

	/* ----------------------------------------------------------------
	 * 7. Sv39 Page Fault Priority ahead of Uncached Access Fault
	 *    Build minimal 1 GiB leaf PTEs:
	 *      VPN2=2 (0x80000000): RWXDA identity (DDR)
	 *      VPN2=0 (0x00000000): unmapped (V=0) -> Page Fault on 0x10000300
	 * ---------------------------------------------------------------- */
	la	t0, pt_root
	li	t1, 0x80000
	slli	t1, t1, 10
	ori	t1, t1, 0xcf		/* V|R|W|X|A|D */
	sd	t1, 16(t0)		/* VPN2 = 2 */
	sd	zero, 0(t0)		/* VPN2 = 0: invalid */
	srli	t0, t0, 12
	li	t1, 8
	slli	t1, t1, 60
	or	t0, t0, t1
	csrw	satp, t0
	sfence.vma

	/* Drop to S-mode and test lr.d / sc.d / amoadd.d on unmapped 0x10000300 */
	li	s2, 0x10000300
	li	t6, DEV_AXICNT
	ld	s3, 0(t6)
	li	a0, 0xdead
	li	t1, 0x77
	ARM	pf_lr_done
	li	t0, 0x1800
	csrc	mstatus, t0
	li	t0, 0x0800
	csrs	mstatus, t0
	la	t0, 1f
	csrw	mepc, t0
	mret
1:	lr.d	a0, (s2)
	ecall
pf_lr_done:
	li	t0, 13
	bne	s8, t0, fail_pf
	bne	s10, s2, fail_pf
	li	t0, 0xdead
	bne	a0, t0, fail_pf
	li	t6, DEV_AXICNT
	ld	s4, 0(t6)
	bne	s3, s4, fail_pf

	ARM	pf_sc_done
	li	t0, 0x1800
	csrc	mstatus, t0
	li	t0, 0x0800
	csrs	mstatus, t0
	la	t0, 1f
	csrw	mepc, t0
	mret
1:	sc.d	a0, t1, (s2)
	ecall
pf_sc_done:
	li	t0, 15
	bne	s8, t0, fail_pf
	bne	s10, s2, fail_pf

	ARM	pf_amo_done
	li	t0, 0x1800
	csrc	mstatus, t0
	li	t0, 0x0800
	csrs	mstatus, t0
	la	t0, 1f
	csrw	mepc, t0
	mret
1:	amoadd.d a0, t1, (s2)
	ecall
pf_amo_done:
	li	t0, 15
	bne	s8, t0, fail_pf
	bne	s10, s2, fail_pf

	csrw	satp, zero
	sfence.vma

	/* ----------------------------------------------------------------
	 * 8. Cached DDR4 AMO / LR / SC still works normally
	 * ---------------------------------------------------------------- */
	li	s2, 0x80060000
	li	t0, 0x55
	sd	t0, 0(s2)
	li	t1, 1
	amoadd.d a0, t1, (s2)
	li	t0, 0x55
	bne	a0, t0, fail_cached
	ld	t0, 0(s2)
	li	t1, 0x56
	bne	t0, t1, fail_cached
	lr.d	a0, (s2)
	bne	a0, t1, fail_cached
	li	t1, 0x99
	sc.d	a0, t1, (s2)
	bnez	a0, fail_cached
	ld	t0, 0(s2)
	bne	t0, t1, fail_cached

	/* ALL PASS */
	li	t5, 0
	li	t6, DEV_EXIT
	sd	t5, 0(t6)
	j	.

fail_clint_mem: FAIL 0x81
fail_plic_mem:  FAIL 0x82
fail_pf:        FAIL 0x83
fail_cached:    FAIL 0x84

	.section .bss
	.balign 4096
pt_root:
	.space	4096
	.balign 64
	.space	1024
stack_top:
	.space	64
