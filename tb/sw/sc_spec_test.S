/*
 * LR/SC Contention, Speculation Recovery & Same-Cycle IRQ Regression Test
 *
 * Covers:
 *   1. 2-hart LR.D/SC.D and LR.W/SC.W contention (repeated SC success & fail)
 *   2. Branch (taken & not-taken), JAL, JALR, ECALL, sfence.vma, and flushing
 *      CSR writes immediately following SC (both SC success and SC fail)
 *   3. Same-cycle timer IRQ (MTIP) swept across every cycle phase around
 *      SC-success, SC-fail, and immediately following branch / flushing CSR
 */

#define DEV_REPORT     0x10000100
#define DEV_EXIT       0x10000108
#define CLINT_MTIMECMP 0x02004000
#define CLINT_MTIME    0x0200BFF8

#define CONTEND_D_N    400
#define CONTEND_W_N    200
#define IRQ_SWEEP_MAX  48

	.section .text.start
	.globl _start
_start:
	la	t0, mtrap
	csrw	mtvec, t0

	/* Disable timer IRQ initially */
	li	t0, CLINT_MTIMECMP
	csrr	t1, mhartid
	slli	t2, t1, 3
	add	t0, t0, t2
	li	t3, -1
	sd	t3, 0(t0)

	/* Split Hart 0 and Hart 1 */
	bnez	t1, hart1_entry

	/* =================================================================
	 * Phase 1: 2-hart LR.D/SC.D & LR.W/SC.W contention
	 * ================================================================= */
	la	t0, h1_go
	li	t1, 1
	sd	t1, 0(t0)

	la	s0, shared_cnt_d
	li	s1, CONTEND_D_N
	li	s2, 0		/* sc_fail_cnt_h0 */
1:
	lr.d	t0, (s0)
	addi	t0, t0, 1
	sc.d	t1, t0, (s0)
	bnez	t1, 2f
	addi	s1, s1, -1
	bnez	s1, 1b
	j	3f
2:
	addi	s2, s2, 1
	j	1b
3:
	/* Wait for Hart 1 to finish D contention */
	la	t0, h1_done_d
4:
	ld	t1, 0(t0)
	beqz	t1, 4b

	ld	t0, 0(s0)
	li	t1, (2 * CONTEND_D_N)
	bne	t0, t1, fail_p1_d

	/* LR.W / SC.W contention */
	la	t0, h1_go_w
	li	t1, 1
	sd	t1, 0(t0)

	la	s0, shared_cnt_w
	li	s1, CONTEND_W_N
5:
	lr.w	t0, (s0)
	addi	t0, t0, 1
	sc.w	t1, t0, (s0)
	bnez	t1, 5b
	addi	s1, s1, -1
	bnez	s1, 5b

	la	t0, h1_done_w
6:
	ld	t1, 0(t0)
	beqz	t1, 6b

	lw	t0, 0(s0)
	li	t1, (2 * CONTEND_W_N)
	bne	t0, t1, fail_p1_w

	/* Report Phase 1 pass */
	li	t6, DEV_REPORT
	li	t5, 0x1001
	sd	t5, 0(t6)

	/* =================================================================
	 * Phase 2: Immediate branch / jump / trap / sfence / CSR after SC
	 *          (both SC success and SC fail, taken and not-taken)
	 * ================================================================= */
	la	s0, scratch_mem
	li	t0, 0xAAAA0000
	sd	t0, 0(s0)

	/* 2A: SC success -> immediately taken branch (beqz) */
	li	t2, 0x11110001
	lr.d	t3, (s0)
	sc.d	t0, t2, (s0)
	beqz	t0, 10f
	j	fail_p2a
10:
	bnez	t0, fail_p2a
	ld	t3, 0(s0)
	bne	t3, t2, fail_p2a

	/* 2B: SC success -> immediately not-taken branch (bnez) */
	li	t2, 0x11110002
	lr.d	t3, (s0)
	sc.d	t0, t2, (s0)
	bnez	t0, fail_p2b
	ld	t3, 0(s0)
	bne	t3, t2, fail_p2b

	/* 2C: SC fail (no reservation) -> immediately taken branch (bnez) */
	li	t2, 0xDEAD0001
	sc.d	t0, t2, (s0)
	bnez	t0, 11f
	j	fail_p2c
11:
	li	t4, 1
	bne	t0, t4, fail_p2c
	ld	t3, 0(s0)
	li	t4, 0x11110002
	bne	t3, t4, fail_p2c

	/* 2D: SC fail -> immediately not-taken branch (beqz) */
	li	t2, 0xDEAD0002
	sc.d	t0, t2, (s0)
	beqz	t0, fail_p2d
	li	t4, 1
	bne	t0, t4, fail_p2d
	ld	t3, 0(s0)
	li	t4, 0x11110002
	bne	t3, t4, fail_p2d

	/* 2E: SC success -> immediate JAL & JALR */
	li	t2, 0x11110003
	lr.d	t3, (s0)
	sc.d	t0, t2, (s0)
	jal	ra, 12f
	j	fail_p2e
12:
	bnez	t0, fail_p2e
	/* ra must equal (address of jal + 4), and j fail_p2e is 4 bytes -> ra + 4 == 12b */
	addi	t5, ra, 4
	la	t4, 12b
	bne	t5, t4, fail_p2e
	ld	t3, 0(s0)
	bne	t3, t2, fail_p2e

	/* 2F: SC fail -> immediate JAL */
	li	t2, 0xDEAD0003
	sc.d	t0, t2, (s0)
	jal	ra, 13f
	j	fail_p2f
13:
	li	t4, 1
	bne	t0, t4, fail_p2f
	addi	t5, ra, 4
	la	t4, 13b
	bne	t5, t4, fail_p2f
	ld	t3, 0(s0)
	li	t4, 0x11110003
	bne	t3, t4, fail_p2f

	/* 2G: SC fail -> immediate JALR */
	la	t5, 14f
	li	t2, 0xDEAD0004
	sc.d	t0, t2, (s0)
	jalr	ra, t5, 0
	j	fail_p2g
14:
	li	t4, 1
	bne	t0, t4, fail_p2g
	addi	t5, ra, 4
	la	t4, 14b
	bne	t5, t4, fail_p2g

	/* 2H: SC success -> immediate ECALL (synchronous trap) */
	la	t4, ecall_seen
	sd	zero, 0(t4)
	li	t2, 0x11110004
	lr.d	t3, (s0)
	sc.d	t0, t2, (s0)
ecall_after_sc_ok:
	ecall
	bnez	t0, fail_p2h
	ld	t3, 0(s0)
	bne	t3, t2, fail_p2h
	ld	t3, 0(t4)
	li	t5, 1
	bne	t3, t5, fail_p2h

	/* 2I: SC fail -> immediate ECALL (synchronous trap) */
	sd	zero, 0(t4)
	li	t2, 0xDEAD0005
	sc.d	t0, t2, (s0)
ecall_after_sc_fail:
	ecall
	li	t5, 1
	bne	t0, t5, fail_p2i
	ld	t3, 0(s0)
	li	t5, 0x11110004
	bne	t3, t5, fail_p2i
	ld	t3, 0(t4)
	li	t5, 1
	bne	t3, t5, fail_p2i

	/* 2J: SC fail -> immediate sfence.vma (exercises flush_next_pc_i!) */
	li	t2, 0xDEAD0006
	sc.d	t0, t2, (s0)
	sfence.vma
	li	t5, 1
	bne	t0, t5, fail_p2j

	/* 2K: SC fail -> immediate flushing CSR write (mstatus) */
	li	t2, 0xDEAD0007
	li	t3, 0x80	/* MPIE bit only, MIE=0 */
	sc.d	t0, t2, (s0)
	csrs	mstatus, t3
	li	t5, 1
	bne	t0, t5, fail_p2k
	csrc	mstatus, t3

	/* 2L: SC success -> immediate flushing CSR write (mstatus, rs1 != x0) */
	li	t2, 0x11110005
	li	t6, 0
	lr.d	t3, (s0)
	sc.d	t0, t2, (s0)
	csrs	mstatus, t6
	bnez	t0, fail_p2l
	ld	t3, 0(s0)
	bne	t3, t2, fail_p2l

	/* Report Phase 2 pass */
	li	t6, DEV_REPORT
	li	t5, 0x2002
	sd	t5, 0(t6)

	/* =================================================================
	 * Phase 3: Same-cycle Timer IRQ swept across SC-fail & SC-success
	 *          + immediate branch / flushing CSR
	 * ================================================================= */
	li	t0, 0x80	/* MTIE */
	csrw	mie, t0
	li	s1, 1		/* delta = 1..IRQ_SWEEP_MAX */
	li	s2, IRQ_SWEEP_MAX
	li	s3, CLINT_MTIME
	li	s4, CLINT_MTIMECMP
	la	s5, irq_cnt
	sd	zero, 0(s5)

sweep_sc_fail_loop:
	/* Schedule MTIP at mtime + delta */
	ld	t0, 0(s3)
	add	t0, t0, s1
	sd	t0, 0(s4)
	/* Enable MIE right before SC-fail + branch + flushing CSR */
	li	t1, 0x8
	csrs	mstatus, t1
	li	t2, 0xDEAD0010
	sc.d	t0, t2, (s0)
	bnez	t0, 20f
	j	fail_p3_fail
20:
	li	t6, 0
	sfence.vma
	csrs	mstatus, t6
	/* Wait until IRQ fires */
21:
	ld	t3, 0(s5)
	blt	t3, s1, 21b
	/* Disable MIE */
	li	t1, 0x8
	csrc	mstatus, t1
	/* Verify SC did NOT corrupt memory and returned 1 */
	li	t4, 1
	bne	t0, t4, fail_p3_fail
	ld	t3, 0(s0)
	li	t4, 0x11110005
	bne	t3, t4, fail_p3_fail
	addi	s1, s1, 1
	ble	s1, s2, sweep_sc_fail_loop

	/* Sweep same-cycle IRQ across LR.D + SC.D (may succeed or fail if IRQ
	 * preempts between LR and SC; either way memory & rd must be consistent!) */
	sd	zero, 0(s5)
	li	s1, 1
sweep_sc_ok_loop:
	li	t4, 0x22220000
	add	t4, t4, s1
	sd	zero, 0(s0)
	ld	t0, 0(s3)
	add	t0, t0, s1
	sd	t0, 0(s4)
	li	t1, 0x8
	csrs	mstatus, t1
	lr.d	t3, (s0)
	sc.d	t0, t4, (s0)
	bnez	t0, 22f
	/* SC succeeded: memory MUST equal t4 */
	ld	t5, 0(s0)
	bne	t5, t4, fail_p3_ok
	j	23f
22:
	/* SC failed: rd MUST be 1 and memory MUST still be 0 */
	li	t5, 1
	bne	t0, t5, fail_p3_ok
	ld	t5, 0(s0)
	bnez	t5, fail_p3_ok
23:
	ld	t3, 0(s5)
	blt	t3, s1, 23b
	li	t1, 0x8
	csrc	mstatus, t1
	addi	s1, s1, 1
	ble	s1, s2, sweep_sc_ok_loop

	/* Report Phase 3 pass */
	li	t6, DEV_REPORT
	li	t5, 0x3003
	sd	t5, 0(t6)

	/* =================================================================
	 * Phase 4: Flush-PC corner cases:
	 *   4A. sfence.vma / fence.i / flushing CSR right after div & fdiv.d stall
	 *   4B. sfence.vma / fence.i / flushing CSR with adjacent Lane-1 loads/stores
	 *   4C. fence.i on the last 4 bytes of a 4 KiB page (0xFFC -> 0x1000)
	 *   4D. sfence.vma / fence.i / flushing CSR right before a Sv39 page fault
	 * ================================================================= */

	/* 4A: Right after integer DIV stall */
	li	t1, 1000003
	li	t2, 97
	div	t3, t1, t2
	sfence.vma
	li	t4, 10309
	bne	t3, t4, fail_p4a

	div	t3, t1, t2
	fence.i
	bne	t3, t4, fail_p4a

	li	t6, 0
	div	t3, t1, t2
	csrs	mstatus, t6
	bne	t3, t4, fail_p4a

	/* 4A (FP): Enable mstatus.FS = Initial (0x2000), test fdiv.d -> flush ops */
	li	t0, 0x2000
	csrs	mstatus, t0
	li	t1, 0x4024000000000000	/* 10.0 */
	li	t2, 0x4000000000000000	/*  2.0 */
	fmv.d.x	f0, t1
	fmv.d.x	f1, t2
	li	t4, 0x4014000000000000	/*  5.0 */

	fdiv.d	f2, f0, f1
	sfence.vma
	fmv.x.d	t3, f2
	bne	t3, t4, fail_p4a

	fdiv.d	f2, f0, f1
	fence.i
	fmv.x.d	t3, f2
	bne	t3, t4, fail_p4a

	li	t6, 0
	fdiv.d	f2, f0, f1
	csrs	mstatus, t6
	fmv.x.d	t3, f2
	bne	t3, t4, fail_p4a

	/* 4B: Same-cycle Lane 1 load/store paired with flush ops (8B aligned bundles) */
	li	t1, 0x55AA1234
	sd	t1, 0(s0)
	.balign 8
	addi	t2, zero, 7
	ld	t3, 0(s0)
	sfence.vma
	ld	t4, 0(s0)
	bne	t3, t1, fail_p4b
	bne	t4, t1, fail_p4b

	.balign 8
	addi	t2, zero, 8
	ld	t3, 0(s0)
	fence.i
	ld	t4, 0(s0)
	bne	t3, t1, fail_p4b
	bne	t4, t1, fail_p4b

	li	t6, 0
	.balign 8
	addi	t2, zero, 9
	ld	t3, 0(s0)
	csrs	mstatus, t6
	ld	t4, 0(s0)
	bne	t3, t1, fail_p4b
	bne	t4, t1, fail_p4b

	/* 4C: fence.i on the exact last 4 bytes of a 4 KiB page (offset 0xFFC) */
	li	t5, 0
	call	fencei_page_end
	li	t4, 0x5A
	bne	t5, t4, fail_p4c

	/* 4D: sfence.vma / fence.i / flushing CSR right before an Sv39 load page fault
	 *     Build a 1-level 1 GiB gigapage mapping for 0x80000000 (PA=0x80000000, RWX),
	 *     leave 0x40000000 unmapped, and enable MPRV=1, MPP=S (0x00020800) so loads
	 *     translate via Sv39 while staying in M-mode. */
	la	t0, sv39_l2
	li	t1, ((0x80000000 >> 12) << 10) | 0xDF	/* V|R|W|X|U|A|D gigapage */
	sd	t1, 16(t0)				/* VPN[2] = 2 -> VA 0x8000_0000 */
	srli	t1, t0, 12
	li	t2, 8
	slli	t2, t2, 60
	or	t1, t1, t2
	csrw	satp, t1
	sfence.vma

	/* Set SUM=1 (bit 18), MPRV=1 (bit 17), and MPP=S (bits 12:11 = 01) */
	li	t0, 0x1800
	csrc	mstatus, t0
	li	t0, 0x60800
	csrs	mstatus, t0

	li	s1, 0x40000000		/* unmapped VA -> Load Page Fault (cause 13) */
	la	t4, pf_seen

	sd	zero, 0(t4)
	sfence.vma
pf_after_sfence:
	ld	t0, 0(s1)
	ld	t3, 0(t4)
	li	t5, 1
	bne	t3, t5, fail_p4d

	sd	zero, 0(t4)
	fence.i
pf_after_fencei:
	ld	t0, 0(s1)
	ld	t3, 0(t4)
	li	t5, 1
	bne	t3, t5, fail_p4d

	sd	zero, 0(t4)
	li	t6, 0
	csrs	mstatus, t6
pf_after_csr:
	ld	t0, 0(s1)
	ld	t3, 0(t4)
	li	t5, 1
	bne	t3, t5, fail_p4d

	/* Clear MPRV and satp */
	li	t0, 0x20000
	csrc	mstatus, t0
	csrw	satp, zero
	sfence.vma

	/* Report Phase 4 pass */
	li	t6, DEV_REPORT
	li	t5, 0x4004
	sd	t5, 0(t6)

	/* All phases passed! */
	li	t6, DEV_REPORT
	li	t5, 0x600D
	sd	t5, 0(t6)
	li	t6, DEV_EXIT
	sd	zero, 0(t6)
	j	.

	/* =================================================================
	 * Hart 1 worker: LR/SC contention partner
	 * ================================================================= */
hart1_entry:
	la	t0, h1_go
1:
	ld	t1, 0(t0)
	beqz	t1, 1b

	la	s0, shared_cnt_d
	li	s1, CONTEND_D_N
2:
	lr.d	t0, (s0)
	addi	t0, t0, 1
	sc.d	t1, t0, (s0)
	bnez	t1, 2b
	addi	s1, s1, -1
	bnez	s1, 2b

	la	t0, h1_done_d
	li	t1, 1
	sd	t1, 0(t0)

	la	t0, h1_go_w
3:
	ld	t1, 0(t0)
	beqz	t1, 3b

	la	s0, shared_cnt_w
	li	s1, CONTEND_W_N
4:
	lr.w	t0, (s0)
	addi	t0, t0, 1
	sc.w	t1, t0, (s0)
	bnez	t1, 4b
	addi	s1, s1, -1
	bnez	s1, 4b

	la	t0, h1_done_w
	li	t1, 1
	sd	t1, 0(t0)
5:
	wfi
	j	5b

	/* =================================================================
	 * Trap Handler (M-mode): handles ECALL (cause 11) and MTIP (cause 7)
	 * ================================================================= */
	.balign 64
mtrap:
	csrw	mscratch, a0
	csrr	a0, mcause
	bltz	a0, mtrap_irq

	/* Synchronous exception: ECALL (cause 11) or Load Page Fault (cause 13) */
	li	a1, 11
	beq	a0, a1, mtrap_ecall
	li	a1, 13
	bne	a0, a1, fail_trap

	/* Load Page Fault (cause 13) in Phase 4D */
	csrr	a0, mepc
	la	a1, pf_after_sfence
	beq	a0, a1, 2f
	la	a1, pf_after_fencei
	beq	a0, a1, 2f
	la	a1, pf_after_csr
	bne	a0, a1, fail_trap
2:
	addi	a0, a0, 4
	csrw	mepc, a0
	la	a0, pf_seen
	li	a1, 1
	sd	a1, 0(a0)
	csrr	a0, mscratch
	mret

mtrap_ecall:
	csrr	a0, mepc
	la	a1, ecall_after_sc_ok
	beq	a0, a1, 1f
	la	a1, ecall_after_sc_fail
	bne	a0, a1, fail_trap
1:
	addi	a0, a0, 4
	csrw	mepc, a0
	la	a0, ecall_seen
	li	a1, 1
	sd	a1, 0(a0)
	csrr	a0, mscratch
	mret

mtrap_irq:
	/* Asynchronous interrupt: must be MTIP (0x8000000000000007) */
	slli	a1, a0, 1
	srli	a1, a1, 1
	li	a2, 7
	bne	a1, a2, fail_trap
	/* Clear MTIP by setting mtimecmp = -1 */
	li	a0, CLINT_MTIMECMP
	li	a1, -1
	sd	a1, 0(a0)
	/* Increment irq_cnt */
	la	a0, irq_cnt
	ld	a1, 0(a0)
	addi	a1, a1, 1
	sd	a1, 0(a0)
	csrr	a0, mscratch
	mret

	/* Failure exit codes */
fail_p1_d:    li a0, 0xE101; j fail_exit
fail_p1_w:    li a0, 0xE102; j fail_exit
fail_p2a:     li a0, 0xE201; j fail_exit
fail_p2b:     li a0, 0xE202; j fail_exit
fail_p2c:     li a0, 0xE203; j fail_exit
fail_p2d:     li a0, 0xE204; j fail_exit
fail_p2e:     li a0, 0xE205; j fail_exit
fail_p2f:     li a0, 0xE206; j fail_exit
fail_p2g:     li a0, 0xE207; j fail_exit
fail_p2h:     li a0, 0xE208; j fail_exit
fail_p2i:     li a0, 0xE209; j fail_exit
fail_p2j:     li a0, 0xE20A; j fail_exit
fail_p2k:     li a0, 0xE20B; j fail_exit
fail_p2l:     li a0, 0xE20C; j fail_exit
fail_p3_fail: li a0, 0xE301; j fail_exit
fail_p3_ok:   li a0, 0xE302; j fail_exit
fail_p4a:     li a0, 0xE401; j fail_exit
fail_p4b:     li a0, 0xE402; j fail_exit
fail_p4c:     li a0, 0xE403; j fail_exit
fail_p4d:     li a0, 0xE404; j fail_exit
fail_trap:    li a0, 0xE999; j fail_exit

fail_exit:
	li	t6, DEV_REPORT
	sd	a0, 0(t6)
	csrr	t5, mcause
	sd	t5, 0(t6)
	csrr	t5, mepc
	sd	t5, 0(t6)
	li	t6, DEV_EXIT
	sd	a0, 0(t6)
	j	.

	/* Place fence.i on the exact last 4 bytes of a 4 KiB page (offset 0xFFC) */
	.balign 4096
	.space 4092, 0
fencei_page_end:
	fence.i
	/* First 4 bytes of the next 4 KiB page (offset 0x000) */
	li	t5, 0x5A
	ret

	.section .data
	.balign 4096
sv39_l2:	.space 4096, 0
	.balign 64
shared_cnt_d:	.quad 0
	.balign 64
shared_cnt_w:	.word 0
	.balign 64
scratch_mem:	.quad 0
	.balign 64
h1_go:		.quad 0
h1_done_d:	.quad 0
h1_go_w:	.quad 0
h1_done_w:	.quad 0
ecall_seen:	.quad 0
pf_seen:	.quad 0
irq_cnt:	.quad 0
