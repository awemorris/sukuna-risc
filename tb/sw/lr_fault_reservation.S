/*
 * lr_fault_reservation.S - an LR that takes an access fault must not leave a reservation.
 *
 * RISC-V Unprivileged ISA, "Zalrsc": an SC may succeed only if its address is in the
 * reservation set of a preceding LR of the same hart.  An LR that raises an exception
 * does not complete, so it registers no reservation, and an SC that follows it to the
 * same address must either fail (rd != 0) or raise an exception.
 *
 * 0x80F00000 is a cacheable address whose cache-line refill answers DECERR
 * (the fault window of tb_sukuna_audit.cpp).  The trap handler makes no memory
 * access, so that the handler itself does not clear a reservation.
 *
 * Exit status (0x10000108): 0 = pass, otherwise the number of the check that failed.
 */
	.section .text.start, "ax"
	.globl _start
_start:
	csrr	t0, mhartid
1:	bnez	t0, 1b
	la	t0, trap
	csrw	mtvec, t0
	li	s0, 0x80F00000		/* faulting line */
	la	s1, word		/* ordinary memory */
	li	s2, 0x1111
	li	s3, 0x2222

	/* 1: lr.d faults with cause 5, tval = address, and leaves rd alone */
	li	s11, 1
	li	s5, 0
	li	a0, 0xdead
	lr.d	a0, (s0)
	mv	s6, s5
	mv	s7, s8
	/* 2: the sc.d to the same address must not succeed */
	li	s5, 0
	li	a1, 0xdead
	sc.d	a1, s2, (s0)
	li	t0, 5
	bne	s6, t0, fail
	bne	s7, s0, fail
	li	t0, 0xdead
	bne	a0, t0, fail
	li	s11, 2
	beqz	a1, fail
	/* 3: nothing was put in a cache: the address still faults */
	li	s11, 3
	li	s5, 0
	ld	a2, 0(s0)
	li	t0, 5
	bne	s5, t0, fail

	/* 4: the same with .w */
	li	s11, 4
	li	a1, 0xdead
	lr.w	a0, (s0)
	sc.w	a1, s2, (s0)
	beqz	a1, fail

	/* 5: an SC to ordinary memory after an LR that faulted elsewhere */
	li	s11, 5
	sd	s3, 0(s1)
	lr.d	a0, (s0)
	sc.d	a1, s2, (s1)
	beqz	a1, fail
	ld	a2, 0(s1)
	bne	a2, s3, fail

	/* 6: LR, an LR that faults, SC: may fail; memory must agree with rd */
	li	s11, 6
	lr.d	a0, (s1)
	lr.d	a2, (s0)
	sc.d	a1, s2, (s1)
	ld	a2, 0(s1)
	mv	t0, s2
	beqz	a1, 1f
	mv	t0, s3
1:	bne	a2, t0, fail

	/* 7: an ordinary LR/SC still succeeds afterwards */
	li	s11, 7
	li	t1, 100
1:	addi	t1, t1, -1
	beqz	t1, fail
	lr.d	a0, (s1)
	sc.d	a1, s3, (s1)
	bnez	a1, 1b
	ld	a2, 0(s1)
	bne	a2, s3, fail

	li	s11, 0
fail:
	li	t0, 0x10000108
	sd	s11, 0(t0)
2:	j	2b

	.balign 4
trap:
	csrr	s5, mcause
	csrr	s8, mtval
	csrr	t6, mepc
	addi	t6, t6, 4
	csrw	mepc, t6
	mret

	.balign 64
word:	.dword	0
	.balign 64
