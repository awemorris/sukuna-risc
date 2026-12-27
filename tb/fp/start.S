/* SPDX-License-Identifier: Zlib */
/* Copyright (C) 2026 Awe Morris */

/*
 * Bare-metal start for the FP checks: main(hart) on both harts in M-mode, with
 * a timer interrupt every IRQ_PERIOD ticks whose handler uses the FPU.  A hart
 * that took fewer than IRQ_MIN interrupts makes the run fail.
 */

#ifndef IRQ_PERIOD
#define IRQ_PERIOD 700
#endif

#ifndef IRQ_MIN
#define IRQ_MIN 20
#endif

	.section .text.start,"ax"
	.globl _start
_start:
	li	t0,0x2000		/* mstatus.FS = initial */
	csrs	mstatus,t0
	csrw	fcsr,zero
	csrr	s0,mhartid
	li	sp,0x80700000
	slli	t0,s0,20
	add	sp,sp,t0
	lla	t0,trap
	csrw	mtvec,t0
	li	s1,0x02004000		/* mtimecmp of this hart */
	slli	t0,s0,3
	add	s1,s1,t0
	csrw	mscratch,s1
	li	t0,0x0200bff8		/* mtime */
	ld	t1,0(t0)
	li	t2,IRQ_PERIOD
	add	t1,t1,t2
	sd	t1,0(s1)
	li	t0,0x80
	csrw	mie,t0
	csrsi	mstatus,8
	mv	a0,s0
	call	main
	csrci	mstatus,8
	bnez	s0,2f
	lla	t1,ticks
	li	t2,IRQ_MIN
	ld	t0,0(t1)
	sltu	t0,t0,t2
	ld	t1,8(t1)
	sltu	t1,t1,t2
	or	t0,t0,t1		/* 1: too few interrupts */
	li	t1,0x10000108
	sd	t0,0(t1)
2:	wfi
	j	2b

	.align	3
trap:
	addi	sp,sp,-80
	sd	t0,0(sp)
	sd	t1,8(sp)
	sd	t2,16(sp)
	csrr	t0,mcause
	bgez	t0,bad
	fsd	ft0,24(sp)
	fsd	ft1,32(sp)
	fsd	ft2,40(sp)
	fsd	fs3,48(sp)
	frcsr	t0
	sd	t0,56(sp)

	/* 25446000000 / 3 through the FPU, against the integer division. */
	li	t0,25446000000
	li	t1,3
	fcvt.d.lu ft0,t0
	fcvt.d.w ft1,t1
	fdiv.d	ft2,ft0,ft1,rne
	fmadd.d	fs3,ft2,ft1,ft0,rne
	fcvt.lu.d t2,fs3,rtz
	divu	t1,t0,t1
	slli	t0,t0,1
	bne	t0,t2,bad
	fcvt.lu.d t2,ft2,rtz
	bne	t1,t2,bad

	ld	t0,56(sp)
	fscsr	t0
	fld	ft0,24(sp)
	fld	ft1,32(sp)
	fld	ft2,40(sp)
	fld	fs3,48(sp)
	li	t0,0x0200bff8
	ld	t1,0(t0)
	li	t2,IRQ_PERIOD
	add	t1,t1,t2
	csrr	t0,mscratch
	sd	t1,0(t0)
	csrr	t1,mhartid
	slli	t1,t1,3
	lla	t0,ticks
	add	t0,t0,t1
	ld	t1,0(t0)
	addi	t1,t1,1
	sd	t1,0(t0)
	ld	t0,0(sp)
	ld	t1,8(sp)
	ld	t2,16(sp)
	addi	sp,sp,80
	mret

bad:	csrr	t0,mcause
	csrr	t1,mepc
	li	t2,0x10000100
	sd	t0,0(t2)
	sd	t1,0(t2)
	li	t0,2
	sd	t0,8(t2)
1:	j	1b

	.bss
	.align	3
ticks:	.space	16		/* interrupts of each hart */
