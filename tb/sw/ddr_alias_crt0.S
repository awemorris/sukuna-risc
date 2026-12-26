/*
 * Moonphaser SoC v1 — DDR Uncached Alias Test Startup (2 Harts)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

	.section .text.start, "ax"
	.globl _start
	.globl trap_vector
	.globl g_trap_taken
	.globl g_trap_mcause
	.globl g_trap_mepc
	.globl g_trap_mtval
	.globl g_trap_resume

_start:
	/* Enable FP (mstatus.FS = Initial) */
	li	t0, 0x2000
	csrs	mstatus, t0

	/* Install trap handler */
	la	t0, trap_vector
	csrw	mtvec, t0

	/* Split Hart 0 and Hart 1 */
	csrr	t0, mhartid
	bnez	t0, hart1_entry

	/* Hart 0: clear BSS then call hart0_main */
	la	sp, stack_hart0_top
	la	t0, __bss_start
	la	t1, __bss_end
1:
	bgeu	t0, t1, 2f
	sd	zero, 0(t0)
	addi	t0, t0, 8
	j	1b
2:
	call	hart0_main
3:
	j	3b

hart1_entry:
	la	sp, stack_hart1_top
	call	hart1_main
4:
	j	4b

	.balign 256
trap_vector:
	/* Save t0, t1 to mscratch/sscratch or stack? Use dedicated globals on Hart 0 */
	la	t0, g_trap_taken
	li	t1, 1
	sd	t1, 0(t0)

	csrr	t1, mcause
	la	t0, g_trap_mcause
	sd	t1, 0(t0)

	csrr	t1, mepc
	la	t0, g_trap_mepc
	sd	t1, 0(t0)

	csrr	t1, mtval
	la	t0, g_trap_mtval
	sd	t1, 0(t0)

	/* Return to M-mode with MIE=0 at g_trap_resume */
	li	t0, 0x80
	csrc	mstatus, t0
	li	t0, 0x1800
	csrs	mstatus, t0
	la	t0, g_trap_resume
	ld	t1, 0(t0)
	csrw	mepc, t1
	mret

	.section .data
	.balign 64
g_trap_taken:  .quad 0
g_trap_mcause: .quad 0
g_trap_mepc:   .quad 0
g_trap_mtval:  .quad 0
g_trap_resume: .quad 0
