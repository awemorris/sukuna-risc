/*
 * Moonphaser SoC v1 — Board Top-Level (moonphaser_xcku5p_top) DDR-Alias Check
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#define SYSREGS_BASE  0x10010000
#define SYS_SCRATCH0  0x28
#define SYS_SCRATCH1  0x2C
#define SYS_CAPS      0x40

	.section .text.start, "ax"
	.globl _start

_start:
	csrr	t0, mhartid
	bnez	t0, park

	la	t0, trap_handler
	csrw	mtvec, t0

	li	s0, SYSREGS_BASE

	/* 1. Verify CAPS == 0x13 */
	lw	t0, SYS_CAPS(s0)
	li	t1, 0x13
	bne	t0, t1, fail_caps

	/* 2. Write & read uncached DDR alias 0x8_4000_1000 -> verify DDR 0x8000_1000 */
	li	s1, 0x840001000
	li	t2, 0x1122334455667788
	sd	t2, 0(s1)
	fence	iorw, iorw
	ld	t3, 0(s1)
	bne	t3, t2, fail_alias_rd
	li	s2, 0x80001000
	ld	t3, 0(s2)
	bne	t3, t2, fail_alias_ddr

	/* 3. High-address truncation check: 0x10_8000_1000 MUST access-fault (load=5, store=7) */
	li	s3, 0x1080001000

	li	s8, 0
	li	s9, -1
	li	s10, -1
	la	s11, after_hi_ld
	ld	t0, 0(s3)
after_hi_ld:
	beqz	s8, fail_hi_ld
	li	t1, 5
	bne	s9, t1, fail_hi_ld
	bne	s10, s3, fail_hi_ld

	li	s8, 0
	li	s9, -1
	li	s10, -1
	la	s11, after_hi_sd
	sd	t2, 0(s3)
after_hi_sd:
	beqz	s8, fail_hi_sd
	li	t1, 7
	bne	s9, t1, fail_hi_sd
	bne	s10, s3, fail_hi_sd

	/* PASS */
	li	t0, 0x600D0001
	sw	t0, SYS_SCRATCH0(s0)
park:
	j	park

fail_caps:
	sw	t0, SYS_SCRATCH1(s0)
	li	t0, 0xBAD00001
	sw	t0, SYS_SCRATCH0(s0)
	j	park

fail_alias_rd:
	li	t0, 0xBAD00002
	sw	t0, SYS_SCRATCH0(s0)
	j	park

fail_alias_ddr:
	li	t0, 0xBAD00003
	sw	t0, SYS_SCRATCH0(s0)
	j	park

fail_hi_ld:
	sw	s9, SYS_SCRATCH1(s0)
	li	t0, 0xBAD00004
	sw	t0, SYS_SCRATCH0(s0)
	j	park

fail_hi_sd:
	sw	s9, SYS_SCRATCH1(s0)
	li	t0, 0xBAD00005
	sw	t0, SYS_SCRATCH0(s0)
	j	park

	.balign 64
trap_handler:
	li	s8, 1
	csrr	s9, mcause
	csrr	s10, mtval
	csrw	mepc, s11
	mret
