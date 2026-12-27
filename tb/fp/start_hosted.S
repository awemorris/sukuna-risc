/* SPDX-License-Identifier: Zlib */
/* Copyright (C) 2026 Awe Morris */

/* Start of the FP checks as a Linux program for qemu. */

	.globl _start
_start:
	andi	sp,sp,-16
	li	a0,0
	call	main
	li	a7,93
	li	a0,0
	ecall
