/* SPDX-License-Identifier: Zlib */
/* Copyright (C) 2026 Awe Morris */

OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS
{
	. = 0x80000000;
	.text : { *(.text.start) *(.text*) }
	. = ALIGN(4096);
	.data : { *(.data*) *(.sdata*) *(.rodata*) *(.srodata*) *(.got*) }
	. = ALIGN(4096);
	.bss : { *(.sbss*) *(.bss*) *(COMMON) }
	/DISCARD/ : { *(.note*) *(.eh_frame*) *(.comment*) }
}
