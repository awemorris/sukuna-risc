OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS
{
	. = 0x80000000;
	.text : { *(.text.start) *(.text*) }
	. = ALIGN(4096);
	.data : { *(.data*) *(.rodata*) }
	. = ALIGN(4096);
	.bss : { *(.bss*) *(COMMON) }
}
