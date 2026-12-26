OUTPUT_ARCH(riscv)
ENTRY(_start)

SECTIONS {
	. = 0x80000000;
	.text : {
		*(.text.start)
		*(.text*)
	}
	.rodata : ALIGN(64) {
		*(.rodata*)
	}
	.data : ALIGN(64) {
		*(.data*)
	}
	.bss : ALIGN(64) {
		__bss_start = .;
		*(.bss*)
		*(COMMON)
		__bss_end = .;
	}
	. = ALIGN(64);
	stack_hart0_bottom = .;
	. += 0x4000;
	stack_hart0_top = .;
	stack_hart1_bottom = .;
	. += 0x4000;
	stack_hart1_top = .;
}
