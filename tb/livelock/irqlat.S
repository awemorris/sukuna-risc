/*
 * Interrupts of hart 0 while hart 1 stores without a pause.  The testbench
 * (+irqlat) measures from the request of the CLINT to the trap and to the end
 * of the request in the handler.
 *
 * -DSW=0    timer interrupts, 2000..4047 cycles after the handler
 * -DSW=1    software interrupts, raised by hart 1 after each pass of its loop
 * -DCOLD=1  every interrupt goes to a copy of the handler that is not in the L1I
 * -DCSR=1   the interrupted loop has a CSR instruction
 * -DA=<n>   hart 1: 0 no stores, 1 memset of 4 KiB, 2 memset of 64 KiB,
 *           3 two stores again and again
 */

#define FLAG    0x80108000
#define NI      40
#define STRIDE  512

.section .text
.globl _start
_start:
    csrr a0, mhartid
    li   s2, FLAG
    li   s3, 0x80200000
    li   s8, 0x02000000            /* msip of hart 0 */
    li   s11, 0x10000100           /* report and end */
    li   t0, 1
    bnez a0, aggressor

    li   sp, 0x8010f000
    li   s10, 0x02004000           /* mtimecmp of hart 0 */
    li   s9, 0x0200bff8            /* mtime */
    li   s6, 0                     /* interrupts taken */
    li   s7, 12345                 /* interval generator */
    lla  t1, handlers
    csrw mtvec, t1
    li   t1, 0x88                  /* MTIE, MSIE */
    csrw mie, t1

    /* one interrupt while hart 1 waits: warms the loop and the first handler */
#if SW
    sw   t0, 0(s8)
#else
    ld   t1, 0(s9)
    addi t1, t1, 200
    sd   t1, 0(s10)
#endif
    li   s5, 1
    csrsi mstatus, 8
    j    loop

go:
    csrci mstatus, 8
#if SW
    sw   zero, 0(s8)
#endif
    li   t1, -1
    sd   t1, 0(s10)
    li   s5, NI + 1
    sd   t0, 0(s2)                 /* release hart 1 */
    li   t1, 300
1:  addi t1, t1, -1
    bnez t1, 1b
    sd   zero, 0(s11)              /* start of the measurement */
#if !SW
    ld   t1, 0(s9)
    addi t1, t1, 500
    sd   t1, 0(s10)
#endif
    csrsi mstatus, 8
    j    loop

    .balign 64
loop:
    ld   a1, 0(sp)
    addi a2, a2, 3
    xor  a3, a3, a2
    sd   a3, 8(sp)
    addi a4, a4, 5
    add  a5, a4, a3
#if CSR
    csrr a6, mscratch
#endif
    ld   a1, 16(sp)
    addi a2, a2, 7
    xor  a3, a3, a2
    addi a4, a4, 1
    blt  s6, s5, loop
    li   t1, 1
    beq  s5, t1, go
    sd   zero, 8(s11)
2:  j    2b

    .macro HANDLER
    addi sp, sp, -256
    .irp r,5,6,7,10,11,12,13,14,15,16,17,28,29,30,31
    sd   x\r, \r*8(sp)
    .endr
    csrr t0, mcause
    csrr t1, mepc
    csrr t2, mstatus
    sd   t1, 0(sp)
    sd   t2, 16(sp)
#if SW
    sw   zero, 0(s8)
#else
    li   a0, 1103515245
    mul  s7, s7, a0
    addi s7, s7, 1234
    srli a1, s7, 16
    andi a1, a1, 2047
    li   a2, 2000
    add  a1, a1, a2
    ld   a0, 0(s9)
    add  a1, a1, a0
    sd   a1, 0(s10)
    ld   a1, 0(s10)
#endif
    addi s6, s6, 1
#if COLD
    csrr t0, mtvec
    addi t0, t0, STRIDE
    csrw mtvec, t0
#endif
    ld   t1, 0(sp)
    ld   t2, 16(sp)
    csrw mepc, t1
    csrw mstatus, t2
    .irp r,5,6,7,10,11,12,13,14,15,16,17,28,29,30,31
    ld   x\r, \r*8(sp)
    .endr
    addi sp, sp, 256
    mret
    .endm

    /* COLD: the warm up takes the first copy, each interrupt then the next */
    .balign STRIDE
handlers:
    .rept NI + 2
    HANDLER
    .balign STRIDE
    .endr

    .balign 64
aggressor:
    ld   t1, 0(s2)
    beqz t1, aggressor
    li   t1, 2000
1:  addi t1, t1, -1
    bnez t1, 1b
#if A == 0
2:  li   t1, 2500
3:  addi t1, t1, -1
    bnez t1, 3b
#elif A == 1 || A == 2
    .balign 64
2:  mv   t1, s3
#if A == 1
    li   t2, 0x1000
#else
    li   t2, 0x10000
#endif
    add  t2, t1, t2
3:  sd   zero, 0(t1)
    sd   zero, 8(t1)
    sd   zero, 16(t1)
    sd   zero, 24(t1)
    sd   zero, 32(t1)
    sd   zero, 40(t1)
    sd   zero, 48(t1)
    sd   zero, 56(t1)
    addi t1, t1, 64
    slli t3, t1, 52                /* every 4 KiB */
    bnez t3, 4f
#if SW
    sw   t0, 0(s8)
#endif
4:  bltu t1, t2, 3b
    j    2b
#elif A == 3
    .balign 64
2:  .rept 256
    sd   t0, 0(s3)
    sd   t0, 0(s3)
    .endr
#endif
#if SW && (A == 0 || A == 3)
    sw   t0, 0(s8)
#endif
#if A == 0 || A == 3
    j    2b
#endif
