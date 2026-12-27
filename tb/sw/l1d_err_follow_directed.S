/*
 * Directed test: L1D refill bus error (cached DECERR) immediately followed by
 * (1) cached load, (2) cached store, (3) AMO, and (4) uncached load.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO */
    li      s10, 0x80060000     /* cached scratch DRAM */
    li      s9,  0x80F00000     /* cached DECERR window */
    li      s8,  0x10000000     /* uncached MMIO address */

    lla     t0, trap_handler
    csrw    mtvec, t0

    li      s2, 0xBEEF2222
    sd      s2, 0x00(s10)
    li      s3, 0xCAFE1111
    sd      s3, 0x80(s10)
    fence   rw, rw

    li      s6, 0               /* pass counter */
    li      s5, 0               /* trap counter */

    /* Case 1: L1D refill error followed by 2 back-to-back cached loads */
    lla     s4, ret_case1
    li      t2, 0x12345678
    li      t4, 0x87654321
    ld      t1, 0x00(s9)        /* cached DECERR refill error */
    ld      t2, 0x00(s10)       /* younger cached load 1 */
    ld      t4, 0x08(s10)       /* younger cached load 2 */
ret_case1:
    li      t0, 1
    bne     s5, t0, fail
    li      t0, 5               /* EXC_LOAD_ACCESS_FAULT */
    bne     s7, t0, fail
    li      t0, 0x12345678
    bne     t2, t0, fail
    li      t0, 0x87654321
    bne     t4, t0, fail
    addi    s6, s6, 1

    /* Case 2: L1D refill error followed by 2 back-to-back cached stores */
    lla     s4, ret_case2
    ld      t1, 0x40(s9)        /* cached DECERR refill error */
    sd      zero, 0x80(s10)     /* younger cached store 1 */
    sd      zero, 0x88(s10)     /* younger cached store 2 */
ret_case2:
    li      t0, 2
    bne     s5, t0, fail
    li      t0, 5
    bne     s7, t0, fail
    ld      t2, 0x80(s10)
    bne     t2, s3, fail
    addi    s6, s6, 1

    /* Case 3: L1D refill error followed by AMO */
    lla     s4, ret_case3
    li      t3, 1
    ld      t1, 0x80(s9)        /* cached DECERR refill error */
    amoadd.d t2, t3, (s10)      /* younger AMO */
ret_case3:
    li      t0, 3
    bne     s5, t0, fail
    li      t0, 5
    bne     s7, t0, fail
    ld      t2, 0x00(s10)
    bne     t2, s2, fail
    addi    s6, s6, 1

    /* Case 4: L1D refill error followed by uncached load */
    lla     s4, ret_case4
    li      t2, 0x55667788
    ld      t1, 0xC0(s9)        /* cached DECERR refill error */
    ld      t2, 0x00(s8)        /* younger uncached load */
ret_case4:
    li      t0, 4
    bne     s5, t0, fail
    li      t0, 5
    bne     s7, t0, fail
    li      t0, 0x55667788
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* All 4 cases passed */
    li      t0, 4
    bne     s6, t0, fail
    sd      s6, 0(s11)
    sd      zero, 8(s11)
1:  wfi
    j       1b

trap_handler:
    addi    s5, s5, 1
    csrr    s7, mcause
    csrw    mepc, s4
    mret

fail:
    li      t0, 0xDEAD0000
    or      t0, t0, s6
    sd      t0, 0(s11)
    li      t0, 2
    sd      t0, 8(s11)
2:  wfi
    j       2b

park_hart1:
    wfi
    j       park_hart1
