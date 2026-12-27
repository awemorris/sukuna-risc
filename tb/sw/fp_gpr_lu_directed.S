/*
 * Directed test: integer load -> FP consumer reading GPR rs1
 * (FMV.W.X, FMV.D.X, FCVT.S.W, FCVT.D.L, FSW base, FSD base)
 * across slot 0 (PC[2]==0) and slot 1 (PC[2]==4) and distances 0..5.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100
    li      s10, 0x80060000

    /* Enable FP (mstatus.FS = 01 Initial) */
    li      t0, (1 << 13)
    csrs    mstatus, t0
    csrw    fcsr, zero

    /* Seed data values in memory */
    li      t0, 0x3F800000          /* +1.0f */
    sw      t0, 0x000(s10)
    li      t0, 0x4008000000000000  /* +3.0d */
    sd      t0, 0x008(s10)
    li      t0, 42                  /* int 42 */
    sw      t0, 0x010(s10)
    li      t0, -17                 /* int -17 */
    sd      t0, 0x018(s10)
    addi    t0, s10, 0x100          /* FSW target addr */
    sd      t0, 0x020(s10)
    addi    t0, s10, 0x108          /* FSD target addr */
    sd      t0, 0x028(s10)

    /* Seed f10 = +1.5f, f11 = +2.5d for FSW/FSD */
    li      t0, 0x3FC00000
    fmv.w.x f10, t0
    li      t0, 0x4004000000000000
    fmv.d.x f11, t0

    /* Expected bit patterns in s2..s7 */
    li      s2, 0x3F800000          /* fmv.w.x -> fmv.x.w */
    li      s3, 0x4008000000000000  /* fmv.d.x -> fmv.x.d */
    li      s4, 0x42280000          /* fcvt.s.w(42) = 42.0f */
    li      s5, 0xC031000000000000  /* fcvt.d.l(-17) = -17.0d */
    li      s6, 0x3FC00000          /* fsw stored word */
    li      s7, 0x4004000000000000  /* fsd stored dword */

    li      s8, 0                   /* pass counter */

.macro PAD_N n
    .rept \n
    addi    x0, x0, 0
    .endr
.endm

.macro RUN_DIST_TESTS slot_pad, dist
    /* 1. lw -> fmv.w.x */
    li      t1, 0xDEAD0001
    .balign 8
    .if \slot_pad
    addi    x0, x0, 0
    .endif
    lw      t1, 0x000(s10)
    PAD_N   \dist
    fmv.w.x f1, t1
    fmv.x.w t2, f1
    bne     t2, s2, fail
    addi    s8, s8, 1

    /* 2. ld -> fmv.d.x */
    li      t1, 0xDEAD0002
    .balign 8
    .if \slot_pad
    addi    x0, x0, 0
    .endif
    ld      t1, 0x008(s10)
    PAD_N   \dist
    fmv.d.x f2, t1
    fmv.x.d t2, f2
    bne     t2, s3, fail
    addi    s8, s8, 1

    /* 3. lw -> fcvt.s.w */
    li      t1, 0xDEAD0003
    .balign 8
    .if \slot_pad
    addi    x0, x0, 0
    .endif
    lw      t1, 0x010(s10)
    PAD_N   \dist
    fcvt.s.w f3, t1
    fmv.x.w t2, f3
    bne     t2, s4, fail
    addi    s8, s8, 1

    /* 4. ld -> fcvt.d.l */
    li      t1, 0xDEAD0004
    .balign 8
    .if \slot_pad
    addi    x0, x0, 0
    .endif
    ld      t1, 0x018(s10)
    PAD_N   \dist
    fcvt.d.l f4, t1
    fmv.x.d t2, f4
    bne     t2, s5, fail
    addi    s8, s8, 1

    /* 5. ld -> fsw (base addr rs1) */
    sw      zero, 0x100(s10)
    li      t1, 0xDEAD0005
    .balign 8
    .if \slot_pad
    addi    x0, x0, 0
    .endif
    ld      t1, 0x020(s10)
    PAD_N   \dist
    fsw     f10, 0(t1)
    lw      t2, 0x100(s10)
    bne     t2, s6, fail
    addi    s8, s8, 1

    /* 6. ld -> fsd (base addr rs1) */
    sd      zero, 0x108(s10)
    li      t1, 0xDEAD0006
    .balign 8
    .if \slot_pad
    addi    x0, x0, 0
    .endif
    ld      t1, 0x028(s10)
    PAD_N   \dist
    fsd     f11, 0(t1)
    ld      t2, 0x108(s10)
    bne     t2, s7, fail
    addi    s8, s8, 1
.endm

    /* Slot 0 and slot 1 across distances 0..5 (72 checks) */
    RUN_DIST_TESTS 0, 0
    RUN_DIST_TESTS 1, 0
    RUN_DIST_TESTS 0, 1
    RUN_DIST_TESTS 1, 1
    RUN_DIST_TESTS 0, 2
    RUN_DIST_TESTS 1, 2
    RUN_DIST_TESTS 0, 3
    RUN_DIST_TESTS 1, 3
    RUN_DIST_TESTS 0, 4
    RUN_DIST_TESTS 1, 4
    RUN_DIST_TESTS 0, 5
    RUN_DIST_TESTS 1, 5

    /* Cold L1D miss variant (12 checks) */
    li      t5, 0x80080000
    li      t6, 32
    li      a5, 4096
evict_loop:
    ld      a1, 0(t5)
    add     t5, t5, a5
    addi    t6, t6, -1
    bnez    t6, evict_loop
    fence   rw, rw

    RUN_DIST_TESTS 0, 0
    RUN_DIST_TESTS 1, 0

    /* Expected total = 84 checks */
    li      t0, 84
    bne     s8, t0, fail

    sd      s8, 0(s11)
    li      t0, 1
    sd      t0, 8(s11)
1:  wfi
    j       1b

fail:
    li      t0, 0xDEAD0000
    or      t0, t0, s8
    sd      t0, 0(s11)
    li      t0, 2
    sd      t0, 8(s11)
2:  wfi
    j       2b

park_hart1:
    wfi
    j       park_hart1
