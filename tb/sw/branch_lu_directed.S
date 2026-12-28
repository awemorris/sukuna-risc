/*
 * Directed test for a branch in an odd word with an older load and a younger
 * user of the loaded value in the next word pair:
 *   1. The user gets the loaded value when the branch is not taken, and has no
 *      effect when it is taken; load hits and misses, 0..3 instructions between
 *      the load and the branch, integer and FP users
 *   2. A taken branch takes as long as in front of an instruction that does not
 *      use the loaded value
 *
 * On a failure the exit code is the part.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park

    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80080000     /* one line for the hits */
    li      s9,  0x800C0000     /* a new line for every miss */
    li      t0, 0x2000
    csrs    mstatus, t0         /* FS = Initial */
    li      s2, 1000
    li      s1, 1

/* The value loaded is s2; a2 becomes s2 + 1 only when the branch falls through */
.macro CASE n, taken, miss, fp
    addi    s2, s2, 1
    .if     \miss
    addi    s9, s9, 64
    mv      s3, s9
    .else
    mv      s3, s10
    .endif
    sd      s2, 0(s3)
    .if     \miss
    cbo.flush (s3)              /* out of the L1 cache */
    .endif
    fence
    li      a1, 0
    li      a2, 7
    fmv.d.x f10, zero
    fmv.d.x f11, zero
    .balign 8
    .if     (\n & 1) == 1       /* the branch goes to the odd word */
    nop
    .endif
    .if     \fp
    fld     f10, 0(s3)
    .else
    ld      a1, 0(s3)
    .endif
    .rept   \n
    addi    t1, t1, 1
    .endr
    .if     \taken
    beq     x0, x0, 77f
    .else
    bne     x0, x0, 77f
    .endif
    .if     \fp
    fsgnj.d f11, f10, f10
    nop
77:
    fmv.x.d a2, f11
    .if     \taken
    li      t0, 0
    .else
    mv      t0, s2
    .endif
    .else
    addi    a2, a1, 1
    nop
77:
    .if     \taken
    li      t0, 7
    .else
    addi    t0, s2, 1
    .endif
    .endif
    beq     a2, t0, 78f
    j       fail
78:
.endm

    .irp    taken, 0, 1
    .irp    miss, 0, 1
    .irp    fp, 0, 1
    .irp    n, 0, 1, 2, 3
    CASE    \n, \taken, \miss, \fp
    .endr
    .endr
    .endr
    .endr

/* 100 rounds of a load, a taken branch and an instruction behind it */
.macro ROUNDS out, src
    li      s4, 2               /* the first run fills the caches */
79:
    li      s3, 100
    csrr    s5, mcycle
    j       80f
    .balign 64
80:
    ld      a1, 0(s10)
    beq     x0, x0, 81f
    addi    a2, \src, 1
    nop
81:
    addi    s3, s3, -1
    bnez    s3, 80b
    csrr    s6, mcycle
    sub     \out, s6, s5
    addi    s4, s4, -1
    bnez    s4, 79b
.endm

    li      s1, 2
    ROUNDS  s7, a1
    ROUNDS  t6, a3
    addi    t6, t6, 40
    bltu    t6, s7, fail
    sd      zero, 8(s11)
    j       park

fail:
    sd      s1, 8(s11)
park:
    wfi
    j       park
