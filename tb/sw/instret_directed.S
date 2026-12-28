/*
 * Directed test for reads of minstret and instret:
 *   N instructions after a read, the next read is exactly N + 1 higher (the first
 *   read counts itself), whatever the last instruction before the second read is
 *   and whichever slot the read is in.  A write followed by N instructions reads
 *   back the written value plus N.
 *
 * On a failure gp holds the number of the case, counted from 1.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80080000     /* DDR scratch buffer */
    li      s9, 0x800C0000      /* never touched before: load misses */
    li      t0, 0x2000
    csrs    mstatus, t0         /* FS = Initial */
    li      t0, 7
    sd      t0, 0(s10)
    li      t0, 2
    fcvt.d.l f1, t0
    li      t0, 3
    fcvt.d.l f2, t0
    li      s2, 91
    li      s3, 7
    li      gp, 0

/* The last instruction before the read, by name: one instruction each */
.macro LAST k
    .ifc \k,alu
    addi    t1, t1, 1
    .endif
    .ifc \k,mul
    mul     t1, s2, s3
    .endif
    .ifc \k,div
    div     t1, s2, s3
    .endif
    .ifc \k,ld
    ld      t1, 0(s10)
    .endif
    .ifc \k,ldmiss
    ld      t1, 0(s9)
    .endif
    .ifc \k,sd
    sd      t1, 8(s10)
    .endif
    .ifc \k,amo
    amoadd.d t1, s3, (s10)
    .endif
    .ifc \k,taken
    beq     x0, x0, 77f
77:
    .endif
    .ifc \k,ntaken
    bne     x0, x0, 77f
77:
    .endif
    .ifc \k,jal
    j       77f
77:
    .endif
    .ifc \k,fadd
    fadd.d  f3, f1, f2
    .endif
    .ifc \k,fdiv
    fdiv.d  f3, f1, f2
    .endif
    .ifc \k,fcvt
    fcvt.l.d t1, f1, rtz
    .endif
    .ifc \k,fld
    fld     f4, 0(s10)
    .endif
    .ifc \k,fsd
    fsd     f1, 16(s10)
    .endif
    .ifc \k,csr
    csrr    t1, mscratch
    .endif
    .ifc \k,fence
    fence
    .endif
.endm

.macro NOPS n
    .rept \n
    nop
    .endr
.endm

.macro CHECK want
    li      t0, \want
    beq     a7, t0, 78f
    j       fail
78:
    li      a7, 0
    li      a6, 0
.endm

/* a shifts the slot, b nops come before and c after the instruction under test */
.macro ONE csr, k, m, a, b, c
    addi    gp, gp, 1
    addi    s9, s9, 64
    .balign 8
    NOPS    \a
    csrr    a6, \csr
    NOPS    \b
    LAST    \k
    NOPS    \c
    csrr    a7, \csr
    sub     a7, a7, a6
    CHECK   (1 + \b + \m + \c)
.endm

/* The same after a write of the counter */
.macro WR k, m, a, b
    addi    gp, gp, 1
    addi    s9, s9, 64
    li      a6, 1000
    .balign 8
    NOPS    \a
    csrw    minstret, a6
    NOPS    \b
    LAST    \k
    csrr    a7, minstret
    CHECK   (1000 + \b + \m)
.endm

.macro KIND k, m
    .irp    a, 0, 1
    .irp    b, 0, 1, 2
    .irp    c, 0, 1, 2
    ONE     minstret, \k, \m, \a, \b, \c
    ONE     instret, \k, \m, \a, \b, \c
    .endr
    WR      \k, \m, \a, \b
    .endr
    .endr
.endm

    KIND    none, 0
    KIND    alu, 1
    KIND    mul, 1
    KIND    div, 1
    KIND    ld, 1
    KIND    ldmiss, 1
    KIND    sd, 1
    KIND    amo, 1
    KIND    taken, 1
    KIND    ntaken, 1
    KIND    jal, 1
    KIND    fadd, 1
    KIND    fdiv, 1
    KIND    fcvt, 1
    KIND    fld, 1
    KIND    fsd, 1
    KIND    csr, 1
    KIND    fence, 1

    sd      zero, 8(s11)
    j       park_hart1
fail:
    sd      gp, 8(s11)
park_hart1:
    wfi
    j       park_hart1
