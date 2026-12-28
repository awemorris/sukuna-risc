/*
 * Directed test: FP operations that younger instructions overtake.
 *
 * Every case runs a short sequence twice back to back (so the second pass is
 * fetched from a warm cache) and then once more with a fflags read after each
 * FP instruction, which holds the sequence until the FPU is idle. The FP
 * registers, fflags and a few integer results of the two runs must be equal.
 *
 * Groups:
 *   1. read after write (rs1/rs2/rs3/FSD/FMV.X/FEQ) at many spacings
 *   2. write after write to the same FP register
 *   3. operand arriving while EX waits for a load
 *   4. FP register write port collisions with FP loads (L1D hit, uncached,
 *      DTLB miss, L1D miss)
 *   5. traps: a younger FP operation after a faulting load is dropped, an older
 *      one before a trap completes
 *   6. fflags/frm/fcsr/mstatus.FS/minstret right after FP instructions
 *   7. software interrupts during an FP stream
 *   8. DTLB miss replay of an FP load while the FPU writes (port rule)
 *   9. an uncached FP load whose response meets an FPU write
 *
 * With TWO_HART both harts run the list at once, sharing the FPU, and hart 0
 * then measures that short operations are not starved by an FP stream.
 */

/* Data and page tables lie above the code */
.equ BUF_A,   0x800C0000
.equ DATA,    0x800C1000      /* FP constants, within one 4 KiB page */
.equ BUF_A1,  0x800C2000      /* hart 1 */
.equ DONE1,   0x800C3000      /* +0: hart 1 is done, +8: stop, +16: start */
.equ EVICT,   0x800D0000
.equ PT_ROOT, 0x800E0000
.equ DECERR,  0x80F00000
.equ UNMAPPED, 0x80100000
.equ CLINT_MSIP, 0x02000000
.equ CLINT_MTIMECMP, 0x02004000

.section .text.start
.globl _start
_start:
    li      s11, 0x10000100
    li      s3, DATA
    li      s7, DECERR
    li      s4, 0               /* case number */
    li      s9, 0
    lla     t0, trap_handler
    csrw    mtvec, t0
    li      t0, (1 << 13)
    csrs    mstatus, t0
    csrw    fcsr, zero
    csrr    a0, mhartid
    bnez    a0, hart1
    li      s10, BUF_A
    li      s6, CLINT_MTIMECMP  /* uncached FP source and store base */
    li      s8, CLINT_MSIP

    /* Constants */
    lla     t0, const_table
    mv      t1, s3
    li      t2, 16
1:  ld      t3, 0(t0)
    sd      t3, 0(t1)
    addi    t0, t0, 8
    addi    t1, t1, 8
    addi    t2, t2, -1
    bnez    t2, 1b

    /* Identity Sv39 map of 0x80000000..0x800FFFFF, the next megabyte invalid */
    li      t0, PT_ROOT
    li      t1, ((PT_ROOT + 0x1000) >> 12) << 10 | 0x01
    sd      t1, 16(t0)
    li      t0, PT_ROOT + 0x1000
    li      t1, ((PT_ROOT + 0x2000) >> 12) << 10 | 0x01
    sd      t1, 0(t0)
    li      t0, PT_ROOT + 0x2000
    li      t1, 0
    li      t2, 256
2:  li      t3, 0x80000
    add     t3, t3, t1
    slli    t3, t3, 10
    ori     t3, t3, 0xCF          /* D A X W R V */
    slli    t4, t1, 3
    add     t4, t0, t4
    sd      t3, 0(t4)
    addi    t1, t1, 1
    blt     t1, t2, 2b
    li      t0, PT_ROOT + 0x2800
    li      t1, 256
3:  sd      zero, 0(t0)
    addi    t0, t0, 8
    addi    t1, t1, -1
    bnez    t1, 3b
    fence   rw, rw
    li      t0, (8 << 60) | (PT_ROOT >> 12)
    csrw    satp, t0
    sfence.vma
#ifdef TWO_HART
    li      t0, DONE1
    sd      zero, 0(t0)
    sd      zero, 8(t0)
    fence   rw, rw
    li      t1, 1
    sd      t1, 16(t0)          /* hart 1 may start */
#endif
    j       cases
hart1:
#ifdef TWO_HART
    li      s10, BUF_A1
    li      s6, CLINT_MTIMECMP + 8
    li      s8, CLINT_MSIP + 4
    li      t0, DONE1
1:  ld      t1, 16(t0)
    beqz    t1, 1b
    li      t0, (8 << 60) | (PT_ROOT >> 12)
    csrw    satp, t0
    sfence.vma
#else
    j       park_hart1
#endif

/* ------------------------------------------------------------------ helpers */
.macro SY s
    .if \s
    frflags t6
    .endif
.endm

/* Data accesses translated as S-mode (MPRV) */
.macro TLB_ON
    li      t0, (3 << 11)
    csrc    mstatus, t0
    li      t0, (1 << 17) | (1 << 11)
    csrs    mstatus, t0
.endm

.macro NOPS n
    .rept \n
    addi    x0, x0, 0
    .endr
.endm

/* An operation that writes FP register rd */
.macro PROD s, p, rd
    .ifc \p,fadd
    fadd.d  \rd, f1, f2
    .endif
    .ifc \p,fmul
    fmul.d  \rd, f1, f4
    .endif
    .ifc \p,fmadd
    fmadd.d \rd, f1, f2, f4
    .endif
    .ifc \p,fsgnj
    fsgnjn.d \rd, f4, f2
    .endif
    .ifc \p,fmin
    fmin.d  \rd, f2, f5
    .endif
    .ifc \p,fcvtds
    fcvt.d.s \rd, f9
    .endif
    .ifc \p,fcvtsd
    fcvt.s.d \rd, f4
    .endif
    .ifc \p,fmvdx
    fmv.d.x \rd, a1
    .endif
    .ifc \p,fcvtdl
    fcvt.d.l \rd, a2
    .endif
    .ifc \p,fdiv
    fdiv.d  \rd, f1, f3
    .endif
    .ifc \p,fsqrt
    fsqrt.d \rd, f2
    .endif
    .ifc \p,fld
    fld     \rd, 24(s3)
    .endif
    SY      \s
.endm

/* A reader of f10 */
.macro CONS s, c
    .ifc \c,rs1
    fadd.d  f11, f10, f7
    .endif
    .ifc \c,rs2
    fsub.d  f11, f7, f10
    .endif
    .ifc \c,rs3
    fmadd.d f11, f7, f8, f10
    .endif
    .ifc \c,fsd
    fsd     f10, 0x200(s10)
    SY      \s
    ld      a5, 0x200(s10)
    .endif
    .ifc \c,fmvx
    fmv.x.d a5, f10
    .endif
    .ifc \c,fle
    fle.d   a5, f10, f7
    .endif
    .ifc \c,fcvtl
    fcvt.l.d a5, f10
    .endif
    SY      \s
.endm

/* ------------------------------------------------------------------- bodies */
.macro B_RAW s, k, p, c
    PROD    \s, \p, f10
    NOPS    \k
    CONS    \s, \c
.endm

/* Two writers in flight, read in the reverse order */
.macro B_RAW2 s, k, p, q
    PROD    \s, \p, f10
    PROD    \s, \q, f12
    NOPS    \k
    fsub.d  f11, f12, f10
    SY      \s
    fmadd.d f13, f10, f7, f12
    SY      \s
.endm

.macro B_WAW s, k, p, q
    PROD    \s, \p, f10
    NOPS    \k
    PROD    \s, \q, f10
    fmv.x.d a5, f10
    SY      \s
    fadd.d  f11, f10, f7
    SY      \s
.endm

/* The consumer waits for an uncached FP load while f10 arrives */
.macro B_CAPT_FLD s, k, p, c
    PROD    \s, \p, f10
    NOPS    \k
    fld     f12, 0(s6)
    .ifc \c,rs1
    fadd.d  f11, f10, f12
    .endif
    .ifc \c,rs2
    fsub.d  f11, f12, f10
    .endif
    .ifc \c,rs3
    fmadd.d f11, f12, f7, f10
    .endif
    SY      \s
.endm

/* FSD waits for its base from a load while f10 arrives */
.macro B_CAPT_BASE s, k, p
    PROD    \s, \p, f10
    NOPS    \k
    sd      s10, 0(s6)
    ld      a6, 0(s6)
    fsd     f10, 0x208(a6)
    SY      \s
    ld      a5, 0x208(s10)
    li      a6, 0
.endm

/* FP loads around an FPU write */
.macro B_PORT s, k, p, q
    fld     f12, 0(s3)
    fld     f13, 8(s3)
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    NOPS    \k
    fld     f14, 16(s3)
    fld     f15, 24(s3)
    fld     f16, 32(s3)
    fld     f17, 40(s3)
    fadd.d  f18, f10, f14
    SY      \s
    fmv.x.d a5, f11
    SY      \s
.endm

.macro B_PORT_UNC s, k, p, q
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    NOPS    \k
    fld     f12, 0(s6)
    fld     f14, 16(s3)
    fld     f13, 0(s6)
    fld     f15, 24(s3)
    fadd.d  f18, f10, f12
    SY      \s
.endm

/* The loads miss the DTLB (MPRV, S-mode translation) */
.macro B_PORT_TLB s, k, p, q
    TLB_ON
    sfence.vma
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    NOPS    \k
    fld     f12, 0(s3)
    fld     f13, 8(s3)
    fld     f14, 16(s3)
    fld     f15, 24(s3)
    fadd.d  f18, f10, f12
    SY      \s
    li      t0, (1 << 17)
    csrc    mstatus, t0
.endm

/* The loads miss the L1D (64 lines of the same set evict it first) */
.macro B_PORT_MISS s, k, p, q
    li      t0, EVICT
    li      t1, 64
    li      t2, 4096
904:
    ld      t3, 0(t0)
    add     t0, t0, t2
    addi    t1, t1, -1
    bnez    t1, 904b
    fence   rw, rw
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    NOPS    \k
    fld     f12, 0(s3)
    fld     f13, 64(s3)
    fld     f14, 16(s3)
    fadd.d  f18, f10, f12
    SY      \s
.endm

/* A younger FP operation behind a faulting load must not take effect */
.macro B_DROP s, k, p, q
    lla     s9, 903f
    fence.i                     /* every older instruction is counted */
    csrr    a6, minstret
    ld      a5, 0(s7)
    NOPS    \k
    PROD    \s, \p, f10
    PROD    \s, \q, f11
903:
    fence.i                     /* every older instruction is counted */
    csrr    a7, minstret
    sub     a6, a7, a6
    li      a7, 0
.endm

/* The same behind a load page fault: the FP operation waits on a page walk */
.macro B_DROP_TLB s, k, p, q
    TLB_ON
    sfence.vma
    lla     s9, 903f
    li      t1, UNMAPPED
    fence.i                     /* every older instruction is counted */
    csrr    a6, minstret
    ld      a5, 0(t1)
    NOPS    \k
    PROD    \s, \p, f10
    PROD    \s, \q, f11
903:
    fence.i                     /* every older instruction is counted */
    csrr    a7, minstret
    sub     a6, a7, a6
    li      a7, 0
    li      t0, (1 << 17)
    csrc    mstatus, t0
    li      a5, 0
.endm

/* The dropped operations run once, when the trap returns to them */
.macro B_REDO s, k, p, q
    lla     s9, 903f
    fence.i                     /* every older instruction is counted */
    csrr    a6, minstret
    ld      a5, 0(s7)
903:
    NOPS    \k
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    fence.i                     /* every older instruction is counted */
    csrr    a7, minstret
    sub     a6, a7, a6
    .if \s
    addi    a6, a6, -2          /* the two fflags reads of this run */
    .endif
    li      a5, 0
    li      a7, 0
.endm

/* Older FP operations complete although a younger instruction traps */
.macro B_TRAP s, k, p, t
    lla     s9, 903f
    fence.i                     /* every older instruction is counted */
    csrr    a6, minstret
    PROD    \s, \p, f10
    fmul.d  f11, f1, f4
    SY      \s
    NOPS    \k
    .ifc \t,load
    ld      a5, 0(s7)
    .endif
    .ifc \t,illegal
    .word   0xffffffff
    .endif
    .ifc \t,ecall
    ecall
    .endif
    .ifc \t,misal
    ld      a5, 1(s10)
    .endif
903:
    fence.i                     /* every older instruction is counted */
    csrr    a7, minstret
    sub     a6, a7, a6
    .if \s
    addi    a6, a6, -2          /* the two fflags reads of this run */
    .endif
    li      a5, 0
    li      a7, 0
.endm

/* An FP instruction with a reserved rounding mode traps behind a load that
   misses: OP-FP, a fused operation, and one whose destination is pending.
   The dependent instruction behind it must not take effect */
.macro B_TRAP_FP s, k, p, t
    li      t0, EVICT
    li      t1, 64
    li      t2, 4096
904:
    ld      t3, 0(t0)
    add     t0, t0, t2
    addi    t1, t1, -1
    bnez    t1, 904b
    fence   rw, rw
    lla     s9, 903f
    fence.i                     /* every older instruction is counted */
    csrr    a6, minstret
    PROD    \s, \p, f10
    SY      \s
    ld      a5, 0(s3)
    NOPS    \k
    .ifc \t,rm
    .word   0x02c55953          /* fadd.d f18, f10, f12 with rm = 5 */
    .endif
    .ifc \t,fma
    .word   0x72c56943          /* fmadd.d f18, f10, f12, f14 with rm = 6 */
    .endif
    .ifc \t,rdpend
    .word   0x02c55553          /* fadd.d f10, f10, f12 with rm = 5 */
    .endif
    fsgnj.d f19, f18, f18
903:
    fence.i                     /* every older instruction is counted */
    csrr    a7, minstret
    sub     a6, a7, a6
    .if \s
    addi    a6, a6, -2          /* the two fflags reads of this run */
    .endif
    li      a7, 0
.endm

/* A fetch access fault whose instruction bits look like an FP instruction:
   the L1I gives the last refilled pair, here the first one of the line below.
   Its destination is pending in the divider when the fault reaches EX */
.macro B_FETCH_FP s, k, p, t
    li      t4, DECERR
    lla     s9, 903f
    fence.i                     /* the line below misses */
    PROD    \s, \p, f11
    NOPS    \k
    j       904f
    .balign 64
904:
    .ifc \t,add
    fadd.d  f10, f1, f2
    .endif
    .ifc \t,fma
    fmadd.d f10, f1, f2, f3
    .endif
    .ifc \t,fld
    fld     f10, 0(s3)
    .endif
    .ifc \t,flw
    flw     f10, 0(s3)
    .endif
    fdiv.d  f10, f10, f3
    fdiv.d  f10, f10, f3
    jr      t4
    .balign 64
903:
    SY      \s
.endm

.macro B_FLAGS s, k, p
    PROD    \s, \p, f10
    NOPS    \k
    frflags a5
    PROD    \s, fdiv, f11
    NOPS    \k
    csrrwi  a6, fflags, 0
    fmul.d  f12, f1, f1
    SY      \s
    frcsr   a7
.endm

.macro B_FRM s, k, p
    fsrmi   3
    PROD    \s, \p, f10
    NOPS    \k
    fsrmi   2
    fdiv.d  f11, f1, f3
    SY      \s
    NOPS    \k
    fsrmi   0
.endm

.macro B_FS s, k, p, start
    li      t0, (3 << 13)
    csrc    mstatus, t0
    li      t0, (\start << 13)
    csrs    mstatus, t0
    .ifc \p,feq
    feq.d   a6, f1, f2
    .endif
    .ifc \p,flt_nan
    flt.d   a6, f1, f6
    .endif
    .ifnc \p,feq
    .ifnc \p,flt_nan
    PROD    \s, \p, f10
    .endif
    .endif
    SY      \s
    NOPS    \k
    csrr    a5, mstatus
    srli    a5, a5, 13
    andi    a5, a5, 3
    li      t0, (1 << 13)
    csrs    mstatus, t0
.endm

/* minstret counts FP instructions before the read */
.macro B_CNT s, k, p, q
    fence.i                     /* every older instruction is counted */
    csrr    a6, minstret
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    fadd.d  f12, f1, f2
    SY      \s
    NOPS    \k
    fence.i                     /* every older instruction is counted */
    csrr    a7, minstret
    sub     a6, a7, a6
    .if \s
    addi    a6, a6, -3          /* the three fflags reads of this run */
    .endif
    li      a7, 0
.endm

.macro B_IRQ s, k, p, q
    li      t0, (1 << 3)
    csrs    mie, t0
    csrs    mstatus, t0
    mv      t1, s8
    li      t2, 1
    sw      t2, 0(t1)
    NOPS    \k
    PROD    \s, \p, f10
    PROD    \s, \q, f11
    fadd.d  f12, f10, f11
    SY      \s
    fmul.d  f13, f12, f4
    SY      \s
    fsgnj.d f14, f13, f10
    SY      \s
    fld     f15, 32(s3)
    fmadd.d f16, f13, f15, f14
    SY      \s
    csrci   mstatus, (1 << 3)
    lw      t2, 0(t1)          /* wait for the MSIP store to drain */
.endm

/* A FP load replayed after a DTLB miss while the FPU writes */
.macro B_REPLAY s, k, p, q
    TLB_ON
    sfence.vma
    fadd.d  f10, f1, f2
    fadd.d  f11, f1, f3
    fadd.d  f12, f1, f4
    fadd.d  f13, f1, f5
    fadd.d  f14, f2, f3
    fadd.d  f15, f2, f4
    fadd.d  f16, f2, f5
    fadd.d  f17, f3, f4
    SY      \s
    NOPS    \k
    ld      a5, 0(s3)
    fld     f18, 64(s3)
    fld     f19, 128(s3)
    SY      \s
    li      t0, (1 << 17)
    csrc    mstatus, t0
.endm

/* An uncached FP load answered while the FPU writes */
.macro B_UNC_HOLD s, k, p, q
    fld     f12, 0(s6)
    NOPS    \k
    fadd.d  f10, f1, f2
    fadd.d  f11, f1, f3
    fadd.d  f13, f1, f4
    fadd.d  f14, f1, f5
    fadd.d  f15, f2, f3
    fadd.d  f16, f2, f4
    fadd.d  f17, f2, f5
    fadd.d  f18, f3, f4
    fadd.d  f19, f3, f5
    SY      \s
    fsd     f12, 0x200(s10)
    SY      \s
.endm

/* -------------------------------------------------------------------- cases */
.macro RUN body, k, p, q
    addi    s4, s4, 1
    li      s5, 2
905:
    call    init
    \body   0, \k, \p, \q
    mv      s2, s10
    call    save
    addi    s5, s5, -1
    bnez    s5, 905b
    call    init
    \body   1, \k, \p, \q
    addi    s2, s10, 0x100
    call    save
    call    compare
.endm

.macro RUN1 body, k, p
    addi    s4, s4, 1
    li      s5, 2
905:
    call    init
    \body   0, \k, \p
    mv      s2, s10
    call    save
    addi    s5, s5, -1
    bnez    s5, 905b
    call    init
    \body   1, \k, \p
    addi    s2, s10, 0x100
    call    save
    call    compare
.endm

cases:
    /* Group 1 */
    .irp p, fadd, fmul, fmadd, fsgnj, fmin, fcvtds, fcvtsd, fmvdx, fcvtdl, fdiv, fsqrt, fld
    .irp c, rs1, rs2, rs3, fsd, fmvx, fle, fcvtl
    .irp k, 0, 1, 2, 4, 7, 15
    RUN     B_RAW, \k, \p, \c
    .endr
    .endr
    .endr
    .irp k, 0, 1, 2, 3, 5, 9, 14, 19
    RUN     B_RAW2, \k, fdiv, fmvdx
    RUN     B_RAW2, \k, fadd, fsgnj
    RUN     B_RAW2, \k, fmin, fadd
    RUN     B_RAW2, \k, fmadd, fld
    RUN     B_RAW2, \k, fsqrt, fcvtds
    .endr

    /* Every spacing up to past the longest fixed latency */
    .irp p, fmvdx, fadd
    .irp c, rs1, fsd
    .irp k, 3, 5, 6, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 19, 20
    RUN     B_RAW, \k, \p, \c
    .endr
    .endr
    .endr

    /* Group 2 */
    .irp k, 0, 1, 2, 3, 5, 9, 17
    RUN     B_WAW, \k, fdiv, fadd
    RUN     B_WAW, \k, fadd, fld
    RUN     B_WAW, \k, fld, fadd
    RUN     B_WAW, \k, fld, fmvdx
    RUN     B_WAW, \k, fdiv, fld
    RUN     B_WAW, \k, fmadd, fsgnj
    RUN     B_WAW, \k, fsqrt, fmin
    .endr

    /* Group 3 */
    .irp p, fmvdx, fmin, fadd, fdiv
    .irp k, 0, 1, 2, 3, 5, 8
    RUN     B_CAPT_FLD, \k, \p, rs1
    RUN     B_CAPT_FLD, \k, \p, rs2
    RUN     B_CAPT_FLD, \k, \p, rs3
    RUN1    B_CAPT_BASE, \k, \p
    .endr
    .endr

    /* Group 4 */
    .irp p, fmvdx, fsgnj, fmin, fcvtsd, fcvtdl, fadd
    .irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8
    RUN     B_PORT, \k, \p, fmvdx
    RUN     B_PORT, \k, \p, fadd
    .endr
    .endr
    .irp k, 0, 1, 2, 3, 4, 6, 10
    RUN     B_PORT_UNC, \k, fmvdx, fsgnj
    RUN     B_PORT_UNC, \k, fadd, fmin
    RUN     B_PORT_TLB, \k, fmvdx, fsgnj
    RUN     B_PORT_TLB, \k, fadd, fmin
    RUN     B_PORT_TLB, \k, fmadd, fcvtsd
    .endr
    .irp k, 0, 2, 5, 11
    RUN     B_PORT_MISS, \k, fmvdx, fsgnj
    RUN     B_PORT_MISS, \k, fadd, fmin
    .endr

    /* Group 5 */
    .irp k, 0, 1, 2, 3, 5, 9
    RUN     B_DROP, \k, fdiv, fadd
    RUN     B_DROP, \k, fmvdx, fsgnj
    RUN     B_DROP_TLB, \k, fdiv, fmvdx
    RUN     B_DROP_TLB, \k, fadd, fld
    RUN     B_REDO, \k, fdiv, fadd
    RUN     B_REDO, \k, fmvdx, fmul
    .endr
    .irp k, 0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 14, 16, 18, 20
    RUN     B_TRAP, \k, fdiv, load
    RUN     B_TRAP, \k, fmvdx, load
    RUN     B_TRAP, \k, fadd, illegal
    RUN     B_TRAP, \k, fdiv, ecall
    RUN     B_TRAP, \k, fmadd, misal
    RUN     B_TRAP_FP, \k, fdiv, rm
    RUN     B_TRAP_FP, \k, fmvdx, fma
    RUN     B_TRAP_FP, \k, fdiv, rdpend
    RUN     B_FETCH_FP, \k, fmvdx, add
    RUN     B_FETCH_FP, \k, fdiv, add
    RUN     B_FETCH_FP, \k, fdiv, fma
    RUN     B_FETCH_FP, \k, fdiv, fld
    RUN     B_FETCH_FP, \k, fdiv, flw
    .endr

    /* Group 6 */
    .irp k, 0, 1, 2, 4, 9, 17
    RUN1    B_FLAGS, \k, fdiv
    RUN1    B_FLAGS, \k, fsqrt
    RUN1    B_FRM, \k, fdiv
    RUN1    B_FRM, \k, fadd
    RUN     B_FS, \k, fmvdx, 1
    RUN     B_FS, \k, fld, 2
    RUN     B_FS, \k, feq, 2
    RUN     B_FS, \k, flt_nan, 2
    RUN     B_CNT, \k, fdiv, fadd
    RUN     B_CNT, \k, fmvdx, fsgnj
    .endr

    /* Group 7 */
    .irp k, 0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 30
    RUN     B_IRQ, \k, fdiv, fadd
    RUN     B_IRQ, \k, fmvdx, fmadd
    .endr

    /* Group 8 */
    .irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23
    RUN     B_REPLAY, \k, fadd, fadd
    .endr

    /* Group 9 */
    .irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19
    RUN     B_UNC_HOLD, \k, fadd, fadd
    .endr

#ifdef TWO_HART
    csrr    a0, mhartid
    beqz    a0, 1f
    li      t0, DONE1
    li      t1, 1
    sd      t1, 0(t0)
    /* Keep the FPU busy until hart 0 has measured */
2:  fadd.d  f10, f1, f2
    fadd.d  f11, f1, f3
    fadd.d  f12, f1, f4
    fadd.d  f13, f1, f5
    ld      t1, 8(t0)
    beqz    t1, 2b
    j       park_hart1
1:  li      t0, DONE1
3:  ld      t1, 0(t0)
    beqz    t1, 3b
    call    init
    /* 200 moves to and from the FPU, each waited for */
    li      t2, 200
    csrr    t3, mcycle
4:  fmv.d.x f10, t2
    fmv.x.d t4, f10
    bne     t4, t2, fail_cnt
    addi    t2, t2, -1
    bnez    t2, 4b
    csrr    t4, mcycle
    sub     t3, t4, t3
    sd      t3, 0(s11)          /* cycles of the 200 rounds */
    li      t4, 200 * 100       /* bounded: not starved */
    bgtu    t3, t4, fail_cnt
    li      t1, 1
    sd      t1, 8(t0)           /* stop hart 1 */
#endif
    /* Done: report the number of cases */
    sd      s4, 0(s11)
    sd      zero, 8(s11)
1:  wfi
    j       1b

#ifdef TWO_HART
fail_cnt:
    li      t0, 4
    sd      t0, 8(s11)
1:  wfi
    j       1b
#endif

/* Load the source registers and clear the destinations and fflags */
init:
    li      t0, DATA
    ld      t1, 88(t0)
    sd      t1, 0(s6)
    fld     f1, 0(t0)
    fld     f2, 8(t0)
    fld     f3, 16(t0)
    fld     f4, 32(t0)
    fld     f5, 40(t0)
    fld     f6, 48(t0)
    fld     f7, 56(t0)
    fld     f8, 64(t0)
    flw     f9, 72(t0)
    fmv.d.x f0, zero
    fmv.d.x f10, zero
    fmv.d.x f11, zero
    fmv.d.x f12, zero
    fmv.d.x f13, zero
    fmv.d.x f14, zero
    fmv.d.x f15, zero
    fmv.d.x f16, zero
    fmv.d.x f17, zero
    fmv.d.x f18, zero
    fmv.d.x f19, zero
    csrw    fcsr, zero
    li      a1, 0x400921FB54442D18
    li      a2, -12345
    li      a5, 0
    li      a6, 0
    li      a7, 0
    fence   rw, rw
    ret

save:
    fsd     f0, 0(s2)
    fsd     f10, 8(s2)
    fsd     f11, 16(s2)
    fsd     f12, 24(s2)
    fsd     f13, 32(s2)
    fsd     f14, 40(s2)
    fsd     f15, 48(s2)
    fsd     f16, 56(s2)
    fsd     f17, 64(s2)
    fsd     f18, 72(s2)
    fsd     f19, 80(s2)
    frflags t0
    sd      t0, 88(s2)
    sd      a5, 96(s2)
    sd      a6, 104(s2)
    sd      a7, 112(s2)
    ld      t0, 0x200(s10)
    sd      t0, 120(s2)
    sd      zero, 0x200(s10)
    ld      t0, 0x208(s10)
    sd      t0, 128(s2)
    sd      zero, 0x208(s10)
    ret

compare:
    mv      t0, s10
    addi    t1, s10, 0x100
    li      t2, 17
1:  ld      t3, 0(t0)
    ld      t4, 0(t1)
    bne     t3, t4, fail
    addi    t0, t0, 8
    addi    t1, t1, 8
    addi    t2, t2, -1
    bnez    t2, 1b
    ret

/* Report the failing case (upper half) and the dword index (lower half) */
fail:
    li      t5, 17
    sub     t5, t5, t2
    slli    t6, s4, 32
    or      t6, t6, t5
    sd      t6, 0(s11)
    sd      t3, 0(s11)
    sd      t4, 0(s11)
    li      t0, 2
    sd      t0, 8(s11)
2:  wfi
    j       2b

trap_handler:
    csrr    t0, mcause
    bltz    t0, 1f
    beqz    s9, 3f
    csrw    mepc, s9
    li      s9, 0              /* a case expects one trap */
    mret
    /* Unexpected trap: report the case, cause and pc */
3:  sd      s4, 0(s11)
    sd      t0, 0(s11)
    csrr    t0, mepc
    sd      t0, 0(s11)
    li      t0, 3
    sd      t0, 8(s11)
4:  wfi
    j       4b
1:  sw      zero, 0(s8)
    lw      t0, 0(s8)
    mret

park_hart1:
    wfi
    j       park_hart1

.section .data
.balign 8
const_table:
    .dword  0x3FF0000000000000     /*  0: 1.0 */
    .dword  0x401C000000000000     /*  8: 7.0 */
    .dword  0x4008000000000000     /* 16: 3.0 */
    .dword  0x4004000000000000     /* 24: 2.5 */
    .dword  0x3FB999999999999A     /* 32: 0.1 */
    .dword  0xC000000000000000     /* 40: -2.0 */
    .dword  0x7FF8000000000000     /* 48: quiet NaN */
    .dword  0x7E37E43C8800759C     /* 56: 1e300 */
    .dword  0x0010000000000001     /* 64: tiny normal */
    .dword  0x000000003EAAAAAB     /* 72: 0.333333f */
    .dword  0x4045000000000000     /* 80: 42.0 */
    .dword  0x4023333333333333     /* 88: 9.6 */
    .dword  0x3FF3C0CA428C59FB
    .dword  0x4000000000000000
    .dword  0x3FE0000000000000
    .dword  0x41D0000000000001
