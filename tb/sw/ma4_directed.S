/*
 * Directed test of the memory-access pipeline boundaries (EX/S1, S1/S2,
 * S2/waiting stage and replay ring, S2 or waiting stage to WB, WB to
 * consumer). Hart 0 runs in S-mode with an identity Sv39 map; hart 1 runs
 * bare in M-mode and serves the two-hart cases.
 *
 *   D1  one hit load per cycle
 *   D2  load right behind a store
 *   D3  miss followed by every pair of load/store/uncached/trapping accesses
 *   D4  uncached accesses reach the bus exactly once
 *   D5  faults detected before the access leaves the core
 *   D6  bus errors
 *   D7  DTLB misses and page faults
 *   D8  store buffer full
 *   D9  EX bubbles between a replayed access and younger ones
 *   D10 load result to consumer
 *   D11 younger ALU results behind a load
 *   D12 LR/SC/AMO, two harts
 *   D13 timer interrupt during a miss, uncached access or page walk
 *   D14 one hart stalled, the other streaming
 *
 * Registers: gp mailbox, s0 next unused (never cached) line, s1 scratch, s2 trap resume,
 * s3 mcause, s4 mepc, s5 mtval, s6 trap count, s7 interrupt count,
 * s8 reads and s9 writes seen by the bus counters, s10 counter base,
 * ra hart-1 go sequence,
 * s11 report/exit MMIO, a7 test id, t6 scratch of the checks.
 */

#define SCRATCH     0x80100000
#define ROOT_PT     0x80200000
#define L1_PT       0x80201000
#define L0_PT       0x80202000
#define PAGES       0x80400000
#define FAULT_PAGE  0x80408000
#define DECERR      0x80F00000
#define CNT         0x10000400      /* +0: reads of +0, +16: writes of +16 */
#define SLVERR      0x10000200
#define MTIMECMP    0x02004000
#define MTIME       0x0200BFF8
#define PATTERN     0x8182838485868788
#define PAGE_TAG    0x7700000000000000

/* Mailbox lines (gp) */
#define MAILBOX     (SCRATCH + 0x4000)
#define MB_GO       0x000
#define MB_DONE     0x040
#define MB_ADDR     0x080
#define MB_DELAY    0x0c0
#define MB_CYCLES   0x100

    .macro expect reg, val
    li      t6, \val
    bne     \reg, t6, fail
    .endm

    .macro cold reg
    mv      \reg, s0
    addi    s0, s0, 64
    .endm

    .macro fill n
    .rept \n
    addi    x0, x0, 0
    .endr
    .endm

    /* independent loads of the warm line at a0 */
    .macro lfill n
    .rept \n
    ld      a5, 0(a0)
    .endr
    .endm

    .section .text.start
    .globl _start
_start:
    li      s1, SCRATCH
    li      gp, MAILBOX
    csrr    a0, mhartid
    bnez    a0, hart1

    li      s10, CNT
    li      s11, 0x10000100
    li      s2, 0
    li      s6, 0
    li      s7, 0
    li      s8, 0
    li      s9, 0
    li      a7, 100
    la      s0, cold_area
    la      t0, mtrap
    csrw    mtvec, t0
    li      t0, 7
    csrw    mcounteren, t0

    /* Page tables (flags: 0xC7 = VRWAD, 0xCF = VRWXAD) */
    li      t0, ROOT_PT
    li      t1, 0xC7
    sd      t1, 0(t0)                       /* 0 .. 1 GB: devices */
    li      t1, (L1_PT >> 2) | 1
    sd      t1, 16(t0)
    li      t0, L1_PT
    li      t1, (0x80000 << 10) | 0xCF
    sd      t1, 0(t0)
    li      t1, (0x80200 << 10) | 0xC7
    sd      t1, 8(t0)
    li      t1, (L0_PT >> 2) | 1
    sd      t1, 16(t0)
    li      t1, (0x80E00 << 10) | 0xC7
    sd      t1, 56(t0)

    li      t0, L0_PT
    li      t2, 0                           /* page index */
    li      t3, PAGES
    li      t4, PAGE_TAG
1:  srli    t1, t3, 2
    ori     t1, t1, 0xC7
    li      t5, 8
    bltu    t2, t5, 2f
    li      t5, 12
    bgeu    t2, t5, 2f
    li      t1, 0                           /* pages 8..11 are not mapped */
    j       3f
2:  sd      t4, 0(t3)
3:  sd      t1, 0(t0)
    addi    t0, t0, 8
    li      t5, 4096
    add     t3, t3, t5
    addi    t4, t4, 1
    addi    t2, t2, 1
    li      t5, 16
    bltu    t2, t5, 1b

    fence   rw, rw
    sfence.vma
    li      t0, (8 << 60) | (ROOT_PT >> 12)
    csrw    satp, t0
    li      t0, 0x1800
    csrc    mstatus, t0
    li      t0, 0x800 | 0x2000              /* MPP = S, FS = Initial */
    csrs    mstatus, t0
    li      t0, -1
    li      t1, MTIMECMP
    sd      t0, 0(t1)
    li      t0, 0x80                        /* MTIE */
    csrw    mie, t0
    la      t0, main
    csrw    mepc, t0
    mret

    .balign 4
mtrap:
    csrr    s3, mcause
    bltz    s3, mirq
    csrr    s4, mepc
    csrr    s5, mtval
    addi    s6, s6, 1
    csrw    mepc, s2
    mret
mirq:
    csrw    mscratch, t0
    li      t0, MTIMECMP
    li      s3, -1
    sd      s3, 0(t0)
    addi    s7, s7, 1
    csrr    t0, mscratch
    mret

fail:
    sd      a7, 0(s11)
    sd      s3, 0(s11)
    sd      s4, 0(s11)
    sd      s5, 0(s11)
    sd      a7, 8(s11)
1:  j       1b

/* -------------------------------------------------------------------------- */
main:

/* D1: 32 hit loads take 32 cycles plus the rdcycle overhead */
    li      a7, 1
    mv      a0, s1
    li      t0, 0
1:  slli    t1, t0, 3
    add     t1, t1, a0
    sd      t0, 0(t1)
    addi    t0, t0, 1
    li      t2, 8
    bltu    t0, t2, 1b
    fence   rw, rw
    li      a1, 2                           /* second pass runs from the L1I */
2:  .balign 64
    rdcycle t0
    .rept 4
    ld      t1, 0(a0)
    ld      t2, 8(a0)
    ld      t3, 16(a0)
    ld      t4, 24(a0)
    ld      t1, 32(a0)
    ld      t2, 40(a0)
    ld      t3, 48(a0)
    ld      t4, 56(a0)
    .endr
    rdcycle t5
    addi    a1, a1, -1
    bnez    a1, 2b
    sub     t5, t5, t0
    sd      t5, 0(s11)
    li      t6, 32 + 12
    bgtu    t5, t6, fail
    expect  t1, 4
    expect  t4, 7

/* D2: a load behind a store sees the new value */
    li      a7, 2
    li      a0, SCRATCH + 0x1000
    li      a1, SCRATCH + 0x2000            /* same L1D set, other way */
    ld      t0, 0(a0)
    ld      t0, 0(a1)

    .macro d2 n
    li      t1, 0x1000 + \n
    sd      t1, 0(a0)
    fill    \n
    ld      t2, 0(a0)
    bne     t2, t1, fail
    li      t3, 0x2000 + \n
    sd      t3, 8(a0)
    fill    \n
    ld      t2, 0(a0)                       /* other dword, same line */
    bne     t2, t1, fail
    ld      t4, 8(a0)
    bne     t4, t3, fail
    li      t5, 0x3000 + \n
    sd      t5, 0(a1)
    fill    \n
    ld      t2, 0(a1)
    bne     t2, t5, fail
    ld      t4, 0(a0)
    bne     t4, t1, fail
    cold    a2                              /* store and load miss */
    sd      t1, 0(a2)
    fill    \n
    ld      t2, 0(a2)
    bne     t2, t1, fail
    ld      t4, 16(a2)
    sd      t4, 24(a2)
    fill    \n
    ld      t2, 24(a2)
    bne     t2, t4, fail
    .endm

    d2      0
    d2      1
    d2      2
    d2      3

/* D3: miss, then B, then C for every pair of access kinds */
    li      a7, 3
    li      t0, SCRATCH + 0x200
    li      t1, 0x1111
    sd      t1, 0(t0)
    li      t1, 0x2222
    sd      t1, 8(t0)

    /* Operands of one access: address in \ar, value or destination in \vr */
    .macro setup kind, ar, vr, pos
    .ifc \kind, ld
    li      \ar, SCRATCH + 0x200 + 8 * \pos
    li      \vr, 0
    .endif
    .ifc \kind, st
    li      \ar, SCRATCH + 0x300 + 8 * \pos
    sd      zero, 0(\ar)
    li      \vr, 0x3333 + \pos
    .endif
    .ifc \kind, uld
    mv      \ar, s10
    li      \vr, 0
    .endif
    .ifc \kind, ust
    addi    \ar, s10, 16
    li      \vr, 7
    .endif
    .ifc \kind, mis
    li      \ar, SCRATCH + 0x201 + 8 * \pos
    li      \vr, 0
    .endif
    .ifc \kind, flt
    li      \ar, FAULT_PAGE + 8 * \pos
    li      \vr, 0
    .endif
    .endm

    .macro access kind, ar, vr
    .ifc \kind, st
    sd      \vr, 0(\ar)
    .else
    .ifc \kind, ust
    sd      \vr, 0(\ar)
    .else
    ld      \vr, 0(\ar)
    .endif
    .endif
    .endm

    /* Effect of one access; \done is 1 when it must have completed */
    .macro effect kind, ar, vr, pos, done
    .ifc \kind, ld
    .if \done
    expect  \vr, 0x1111 * (\pos + 1)
    .else
    bnez    \vr, fail
    .endif
    .endif
    .ifc \kind, st
    ld      t5, 0(\ar)
    .if \done
    bne     t5, \vr, fail
    .else
    bnez    t5, fail
    .endif
    .endif
    .ifc \kind, uld
    .if \done
    addi    s8, s8, 1
    bne     \vr, s8, fail
    .else
    bnez    \vr, fail
    .endif
    .endif
    .ifc \kind, ust
    .if \done
    addi    s9, s9, 1
    .endif
    .endif
    .endm

    .macro traps kind, ar, pc
    .ifc \kind, mis
    expect  s3, 4
    .else
    expect  s3, 13
    .endif
    la      t6, \pc
    bne     s4, t6, fail
    bne     s5, \ar, fail
    addi    a6, a6, 1
    .endm

    .macro is_trap kind
    .set    trapping, 0
    .ifc \kind, mis
    .set    trapping, 1
    .endif
    .ifc \kind, flt
    .set    trapping, 1
    .endif
    .endm

    .macro d3 b, c
    setup   \b, a1, a3, 0
    setup   \c, a4, a5, 1
    mv      a6, s6
    fence   rw, rw
    la      s2, .Ld3_end\@
    cold    a0
    ld      a2, 0(a0)
.Ld3_b\@:
    access  \b, a1, a3
.Ld3_c\@:
    access  \c, a4, a5
.Ld3_end\@:
    fence   rw, rw
    expect  a2, PATTERN
    is_trap \b
    .if trapping
    traps   \b, a1, .Ld3_b\@
    effect  \b, a1, a3, 0, 0
    effect  \c, a4, a5, 1, 0
    .else
    effect  \b, a1, a3, 0, 1
    is_trap \c
    .if trapping
    traps   \c, a4, .Ld3_c\@
    effect  \c, a4, a5, 1, 0
    .else
    effect  \c, a4, a5, 1, 1
    .endif
    .endif
    bne     s6, a6, fail
    ld      t5, 16(s10)                     /* uncached writes so far */
    bne     t5, s9, fail
    .endm

    .irp b, ld, st, uld, ust, mis, flt
    .irp c, ld, st, uld, ust, mis, flt
    d3      \b, \c
    .endr
    .endr

/* D4: uncached accesses that themselves miss the DTLB */
    li      a7, 4
    .rept 3
    sfence.vma
    ld      a3, 0(s10)
    addi    s8, s8, 1
    bne     a3, s8, fail
    sfence.vma
    sd      a3, 16(s10)
    addi    s9, s9, 1
    ld      t5, 16(s10)
    bne     t5, s9, fail
    .endr

/* D5: nothing behind a faulting access reaches memory or the bus */
    li      a7, 5
    li      a0, SCRATCH + 0x400

    .macro d5 kind, cause, n
    sd      zero, 0(a0)
    sd      zero, 8(a0)
    sd      zero, 16(a0)
    sd      zero, 24(a0)
    fence   rw, rw
    mv      a6, s6
    li      a3, 0x55
    .ifc \kind, mis_ld
    li      a1, SCRATCH + 0x201
    .endif
    .ifc \kind, mis_st
    li      a1, SCRATCH + 0x201
    .endif
    .ifc \kind, flt
    li      a1, FAULT_PAGE
    .endif
    .ifc \kind, lr
    mv      a1, s10
    .endif
    .ifc \kind, sc
    addi    a1, s10, 16
    .endif
    .ifc \kind, amo
    addi    a1, s10, 16
    .endif
    la      s2, .Ld5_end\@
.Ld5_f\@:
    .ifc \kind, mis_ld
    ld      a2, 0(a1)
    .endif
    .ifc \kind, mis_st
    sd      a3, 0(a1)
    .endif
    .ifc \kind, flt
    ld      a2, 0(a1)
    .endif
    .ifc \kind, lr
    lr.d    a2, (a1)
    .endif
    .ifc \kind, sc
    sc.d    a2, a3, (a1)
    .endif
    .ifc \kind, amo
    amoadd.d a2, a3, (a1)
    .endif
    sd      a3, 0(a0)
    .if \n > 1
    sd      a3, 8(a0)
    .endif
    .if \n > 2
    sd      a3, 16(a0)
    .endif
    .if \n > 3
    sd      a3, 24(a0)
    .endif
.Ld5_end\@:
    addi    a6, a6, 1
    bne     s6, a6, fail
    expect  s3, \cause
    la      t6, .Ld5_f\@
    bne     s4, t6, fail
    bne     s5, a1, fail
    fence   rw, rw
    ld      t5, 0(a0)
    bnez    t5, fail
    ld      t5, 8(a0)
    bnez    t5, fail
    ld      t5, 16(a0)
    bnez    t5, fail
    ld      t5, 24(a0)
    bnez    t5, fail
    ld      a3, 0(s10)
    addi    s8, s8, 1
    bne     a3, s8, fail
    ld      t5, 16(s10)
    bne     t5, s9, fail
    .endm

    .irp n, 1, 2, 3, 4
    d5      mis_ld, 4, \n
    d5      mis_st, 6, \n
    d5      flt, 13, \n
    d5      lr, 5, \n
    d5      sc, 7, \n
    d5      amo, 7, \n
    .endr

/* D6: bus errors on a cached refill and on uncached accesses */
    li      a7, 6
    li      s10, CNT

    .macro d6 kind, cause, n
    sd      zero, 0(a0)
    sd      zero, 8(a0)
    fence   rw, rw
    mv      a6, s6
    li      a3, 0x66
    li      a4, 0
    .ifc \kind, cld
    li      t0, DECERR
    add     a1, t0, a5
    addi    a5, a5, 64
    .else
    li      a1, SLVERR
    .endif
    la      s2, .Ld6_end\@
.Ld6_f\@:
    .ifc \kind, ust
    sd      a3, 0(a1)
    .else
    ld      a2, 0(a1)
    .endif
    sd      a3, 0(a0)
    .if \n > 1
    sd      a3, 16(s10)
    .endif
    .if \n > 2
    ld      a4, 0(s10)
    .endif
    .if \n > 3
    sd      a3, 8(a0)
    .endif
.Ld6_end\@:
    addi    a6, a6, 1
    bne     s6, a6, fail
    expect  s3, \cause
    la      t6, .Ld6_f\@
    bne     s4, t6, fail
    bne     s5, a1, fail
    bnez    a4, fail
    fence   rw, rw
    ld      t5, 0(a0)
    bnez    t5, fail
    ld      t5, 8(a0)
    bnez    t5, fail
    ld      a3, 0(s10)
    addi    s8, s8, 1
    bne     a3, s8, fail
    ld      t5, 16(s10)
    bne     t5, s9, fail
    .endm

    li      a5, 0
    .irp n, 1, 2, 3, 4
    d6      cld, 5, \n
    d6      uld, 5, \n
    d6      ust, 7, \n
    .endr

/* D7: every load walks; one page of the four may be unmapped */
    li      a7, 7
    li      a0, PAGES
    li      a1, PAGES + 0x1000
    li      a2, PAGES + 0x2000
    li      a3, PAGES + 0x3000
    .rept 3
    sfence.vma
    ld      t0, 0(a0)
    ld      t1, 0(a1)
    ld      t2, 0(a2)
    ld      t3, 0(a3)
    expect  t0, PAGE_TAG + 0
    expect  t1, PAGE_TAG + 1
    expect  t2, PAGE_TAG + 2
    expect  t3, PAGE_TAG + 3
    .endr

    .macro d7 pos
    li      a4, FAULT_PAGE
    mv      a5, a0
    mv      t4, a1
    mv      t5, a2
    .if \pos == 1
    mv      t4, a4
    .endif
    .if \pos == 2
    mv      t5, a4
    .endif
    .if \pos == 0
    mv      a5, a4
    .endif
    li      t0, 0
    li      t1, 0
    li      t2, 0
    li      t3, 0
    li      a6, SCRATCH + 0x440
    sd      zero, 0(a6)
    fence   rw, rw
    sfence.vma
    la      s2, .Ld7_end\@
    mv      a4, s6
    ld      t0, 0(a5)
    ld      t1, 0(t4)
    ld      t2, 0(t5)
    .if \pos == 3
    li      t5, FAULT_PAGE
    ld      t3, 0(t5)
    .else
    ld      t3, 0(a3)
    .endif
    sd      a0, 0(a6)
.Ld7_end\@:
    addi    a4, a4, 1
    bne     s6, a4, fail
    expect  s3, 13
    expect  s5, FAULT_PAGE
    .if \pos > 0
    expect  t0, PAGE_TAG + 0
    .else
    bnez    t0, fail
    .endif
    .if \pos > 1
    expect  t1, PAGE_TAG + 1
    .else
    bnez    t1, fail
    .endif
    .if \pos > 2
    expect  t2, PAGE_TAG + 2
    .else
    bnez    t2, fail
    .endif
    bnez    t3, fail
    ld      t6, 0(a6)
    bnez    t6, fail
    .endm

    d7      0
    d7      1
    d7      2
    d7      3

/* D8: loads, SC and AMO behind a full store buffer */
    li      a7, 8
    li      a0, SCRATCH + 0x500

    .macro stores12 base
    .irp i, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11
    li      t1, \base + \i
    sd      t1, 8 * \i(a0)
    .endr
    .endm

    stores12 0x800
    ld      t2, 88(a0)
    expect  t2, 0x80B
    stores12 0x900
    lr.d    t2, (a0)
    addi    t2, t2, 0x40
    sc.d    t3, t2, (a0)
    bnez    t3, fail
    ld      t4, 0(a0)
    expect  t4, 0x940
    stores12 0xA00
    li      t5, 1
    amoadd.d t2, t5, (a0)
    ld      t3, 0(a0)
    expect  t2, 0xA00
    expect  t3, 0xA01
    stores12 0xB00
    cold    a2
    ld      t2, 0(a2)
    expect  t2, PATTERN
    ld      t3, 8(a0)
    expect  t3, 0xB01

/* D9: bubbles in EX while older accesses wait in the ring */
    li      a7, 9
    li      a0, SCRATCH + 0x600
    li      a1, SCRATCH + 0x640
    ld      t0, 0(a0)
    ld      t0, 0(a1)

    .macro bubble n
    .rept \n
    j       1f
1:
    .endr
    .endm

    .macro d9 walk, n, m
    li      t1, 0x40 + \n * 4 + \m
    li      t2, 0x80 + \n * 4 + \m
    sd      zero, 0(a0)
    sd      zero, 0(a1)
    fence   rw, rw
    .if \walk
    li      a2, PAGES + 0x4000
    sfence.vma
    .else
    cold    a2
    .endif
    ld      t0, 0(a2)                       /* A: replayed or waiting */
    ld      t3, 0(a1)                       /* B */
    sd      t1, 0(a0)                       /* C */
    .if \n > 0
    bubble  \n
    .endif
    sd      t2, 0(a0)                       /* D */
    .if \m > 0
    fill    \m
    .endif
    ld      t4, 0(a0)
    bnez    t3, fail
    bne     t4, t2, fail
    .if \walk
    expect  t0, PAGE_TAG + 4
    .else
    expect  t0, PATTERN
    .endif
    cold    a2
    .if \walk
    li      a2, PAGES + 0x5000
    sfence.vma
    .endif
    ld      t0, 0(a2)
    fill    \m
    sd      t1, 0(a1)
    .if \n > 0
    bubble  \n
    .endif
    ld      t3, 0(a1)                       /* load must see the store */
    bne     t3, t1, fail
    ld      a3, 0(s10)
    addi    s8, s8, 1
    bne     a3, s8, fail
    .endm

    .irp w, 0, 1
    .irp n, 0, 1, 2, 3
    .irp m, 0, 1, 2, 3
    d9      \w, \n, \m
    .endr
    .endr
    .endr

/* D10: every load width to every kind of consumer at distance 1..6, with
 * independent loads in between (integer instructions would stop behind the load) */
    li      a7, 10
    li      a0, SCRATCH + 0x700
    li      t0, PATTERN
    sd      t0, 0(a0)
    la      t0, ptr_target
    sd      t0, 8(a0)
    li      a1, SCRATCH + 0x740
    fmv.d.x fa3, x0
    li      t0, 0x3FF0000000000000
    fmv.d.x fa4, t0                         /* 1.0 */
    fcvt.s.d fa5, fa4                       /* 1.0f */
    fmv.w.x fa6, x0

    .macro line miss
    .if \miss
    cold    a2
    .else
    mv      a2, a0
    ld      t0, 0(a2)
    .endif
    .endm

    .macro d10i op, val, miss, d, use
    line    \miss
    li      a4, 5
    li      t1, 0
    \op     t1, 0(a2)
    lfill   \d - 1
    .ifc \use, rs1
    addi    a3, t1, 1
    expect  a3, \val + 1
    .endif
    .ifc \use, rs2
    add     a3, a4, t1
    expect  a3, \val + 5
    .endif
    .ifc \use, both
    add     a3, t1, t1
    expect  a3, \val + \val
    .endif
    .ifc \use, data
    sd      t1, 0(a1)
    ld      a3, 0(a1)
    expect  a3, \val
    .endif
    .ifc \use, branch
    li      a3, \val
    \op     t1, 0(a2)
    lfill   \d - 1
    bne     t1, a3, fail
    .endif
    .endm

    .macro d10p miss, d
    line    \miss
    li      t1, 0
    ld      t1, 8(a2)
    lfill   \d - 1
    ld      a3, 0(t1)
    expect  a3, 0x1234
    line    \miss
    ld      t1, 8(a2)
    lfill   \d - 1
    li      a3, 0x4321
    sd      a3, 8(t1)
    ld      a3, 8(t1)
    expect  a3, 0x4321
    .endm

    .macro d10f op, val, fmt, miss, d, use
    line    \miss
    \op     fa1, 0(a2)
    lfill   \d - 1
    .ifc \use, mv
    fmv.x.d a3, fa1
    .endif
    .ifc \use, data
    fsd     fa1, 0(a1)
    ld      a3, 0(a1)
    .endif
    .ifc \use, rs12
    fsgnj.d fa2, fa1, fa1
    fmv.x.d a3, fa2
    .endif
    .ifc \use, rs3
    .ifc \fmt, s
    fmadd.s fa2, fa6, fa5, fa1
    .else
    fmadd.d fa2, fa3, fa4, fa1
    .endif
    fmv.x.d a3, fa2
    .endif
    expect  a3, \val
    .endm

    .irp miss, 0, 1
    .irp d, 1, 2, 3, 4, 5, 6
    .irp use, rs1, rs2, both, data, branch
    d10i    lb,  0xffffffffffffff88, \miss, \d, \use
    d10i    lbu, 0x88, \miss, \d, \use
    d10i    lh,  0xffffffffffff8788, \miss, \d, \use
    d10i    lhu, 0x8788, \miss, \d, \use
    d10i    lw,  0xffffffff85868788, \miss, \d, \use
    d10i    lwu, 0x85868788, \miss, \d, \use
    d10i    ld,  PATTERN, \miss, \d, \use
    .endr
    d10p    \miss, \d
    .irp use, mv, data, rs12, rs3
    d10f    flw, 0xffffffff85868788, s, \miss, \d, \use
    d10f    fld, PATTERN, d, \miss, \d, \use
    .endr
    .endr
    .endr

    /* Upper byte lanes */
    ld      t0, 0(a0)
    lb      t1, 7(a0)
    addi    t1, t1, 0
    expect  t1, 0xffffffffffffff81
    lh      t2, 6(a0)
    expect  t2, 0xffffffffffff8182
    lw      t3, 4(a0)
    expect  t3, 0xffffffff81828384
    lbu     t4, 3(a0)
    expect  t4, 0x85
    lhu     t5, 2(a0)
    expect  t5, 0x8586
    flw     fa1, 4(a0)
    fmv.x.d a3, fa1
    expect  a3, 0xffffffff81828384

    /* Two loads of one register, and a load of another between them */
    .irp d, 0, 1, 2, 3, 4, 5, 6
    cold    a2
    ld      t1, 0(a2)
    lfill   \d
    ld      t2, 0(a0)
    ld      t1, 8(a0)
    add     a3, t1, x0
    la      t6, ptr_target
    bne     a3, t6, fail
    expect  t2, PATTERN
    cold    a2
    ld      t1, 8(a0)
    lfill   \d
    ld      t2, 16(a2)
    ld      t1, 0(a2)
    addi    a3, t1, 1
    expect  a3, PATTERN + 1
    .endr

    /* An FP result older than a missing FP load is bypassed while the load
     * waits (fa4 = 1.0, so ft1 = 2.0 and ft2 = 4.0) */
    .macro d10w k, d
    fmv.d.x ft1, x0
    fmv.d.x ft2, x0
    cold    a2
    fadd.d  ft1, fa4, fa4
    fill    \k
    fld     fa1, 0(a2)
    fill    \d
    fmv.x.d a3, ft1
    fadd.d  ft2, ft1, ft1
    fmv.x.d a4, ft2
    expect  a3, 0x4000000000000000
    expect  a4, 0x4010000000000000
    fmv.d.x ft1, x0
    cold    a2
    fadd.d  ft1, fa4, fa4
    fill    \k
    flw     fa1, 0(a2)
    fill    \d
    fsd     ft1, 0(a1)
    ld      a3, 0(a1)
    expect  a3, 0x4000000000000000
    .endm

    .irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8
    .irp d, 0, 1, 2, 3, 4, 5, 6, 7, 8
    d10w    \k, \d
    .endr
    .endr

/* D11: younger ALU results behind a load, including the same register */
    li      a7, 11

    .macro d11 miss
    line    \miss
    li      a3, 1
    ld      t1, 0(a2)
    addi    t1, x0, 9
    addi    a3, a3, 1
    addi    a4, a3, 1
    expect  t1, 9
    expect  a3, 2
    expect  a4, 3
    line    \miss
    ld      t1, 0(a2)
    addi    a3, x0, 3
    addi    t2, x0, 4
    addi    t1, t1, 1
    expect  t1, PATTERN + 1
    .endm

    d11     0
    d11     1

    .irp n, 1, 2, 3
    mv      a6, s6
    li      t0, DECERR + 0x1000 + 64 * \n
    li      t1, 0x11
    li      a3, 0x22
    li      a4, 0x33
    la      s2, 1f
    ld      t1, 0(t0)
    addi    a3, x0, 1
    .if \n > 1
    addi    t1, x0, 2
    .endif
    .if \n > 2
    addi    a4, x0, 3
    .endif
1:  addi    a6, a6, 1
    bne     s6, a6, fail
    expect  t1, 0x11
    expect  a3, 0x22
    expect  a4, 0x33
    .endr

/* D12: LR/SC/AMO behind DTLB and L1D misses */
    li      a7, 12
    li      a0, PAGES + 0x6000
    .rept 2
    sfence.vma
    lr.d    t0, (a0)
    addi    t0, t0, 1
    sc.d    t1, t0, (a0)
    bnez    t1, fail
    ld      t2, 0(a0)
    bne     t2, t0, fail
    .endr
    sfence.vma
    li      t3, 1
    amoadd.d t4, t3, (a0)
    bne     t4, t2, fail
    cold    a1
    amoadd.d t4, t3, (a1)
    expect  t4, PATTERN
    ld      t5, 0(a1)
    expect  t5, PATTERN + 1
    cold    a1
    lr.d    t0, (a1)
    expect  t0, PATTERN
    sc.d    t1, t3, (a1)
    bnez    t1, fail
    ld      t5, 0(a1)
    expect  t5, 1

    /* A faulting LR reserves nothing */
    li      a0, DECERR + 0x2000
    mv      a6, s6
    la      s2, 1f
    lr.d    t0, (a0)
1:  addi    a6, a6, 1
    bne     s6, a6, fail
    expect  s3, 5
    sc.d    t1, t3, (a0)
    expect  t1, 1
    bne     s6, a6, fail

    /* Hart 1 increments the dword while hart 0 increments it with LR/SC */
    li      a5, 0                           /* round */
    li      ra, 0                           /* go sequence */
1:  cold    a0
    li      t0, 32
    bltu    a5, t0, 2f
    ld      t0, 8(a0)                       /* second half: line present */
2:  sd      a0, MB_ADDR(gp)
    andi    t0, a5, 31
    sd      t0, MB_DELAY(gp)
    fence   rw, rw
    addi    ra, ra, 1
    sd      ra, MB_GO(gp)
    li      t0, 6
3:  addi    t0, t0, -1
    bnez    t0, 3b
4:  lr.d    t1, (a0)
    addi    t1, t1, 1
    sc.d    t2, t1, (a0)
    bnez    t2, 4b
5:  ld      t3, MB_DONE(gp)
    bne     t3, ra, 5b
    fence   rw, rw
    ld      t4, 0(a0)
    expect  t4, PATTERN + 2
    addi    a5, a5, 1
    li      t0, 64
    bltu    a5, t0, 1b

/* D13: timer interrupt while a miss, an uncached load and a walk are live */
    li      a7, 13
    li      a5, 0
1:  mv      a6, s7
    cold    a0
    li      a1, PAGES + 0x7000
    li      t0, MTIME
    li      t1, MTIMECMP
    sfence.vma
    ld      t2, 0(t0)
    add     t2, t2, a5
    sd      t2, 0(t1)
    ld      t3, 0(a0)
    ld      a3, 0(s10)
    ld      t4, 0(a1)
    addi    t5, t3, 1
    addi    s8, s8, 1
    bne     a3, s8, fail
    expect  t3, PATTERN
    expect  t5, PATTERN + 1
    expect  t4, PAGE_TAG + 7
    li      t0, 100000
2:  addi    t0, t0, -1
    beqz    t0, fail
    beq     s7, a6, 2b
    addi    a6, a6, 1
    bne     s7, a6, fail
    addi    a5, a5, 1
    li      t0, 48
    bltu    a5, t0, 1b

/* D14: hart 0 keeps walking and going uncached while hart 1 streams hits */
    li      a7, 14
    li      t0, -1
    sd      t0, MB_ADDR(gp)
    fence   rw, rw
    addi    ra, ra, 1
    sd      ra, MB_GO(gp)
1:  sfence.vma
    li      a0, PAGES
    ld      t0, 0(a0)
    ld      a3, 0(s10)
    addi    s8, s8, 1
    bne     a3, s8, fail
    expect  t0, PAGE_TAG
    ld      t1, MB_DONE(gp)
    bne     t1, ra, 1b
    fence   rw, rw
    ld      t2, MB_CYCLES(gp)
    sd      t2, 0(s11)

    sd      zero, 8(s11)
9:  j       9b

/* -------------------------------------------------------------------------- */
/* Hart 1: for each go, either increment a dword after a delay or time 4000
 * hit loads (address -1) */
hart1:
    li      a6, 0
1:  addi    a6, a6, 1
2:  ld      t0, MB_GO(gp)
    bne     t0, a6, 2b
    fence   rw, rw
    ld      a0, MB_ADDR(gp)
    li      t0, -1
    beq     a0, t0, 4f
    ld      t1, MB_DELAY(gp)
    beqz    t1, 3f
9:  addi    t1, t1, -1
    bnez    t1, 9b
3:  li      t2, 1
    amoadd.d x0, t2, (a0)
    fence   rw, rw
    sd      a6, MB_DONE(gp)
    j       1b
4:  li      a1, SCRATCH + 0x3000
    ld      t0, 0(a1)
    li      t5, 500
    rdcycle t3
5:  .rept 8
    ld      t0, 0(a1)
    .endr
    addi    t5, t5, -1
    bnez    t5, 5b
    rdcycle t4
    sub     t4, t4, t3
    sd      t4, MB_CYCLES(gp)
    fence   rw, rw
    sd      a6, MB_DONE(gp)
    j       1b

    .section .data
    .balign 64
ptr_target:
    .quad   0x1234
    .quad   0
    .balign 64
cold_area:
    .rept 700
    .quad   PATTERN
    .quad   ptr_target
    .quad   0
    .zero   40
    .endr
