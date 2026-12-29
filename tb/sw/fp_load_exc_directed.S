/*
 * Directed test: FP load exceptions (misaligned, page fault, cached DECERR
 * access fault, uncached SLVERR access fault) followed by subsequent FPR writes,
 * older in-flight FPU results racing with faulting FP loads, S-mode delegation,
 * and integer load exceptions with same-rd writes on both GPR write ports.
 *
 * Groups:
 *   1: FP load misaligned (flw offsets 5..7, fld offsets 1..7) + younger squash
 *      + immediate FPR write (after mret and inside trap handler)
 *   2: FP load page fault (flw/fld on unmapped Sv39 page) + younger squash
 *      + immediate FPR write (after mret and inside trap handler)
 *   3: FP load access fault (flw/fld on cached DECERR and uncached SLVERR)
 *      + younger squash + immediate FPR write (after mret and inside trap handler)
 *   4: Older confirmed FPU ops (fdiv.d, fadd.d) racing with younger faulting
 *      FP loads across spacings k=0..16 (misaligned, page fault, DECERR, SLVERR)
 *   5: Integer load exceptions (lw/ld misaligned, page fault, DECERR, SLVERR)
 *      + immediate Bank 0 / Bank 1 GPR writes + same_rd_l1_older hit/miss
 *      + older load, load, dependent ALU writing one rd (WAW ordering)
 *   6: S-mode delegated FP load exceptions (medeleg bits 4, 5, 13 -> stvec/sret)
 *      + immediate FPR writes
 */

#define SCRATCH     0x80100000
#define ROOT_PT     0x80200000
#define L1_PT       0x80201000
#define L0_PT       0x80202000
#define PAGES       0x80400000
#define FAULT_PAGE  0x80408000
#define DECERR      0x80F00000
#define SLVERR      0x10000200
#define TB_MMIO     0x10000100

#define SENT0       0xA1A2A3A4B1B2B3B4
#define SENT1       0xC1C2C3C4D1D2D3D4
#define SENT2       0xE1E2E3E4F1F2F3F4
#define VAL_A       0x3FF0000000000000  /* 1.0 */
#define VAL_B       0x4014000000000000  /* 5.0 */
#define VAL_C       0x123456789ABCDEF0  /* distinct hi/lo 32-bit halves */
#define VAL_D       0x4020000000000000  /* 8.0 */
#define VAL_WPAIR   0x3F80000040400000  /* hi=1.0f, lo=3.0f */
#define VAL_WLO_NB  0xFFFFFFFF40400000  /* NaN-boxed 3.0f */
#define VAL_WHI_NB  0xFFFFFFFF3F800000  /* NaN-boxed 1.0f */
#define VAL_F1      0x4008000000000000  /* 3.0 */
#define VAL_F2      0x3FF8000000000000  /* 1.5 */
#define VAL_F3      0x4000000000000000  /* 2.0 */
#define VAL_SUM12   0x4012000000000000  /* 3.0 + 1.5 = 4.5 */
#define VAL_DIV13   0x3FF8000000000000  /* 3.0 / 2.0 = 1.5 */
#define VAL_FMA     0x4029000000000000  /* 3.0 * 1.5 + 8.0 = 12.5 */

    .macro expect reg, val
    li      t6, \val
    bne     \reg, t6, fail
    .endm

    /* Verify an FPR through rs1 (fmv.x.d), rs2 (fsd), and rs1/rs2 (fsgnj.d) */
    .macro check_fpr freg, val
    li      t6, \val
    fmv.x.d t5, \freg
    bne     t5, t6, fail
    fsd     \freg, 40(s1)
    ld      t5, 40(s1)
    bne     t5, t6, fail
    fsgnj.d f30, \freg, \freg
    fmv.x.d t5, f30
    bne     t5, t6, fail
    .endm

    .macro nops n
    .rept \n
    addi    x0, x0, 0
    .endr
    .endm

    .section .text.start
    .globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      s1, SCRATCH
    li      s9, FAULT_PAGE
    li      s10, DECERR
    li      s11, TB_MMIO
    li      gp, SLVERR
    li      s2, 0
    li      s3, 0
    li      s4, 0
    li      s5, 0
    li      s6, 0
    li      s7, 0
    li      s8, 0
    li      a7, 100
    la      s0, cold_area

    la      t0, mtrap
    csrw    mtvec, t0
    la      t0, strap
    csrw    stvec, t0
    csrw    medeleg, zero

    /* Initialize scratch data lines */
    li      t0, VAL_A
    sd      t0, 0(s1)
    li      t0, VAL_B
    sd      t0, 8(s1)
    li      t0, VAL_C
    sd      t0, 16(s1)
    li      t0, VAL_D
    sd      t0, 24(s1)
    li      t0, VAL_WPAIR
    sd      t0, 32(s1)
    sd      zero, 40(s1)

    /* Sv39 identity page tables (0xC7=VRWAD, 0xCF=VRWXAD) */
    li      t0, ROOT_PT
    li      t1, 0xC7
    sd      t1, 0(t0)                       /* 0 .. 1 GiB: MMIO / SLVERR */
    li      t1, (L1_PT >> 2) | 1
    sd      t1, 16(t0)                      /* 2 .. 3 GiB: RAM */

    li      t0, L1_PT
    li      t1, (0x80000 << 10) | 0xCF      /* 0x80000000..0x801FFFFF */
    sd      t1, 0(t0)
    li      t1, (0x80200 << 10) | 0xC7      /* 0x80200000..0x803FFFFF */
    sd      t1, 8(t0)
    li      t1, (L0_PT >> 2) | 1            /* 0x80400000..0x805FFFFF */
    sd      t1, 16(t0)
    li      t1, (0x80E00 << 10) | 0xC7      /* 0x80E00000..0x80FFFFFF (DECERR) */
    sd      t1, 56(t0)

    li      t0, L0_PT
    li      t2, 0
    li      t3, PAGES
1:  srli    t1, t3, 2
    ori     t1, t1, 0xC7
    li      t5, 8
    bltu    t2, t5, 2f
    li      t5, 12
    bgeu    t2, t5, 2f
    li      t1, 0                           /* pages 8..11 unmapped (FAULT_PAGE) */
2:  sd      t1, 0(t0)
    addi    t0, t0, 8
    li      t5, 4096
    add     t3, t3, t5
    addi    t2, t2, 1
    li      t5, 16
    bltu    t2, t5, 1b

    fence   rw, rw
    sfence.vma
    li      t0, (8 << 60) | (ROOT_PT >> 12)
    csrw    satp, t0

    /* Enter S-mode with FS = Initial */
    li      t0, 0x1800
    csrc    mstatus, t0
    li      t0, 0x800 | 0x2000              /* MPP = S, FS = Initial */
    csrs    mstatus, t0
    la      t0, main
    csrw    mepc, t0
    mret

    .balign 4
mtrap:
    csrr    s3, mcause
    li      t6, 9                           /* S-mode ECALL: set medeleg = a0 */
    beq     s3, t6, mtrap_ecall
    csrr    s4, mepc
    csrr    s5, mtval
    addi    s6, s6, 1
    beqz    s8, 1f
    fld     f10, 16(s1)                     /* immediate FPR load write in trap */
    fadd.d  f14, f1, f2                     /* immediate FPU write in trap */
1:  csrw    mepc, s2
    mret

mtrap_ecall:
    csrw    medeleg, a0
    csrr    t6, mepc
    addi    t6, t6, 4
    csrw    mepc, t6
    mret

    .balign 4
strap:
    csrr    s3, scause
    csrr    s4, sepc
    csrr    s5, stval
    addi    s7, s7, 1
    beqz    s8, 1f
    fld     f10, 16(s1)                     /* immediate FPR load write in S-trap */
    fadd.d  f14, f1, f2                     /* immediate FPU write in S-trap */
1:  csrw    sepc, s2
    sret

fail:
    sd      a7, 0(s11)
    sd      s3, 0(s11)
    sd      s4, 0(s11)
    sd      s5, 0(s11)
    sd      a7, 8(s11)
1:  wfi
    j       1b

park_hart1:
    wfi
    j       park_hart1

/* -------------------------------------------------------------------------- */
/* Macro: run one faulting FP load (op=flw|fld, addr_reg, off), check trap    */
/* (expected_cause, trap_cnt_reg), check sentinel preserved (when in_trap=0)  */
/* or overwritten cleanly inside trap handler (when in_trap=1), then follow   */
/* with fresh FPR writes (fld, flw, fadd.d, fmv.d.x, fmadd.d).                */
/* -------------------------------------------------------------------------- */
    .macro test_fp_fault op, areg, off, ecause, tcnt, in_trap
    li      s8, \in_trap
    mv      a6, \tcnt
    li      t0, SENT0
    fmv.d.x f10, t0
    li      t0, SENT1
    fmv.d.x f12, t0
    li      t0, SENT2
    fmv.d.x f13, t0
    fmv.d.x f14, t0
    li      t1, 0x5A5A
    la      s2, 2f
    .if \ecause == 13
    sfence.vma
    .endif
1:  \op     f10, \off(\areg)
    fld     f12, 0(s1)                      /* younger FP load: must be squashed */
    fadd.d  f13, f1, f2                     /* younger FPU op: must be squashed */
    addi    t1, x0, 99                      /* younger ALU op: must be squashed */
2:  addi    a6, a6, 1
    bne     \tcnt, a6, fail
    expect  s3, \ecause
    la      t6, 1b
    bne     s4, t6, fail
    addi    t6, \areg, \off
    bne     s5, t6, fail
    expect  t1, 0x5A5A
    check_fpr f12, SENT1
    check_fpr f13, SENT2
    .if \in_trap
    check_fpr f10, VAL_C
    check_fpr f14, VAL_SUM12
    .else
    check_fpr f10, SENT0                    /* faulting load must NOT write f10 */
    /* Subsequent FPR writes immediately after trap return: same & diff rd */
    fld     f10, 16(s1)
    fld     f14, 24(s1)
    check_fpr f10, VAL_C
    check_fpr f14, VAL_D
    flw     f10, 32(s1)
    flw     f14, 36(s1)
    check_fpr f10, VAL_WLO_NB
    check_fpr f14, VAL_WHI_NB
    fadd.d  f10, f1, f2
    fmadd.d f14, f1, f2, f15                /* f15 = VAL_D (8.0) -> 12.5 (tests rs3) */
    check_fpr f10, VAL_SUM12
    check_fpr f14, VAL_FMA
    li      t2, VAL_B
    fmv.d.x f10, t2
    check_fpr f10, VAL_B
    .endif
    li      s8, 0
    .endm

/* -------------------------------------------------------------------------- */
/* Macro: older confirmed FPU op racing with a younger faulting FP load       */
/* -------------------------------------------------------------------------- */
    .macro test_fp_race fop, res_val, ldop, areg, off, ecause, k
    li      s8, 0
    mv      a6, s6
    li      t0, SENT0
    fmv.d.x f10, t0
    li      t0, SENT1
    fmv.d.x f20, t0
    li      t0, SENT2
    fmv.d.x f12, t0
    la      s2, 2f
    .if \ecause == 13
    sfence.vma
    .endif
    fence.i                                 /* start with clean pipeline timing */
    .ifc \fop, fdiv
    fdiv.d  f20, f1, f3                     /* older confirmed FPU op -> 1.5 */
    .else
    fadd.d  f20, f1, f2                     /* older confirmed FPU op -> 4.5 */
    .endif
    nops    \k
1:  \ldop   f10, \off(\areg)                /* younger faulting FP load */
    fld     f12, 0(s1)                      /* squashed behind fault */
2:  addi    a6, a6, 1
    bne     s6, a6, fail
    expect  s3, \ecause
    la      t6, 1b
    bne     s4, t6, fail
    check_fpr f20, \res_val                 /* older FPU op MUST commit */
    check_fpr f10, SENT0                    /* faulting FP load MUST NOT write */
    check_fpr f12, SENT2                    /* younger FP load MUST NOT write */
    /* Follow with immediate new FPR writes */
    fld     f10, 16(s1)
    fadd.d  f20, f1, f2
    check_fpr f10, VAL_C
    check_fpr f20, VAL_SUM12
    .endm

/* -------------------------------------------------------------------------- */
main:
    /* Load FP constants */
    li      t0, VAL_F1
    fmv.d.x f1, t0
    li      t0, VAL_F2
    fmv.d.x f2, t0
    li      t0, VAL_F3
    fmv.d.x f3, t0
    fld     f15, 24(s1)                     /* f15 = 8.0 */

/* Group 1: FP load misaligned (mcause == 4) */
    li      a7, 1
    .irp off, 5, 6, 7
    test_fp_fault flw, s1, \off, 4, s6, 0
    test_fp_fault flw, s1, \off, 4, s6, 1
    .endr
    .irp off, 1, 2, 3, 4, 5, 6, 7
    test_fp_fault fld, s1, \off, 4, s6, 0
    .endr
    test_fp_fault fld, s1, 1, 4, s6, 1
    test_fp_fault fld, s1, 4, 4, s6, 1

/* Group 2: FP load page fault (mcause == 13) */
    li      a7, 2
    test_fp_fault flw, s9, 0, 13, s6, 0
    test_fp_fault flw, s9, 4, 13, s6, 0
    test_fp_fault flw, s9, 0, 13, s6, 1
    test_fp_fault fld, s9, 0, 13, s6, 0
    test_fp_fault fld, s9, 8, 13, s6, 0
    test_fp_fault fld, s9, 0, 13, s6, 1

/* Group 3: FP load access fault (mcause == 5), cached DECERR + uncached SLVERR */
    li      a7, 3
    /* Cached DECERR (distinct 64-byte lines so each triggers a fresh refill error) */
    test_fp_fault flw, s10, 0x000, 5, s6, 0
    test_fp_fault flw, s10, 0x044, 5, s6, 1
    test_fp_fault fld, s10, 0x080, 5, s6, 0
    test_fp_fault fld, s10, 0x0C0, 5, s6, 1
    /* Uncached SLVERR */
    test_fp_fault flw, gp,  0x00,  5, s6, 0
    test_fp_fault flw, gp,  0x04,  5, s6, 1
    test_fp_fault fld, gp,  0x00,  5, s6, 0
    test_fp_fault fld, gp,  0x08,  5, s6, 1

/* Group 4: Older confirmed FPU ops racing with younger faulting FP loads */
    li      a7, 4
    .irp k, 0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16
    test_fp_race fdiv, VAL_DIV13, fld, s1,  1,     4, \k
    test_fp_race fadd, VAL_SUM12, flw, s1,  5,     4, \k
    .endr
    .irp k, 0, 2, 4, 6, 8, 12
    test_fp_race fdiv, VAL_DIV13, fld, s9,  0,    13, \k
    test_fp_race fadd, VAL_SUM12, flw, s9,  4,    13, \k
    test_fp_race fdiv, VAL_DIV13, fld, gp,  0,     5, \k
    test_fp_race fadd, VAL_SUM12, flw, gp,  4,     5, \k
    .endr
    /* Cached DECERR race with older FPU op (distinct lines) */
    test_fp_race fdiv, VAL_DIV13, fld, s10, 0x100, 5, 0
    test_fp_race fdiv, VAL_DIV13, fld, s10, 0x140, 5, 4
    test_fp_race fdiv, VAL_DIV13, fld, s10, 0x180, 5, 8
    test_fp_race fadd, VAL_SUM12, flw, s10, 0x1C0, 5, 0
    test_fp_race fadd, VAL_SUM12, flw, s10, 0x200, 5, 2
    test_fp_race fadd, VAL_SUM12, flw, s10, 0x240, 5, 4

/* Group 5: GPR Bank 1 WE & LVT checks (integer load exceptions + same_rd_l1_older) */
    li      a7, 5
    .macro test_gpr_fault op, areg, off, ecause, from_b1
    mv      a6, s6
    .if \from_b1
    /* Put sentinel in Bank 1 via a normal load (lvt_q[t2] = 1) */
    ld      t2, 16(s1)                      /* VAL_C in Bank 1 */
    .else
    /* Put sentinel in Bank 0 via integer op (lvt_q[t2] = 0) */
    li      t2, VAL_C
    .endif
    li      t3, SENT1
    la      s2, 2f
    .if \ecause == 13
    sfence.vma
    .endif
1:  \op     t2, \off(\areg)
    ld      t3, 0(s1)                       /* younger load: squashed */
    addi    t2, x0, 123                     /* younger ALU: squashed */
2:  addi    a6, a6, 1
    bne     s6, a6, fail
    expect  s3, \ecause
    la      t6, 1b
    bne     s4, t6, fail
    expect  t2, VAL_C                       /* pre-fault Bank 0/1 value intact */
    expect  t3, SENT1
    /* Immediate Bank 1 write, then Bank 0 write, then Bank 1 write */
    ld      t2, 8(s1)                       /* Bank 1: VAL_B */
    expect  t2, VAL_B
    addi    t2, x0, 77                      /* Bank 0: 77 */
    expect  t2, 77
    ld      t2, 16(s1)                      /* Bank 1: VAL_C */
    expect  t2, VAL_C
    .endm

    .irp b1, 0, 1
    test_gpr_fault lw, s1,  5,     4, \b1
    test_gpr_fault ld, s1,  1,     4, \b1
    test_gpr_fault lw, s9,  0,    13, \b1
    test_gpr_fault ld, s9,  0,    13, \b1
    test_gpr_fault lw, gp,  0,     5, \b1
    test_gpr_fault ld, gp,  0,     5, \b1
    .endr
    test_gpr_fault lw, s10, 0x280, 5, 0
    test_gpr_fault ld, s10, 0x2C0, 5, 1

    /* same_rd_l1_older: older ld t2 + younger addi t2 (hit and cold miss) */
    .rept 4
    mv      a2, s0
    addi    s0, s0, 64
    ld      t2, 0(a2)                       /* cold miss -> Bank 1 */
    addi    t2, x0, 0x55                    /* younger same-rd -> Bank 0 must win */
    add     t3, t2, zero
    add     t4, zero, t2
    expect  t2, 0x55
    expect  t3, 0x55
    expect  t4, 0x55
    /* Warm hit version */
    ld      t2, 0(a2)                       /* hit -> Bank 1 */
    addi    t2, x0, 0xAA                    /* younger same-rd -> Bank 0 must win */
    expect  t2, 0xAA
    /* Subsequent Bank 1 write to same register must now read Bank 1 */
    ld      t2, 0(a2)
    expect  t2, VAL_C
    .endr

    /*
     * Older load to t2 followed by an ALU op to t2 that depends on a different,
     * earlier load. The ALU result is the younger write whether the two writes
     * reach the register file in the same cycle or in different cycles.
     */
    li      t1, 0x100
    sd      t1, 48(s1)
    ld      a3, 48(s1)
    ld      t0, 0(s1)
    .macro test_waw k, pre
    li      a4, 3
    .balign 64
3:  li      t2, 3
    fence
    nops    \pre
    ld      a3, 48(s1)
    ld      t2, 0(s1)
    addi    t2, a3, 0x55
    .rept \k
    addi    a5, a5, 1
    .endr
    add     t3, t2, zero
    .rept 8
    addi    a5, a5, 1
    .endr
    add     t4, zero, t2
    expect  t2, 0x155
    expect  t3, 0x155
    expect  t4, 0x155
    ld      t2, 48(s1)                      /* later Bank 1 write must be read */
    .rept 8
    addi    a5, a5, 1
    .endr
    expect  t2, 0x100
    addi    a4, a4, -1
    bnez    a4, 3b
    .endm
    .irp k, 0, 1, 2, 3, 4
    test_waw \k, 0
    test_waw \k, 1
    .endr

/* Group 6: S-mode delegated FP load exceptions (medeleg bits 4, 5, 13 -> stvec/sret) */
    li      a7, 6
    li      a0, (1 << 4) | (1 << 5) | (1 << 13)
    ecall                                   /* delegate causes 4, 5, 13 to S-mode */

    test_fp_fault flw, s1,  5,     4, s7, 0
    test_fp_fault fld, s1,  3,     4, s7, 1
    test_fp_fault flw, s9,  0,    13, s7, 0
    test_fp_fault fld, s9,  0,    13, s7, 1
    test_fp_fault flw, s10, 0x300, 5, s7, 0
    test_fp_fault fld, s10, 0x340, 5, s7, 1
    test_fp_fault flw, gp,  0x00,  5, s7, 0
    test_fp_fault fld, gp,  0x00,  5, s7, 1

    /* Clear medeleg before exiting */
    li      a0, 0
    ecall

    /* Report trap counts and pass */
    sd      s6, 0(s11)
    sd      s7, 0(s11)
    sd      zero, 8(s11)
9:  wfi
    j       9b

    .section .data
    .balign 64
cold_area:
    .rept 16
    .quad   VAL_C
    .quad   VAL_B
    .zero   48
    .endr
