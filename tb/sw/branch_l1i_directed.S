/*
 * Directed test for branch comparison, forwarding, misaligned targets, JALR
 * low-bit carries, dual-lane slot ordering, and L1I multi-way stalls:
 *   1. All 6 branch conditions (beq/bne/blt/bge/bltu/bgeu) across signed,
 *      unsigned, equal, carry-boundary, and per-16-bit-slice value pairs in
 *      both even (slot0 older) and odd (slot1 older) slots, including opposite
 *      branch outcomes in the same even/odd pair.
 *   2. Misaligned targets (+6) for all 6 branch conditions (taken trap and
 *      not-taken fall-through) and jal, plus all 16 combinations of JALR
 *      rs1[1:0] x imm[1:0] in both even and odd slots (with and without
 *      back-to-back forwarding).
 *   3. Immediate back-to-back forwarding into branch rs1 and rs2 right after
 *      ld (L1D hit and miss, single and back-to-back dual load capture),
 *      mul/mulh/div, FP compare/convert/move (feq.d/flt.d/fle.d/fmv.x.d), and
 *      wb_hold overlap in both even and odd slots.
 *   4. L1I stall coverage: IF2 non-pairable stall overlapping EX stalls
 *      (mul/div/ld-miss/feq.d/csrr), cold L1I miss refill and hits across both
 *      L1I ways (4 KiB stride) and eviction, plus self-modifying fence.i
 *      under active EX/IF2 stalls.
 *
 * On failure, exit code at 0x10000108 identifies the failing subtest.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park

    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80080000     /* L1D hit scratch line */
    li      s9,  0x800C0000     /* L1D miss scratch base (advanced per miss) */

    /* Enable FPU (mstatus.FS = Initial) */
    li      t0, 0x2000
    csrs    mstatus, t0

    /* Install trap handler; s6=0 means traps are unexpected */
    li      s6, 0
    li      s7, 0
    lla     t0, trap_handler
    csrw    mtvec, t0

    j       part1

/* ============================================================================
 * Trap handler for expected instruction-address-misaligned traps (mcause == 0)
 *   Inputs when s6 != 0:
 *     s4 = expected mepc
 *     s5 = expected mtval
 *   On match: s7++, mepc = s4 + 4, mret.
 * ============================================================================ */
    .balign 8
trap_handler:
    beqz    s6, fail
    csrr    t6, mcause
    bnez    t6, fail            /* must be EXC_INST_ADDR_MISALIGNED (0) */
    csrr    t6, mepc
    bne     t6, s4, fail
    csrr    t6, mtval
    bne     t6, s5, fail
    addi    s7, s7, 1
    addi    t6, s4, 4
    csrw    mepc, t6
    mret

/* ============================================================================
 * PART 1: All 6 branch conditions x even/odd slots x 64-bit corner pairs
 * ============================================================================ */

/* Helper: check one branch instruction in BOTH even and odd word positions,
 * and also via direct jump to odd PC (if1_odd=1). */
.macro CHK_BR6_ONE op, exp
    /* Even word (slot1_is_older = 0) */
    .balign 8
    \op     a0, a1, 1f
    li      t0, 0
    j       2f
1:
    li      t0, 1
2:
    li      t1, \exp
    bne     t0, t1, fail

    /* Odd word via sequential non-pairable even inst (slot1_is_older = 1) */
    .balign 8
    add     t2, t2, zero
    \op     a0, a1, 3f
    li      t0, 0
    j       4f
3:
    li      t0, 1
4:
    li      t1, \exp
    bne     t0, t1, fail

    /* Odd word reached directly by jump (if1_odd = 1, slot1_is_older = 1) */
    j       5f
    .balign 8
    nop
5:
    \op     a0, a1, 6f
    li      t0, 0
    j       7f
6:
    li      t0, 1
7:
    li      t1, \exp
    bne     t0, t1, fail
.endm

.macro CHK_PAIR id, va, vb, e_eq, e_ne, e_lt, e_ge, e_ltu, e_geu
    li      s1, \id
    li      a0, \va
    li      a1, \vb
    CHK_BR6_ONE beq,  \e_eq
    CHK_BR6_ONE bne,  \e_ne
    CHK_BR6_ONE blt,  \e_lt
    CHK_BR6_ONE bge,  \e_ge
    CHK_BR6_ONE bltu, \e_ltu
    CHK_BR6_ONE bgeu, \e_geu
.endm

    .balign 8
part1:
    /* Equal positive, zero, INT64_MIN, -1 */
    CHK_PAIR 0x101, 0x0123456789ABCDEF, 0x0123456789ABCDEF, 1, 0, 0, 1, 0, 1
    CHK_PAIR 0x102, 0x0000000000000000, 0x0000000000000000, 1, 0, 0, 1, 0, 1
    CHK_PAIR 0x103, 0x8000000000000000, 0x8000000000000000, 1, 0, 0, 1, 0, 1
    CHK_PAIR 0x104, 0xFFFFFFFFFFFFFFFF, 0xFFFFFFFFFFFFFFFF, 1, 0, 0, 1, 0, 1

    /* Carry propagation across bit 31->32 and bit 62->63 */
    CHK_PAIR 0x105, 0x00000000FFFFFFFF, 0x0000000100000000, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x106, 0x0000000100000000, 0x00000000FFFFFFFF, 0, 1, 0, 1, 0, 1
    CHK_PAIR 0x107, 0x3FFFFFFFFFFFFFFF, 0x4000000000000000, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x108, 0x4000000000000000, 0x3FFFFFFFFFFFFFFF, 0, 1, 0, 1, 0, 1

    /* Both negative: INT64_MIN vs -1, -2 vs -1 */
    CHK_PAIR 0x109, 0x8000000000000000, 0xFFFFFFFFFFFFFFFF, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x10A, 0xFFFFFFFFFFFFFFFF, 0x8000000000000000, 0, 1, 0, 1, 0, 1
    CHK_PAIR 0x10B, 0xFFFFFFFFFFFFFFFE, 0xFFFFFFFFFFFFFFFF, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x10C, 0xFFFFFFFFFFFFFFFF, 0xFFFFFFFFFFFFFFFE, 0, 1, 0, 1, 0, 1

    /* Opposite signs: signed != unsigned */
    CHK_PAIR 0x10D, 0x8000000000000000, 0x0000000000000000, 0, 1, 1, 0, 0, 1
    CHK_PAIR 0x10E, 0x0000000000000000, 0x8000000000000000, 0, 1, 0, 1, 1, 0
    CHK_PAIR 0x10F, 0xFFFFFFFFFFFFFFFF, 0x0000000000000000, 0, 1, 1, 0, 0, 1
    CHK_PAIR 0x110, 0x0000000000000000, 0xFFFFFFFFFFFFFFFF, 0, 1, 0, 1, 1, 0
    CHK_PAIR 0x111, 0xFFFFFFFFFFFFFFFF, 0x7FFFFFFFFFFFFFFF, 0, 1, 1, 0, 0, 1
    CHK_PAIR 0x112, 0x7FFFFFFFFFFFFFFF, 0xFFFFFFFFFFFFFFFF, 0, 1, 0, 1, 1, 0

    /* Per-16-bit slice diffs (s0: bit 0, s1: bit 16, s2: bit 32, s3: bit 48) */
    CHK_PAIR 0x113, 0x0000000000000000, 0x0000000000000001, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x114, 0x0000000000000001, 0x0000000000000000, 0, 1, 0, 1, 0, 1
    CHK_PAIR 0x115, 0x0000000000000000, 0x0000000000010000, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x116, 0x0000000000010000, 0x0000000000000000, 0, 1, 0, 1, 0, 1
    CHK_PAIR 0x117, 0x0000000000000000, 0x0000000100000000, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x118, 0x0000000100000000, 0x0000000000000000, 0, 1, 0, 1, 0, 1
    CHK_PAIR 0x119, 0x0000000000000000, 0x0001000000000000, 0, 1, 1, 0, 1, 0
    CHK_PAIR 0x11A, 0x0001000000000000, 0x0000000000000000, 0, 1, 0, 1, 0, 1

    /* Opposite branch outcomes in the same 64-bit fetch pair:
     * Case A: slot0 NOT taken, slot1 TAKEN (both in EX sequentially from same pair) */
    li      s1, 0x120
    li      a0, 5
    li      a1, 10
    li      t0, 0
    .balign 8
    beq     a0, a1, fail        /* slot0: not taken */
    blt     a0, a1, 1f          /* slot1: taken */
    j       fail
1:
    /* Case B: slot0 TAKEN, slot1 NOT taken (slot1 must never execute) */
    li      s1, 0x121
    .balign 8
    blt     a0, a1, 2f          /* slot0: taken */
    beq     a0, a1, fail        /* slot1: must be squashed */
    j       fail
2:
    /* Case C: slot0 TAKEN, slot1 ALSO TAKEN (slot0 target must win!) */
    li      s1, 0x122
    .balign 8
    bne     a0, a1, 3f          /* slot0: taken -> 3f */
    bltu    a0, a1, fail        /* slot1: would go to fail if slot0 missed */
    j       fail
3:

/* ============================================================================
 * PART 2: Misaligned targets (+6) for all 6 branches + JAL, and JALR low bits
 * ============================================================================ */
part2:
    /* Raw B-type encodings for a0 (x10), a1 (x11), imm = +6 (bit1=1) */
    .equ ENC_BEQ_P6,  0x00b50363
    .equ ENC_BNE_P6,  0x00b51363
    .equ ENC_BLT_P6,  0x00b54363
    .equ ENC_BGE_P6,  0x00b55363
    .equ ENC_BLTU_P6, 0x00b56363
    .equ ENC_BGEU_P6, 0x00b57363
    .equ ENC_JAL_T0_P6, 0x006002ef

.macro CHK_MISAL_BR id, enc, va, vb, expect_trap, odd
    li      s1, \id
    li      a0, \va
    li      a1, \vb
    lla     s4, 1f
    addi    s5, s4, 6
    li      s6, \expect_trap
    mv      t3, s7
    .balign 8
    .if \odd
    nop
    .endif
1:
    .word   \enc
    li      s6, 0
    addi    t3, t3, \expect_trap
    bne     s7, t3, fail
.endm

    /* Test all 6 branch types x {taken->trap, not-taken->no trap} x {even, odd} */
    .irp odd, 0, 1
    CHK_MISAL_BR (0x200 + \odd*16 + 0),  ENC_BEQ_P6,  7,  7, 1, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 1),  ENC_BEQ_P6,  7,  8, 0, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 2),  ENC_BNE_P6,  7,  8, 1, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 3),  ENC_BNE_P6,  7,  7, 0, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 4),  ENC_BLT_P6, -5,  3, 1, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 5),  ENC_BLT_P6,  3, -5, 0, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 6),  ENC_BGE_P6,  3, -5, 1, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 7),  ENC_BGE_P6, -5,  3, 0, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 8),  ENC_BLTU_P6, 3, -5, 1, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 9),  ENC_BLTU_P6,-5,  3, 0, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 10), ENC_BGEU_P6,-5,  3, 1, \odd
    CHK_MISAL_BR (0x200 + \odd*16 + 11), ENC_BGEU_P6, 3, -5, 0, \odd

    /* Misaligned JAL: must trap and preserve rd (t0) */
    li      s1, (0x200 + \odd*16 + 12)
    li      t0, 0x55AA1234
    lla     s4, 1f
    addi    s5, s4, 6
    li      s6, 1
    mv      t3, s7
    .balign 8
    .if \odd
    nop
    .endif
1:
    .word   ENC_JAL_T0_P6
    li      s6, 0
    addi    t3, t3, 1
    bne     s7, t3, fail
    li      t1, 0x55AA1234
    bne     t0, t1, fail        /* rd must not be written on trap */
    .endr

    /* JALR: all 16 combinations of rs1[1:0] (r) x imm[1:0] (m) in even & odd slots */
.macro CHK_JALR_BITS id, r, m, odd
    li      s1, \id
    .if (((\r + \m) & 2) == 0)
    /* Aligned target: (base + r + m) & ~1 == 2f */
    lla     a0, 2f
    addi    a0, a0, (\r - ((\r + \m) & ~1))
    li      t0, 0
    lla     t4, 1f
    addi    t4, t4, 4           /* expected link PC */
    .balign 8
    .if \odd
    nop
    .endif
1:
    jalr    t0, \m(a0)
    j       fail
    .balign 8
2:
    bne     t0, t4, fail
    .else
    /* Misaligned target: (base + r + m) & ~1 == 1f + 6 (or base+2) */
    lla     a0, 2f
    addi    a0, a0, \r
    addi    s5, a0, \m
    andi    s5, s5, -2          /* cleared bit 0, bit 1 == 1 */
    lla     s4, 1f
    li      t0, 0x33CC7711
    li      s6, 1
    mv      t3, s7
    .balign 8
    .if \odd
    nop
    .endif
1:
    jalr    t0, \m(a0)
    li      s6, 0
    addi    t3, t3, 1
    bne     s7, t3, fail
    li      t1, 0x33CC7711
    bne     t0, t1, fail        /* rd must not be written on misaligned trap */
    j       3f
    .balign 8
2:
    j       fail
3:
    .endif
.endm

    .irp odd, 0, 1
    .irp r, 0, 1, 2, 3
    .irp m, 0, 1, 2, 3
    CHK_JALR_BITS (0x240 + \odd*32 + \r*4 + \m), \r, \m, \odd
    .endr
    .endr
    .endr

    /* JALR with back-to-back forwarding from ld (hit & miss), mul, and feq.d */
    li      s1, 0x280
    lla     t2, jalr_fwd_tgt
    addi    t2, t2, 3           /* rs1[1:0]=3, imm=1 -> sum[1:0]=00 aligned! */
    sd      t2, 0(s10)
    fence
    .balign 8
    ld      a0, 0(s10)
    jalr    t0, 1(a0)           /* odd slot, back-to-back after ld hit */
    j       fail
    .balign 8
jalr_fwd_tgt:
    /* Same after L1D miss (cbo.flush) */
    li      s1, 0x281
    addi    s9, s9, 64
    lla     t2, jalr_fwd_tgt2
    addi    t2, t2, 1           /* rs1[1:0]=1, imm=0 -> cleared bit 0 -> aligned! */
    sd      t2, 0(s9)
    cbo.flush (s9)
    fence
    .balign 8
    ld      a0, 0(s9)
    jalr    t0, 0(a0)           /* odd slot, back-to-back after ld miss */
    j       fail
    .balign 8
jalr_fwd_tgt2:
    /* Same after mul */
    li      s1, 0x282
    lla     t2, jalr_fwd_tgt3
    li      t3, 1
    .balign 8
    mul     a0, t2, t3
    jalr    t0, 0(a0)
    j       fail
    .balign 8
jalr_fwd_tgt3:

/* ============================================================================
 * PART 3: Immediate EX forwarding into branch rs1 & rs2 (ld, mul, FP cmp, wb_hold)
 * ============================================================================ */
part3:
    /* 3A. Immediately after ld (hit AND miss) into rs1, rs2, and both (even & odd) */
.macro CHK_LD_BR id, op, va, vb, exp, miss, swap_rs, odd
    li      s1, \id
    li      t5, \va
    li      t6, \vb
    .if \miss
    addi    s9, s9, 64
    mv      s3, s9
    .else
    mv      s3, s10
    .endif
    .if \swap_rs
    sd      t6, 0(s3)
    mv      a0, t5
    li      a1, 0
    .else
    sd      t5, 0(s3)
    mv      a1, t6
    li      a0, 0
    .endif
    .if \miss
    cbo.flush (s3)
    .endif
    fence
    .balign 8
    .if \odd
    /* ld at even (offset 0), branch at odd (offset 4) */
    .if \swap_rs
    ld      a1, 0(s3)
    .else
    ld      a0, 0(s3)
    .endif
    \op     a0, a1, 1f
    .else
    /* nop at offset 0, ld at offset 4, branch at offset 8 (even!) */
    nop
    .if \swap_rs
    ld      a1, 0(s3)
    .else
    ld      a0, 0(s3)
    .endif
    \op     a0, a1, 1f
    .endif
    li      t0, 0
    j       2f
1:
    li      t0, 1
2:
    li      t1, \exp
    bne     t0, t1, fail
.endm

    .irp miss, 0, 1
    .irp swap_rs, 0, 1
    .irp odd, 0, 1
    CHK_LD_BR (0x300 + \miss*32 + \swap_rs*16 + \odd*8 + 0), beq,  0x0001000000000005, 0x0001000000000005, 1, \miss, \swap_rs, \odd
    CHK_LD_BR (0x300 + \miss*32 + \swap_rs*16 + \odd*8 + 1), bne,  0x0001000000000005, 0x0000000000000005, 1, \miss, \swap_rs, \odd
    CHK_LD_BR (0x300 + \miss*32 + \swap_rs*16 + \odd*8 + 2), blt,  0x8000000000000001, 0x0000000000000001, 1, \miss, \swap_rs, \odd
    CHK_LD_BR (0x300 + \miss*32 + \swap_rs*16 + \odd*8 + 3), bge,  0x8000000000000001, 0x0000000000000001, 0, \miss, \swap_rs, \odd
    CHK_LD_BR (0x300 + \miss*32 + \swap_rs*16 + \odd*8 + 4), bltu, 0x00000000FFFFFFFF, 0x0000000100000000, 1, \miss, \swap_rs, \odd
    CHK_LD_BR (0x300 + \miss*32 + \swap_rs*16 + \odd*8 + 5), bgeu, 0x00000000FFFFFFFF, 0x0000000100000000, 0, \miss, \swap_rs, \odd
    .endr
    .endr
    .endr

    /* 3B. Two back-to-back loads (exercises ma_cap_vld_br capturing rs1 while waiting on rs2) */
    .irp miss, 0, 1
    .irp odd, 0, 1
    li      s1, (0x340 + \miss*4 + \odd*2)
    addi    s9, s9, 64
    mv      s3, s9
    li      t5, 0x8000000012345678
    li      t6, 0x7FFFFFFF12345678
    sd      t5, 0(s3)
    sd      t6, 8(s3)
    .if \miss
    cbo.flush (s3)
    .endif
    fence
    li      a0, 0
    li      a1, 0
    .balign 8
    .if \odd
    nop
    .endif
    ld      a0, 0(s3)
    ld      a1, 8(s3)
    blt     a0, a1, 1f          /* signed: negative < positive -> taken */
    j       fail
1:
    li      s1, (0x340 + \miss*4 + \odd*2 + 1)
    .if \miss
    cbo.flush (s3)
    fence
    .endif
    li      a0, 0
    li      a1, 0
    .balign 8
    .if \odd
    nop
    .endif
    ld      a0, 0(s3)
    ld      a1, 8(s3)
    bltu    a0, a1, fail        /* unsigned: 0x8000.. > 0x7FFF.. -> NOT taken */
    .endr
    .endr

    /* 3C. Immediately after mul / mulh / div into rs1 & rs2 (even & odd) */
.macro CHK_MUL_BR id, op, m1, m2, vb, exp, swap_rs, odd
    li      s1, \id
    li      t4, \m1
    li      t5, \m2
    li      t6, \vb
    .if \swap_rs
    mv      a0, t6
    li      a1, 0
    .else
    mv      a1, t6
    li      a0, 0
    .endif
    .balign 8
    .if \odd
    .if \swap_rs
    mul     a1, t4, t5
    .else
    mul     a0, t4, t5
    .endif
    \op     a0, a1, 1f
    .else
    nop
    .if \swap_rs
    mul     a1, t4, t5
    .else
    mul     a0, t4, t5
    .endif
    \op     a0, a1, 1f
    .endif
    li      t0, 0
    j       2f
1:
    li      t0, 1
2:
    li      t1, \exp
    bne     t0, t1, fail
.endm

    .irp swap_rs, 0, 1
    .irp odd, 0, 1
    CHK_MUL_BR (0x350 + \swap_rs*16 + \odd*8 + 0), beq,  0x10001, 0x10000, 0x100010000, 1, \swap_rs, \odd
    CHK_MUL_BR (0x350 + \swap_rs*16 + \odd*8 + 1), bne,  0x10001, 0x10000, 0x100000000, 1, \swap_rs, \odd
    CHK_MUL_BR (0x350 + \swap_rs*16 + \odd*8 + 2), blt,  -7, 9, -60, (1 - \swap_rs), \swap_rs, \odd
    CHK_MUL_BR (0x350 + \swap_rs*16 + \odd*8 + 3), bge,  -7, 9, -60, \swap_rs, \swap_rs, \odd
    CHK_MUL_BR (0x350 + \swap_rs*16 + \odd*8 + 4), bltu, -7, 9, 100, \swap_rs, \swap_rs, \odd
    CHK_MUL_BR (0x350 + \swap_rs*16 + \odd*8 + 5), bgeu, -7, 9, 100, (1 - \swap_rs), \swap_rs, \odd
    .endr
    .endr

    /* Also immediately after div (even & odd) */
    .irp odd, 0, 1
    li      s1, (0x370 + \odd)
    li      t4, -100
    li      t5, 7
    li      a1, -14             /* -100 / 7 == -14 */
    .balign 8
    .if !\odd
    nop
    .endif
    div     a0, t4, t5
    beq     a0, a1, 1f
    j       fail
1:
    .endr

    /* 3D. Immediately after FP compares (feq.d, flt.d, fle.d) and fmv.x.d (even & odd) */
    li      t0, 0x3FF0000000000000  /* +1.0 */
    li      t1, 0x4000000000000000  /* +2.0 */
    li      t2, 0xBFF0000000000000  /* -1.0 */
    li      t3, 0x7FF8000000000000  /* qNaN */
    fmv.d.x f0, t0
    fmv.d.x f1, t1
    fmv.d.x f2, t2
    fmv.d.x f3, t3

.macro CHK_FPCMP_BR id, fop, fs1, fs2, bop, cmpval, exp, swap_rs, odd
    li      s1, \id
    li      t6, \cmpval
    .if \swap_rs
    mv      a0, t6
    li      a1, 99
    .else
    mv      a1, t6
    li      a0, 99
    .endif
    .balign 8
    .if !\odd
    nop
    .endif
    .if \swap_rs
    \fop    a1, \fs1, \fs2
    .else
    \fop    a0, \fs1, \fs2
    .endif
    \bop    a0, a1, 1f
    li      t0, 0
    j       2f
1:
    li      t0, 1
2:
    li      t1, \exp
    bne     t0, t1, fail
.endm

    .irp swap_rs, 0, 1
    .irp odd, 0, 1
    /* feq.d: 1.0 == 1.0 -> 1; 1.0 == 2.0 -> 0; NaN == NaN -> 0 */
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 0), feq.d, f0, f0, beq,  1, 1, \swap_rs, \odd
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 1), feq.d, f0, f1, bne,  1, 1, \swap_rs, \odd
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 2), feq.d, f3, f3, beq,  0, 1, \swap_rs, \odd
    /* flt.d: -1.0 < 1.0 -> 1; 2.0 < 1.0 -> 0 */
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 3), flt.d, f2, f0, bne,  0, 1, \swap_rs, \odd
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 4), flt.d, f1, f0, beq,  0, 1, \swap_rs, \odd
    /* fle.d: 1.0 <= 1.0 -> 1; 2.0 <= -1.0 -> 0; NaN <= 1.0 -> 0 */
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 5), fle.d, f0, f0, bltu, 2, (1 - \swap_rs), \swap_rs, \odd
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 6), fle.d, f1, f2, bge,  0, 1, \swap_rs, \odd
    CHK_FPCMP_BR (0x380 + \swap_rs*32 + \odd*16 + 7), fle.d, f3, f0, blt,  1, (1 - \swap_rs), \swap_rs, \odd
    .endr
    .endr

    /* fmv.x.d with negative bit 63 (-1.0 = 0xBFF0...) right before signed/unsigned branch */
    .irp odd, 0, 1
    li      s1, (0x3C0 + \odd*2)
    li      a1, 0
    .balign 8
    .if !\odd
    nop
    .endif
    fmv.x.d a0, f2              /* 0xBFF0000000000000 -> negative signed, huge unsigned */
    blt     a0, a1, 1f
    j       fail
1:
    li      s1, (0x3C0 + \odd*2 + 1)
    .balign 8
    .if !\odd
    nop
    .endif
    fmv.x.d a0, f2
    bltu    a0, a1, fail
    .endr

    /* 3E. wb_hold active path (wb_hold_cap_br):
     * Long-latency L1D miss (ld t5) -> 1-cycle addi a0 overlaps MA and enters
     * wb_hold_data_q -> immediately followed by branch consuming BOTH a0 (via
     * wb_hold_cap_br) and t5 (via ma_cap_vld_br / MA_WB), in both even & odd! */
    .irp odd, 0, 1
    li      s1, (0x3D0 + \odd*4 + 0)
    addi    s9, s9, 64
    li      t2, 0x0000000100000000
    sd      t2, 0(s9)
    cbo.flush (s9)
    fence
    li      t3, 0x00000000FFFFFFFF
    li      a0, 0
    li      a1, 0
    .balign 8
    .if \odd
    nop
    .endif
    ld      a1, 0(s9)           /* miss -> ma_busy stays 1 for many cycles */
    addi    a0, t3, 1           /* 1-cycle INT overlaps MA -> held in wb_hold_data_q! */
    beq     a0, a1, 1f          /* consumes wb_hold_data_q (a0) and ld miss (a1)! */
    j       fail
1:
    li      s1, (0x3D0 + \odd*4 + 1)
    addi    s9, s9, 64
    li      t2, 0x8000000000000000
    sd      t2, 0(s9)
    cbo.flush (s9)
    fence
    li      t3, 0x7FFFFFFFFFFFFFFE
    .balign 8
    .if \odd
    nop
    .endif
    ld      a1, 0(s9)           /* miss: a1 = INT64_MIN */
    addi    a0, t3, 1           /* overlaps MA -> wb_hold_data_q = INT64_MAX */
    bltu    a0, a1, 2f          /* unsigned: INT64_MAX < INT64_MIN -> taken */
    j       fail
2:
    li      s1, (0x3D0 + \odd*4 + 2)
    addi    s9, s9, 64
    sd      t2, 0(s9)
    cbo.flush (s9)
    fence
    .balign 8
    .if \odd
    nop
    .endif
    ld      a1, 0(s9)           /* miss: a1 = INT64_MIN */
    addi    a0, t3, 1           /* wb_hold_data_q = INT64_MAX */
    blt     a0, a1, fail        /* signed: INT64_MAX < INT64_MIN -> NOT taken */
    .endr

/* ============================================================================
 * PART 4: L1I stall coverage (IF2+EX stall overlap, 2-way refill/hits, fence.i)
 *   L1I = 8 KiB, 2-way, 64B line -> 4 KiB (0x1000) way stride.
 *   We copy a small kernel into 0x80020000 (way 0), 0x80021000 (way 1), and
 *   0x80022000 (way eviction + refill), executing non-pairable even/odd bundles
 *   interleaved with EX-stalling ops (ld miss, mul, div, feq.d, csrr) and
 *   self-modifying fence.i.
 * ============================================================================ */
part4:
    li      s1, 0x400

    /* Copy l1i_kernel to three 4 KiB-aligned addresses sharing L1I set index */
    li      s2, 0x80020000      /* way 0 target */
    li      s3, 0x80021000      /* way 1 target (same L1I index) */
    li      s4, 0x80022000      /* 3rd line (forces eviction & refill) */

    lla     t0, l1i_kernel_start
    lla     t1, l1i_kernel_end
    mv      t2, s2
    mv      t3, s3
    mv      t4, s4
copy_loop:
    bgeu    t0, t1, copy_done
    lw      t5, 0(t0)
    sw      t5, 0(t2)
    sw      t5, 0(t3)
    sw      t5, 0(t4)
    addi    t0, t0, 4
    addi    t2, t2, 4
    addi    t3, t3, 4
    addi    t4, t4, 4
    j       copy_loop

copy_done:
    /* Patch each copy's tag immediate (addi a0, a0, <tag>) so we verify the
     * exact way/address executed, then fence.i */
    lla     t0, l1i_kernel_tag_off
    lla     t1, l1i_kernel_start
    sub     t0, t0, t1          /* byte offset of tag addi instruction */
    /* addi a0, a0, 0x111 / 0x222 / 0x333 */
    li      t5, 0x11150513
    add     t6, s2, t0
    sw      t5, 0(t6)
    li      t5, 0x22250513
    add     t6, s3, t0
    sw      t5, 0(t6)
    li      t5, 0x33350513
    add     t6, s4, t0
    sw      t5, 0(t6)
    fence.i

    /* Run 1: cold refill into Way 0, then cold refill into Way 1, then hit both
     * ways alternately, then evict with Way 2 and re-call Way 0 & Way 1 */
    li      s1, 0x401
    li      a2, 13
    li      a3, 7
    addi    s9, s9, 64
    li      t5, 42
    sd      t5, 0(s9)
    cbo.flush (s9)
    fence
    mv      a4, s9              /* miss address for kernel's ld */
    jalr    ra, 0(s2)           /* cold miss -> fills Way 0 */
    li      t0, (0x111 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    li      s1, 0x402
    addi    s9, s9, 64
    sd      t5, 0(s9)
    cbo.flush (s9)
    fence
    mv      a4, s9
    jalr    ra, 0(s3)           /* cold miss -> fills Way 1 (same set!) */
    li      t0, (0x222 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    /* Alternate hits in Way 0 and Way 1 while EX stalls overlap IF2 stalls */
    li      s5, 4
way_hit_loop:
    li      s1, 0x403
    addi    s9, s9, 64
    sd      t5, 0(s9)
    cbo.flush (s9)
    fence
    mv      a4, s9
    jalr    ra, 0(s2)           /* Way 0 hit */
    li      t0, (0x111 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    li      s1, 0x404
    addi    s9, s9, 64
    sd      t5, 0(s9)
    cbo.flush (s9)
    fence
    mv      a4, s9
    jalr    ra, 0(s3)           /* Way 1 hit */
    li      t0, (0x222 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    addi    s5, s5, -1
    bnez    s5, way_hit_loop

    /* Force eviction with 3rd line at 0x80022000, then re-fetch 0x80020000 */
    li      s1, 0x405
    mv      a4, s10
    sd      t5, 0(s10)
    fence
    jalr    ra, 0(s4)
    li      t0, (0x333 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    li      s1, 0x406
    jalr    ra, 0(s2)
    li      t0, (0x111 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    /* 4B. Self-modifying fence.i on BOTH way 0 (s2) and way 1 (s3) right after
     * EX-stalling mul + non-pairable pair */
    li      s1, 0x407
    lla     t0, l1i_kernel_tag_off
    lla     t1, l1i_kernel_start
    sub     t0, t0, t1
    li      t5, 0x44450513      /* addi a0, a0, 0x444 */
    add     t6, s2, t0
    li      t2, 0x55550513      /* addi a0, a0, 0x555 */
    add     t3, s3, t0
    .balign 8
    sw      t5, 0(t6)
    sw      t2, 0(t3)
    mul     t4, a2, a3          /* EX stall */
    add     t4, t4, a2          /* non-pairable pair -> IF2 stall overlaps EX stall */
    fence.i
    add     t4, t4, a3          /* non-pairable immediately after fence.i */
    jalr    ra, 0(s2)
    li      t0, (0x444 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    li      s1, 0x408
    jalr    ra, 0(s3)
    li      t0, (0x555 + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4)
    bne     a0, t0, fail

    /* All tests passed! */
    sd      zero, 8(s11)
    j       park

/* ============================================================================
 * L1I stall kernel (copied to 4 KiB-aligned addresses).
 * Deliberately places non-pairable even/odd ALU+ALU bundles directly behind
 * multi-cycle EX stalls (ld miss, mul, div, feq.d, csrr) across a 64B cache
 * line boundary so IF2 stall (if2_stall_req) overlaps EX stall and L1I refill!
 * Inputs:  a2=13, a3=7, a4=ptr to 42, f0=1.0
 * Returns: a0 = tag + 42 + 91 + 1 + 1 + 1 + 2 + 3 + 4
 * ============================================================================ */
    .balign 64
l1i_kernel_start:
    li      a0, 0
    /* ld miss + consumer (EX lu_wait stall) followed by non-pairable ALU+ALU */
    ld      t0, 0(a4)
    add     a0, a0, t0          /* stalls on ld miss; next pair has IF2 stall! */
    addi    a0, a0, 1
    addi    a0, a0, 2           /* non-pairable with previous even addi */
    /* mul (EX int_busy stall) followed by non-pairable ALU+ALU */
    mul     t1, a2, a3          /* 13 * 7 = 91 */
    add     a0, a0, t1
    /* div (long EX int_busy stall) followed by non-pairable ALU+ALU */
    div     t2, a2, a3          /* 13 / 7 = 1 */
    add     a0, a0, t2
    /* feq.d (EX fp_busy stall) followed by non-pairable ALU+ALU */
    feq.d   t3, f0, f0          /* 1 */
    add     a0, a0, t3
    /* csrr (EX csr_stall) across line boundary followed by non-pairable ALU+ALU */
    csrr    t4, mhartid         /* 0 */
    add     a0, a0, t4
    addi    a0, a0, 3
    addi    a0, a0, 4
    /* Cross into next 64B cache line so refill happens mid-kernel */
    .balign 64
l1i_kernel_tag_off:
    addi    a0, a0, 0           /* patched per copy */
    ret
    .balign 8
l1i_kernel_end:

fail:
    sd      s1, 8(s11)
park:
    wfi
    j       park
