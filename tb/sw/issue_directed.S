/*
 * Directed test for non-shifting dual-issue, FPR 2R per slot, and 5-bit sequence ordering:
 *   1. Even-PC and odd-PC R4-type FMA (fmadd.d/fmsub.d/fnmsub.d/fnmadd.d) with rs3 forwarding
 *   2. Odd-PC (slot 1 older) illegal instruction and misaligned load exceptions (younger slot 0 suppressed)
 *   3. Deterministic MSIP software interrupt during odd-PC execution
 *   4. Older L1D-miss load + younger integer ALU writing same rd (WAW) at even and odd alignments
 *   5. L1I refill overlap with EX stall (div/load-use), fence.i, and branch flush
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80080000     /* cold DDR scratch buffer */

    /* Enable FPU (mstatus.FS = Initial) */
    li      t0, 0x2000
    csrs    mstatus, t0

    /* Install trap handler */
    lla     t0, trap_handler
    csrw    mtvec, t0

    /* ----------------------------------------------------------------------
     * Test 1: Even-PC (slot 0) and Odd-PC (slot 1) FMA + rs3 forwarding
     *   f1 = 2.0, f2 = 3.0, f3 = 5.0
     *   fmadd.d  f4, f1, f2, f3  => 2*3 + 5 = 11.0
     *   fmsub.d  f5, f1, f2, f3  => 2*3 - 5 =  1.0
     *   fnmsub.d f6, f1, f2, f3  => -(2*3) + 5 = -1.0
     *   fnmadd.d f7, f1, f2, f3  => -(2*3) - 5 = -11.0
     * ---------------------------------------------------------------------- */
    li      t0, 2
    fcvt.d.l f1, t0
    li      t0, 3
    fcvt.d.l f2, t0
    li      t0, 5
    fcvt.d.l f3, t0

    /* Even-PC FMA (slot 0) */
    .balign 8
    fmadd.d  f4, f1, f2, f3
    fcvt.l.d t1, f4, rtz
    li       t2, 11
    bne      t1, t2, fail_t1

    .balign 8
    fmsub.d  f5, f1, f2, f3
    fcvt.l.d t1, f5, rtz
    li       t2, 1
    bne      t1, t2, fail_t1

    /* Odd-PC FMA (slot 1) */
    .balign 8
    nop
    fmadd.d  f4, f1, f2, f3
    fcvt.l.d t1, f4, rtz
    li       t2, 11
    bne      t1, t2, fail_t1

    .balign 8
    nop
    fmsub.d  f5, f1, f2, f3
    fcvt.l.d t1, f5, rtz
    li       t2, 1
    bne      t1, t2, fail_t1

    .balign 8
    nop
    fnmsub.d f6, f1, f2, f3
    fcvt.l.d t1, f6, rtz
    li       t2, -1
    bne      t1, t2, fail_t1

    .balign 8
    nop
    fnmadd.d f7, f1, f2, f3
    fcvt.l.d t1, f7, rtz
    li       t2, -11
    bne      t1, t2, fail_t1

    /* Back-to-back rs3 forwarding into odd-PC FMA (fadd.d -> fmadd.d) */
    .balign 8
    fadd.d   f8, f1, f2         /* f8 = 5.0 (even) */
    fmadd.d  f9, f1, f2, f8     /* f9 = 2*3 + 5 = 11.0 (odd, rs3 fwd) */
    fcvt.l.d t1, f9, rtz
    li       t2, 11
    bne      t1, t2, fail_t1

    /* Load-use rs3 forwarding into odd-PC FMA (fld -> fmadd.d) */
    fsd      f3, 0(s10)
    .balign 8
    fld      f10, 0(s10)        /* even */
    fmadd.d  f11, f2, f2, f10   /* odd: 3*3 + 5 = 14.0 */
    fcvt.l.d t1, f11, rtz
    li       t2, 14
    bne      t1, t2, fail_t1

    li       t0, 1
    sd       t0, 0(s11)

    /* ----------------------------------------------------------------------
     * Test 2: Odd-PC (slot 1 older) exceptions — younger slot 0 must not commit
     * ---------------------------------------------------------------------- */
    li       s2, 0              /* sentinel modified only if younger slot 0 leaks */
    li       s3, 0              /* trap count */
    .balign 8
    nop                         /* even: solo */
odd_ill_pc:
    .word    0xffffffff         /* odd (slot 1 older): illegal instruction */
    addi     s2, s2, 1          /* even (slot 0 younger): MUST be suppressed */
    li       t0, 1
    bne      s3, t0, fail_t2
    bnez     s2, fail_t2
    lla      t0, odd_ill_pc
    bne      s4, t0, fail_t2    /* s4 = saved mepc */
    li       t0, 2
    bne      s5, t0, fail_t2    /* s5 = saved mcause == 2 (illegal) */

    /* Odd-PC misaligned load (slot 1 older) + younger slot 0 addi */
    li       s2, 0
    li       s3, 0
    addi     t3, s10, 1         /* unaligned address */
    .balign 8
    nop
odd_misal_pc:
    ld       t4, 0(t3)          /* odd: load address misaligned (cause 4) */
    addi     s2, s2, 1          /* even: MUST be suppressed */
    li       t0, 1
    bne      s3, t0, fail_t2
    bnez     s2, fail_t2
    lla      t0, odd_misal_pc
    bne      s4, t0, fail_t2
    li       t0, 4
    bne      s5, t0, fail_t2

    li       t0, 2
    sd       t0, 0(s11)

    /* ----------------------------------------------------------------------
     * Test 3: Older L1D-miss load + younger INT same-rd WAW (even & odd)
     * ---------------------------------------------------------------------- */
    li       t0, 0x11112222
    sd       t0, 0x100(s10)
    sd       t0, 0x200(s10)
    /* Evict line 0x100(s10) by touching conflicting sets */
    li       t1, 0x4000
    add      t2, s10, t1
    ld       t5, 0x100(t2)
    li       t1, 0x8000
    add      t2, s10, t1
    ld       t5, 0x100(t2)
    li       t1, 0xc000
    add      t2, s10, t1
    ld       t5, 0x100(t2)
    li       t1, 0x10000
    add      t2, s10, t1
    ld       t5, 0x100(t2)

    /* Even-PC cold load + odd-PC same-rd addi */
    .balign 8
    ld       t6, 0x100(s10)
    addi     t6, zero, 0x5a5
    li       t2, 0x5a5
    bne      t6, t2, fail_t3

    /* Evict line 0x200(s10) */
    li       t1, 0x4000
    add      t2, s10, t1
    ld       t5, 0x200(t2)
    li       t1, 0x8000
    add      t2, s10, t1
    ld       t5, 0x200(t2)
    li       t1, 0xc000
    add      t2, s10, t1
    ld       t5, 0x200(t2)
    li       t1, 0x10000
    add      t2, s10, t1
    ld       t5, 0x200(t2)

    /* Odd-PC cold load + even-PC same-rd addi */
    .balign 8
    nop
    ld       t6, 0x200(s10)
    addi     t6, zero, 0x3c3
    li       t2, 0x3c3
    bne      t6, t2, fail_t3

    li       t0, 3
    sd       t0, 0(s11)

    /* ----------------------------------------------------------------------
     * Test 4: Deterministic MSIP software IRQ during odd-PC loop
     * ---------------------------------------------------------------------- */
    li       s6, 0              /* irq counter */
    li       t0, 0x8
    csrs     mie, t0            /* MSIE */
    csrs     mstatus, t0        /* MIE */
    li       t1, 0x02000000     /* CLINT MSIP hart 0 */
    li       t2, 1
    sw       t2, 0(t1)          /* trigger MSIP */
    li       s7, 0
    li       t3, 32
    .balign 8
    nop
irq_loop:
    addi     s7, s7, 1
    addi     t3, t3, -1
    bnez     t3, irq_loop
    li       t0, 0x8
    csrc     mstatus, t0
    beqz     s6, fail_t4
    li       t0, 32
    bne      s7, t0, fail_t4

    li       t0, 4
    sd       t0, 0(s11)

    /* ----------------------------------------------------------------------
     * Test 5: Stall x refill_done, Stall x fence.i, Stall x flush
     * ---------------------------------------------------------------------- */
    li       a1, 1000003
    li       a2, 7
    li       s8, 0
    .balign 64
    /* Force cold L1I line refill right while div (EX stall) is in flight */
    div      a3, a1, a2
    addi     s8, s8, 1
    div      a4, a1, a2
    ld       a5, 0(s10)
    addi     s8, s8, 1
    /* Non-pairable pair crossing into cold 64B line with fence.i & branch */
    .balign 64
    addi     s8, s8, 1
    addi     s8, s8, 1
    fence.i
    .balign 8
    nop
    addi     s8, s8, 1
    beq      zero, zero, branch_odd_target
    addi     s8, s8, 99         /* MUST be flushed */
    .balign 64
    nop
branch_odd_target:
    addi     s8, s8, 1          /* odd branch target (slot 1) */
    ld       a6, 0(s10)         /* even (slot 0) */
    addi     s8, s8, 1          /* odd */
    addi     s8, s8, 1          /* even */
    li       t0, 8
    bne      s8, t0, fail_t5

    li       t0, 5
    sd       t0, 0(s11)

    /* PASS exit */
    sd       zero, 8(s11)
    j        park_hart1

fail_t1:
    li       t0, 0x101
    sd       t0, 8(s11)
    j        park_hart1
fail_t2:
    li       t0, 0x102
    sd       t0, 8(s11)
    j        park_hart1
fail_t3:
    li       t0, 0x103
    sd       t0, 8(s11)
    j        park_hart1
fail_t4:
    li       t0, 0x104
    sd       t0, 8(s11)
    j        park_hart1
fail_t5:
    li       t0, 0x105
    sd       t0, 8(s11)
    j        park_hart1

.balign 8
trap_handler:
    csrr     s4, mepc
    csrr     s5, mcause
    bltz     s5, handle_irq
    addi     s3, s3, 1
    addi     t0, s4, 8          /* skip faulting inst + suppressed younger inst */
    csrw     mepc, t0
    mret
handle_irq:
    li       t0, 0x02000000
    sw       zero, 0(t0)        /* clear MSIP */
    addi     s6, s6, 1
    mret

park_hart1:
    wfi
    j        park_hart1
