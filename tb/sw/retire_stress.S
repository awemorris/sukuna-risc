/*
 * Single-hart deterministic retire-stream stress test for Sukuna memory pipeline.
 * Covers:
 *   1. ld(miss) + jal/jalr (ra check), misaligned branch target, mul/div/sll, FP/fflags, minstret
 *   2. Faulting ld (cached DECERR & Sv39 page fault) + younger cached/uncached sd (dist 1..3)
 *      and addi double-execution check
 *   3. Back-to-back ld + addi burst under deterministic software interrupt (MSIP)
 *   4. ld(hit); ld(miss); add(uses ld1), load-use dist 1..4, same-rd WAW
 *   5. sd->ld dist 1..3 x byte/half/word/dword overlaps, ld(miss)+same-line sd->ld, sbuf-full burst
 *   6. ld1(L1D miss) + ld2(DTLB miss -> page fault)
 */

.macro evict_line base, off
    li      t0, 0x1000
    add     t0, \base, t0
    ld      t0, \off(t0)
    li      t1, 0x2000
    add     t1, \base, t1
    ld      t1, \off(t1)
.endm

.section .text.init
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80060000     /* scratch DDR buffer (cold lines) */
    li      s9,  0x8007F000     /* forbidden cached guard address */
    li      s8,  0x10000300     /* forbidden uncached guard MMIO */

    /* Enable FPU (mstatus.FS = 01 Initial) */
    li      t0, (1 << 13)
    csrs    mstatus, t0
    csrw    fcsr, zero

    /* Install trap handler */
    li      s5, 0
    lla     t0, trap_handler
    csrw    mtvec, t0

    /* Initialize guard word to sentinel */
    li      t0, 0xDEADBEEF12345678
    sd      t0, 0(s9)
    /* Initialize scratch lines with distinct patterns */
    li      t0, 0
    li      t1, 0x4000
1:
    add     t2, s10, t0
    li      t3, 0xA5A5000000000000
    or      t3, t3, t0
    sd      t3, 0(t2)
    addi    t0, t0, 8
    blt     t0, t1, 1b
    fence   rw, rw

    /* =====================================================================
     * TEST 1: ld(miss) + jal/jalr (ra), br_misal, mul/div/sll, FP/fflags, minstret
     * ===================================================================== */
    /* Evict line at s10+0x0000 by touching 2 other ways at same set (stride 4 KiB) */
    evict_line s10, 0x000
    /* Now s10+0 is an L1D miss! Follow immediately with jal and check ra */
    li      ra, 0
    ld      a0, 0(s10)
    jal     ra, t1_jal_target
t1_jal_ret:
    lla     t2, t1_jal_ret
    bne     ra, t2, fail_test
    li      t3, 0xA5A5000000000000
    bne     a0, t3, fail_test

    /* ld(miss) + jalr */
    evict_line s10, 0x040
    lla     t4, t1_jalr_target
    li      ra, 0
    ld      a0, 0x40(s10)
    jalr    ra, 0(t4)
t1_jalr_ret:
    lla     t2, t1_jalr_ret
    bne     ra, t2, fail_test

    /* ld(miss) + mul / div / sll */
    evict_line s10, 0x080
    li      t2, 7
    li      t3, 13
    li      t4, 100
    ld      a0, 0x80(s10)
    mul     a1, t2, t3          /* 91 */
    div     a2, t4, t2          /* 14 */
    sll     a3, t3, t2          /* 13 << 7 = 1664 */
    li      t5, 91
    bne     a1, t5, fail_test
    li      t5, 14
    bne     a2, t5, fail_test
    li      t5, 1664
    bne     a3, t5, fail_test

    /* ld(miss) + FP op (fdiv.d sets NX fflag) */
    evict_line s10, 0x0C0
    li      t2, 1
    li      t3, 3
    fcvt.d.l f1, t2
    fcvt.d.l f2, t3
    csrw    fflags, zero
    ld      a0, 0xC0(s10)
    fdiv.d  f3, f1, f2          /* 1.0/3.0 -> NX (bit 0) */
    frflags t4
    andi    t4, t4, 1
    beqz    t4, fail_test

    /* ld(miss) + misaligned branch target (cause 0) */
    evict_line s10, 0x100
    li      s0, 0               /* trap counter */
    li      s1, 0               /* last mcause */
    lla     t2, t1_misal_ok
    ori     t3, t2, 2           /* misaligned target (bit 1 = 1) */
    ld      a0, 0x100(s10)
    jr      t3
    nop
t1_misal_ok:
    li      t4, 1
    bne     s0, t4, fail_test
    bnez    s1, fail_test       /* cause 0 = inst addr misaligned */

    /* minstret sanity check across ld + addi sequence */
    nop
    nop
    csrr    t0, minstret
    ld      a0, 0(s10)
    addi    a1, a0, 1
    addi    a2, a1, 1
    addi    a3, a2, 1
    nop
    nop
    csrr    t1, minstret
    sub     t1, t1, t0
    li      t2, 7               /* csrr + ld + 3*addi + 2*nop = 7 insts */
    bne     t1, t2, fail_test

    li      t0, 1
    sd      t0, 0(s11)

    /* =====================================================================
     * TEST 2: Faulting ld (DECERR & Sv39 Page Fault) + younger sd (dist 1..3)
     *         + addi double-execution check
     * ===================================================================== */
    li      t6, 0x80F00000      /* DECERR fault window */
    li      t5, 0xBAD00000BAD00000

    /* 2a. DECERR ld + dist 1: addi (must NOT execute) + cached sd (must NOT write) */
    li      s0, 0
    li      a4, 0
    lla     s2, t2a_resume
    ld      a0, 0(t6)           /* DECERR -> Load Access Fault (cause 5) */
    addi    a4, a4, 1
    sd      t5, 0(s9)
    sd      t5, 0(s8)
t2a_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 5
    bne     s1, t0, fail_test
    bnez    a4, fail_test       /* addi must NOT have executed */
    ld      t0, 0(s9)
    li      t1, 0xDEADBEEF12345678
    bne     t0, t1, fail_test   /* guard must be untouched */

    /* 2b. DECERR ld + dist 1 cached sd, dist 2 uncached sd */
    li      s0, 0
    lla     s2, t2b_resume
    ld      a0, 0x40(t6)
    sd      t5, 0(s9)
    sd      t5, 0(s8)
t2b_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    ld      t0, 0(s9)
    li      t1, 0xDEADBEEF12345678
    bne     t0, t1, fail_test

    /* 2c. DECERR ld + dist 3 cached sd */
    li      s0, 0
    li      a4, 0
    lla     s2, t2c_resume
    ld      a0, 0x80(t6)
    addi    a4, a4, 1
    addi    a4, a4, 2
    sd      t5, 0(s9)
t2c_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    bnez    a4, fail_test
    ld      t0, 0(s9)
    li      t1, 0xDEADBEEF12345678
    bne     t0, t1, fail_test

    /* 2d. Sv39 Load Page Fault (cause 13) + dist 1..3 addi & sd */
    /* Build minimal Sv39 PT at 0x80080000: map 0x80000000..0x800FFFFF valid, 0x80200000 unmapped! */
    li      t0, 0x80080000
    li      t1, 0
    li      t2, 12288
1:  add     t3, t0, t1
    sd      zero, 0(t3)
    addi    t1, t1, 8
    blt     t1, t2, 1b
    /* L2[0] = 1GiB gigapage 0x00000000 (MMIO/CLINT) */
    li      t1, 0xCF
    sd      t1, 0(t0)
    /* L2[2] -> L1 at 0x80081000 */
    li      t1, (0x80081000 >> 12) << 10 | 0x01
    sd      t1, 16(t0)
    /* L1[0] -> L0 at 0x80082000 (covers 0x80000000..0x801FFFFF) */
    li      t0, 0x80081000
    li      t1, (0x80082000 >> 12) << 10 | 0x01
    sd      t1, 0(t0)
    /* L1[7] = 2MiB megapage 0x80E00000..0x80FFFFFF (covers DECERR window 0x80F00000) */
    li      t1, (0x80E00 << 10) | 0xDF
    sd      t1, 56(t0)
    /* L0[0..255]: 4 KiB pages for 0x80000000..0x800FFFFF; L0[256..511] left invalid (page fault!) */
    li      t0, 0x80082000
    li      t1, 0
    li      t2, 256
2:  li      t3, 0x80000
    add     t3, t3, t1
    slli    t3, t3, 10
    ori     t3, t3, 0xFF        /* D|A|G|U|X|W|R|V */
    slli    t4, t1, 3
    add     t4, t0, t4
    sd      t3, 0(t4)
    addi    t1, t1, 1
    blt     t1, t2, 2b
    fence   rw, rw

    li      t0, (8 << 60) | (0x80080000 >> 12)
    csrw    satp, t0
    sfence.vma zero, zero
    /* Enable MPRV=1, MPP=01 (S-mode) for data accesses */
    li      t0, (1 << 17) | (1 << 11)
    csrs    mstatus, t0

    li      t6, 0x80100000      /* unmapped in L0[256] -> Load Page Fault (cause 13) */
    li      s0, 0
    li      a4, 0
    lla     s2, t2d_resume
    ld      a0, 0(t6)
    addi    a4, a4, 1
    sd      t5, 0(s9)
    sd      t5, 0(s8)
t2d_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 13
    bne     s1, t0, fail_test
    bnez    a4, fail_test
    ld      t0, 0(s9)
    li      t1, 0xDEADBEEF12345678
    bne     t0, t1, fail_test

    /* =====================================================================
     * TEST 6 (while Sv39 MPRV is on!): ld1(L1D miss) + ld2(DTLB miss -> page fault)
     * ===================================================================== */
    evict_line s10, 0x140
    sfence.vma zero, zero       /* flush DTLB so ld2 misses DTLB -> PTW -> fault */
    /* Pre-warm s10+0x140 page in DTLB by touching s10+0x100 (different line, same page) */
    ld      t0, 0x100(s10)
    li      t4, 0x1000
    add     t4, t6, t4          /* 0x80101000: unmapped page */
    li      s0, 0
    li      a4, 0
    lla     s2, t6_resume
    ld      a0, 0x140(s10)      /* L1D miss (DTLB hit) */
    ld      a1, 0(t4)           /* DTLB miss -> PTW -> Load Page Fault (13) */
    addi    a4, a4, 1
    sd      t5, 0(s9)
t6_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 13
    bne     s1, t0, fail_test
    bnez    a4, fail_test
    li      t0, 0xA5A5000000000140
    bne     a0, t0, fail_test   /* older ld1 MUST have committed its value! */
    ld      t0, 0(s9)
    li      t1, 0xDEADBEEF12345678
    bne     t0, t1, fail_test

    /* Disable MPRV */
    li      t0, (1 << 17)
    csrc    mstatus, t0

    li      t0, 2
    sd      t0, 0(s11)

    /* =====================================================================
     * TEST 3: Back-to-back ld + addi burst while MSIP software IRQ triggers
     * ===================================================================== */
    li      s0, 0
    li      s3, 0x02000000      /* CLINT MSIP[0] */
    li      t0, 0x08            /* MSIE */
    csrs    mie, t0
    li      t0, 1
    sw      t0, 0(s3)           /* pend MSIP[0] before enabling MIE */
    li      a4, 0
    li      a5, 0
    li      a6, 0
    li      a7, 0
    csrsi   mstatus, 8          /* enable MIE -> IRQ arrives during ld burst! */
    ld      t1, 0x00(s10)
    addi    a4, a4, 1
    ld      t2, 0x08(s10)
    addi    a5, a5, 1
    ld      t3, 0x10(s10)
    addi    a6, a6, 1
    ld      t4, 0x18(s10)
    addi    a7, a7, 1
    csrci   mstatus, 8
    /* Verify IRQ fired once, all 4 loads intact, all 4 addis executed exactly once! */
    li      t0, 1
    bne     s0, t0, fail_test
    bne     a4, t0, fail_test
    bne     a5, t0, fail_test
    bne     a6, t0, fail_test
    bne     a7, t0, fail_test
    li      t0, 0xA5A5000000000000
    bne     t1, t0, fail_test
    li      t0, 0xA5A5000000000008
    bne     t2, t0, fail_test
    li      t0, 0xA5A5000000000010
    bne     t3, t0, fail_test
    li      t0, 0xA5A5000000000018
    bne     t4, t0, fail_test

    li      t0, 3
    sd      t0, 0(s11)

    /* =====================================================================
     * TEST 4: ld(hit); ld(miss); add(uses ld1), load-use dist 1..4, same-rd WAW
     * ===================================================================== */
    /* Warm s10+0x200, evict s10+0x240 */
    evict_line s10, 0x240
    ld      t0, 0x200(s10)      /* warm */
    /* ld(hit); ld(miss); add using ld1! */
    ld      a0, 0x200(s10)      /* hit */
    ld      a1, 0x240(s10)      /* miss */
    add     a2, a0, a0          /* uses ld1 while ld2 is missing */
    li      t0, 0xA5A5000000000200
    add     t1, t0, t0
    bne     a2, t1, fail_test
    li      t0, 0xA5A5000000000240
    bne     a1, t0, fail_test

    /* Load-use dist 1..4 */
    ld      a0, 0x200(s10)
    addi    a1, a0, 1
    ld      a2, 0x208(s10)
    nop
    addi    a3, a2, 2
    ld      a4, 0x210(s10)
    nop
    nop
    addi    a5, a4, 3
    ld      a6, 0x218(s10)
    nop
    nop
    nop
    addi    a7, a6, 4
    li      t0, 0xA5A5000000000201
    bne     a1, t0, fail_test
    li      t0, 0xA5A500000000020A
    bne     a3, t0, fail_test
    li      t0, 0xA5A5000000000213
    bne     a5, t0, fail_test
    li      t0, 0xA5A500000000021C
    bne     a7, t0, fail_test

    /* Same-rd WAW: ld(miss) -> ld(hit) to same rd, and ld(miss) -> addi to same rd */
    evict_line s10, 0x280
    ld      a0, 0x280(s10)      /* miss */
    ld      a0, 0x200(s10)      /* hit, younger -> must win! */
    li      t0, 0xA5A5000000000200
    bne     a0, t0, fail_test

    evict_line s10, 0x280
    ld      a0, 0x280(s10)      /* miss */
    li      a0, 0x1234          /* younger ALU to same rd -> must win! */
    li      t0, 0x1234
    bne     a0, t0, fail_test

    li      t0, 4
    sd      t0, 0(s11)

    /* =====================================================================
     * TEST 5: sd->ld dist 1..3 x byte/half/word/dword overlaps,
     *         ld(miss)+same-line sd->ld, sbuf-full 16-store burst
     * ===================================================================== */
    li      s4, 0x80068000
    li      t0, 0x0123456789ABCDEF
    sd      t0, 0(s4)
    /* dist 1: sd -> ld, sb -> ld, sh -> lw, sw -> lh */
    li      t1, 0x1122334455667788
    sd      t1, 0(s4)
    ld      a0, 0(s4)
    bne     a0, t1, fail_test

    li      t2, 0xEE
    sb      t2, 3(s4)
    ld      a0, 0(s4)
    li      t3, 0x11223344EE667788
    bne     a0, t3, fail_test

    li      t2, 0xBEEF
    sh      t2, 2(s4)
    lwu     a0, 0(s4)
    li      t3, 0xBEEF7788
    bne     a0, t3, fail_test

    /* dist 2 & 3 */
    li      t2, 0xCAFEBABE
    sw      t2, 4(s4)
    nop
    lhu     a0, 6(s4)
    li      t3, 0xCAFE
    bne     a0, t3, fail_test

    li      t2, 0x77
    sb      t2, 0(s4)
    nop
    nop
    lbu     a0, 0(s4)
    bne     a0, t2, fail_test

    /* ld(miss) + same-line sd -> ld */
    evict_line s4, 0x000
    li      t2, 0xFEDCBA9876543210
    ld      a0, 0(s4)           /* miss */
    sd      t2, 8(s4)           /* same line! */
    ld      a1, 8(s4)           /* must see new value */
    bne     a1, t2, fail_test

    /* sbuf-full burst: 16 back-to-back stores across lines + readback */
    li      t0, 0
    li      t1, 16
1:
    slli    t2, t0, 6
    add     t3, s4, t2
    addi    t4, t0, 0x100
    sd      t4, 0(t3)
    addi    t0, t0, 1
    blt     t0, t1, 1b

    li      t0, 0
2:
    slli    t2, t0, 6
    add     t3, s4, t2
    ld      a0, 0(t3)
    addi    t4, t0, 0x100
    bne     a0, t4, fail_test
    addi    t0, t0, 1
    blt     t0, t1, 2b

    li      t0, 5
    sd      t0, 0(s11)

    /* =====================================================================
     * TEST 7: Pipelined MA Fault, WAW, Post-Fault Store Kill, & Dependent Load Scenarios (a)-(d)
     * ===================================================================== */
    li      s7, 0x80F00000      /* cached DECERR region (FAULT_BASE) */
    /* Prepare 3 cached guard words at 0(s9), 8(s9), 16(s9) */
    li      t1, 0xDEADBEEF12345678
    sd      t1, 0(s9)
    sd      t1, 8(s9)
    sd      t1, 16(s9)
    fence   rw, rw
    li      t5, 0xBAD0BAD0BAD0BAD0

    /* (a) 4 in-flight S0..S2B followed by ALU + oldest gets DECERR */
    li      s0, 0
    li      a4, 0
    li      t1, 0x1111
    li      t2, 0x2222
    li      t3, 0x3333
    li      t4, 0x4444
    lla     s2, t7a_resume
    ld      t1, 0(s7)           /* oldest: DECERR (cause 5) */
    ld      t2, 0x00(s10)       /* 2nd in-flight */
    ld      t3, 0x08(s10)       /* 3rd in-flight */
    ld      t4, 0x10(s10)       /* 4th in-flight */
    addi    a4, a4, 1           /* ALU after 4 in-flight MAs -> must NOT commit! */
t7a_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 5
    bne     s1, t0, fail_test
    bnez    a4, fail_test
    li      t0, 0x2222
    bne     t2, t0, fail_test
    li      t0, 0x3333
    bne     t3, t0, fail_test
    li      t0, 0x4444
    bne     t4, t0, fail_test

    /* (a2) 4 in-flight with 3 younger stores after oldest DECERR + ALU */
    li      s0, 0
    li      a4, 0
    lla     s2, t7a2_resume
    ld      t1, 0(s7)           /* oldest: DECERR (cause 5) */
    sd      t5, 0(s9)           /* 2nd: must NOT reach L1D/sbuf */
    sd      t5, 8(s9)           /* 3rd: must NOT reach L1D/sbuf */
    sd      t5, 16(s9)          /* 4th: must NOT reach L1D/sbuf */
    addi    a4, a4, 1
t7a2_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 5
    bne     s1, t0, fail_test
    bnez    a4, fail_test
    li      t1, 0xDEADBEEF12345678
    ld      t0, 0(s9)
    bne     t0, t1, fail_test
    ld      t0, 8(s9)
    bne     t0, t1, fail_test
    ld      t0, 16(s9)
    bne     t0, t1, fail_test

    /* (b) ld1 a0; add a0; ld2 fault (both DECERR and S1 misaligned fault) */
    evict_line s10, 0x2C0
    li      s0, 0
    li      a0, 0
    li      a4, 0
    lla     s2, t7b1_resume
    ld      a0, 0x2C0(s10)      /* ld1 a0 (L1D miss) */
    addi    a0, zero, 0x555     /* WAW ALU to a0 (older than ld2!) */
    ld      a1, 0(s7)           /* ld2 DECERR fault (cause 5) */
    addi    a4, a4, 1
t7b1_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 5
    bne     s1, t0, fail_test
    li      t0, 0x555
    bne     a0, t0, fail_test   /* older addi a0 MUST have committed! */
    bnez    a4, fail_test

    evict_line s10, 0x2C0
    li      s0, 0
    li      a0, 0
    li      a4, 0
    lla     s2, t7b2_resume
    ld      a0, 0x2C0(s10)      /* ld1 a0 (L1D miss) */
    addi    a0, zero, 0x666     /* WAW ALU to a0 (older than ld2!) */
    ld      a1, 1(s10)          /* ld2 S1 misaligned fault (cause 4) */
    addi    a4, a4, 1
t7b2_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 4
    bne     s1, t0, fail_test
    li      t0, 0x666
    bne     a0, t0, fail_test   /* older addi a0 MUST have committed! */
    bnez    a4, fail_test

    /* (c) 1..3 stores immediately after S1 fault (misaligned & Sv39 page fault) */
    li      s0, 0
    lla     s2, t7c1_resume
    ld      a0, 1(s10)          /* S1 misaligned fault (cause 4) */
    sd      t5, 0(s9)           /* store +1: must NOT enter L1D/sbuf */
    sd      t5, 8(s9)           /* store +2: must NOT enter L1D/sbuf */
    sd      t5, 16(s9)          /* store +3: must NOT enter L1D/sbuf */
t7c1_resume:
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 4
    bne     s1, t0, fail_test
    li      t1, 0xDEADBEEF12345678
    ld      t0, 0(s9)
    bne     t0, t1, fail_test
    ld      t0, 8(s9)
    bne     t0, t1, fail_test
    ld      t0, 16(s9)
    bne     t0, t1, fail_test

    /* (c2) S1 Sv39 page fault immediately followed by 3 cached stores */
    li      t0, (1 << 17) | (1 << 11)
    csrs    mstatus, t0         /* re-enable MPRV=1, MPP=S (satp still configured) */
    li      t6, 0x80100000      /* unmapped page -> Load Page Fault (13) */
    li      s0, 0
    lla     s2, t7c2_resume
    ld      a0, 0(t6)           /* S1 DTLB page fault */
    sd      t5, 0(s9)           /* store +1 */
    sd      t5, 8(s9)           /* store +2 */
    sd      t5, 16(s9)          /* store +3 */
t7c2_resume:
    li      t0, (1 << 17)
    csrc    mstatus, t0         /* disable MPRV */
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 13
    bne     s1, t0, fail_test
    li      t1, 0xDEADBEEF12345678
    ld      t0, 0(s9)
    bne     t0, t1, fail_test
    ld      t0, 8(s9)
    bne     t0, t1, fail_test
    ld      t0, 16(s9)
    bne     t0, t1, fail_test

    /* (d) ld using address produced by missing ld (both hit & miss on 2nd ld) */
    addi    t0, s4, 0x40
    sd      t0, 0(s4)
    li      t2, 0x13579BDF2468ACE0
    sd      t2, 0x40(s4)
    fence   rw, rw
    /* Case d1: 1st ld misses, 2nd ld hits */
    evict_line s4, 0x000
    ld      a0, 0(s4)           /* miss -> produces address s4+0x40 */
    ld      a1, 0(a0)           /* uses a0 immediately! */
    bne     a1, t2, fail_test
    /* Case d2: 1st ld misses, 2nd ld also misses */
    evict_line s4, 0x000
    evict_line s4, 0x040
    ld      a0, 0(s4)           /* miss -> produces address s4+0x40 */
    ld      a1, 0(a0)           /* miss using a0 immediately! */
    bne     a1, t2, fail_test

    li      t0, 7
    sd      t0, 0(s11)

    /* =====================================================================
     * TEST 8: Oldest DECERR + younger DTLB miss (valid page & unmapped page);
     *         trap handler touches same/valid page while killed walk completes
     * ===================================================================== */
    li      t3, 0x80065000      /* valid mapped 4 KiB page */
    li      t4, 0x55AA12349876CAFE
    sd      t4, 0(t3)
    fence   rw, rw

    /* Enable Sv39 SUM=1, MPRV=1, MPP=S (L0 pages have U=1) */
    li      t0, (1 << 18) | (1 << 17) | (1 << 11)
    csrs    mstatus, t0

    /* 8a: Oldest ld DECERR (0x80F00000, DTLB hit via 2MiB megapage),
     *     younger ld DTLB miss to valid page 0x80065000;
     *     trap handler touches 0x80065000 immediately before mret. */
    sfence.vma zero, zero
    li      t0, 0x80E00000
    ld      t0, 0(t0)           /* warm 2MiB megapage covering 0x80F00000 */
    li      s0, 0
    li      s5, 0x80065000      /* tell trap_handler to load 0(s5) -> s6 */
    li      s6, 0
    li      a1, 0x7777
    lla     s2, t8a_resume
    ld      a0, 0(s7)           /* oldest: DECERR (cause 5) */
    ld      a1, 0(t3)           /* younger: DTLB miss (valid page), killed by DECERR */
t8a_resume:
    li      s5, 0
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 5
    bne     s1, t0, fail_test
    li      t0, 0x7777
    bne     a1, t0, fail_test   /* younger ld must NOT commit */
    bne     s6, t4, fail_test   /* handler's load from same page must return valid data */

    /* 8b: Oldest ld DECERR (0x80F00000), younger ld DTLB miss to unmapped page 0x80102000;
     *     trap handler touches valid page 0x80065000 (must not see killed walk's fault),
     *     then resume touches 0x80102000 (must cleanly take Load Page Fault cause 13). */
    sfence.vma zero, zero
    li      t0, 0x80E00000
    ld      t0, 0(t0)           /* warm 2MiB megapage covering 0x80F00000 */
    li      t6, 0x80102000      /* unmapped page */
    li      s0, 0
    li      s5, 0x80065000      /* handler loads valid page 0x80065000 -> s6 */
    li      s6, 0
    li      a1, 0x8888
    lla     s2, t8b_resume
    ld      a0, 0(s7)           /* oldest: DECERR (cause 5) */
    ld      a1, 0(t6)           /* younger: DTLB miss (unmapped), killed by DECERR */
t8b_resume:
    li      s5, 0
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 5
    bne     s1, t0, fail_test
    li      t0, 0x8888
    bne     a1, t0, fail_test
    bne     s6, t4, fail_test   /* valid page load in handler must succeed */

    /* Now touch the unmapped page 0x80102000 legitimately -> must take cause 13 */
    li      s0, 0
    lla     s2, t8b2_resume
    ld      a1, 0(t6)
t8b2_resume:
    li      t0, (1 << 17)
    csrc    mstatus, t0         /* disable MPRV */
    li      t0, 1
    bne     s0, t0, fail_test
    li      t0, 13
    bne     s1, t0, fail_test

    li      t0, 8
    sd      t0, 0(s11)

    /* All tests passed! */
    li      t0, 0
    sd      t0, 8(s11)
done_loop:
    wfi
    j       done_loop

t1_jal_target:
    ret
t1_jalr_target:
    ret

.align 4
trap_handler:
    addi    s0, s0, 1
    csrr    s1, mcause
    /* Check if interrupt (MSB set) */
    bltz    s1, trap_is_irq
    /* Exception: if cause == 0 (misal), redirect to t1_misal_ok, else s2 */
    bnez    s1, 1f
    lla     t0, t1_misal_ok
    csrw    mepc, t0
    mret
1:
    beqz    s5, 2f
    ld      s6, 0(s5)
2:
    csrw    mepc, s2
    mret

trap_is_irq:
    /* Clear MSIP[0] */
    li      t0, 0x02000000
    sw      zero, 0(t0)
    mret

fail_test:
    li      t0, (1 << 17)
    csrc    mstatus, t0
    li      t0, 1
    sd      t0, 8(s11)
    j       done_loop

park_hart1:
    wfi
    j       park_hart1
