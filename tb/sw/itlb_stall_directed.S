/*
 * Directed ITLB stall-overlap test:
 *   - ITLB miss, instruction page fault (cause 12), and instruction access fault
 *     (PTW DECERR, cause 1) overlapping with EX stall, load-use stall, IF2 stall,
 *     L1I miss, branch flush, sfence.vma, and fence.i.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80040000     /* Sv39 L2 root page table */

    lla     t0, trap_handler
    csrw    mtvec, t0
    csrw    medeleg, zero

    /* Clear 3 pages at 0x80040000..0x80042FFF */
    mv      t0, s10
    li      t1, 1536
clr_pt:
    sd      zero, 0(t0)
    addi    t0, t0, 8
    addi    t1, t1, -1
    bnez    t1, clr_pt

    /* Sv39 root (L2 @ 0x80040000):
     *   VPN[2]=2 (VA 0x8000_0000..0xBFFF_FFFF) -> L1 @ 0x80041000
     * L1 (@ 0x80041000):
     *   VPN[1]=0 (VA 0x8000_0000..0x801F_FFFF) -> L0 @ 0x80042000
     *   VPN[1]=1 (VA 0x8020_0000..0x803F_FFFF) -> 2MB leaf PA 0x80200000 (RWX, valid)
     *   VPN[1]=2 (VA 0x8040_0000..0x805F_FFFF) -> 2MB leaf PA 0x80400000 (RW, NO X -> cause 12)
     *   VPN[1]=3 (VA 0x8060_0000..0x807F_FFFF) -> L0 @ 0x80F00000 (DECERR -> PTW bus err -> cause 1)
     */
    li      t1, (0x80041 << 10) | 0x01
    sd      t1, 16(s10)

    li      t2, 0x80041000
    li      t1, (0x80042 << 10) | 0x01
    sd      t1, 0(t2)
    li      t1, (0x80200 << 10) | 0xCF   /* D A R W X V (U=0) */
    sd      t1, 8(t2)
    li      t1, (0x80400 << 10) | 0xC7   /* D A R W V (X=0 -> fetch page fault) */
    sd      t1, 16(t2)
    li      t1, (0x80F00 << 10) | 0x01   /* non-leaf pointing to DECERR -> cause 1 */
    sd      t1, 24(t2)

    /* L0 (@ 0x80042000): identity map 0x80000000..0x8005FFFF (96 pages, RWX)
     * plus entry 511 (VA 0x801FF000) -> PA 0x80030000 (RWX) for 4KB boundary crossing into 0x80200000 */
    li      t3, 0x80042000
    li      t4, 0x80000
    li      t5, 96
fill_l0:
    slli    t1, t4, 10
    ori     t1, t1, 0xCF
    sd      t1, 0(t3)
    addi    t3, t3, 8
    addi    t4, t4, 1
    addi    t5, t5, -1
    bnez    t5, fill_l0
    li      t3, 0x80042FF8      /* L0[511] = VA 0x801FF000 */
    li      t1, (0x80030 << 10) | 0xCF
    sd      t1, 0(t3)

    /* Place 4KB-boundary stall sequence at PA 0x80030FE8..0x80030FFC (VA 0x801FFFE8..0x801FFFFC):
     *   0xFE8: div  t2, t0, t1   (0x0262c3b3)  -- EX stall while IF1 crosses to 0x80200000
     *   0xFEC: ld   t3, 0(s8)    (0x000c3e03)  -- load-use producer
     *   0xFF0: add  t3, t3, t2   (0x007e0e33)  -- load-use stall
     *   0xFF4: mul  t5, t0, t1   (0x02628f33)  -- non-pairable IF2 stall
     *   0xFF8: mul  t6, t1, t0   (0x02530fb3)
     *   0xFFC: nop               (0x00000013)  -- falls through to 0x80200000!
     */
    li      t0, 0x80030FE8
    li      t1, 0x0262c3b3
    sw      t1, 0(t0)
    li      t1, 0x000c3e03
    sw      t1, 4(t0)
    li      t1, 0x007e0e33
    sw      t1, 8(t0)
    li      t1, 0x02628f33
    sw      t1, 12(t0)
    li      t1, 0x02530fb3
    sw      t1, 16(t0)
    li      t1, 0x00000013
    sw      t1, 20(t0)

    /* Place valid return stub at PA 0x80200000 (addi a5, a5, 1; ret) */
    li      t0, 0x80200000
    li      t1, 0x00178793      /* addi a5, a5, 1 */
    sw      t1, 0(t0)
    li      t1, 0x00008067      /* ret */
    sw      t1, 4(t0)
    /* Second stub at 0x80201000 (different 4KB/cacheline) */
    li      t0, 0x80201000
    li      t1, 0x00278793      /* addi a5, a5, 2 */
    sw      t1, 0(t0)
    li      t1, 0x00008067      /* ret */
    sw      t1, 4(t0)
    fence   rw, rw
    fence.i

    /* Enable Sv39 and drop to S-mode via mret */
    li      t0, (8ULL << 60) | (0x80040)
    csrw    satp, t0
    sfence.vma

    li      t0, 0x1800
    csrc    mstatus, t0
    li      t0, 0x0800          /* MPP = S-mode */
    csrs    mstatus, t0
    lla     t0, smode_entry
    csrw    mepc, t0
    mret

.balign 8
smode_entry:
    li      a5, 0
    li      s2, 0x80200000      /* valid exec page (ITLB miss after sfence) */
    li      s3, 0x80400000      /* non-exec page (cause 12) */
    li      s4, 0x80600000      /* PTW DECERR page (cause 1) */
    li      s8, 0x80050000      /* scratch data */

    /* ======================================================================
     * Group 1: ITLB miss overlapping with EX stall, load-use, IF2 stall,
     *          L1I miss, sfence.vma, fence.i
     * ====================================================================== */

    /* 1a. sfence.vma -> EX stall (div) + load-use + call to ITLB-miss page */
    sfence.vma
    li      t0, 1234567
    li      t1, 13
    sd      s2, 0(s8)
    div     t2, t0, t1          /* multi-cycle EX stall */
    ld      t3, 0(s8)           /* load-use into jalr */
    jalr    ra, t3, 0           /* ITLB miss + L1I miss */
    li      t0, 1
    bne     a5, t0, fail_1

    /* 1b. sfence.vma + fence.i -> non-pairable IF2 stall + call to 0x80201000 */
    sfence.vma
    fence.i
    li      t4, 0x80201000
    .balign 8
    mul     t5, t0, t1          /* non-pairable even pair -> IF2 stall */
    mul     t6, t1, t0
    jalr    ra, t4, 0
    li      t0, 3
    bne     a5, t0, fail_1

    /* 1c. Speculative ITLB miss squashed by taken branch flush */
    sfence.vma
    li      t0, 1
    li      t1, 1
    .balign 8
    beq     t0, t1, skip_1c
    jalr    ra, s3, 0           /* wrong-path non-exec fetch */
skip_1c:
    jalr    ra, s2, 0
    li      t0, 4
    bne     a5, t0, fail_1

    /* ======================================================================
     * Group 2: Instruction page fault (cause 12) overlapping with stalls
     * ====================================================================== */

    /* 2a. sfence.vma -> EX stall (div) + load-use + jalr to non-exec page */
    sfence.vma
    lla     s7, ret_2a
    sd      s3, 0(s8)
    div     t2, t0, t1
    ld      t3, 0(s8)
    jalr    zero, t3, 0
    j       fail_2
ret_2a:
    bne     a1, s3, fail_2
    li      t0, 12
    bne     a2, t0, fail_2
    bne     a3, s3, fail_2

    /* 2b. fence.i + non-pairable IF2 stall + jalr to non-exec page */
    sfence.vma
    fence.i
    lla     s7, ret_2b
    .balign 8
    mul     t5, t0, t1
    mul     t6, t1, t0
    jalr    zero, s3, 0
    j       fail_2
ret_2b:
    bne     a1, s3, fail_2
    li      t0, 12
    bne     a2, t0, fail_2
    bne     a3, s3, fail_2

    /* ======================================================================
     * Group 3: Instruction access fault (PTW DECERR, cause 1) overlapping
     *          with EX stall, load-use, IF2 stall, sfence.vma, fence.i
     * ====================================================================== */

    /* 3a. sfence.vma -> EX stall (div) + load-use + jalr to PTW DECERR page */
    sfence.vma
    lla     s7, ret_3a
    sd      s4, 0(s8)
    div     t2, t0, t1
    ld      t3, 0(s8)
    jalr    zero, t3, 0
    j       fail_3
ret_3a:
    bne     a1, s4, fail_3
    li      t0, 1
    bne     a2, t0, fail_3
    bne     a3, s4, fail_3

    /* 3b. sfence.vma + fence.i -> non-pairable IF2 stall + jalr to PTW DECERR page */
    sfence.vma
    fence.i
    lla     s7, ret_3b
    .balign 8
    mul     t5, t0, t1
    mul     t6, t1, t0
    jalr    zero, s4, 0
    j       fail_3
ret_3b:
    bne     a1, s4, fail_3
    li      t0, 1
    bne     a2, t0, fail_3
    bne     a3, s4, fail_3

    /* ======================================================================
     * Group 4: 4KB page-boundary crossing (VA 0x801FFFE8 -> 0x80200000) with
     *          same-cycle EX div / load-use / IF2 stall + ITLB miss / fault
     * ====================================================================== */

    /* 4a. Same-cycle 4KB boundary ITLB miss + EX div / load-use / IF2 stall */
    sfence.vma
    li      t0, 1234567
    li      t1, 13
    li      t4, 0x801FFFE8
    jalr    ra, t4, 0           /* crosses 0x801FFFFC -> 0x80200000 (ITLB miss) -> a5 += 1 -> ret */
    li      t0, 5
    bne     a5, t0, fail_4

    /* 4b. Same-cycle 4KB boundary inst page fault (cause 12) + stalls */
    li      t2, 0x80041000
    li      t1, (0x80200 << 10) | 0xC7   /* X=0 on 0x80200000 */
    sd      t1, 8(t2)
    sfence.vma
    lla     s7, ret_4b
    li      t0, 1234567
    li      t1, 13
    li      t4, 0x801FFFE8
    jalr    ra, t4, 0
    j       fail_4
ret_4b:
    bne     a1, s2, fail_4
    li      t0, 12
    bne     a2, t0, fail_4
    bne     a3, s2, fail_4

    /* 4c. Same-cycle 4KB boundary inst access fault (PTW DECERR, cause 1) + stalls */
    li      t2, 0x80041000
    li      t1, (0x80F00 << 10) | 0x01   /* non-leaf -> DECERR on 0x80200000 */
    sd      t1, 8(t2)
    sfence.vma
    lla     s7, ret_4c
    li      t0, 1234567
    li      t1, 13
    li      t4, 0x801FFFE8
    jalr    ra, t4, 0
    j       fail_4
ret_4c:
    bne     a1, s2, fail_4
    li      t0, 1
    bne     a2, t0, fail_4
    bne     a3, s2, fail_4

    /* Return to M-mode via ecall */
    lla     s7, ret_done
    ecall

ret_done:
    csrw    satp, zero
    sfence.vma
    li      t0, 4
    sd      t0, 0(s11)
    sd      zero, 8(s11)
    j       park_hart1

fail_1:
    lla     s7, exit_fail_1
    ecall
exit_fail_1:
    csrw    satp, zero
    sfence.vma
    li      t0, 0x401
    sd      t0, 8(s11)
    j       park_hart1
fail_2:
    lla     s7, exit_fail_2
    ecall
exit_fail_2:
    csrw    satp, zero
    sfence.vma
    li      t0, 0x402
    sd      t0, 8(s11)
    j       park_hart1
fail_3:
    lla     s7, exit_fail_3
    ecall
exit_fail_3:
    csrw    satp, zero
    sfence.vma
    li      t0, 0x403
    sd      t0, 8(s11)
    j       park_hart1
fail_4:
    lla     s7, exit_fail_4
    ecall
exit_fail_4:
    csrw    satp, zero
    sfence.vma
    li      t0, 0x404
    sd      t0, 8(s11)
    j       park_hart1

.balign 8
trap_handler:
    csrr    a1, mepc
    csrr    a2, mcause
    csrr    a3, mtval
    lla     t0, ret_done
    beq     s7, t0, to_mmode
    lla     t0, exit_fail_1
    beq     s7, t0, to_mmode
    lla     t0, exit_fail_2
    beq     s7, t0, to_mmode
    lla     t0, exit_fail_3
    beq     s7, t0, to_mmode
    lla     t0, exit_fail_4
    beq     s7, t0, to_mmode
    j       1f
to_mmode:
    li      t0, 0x1800
    csrs    mstatus, t0
1:  csrw    mepc, s7
    mret

park_hart1:
    wfi
    j       park_hart1
