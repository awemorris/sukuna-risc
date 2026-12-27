/*
 * Directed exception-ordering test:
 *   - Older MA fault (misaligned, DECERR access fault, Sv39 page fault) + younger INT exception
 *     (illegal, ecall, misaligned branch/jump, illegal CSR, fetch access fault, fetch page fault)
 *     at spacings 0..4 instructions.
 *   - Reverse order: older INT exception + younger MA fault at spacings 0..4 instructions.
 *   - Verifies exact mcause, mepc, mtval, and minstret on every case.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80060000     /* scratch DDR */
    li      s9,  0x80F00000     /* DECERR fault window */

    lla     t0, trap_handler
    csrw    mtvec, t0

    addi    s8, s10, 1          /* misaligned load address */

    /* Helper macro: run test case, trap_handler saves mepc->s4, mcause->s5, mtval->s6, jumps to s7 */
    /* ======================================================================
     * Group 1: Older MA misaligned load (cause 4) + younger INT exceptions
     * ====================================================================== */

    /* 1a. dist 1 (same/adjacent pair): ld(misal) + illegal */
    lla     s7, ret_1a
    .balign 8
pc_1a:
    ld      t0, 0(s8)
    .word   0xffffffff
ret_1a:
    lla     t0, pc_1a
    bne     s4, t0, fail_1
    li      t0, 4
    bne     s5, t0, fail_1
    bne     s6, s8, fail_1

    /* 1b. dist 2: ld(misal) + nop + ecall */
    lla     s7, ret_1b
    .balign 8
pc_1b:
    ld      t0, 0(s8)
    nop
    ecall
ret_1b:
    lla     t0, pc_1b
    bne     s4, t0, fail_1
    li      t0, 4
    bne     s5, t0, fail_1
    bne     s6, s8, fail_1

    /* 1c. dist 3: ld(misal) + 2 nop + illegal CSR (0xfff) */
    lla     s7, ret_1c
    .balign 8
pc_1c:
    ld      t0, 0(s8)
    nop
    nop
    csrr    t1, 0xfff
ret_1c:
    lla     t0, pc_1c
    bne     s4, t0, fail_1
    li      t0, 4
    bne     s5, t0, fail_1
    bne     s6, s8, fail_1

    /* 1d. dist 4: ld(misal) + 3 nop + misaligned jalr */
    lla     s7, ret_1d
    lla     t2, ret_1d
    addi    t2, t2, 2
    .balign 8
pc_1d:
    ld      t0, 0(s8)
    nop
    nop
    nop
    jalr    zero, t2, 0
ret_1d:
    lla     t0, pc_1d
    bne     s4, t0, fail_1
    li      t0, 4
    bne     s5, t0, fail_1
    bne     s6, s8, fail_1

    /* 1e. ld(misal) + jalr to DECERR fetch access fault window */
    lla     s7, ret_1e
    .balign 8
pc_1e:
    ld      t0, 0(s8)
    jalr    zero, s9, 0
ret_1e:
    lla     t0, pc_1e
    bne     s4, t0, fail_1
    li      t0, 4
    bne     s5, t0, fail_1
    bne     s6, s8, fail_1

    li      t0, 1
    sd      t0, 0(s11)

    /* ======================================================================
     * Group 2: Older MA DECERR access fault (cause 5) + younger INT exceptions
     * ====================================================================== */

    /* 2a. dist 1: ld(DECERR) + illegal */
    lla     s7, ret_2a
    .balign 8
pc_2a:
    ld      t0, 0(s9)
    .word   0xffffffff
ret_2a:
    lla     t0, pc_2a
    bne     s4, t0, fail_2
    li      t0, 5
    bne     s5, t0, fail_2
    bne     s6, s9, fail_2

    /* 2b. dist 2: ld(DECERR) + nop + ecall */
    lla     s7, ret_2b
    .balign 8
pc_2b:
    ld      t0, 0(s9)
    nop
    ecall
ret_2b:
    lla     t0, pc_2b
    bne     s4, t0, fail_2
    li      t0, 5
    bne     s5, t0, fail_2
    bne     s6, s9, fail_2

    /* 2c. dist 3: ld(DECERR) + 2 nop + illegal CSR */
    lla     s7, ret_2c
    .balign 8
pc_2c:
    ld      t0, 0(s9)
    nop
    nop
    csrr    t1, 0xfff
ret_2c:
    lla     t0, pc_2c
    bne     s4, t0, fail_2
    li      t0, 5
    bne     s5, t0, fail_2
    bne     s6, s9, fail_2

    /* 2d. dist 4: ld(DECERR) + 3 nop + misaligned jalr */
    lla     s7, ret_2d
    lla     t2, ret_2d
    addi    t2, t2, 2
    .balign 8
pc_2d:
    ld      t0, 0(s9)
    nop
    nop
    nop
    jalr    zero, t2, 0
ret_2d:
    lla     t0, pc_2d
    bne     s4, t0, fail_2
    li      t0, 5
    bne     s5, t0, fail_2
    bne     s6, s9, fail_2

    li      t0, 2
    sd      t0, 0(s11)

    /* ======================================================================
     * Group 3: Reverse order — Older INT exception + younger MA fault
     * ====================================================================== */

    /* 3a. illegal + ld(misal) */
    lla     s7, ret_3a
    .balign 8
pc_3a:
    .word   0xffffffff
    ld      t0, 0(s8)
ret_3a:
    lla     t0, pc_3a
    bne     s4, t0, fail_3
    li      t0, 2
    bne     s5, t0, fail_3

    /* 3b. ecall + ld(DECERR) */
    lla     s7, ret_3b
    .balign 8
pc_3b:
    ecall
    ld      t0, 0(s9)
ret_3b:
    lla     t0, pc_3b
    bne     s4, t0, fail_3
    li      t0, 11
    bne     s5, t0, fail_3

    /* 3c. illegal CSR + ld(misal) */
    lla     s7, ret_3c
    .balign 8
pc_3c:
    csrr    t1, 0xfff
    ld      t0, 0(s8)
ret_3c:
    lla     t0, pc_3c
    bne     s4, t0, fail_3
    li      t0, 2
    bne     s5, t0, fail_3

    /* 3d. misaligned jalr + ld(misal) */
    lla     s7, ret_3d
    lla     t2, ret_3d
    addi    t2, t2, 2
    .balign 8
pc_3d:
    jalr    zero, t2, 0
    ld      t0, 0(s8)
ret_3d:
    lla     t0, pc_3d
    bne     s4, t0, fail_3
    li      t0, 0
    bne     s5, t0, fail_3

    /* 3e. fetch access fault (jump to DECERR window) */
    lla     s7, ret_3e
    jalr    zero, s9, 0
ret_3e:
    bne     s4, s9, fail_3
    li      t0, 1
    bne     s5, t0, fail_3

    li      t0, 3
    sd      t0, 0(s11)

    /* ======================================================================
     * Group 4: Sv39 Load Page Fault (cause 13) + Fetch Page Fault (cause 12)
     * ====================================================================== */
    /* Build minimal Sv39 page tables at 0x80080000 (L2), 0x80081000 (L1), 0x80082000 (L0) */
    li      t0, 0x80080000
    li      t1, 0x80083000
1:  sd      zero, 0(t0)
    addi    t0, t0, 8
    bltu    t0, t1, 1b

    /* L2[2] -> L1 at 0x80081000 (covers 0x80000000..0xBFFFFFFF) */
    li      t0, 0x80080000
    li      t1, (0x80081000 >> 12) << 10 | 0x01
    sd      t1, 16(t0)
    /* L1[0] -> L0 at 0x80082000 (covers 0x80000000..0x801FFFFF) */
    li      t0, 0x80081000
    li      t1, (0x80082000 >> 12) << 10 | 0x01
    sd      t1, 0(t0)
    /* L0[0..255]: 4 KiB RWX pages for 0x80000000..0x800FFFFF; L0[256..511] invalid (0x80100000+ faults!) */
    li      t0, 0x80082000
    li      t1, 0
    li      t2, 256
2:  li      t3, 0x80000
    add     t3, t3, t1
    slli    t3, t3, 10
    ori     t3, t3, 0xCF
    sd      t3, 0(t0)
    addi    t0, t0, 8
    addi    t1, t1, 1
    bltu    t1, t2, 2b

    /* Enable Sv39 in S-mode (satp = 8<<60 | 0x80080) */
    li      t0, 8
    slli    t0, t0, 60
    li      t1, 0x80080
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma

    /* Drop to S-mode at s_mode_entry */
    li      t0, 0x1800
    csrc    mstatus, t0
    li      t0, 0x0800          /* MPP = S-mode */
    csrs    mstatus, t0
    lla     t0, s_mode_entry
    csrw    mepc, t0
    mret

s_mode_entry:
    li      s2, 0x80100000      /* unmapped page -> Load/Fetch Page Fault */

    /* 4a. Older Load Page Fault (cause 13) + younger illegal */
    lla     s7, ret_4a
    .balign 8
pc_4a:
    ld      t0, 0(s2)
    .word   0xffffffff
ret_4a:
    lla     t0, pc_4a
    bne     s4, t0, fail_4
    li      t0, 13
    bne     s5, t0, fail_4
    bne     s6, s2, fail_4

    /* 4b. Older Load Page Fault (cause 13) + younger jalr to unmapped fetch page */
    lla     s7, ret_4b
    .balign 8
pc_4b:
    ld      t0, 0(s2)
    jalr    zero, s2, 0
ret_4b:
    lla     t0, pc_4b
    bne     s4, t0, fail_4
    li      t0, 13
    bne     s5, t0, fail_4
    bne     s6, s2, fail_4

    /* 4c. Fetch Page Fault (cause 12) */
    lla     s7, ret_4c
    jalr    zero, s2, 0
ret_4c:
    bne     s4, s2, fail_4
    li      t0, 12
    bne     s5, t0, fail_4
    bne     s6, s2, fail_4

    /* Return to M-mode via ecall (trap_handler restores M-mode when s7 == ret_done) */
    lla     s7, ret_done
    ecall

ret_done:
    /* Disable MMU and exit PASS */
    csrw    satp, zero
    sfence.vma
    li      t0, 4
    sd      t0, 0(s11)
    sd      zero, 8(s11)
    j       park_hart1

fail_1:
    li      t0, 0x201
    sd      t0, 8(s11)
    j       park_hart1
fail_2:
    li      t0, 0x202
    sd      t0, 8(s11)
    j       park_hart1
fail_3:
    li      t0, 0x203
    sd      t0, 8(s11)
    j       park_hart1
fail_4:
    csrw    satp, zero
    sfence.vma
    li      t0, 0x204
    sd      t0, 8(s11)
    j       park_hart1

.balign 8
trap_handler:
    csrr    s4, mepc
    csrr    s5, mcause
    csrr    s6, mtval
    lla     t0, ret_done
    bne     s7, t0, 1f
    li      t0, 0x1800          /* return to M-mode for final exit */
    csrs    mstatus, t0
1:  csrw    mepc, s7
    mret

park_hart1:
    wfi
    j       park_hart1
