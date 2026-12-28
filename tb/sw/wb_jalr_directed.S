/*
 * Directed test for WB hold-buffer ordering, misaligned branch/JALR stall,
 * and JALR bit-0 carry alignment checks.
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

    /* Seed distinct cold cache lines in scratch DDR */
    li      t0, 0x1111222233334444
    sd      t0, 0x0000(s10)
    li      t0, 0x5555666677778888
    sd      t0, 0x0040(s10)
    li      t0, 0xAAAA0000BBBB1111
    sd      t0, 0x0080(s10)
    li      t0, 0xCCCC2222DDDD3333
    sd      t0, 0x00C0(s10)
    fence   rw, rw

    /* ======================================================================
     * Group 1: Long L1D-miss MA followed by {INT, MA} pair with same rd and
     *          different rd, in both even and odd alignment.
     * ====================================================================== */

    /* 1a. Even-aligned {INT, MA} with SAME rd (younger load must win) */
    li      t3, 0x80070000      /* cold address */
    li      t0, 0x0123456789ABCDEF
    sd      t0, 0(t3)
    li      t4, 0x80071000      /* second cold address */
    li      t0, 0xFEDCBA9876543210
    sd      t0, 0(t4)
    fence   rw, rw
    /* Evict lines using other sets */
    li      t5, 0x80080000
    li      t6, 64
    li      a5, 4096
evict1:
    ld      a1, 0(t5)
    add     t5, t5, a5
    addi    t6, t6, -1
    bnez    t6, evict1

    li      a2, 0
    li      a3, 0x77
    .balign 8
    ld      a1, 0(t3)           /* long L1D-miss MA */
    .balign 8
    addi    a2, a3, 1           /* slot 0: older INT writing a2 */
    ld      a2, 0(t4)           /* slot 1: younger MA writing a2 */
    li      t0, 0xFEDCBA9876543210
    bne     a2, t0, fail_1
    li      t0, 0x0123456789ABCDEF
    bne     a1, t0, fail_1

    /* 1b. Odd-aligned {INT, MA} with SAME rd (slot1 older INT, slot0 younger MA) */
    li      t5, 0x80080000
    li      t6, 64
evict2:
    ld      a1, 0(t5)
    add     t5, t5, a5
    addi    t6, t6, -1
    bnez    t6, evict2

    li      a2, 0
    .balign 8
    nop
    ld      a1, 0(t3)           /* odd PC: long L1D-miss MA */
    nop
    addi    a2, a3, 2           /* odd PC (slot 1): older INT writing a2 */
    ld      a2, 0(t4)           /* even PC (slot 0): younger MA writing a2 */
    li      t0, 0xFEDCBA9876543210
    bne     a2, t0, fail_1
    li      t0, 0x0123456789ABCDEF
    bne     a1, t0, fail_1

    /* 1c. Even-aligned {INT, MA} with DIFFERENT rd after long L1D-miss MA */
    li      t5, 0x80080000
    li      t6, 64
evict3:
    ld      a1, 0(t5)
    add     t5, t5, a5
    addi    t6, t6, -1
    bnez    t6, evict3

    li      a2, 0
    li      a4, 0
    .balign 8
    ld      a1, 0(t3)
    .balign 8
    addi    a2, a3, 3           /* slot 0: INT -> a2 */
    ld      a4, 0(t4)           /* slot 1: MA -> a4 */
    li      t0, 0x7A
    bne     a2, t0, fail_1
    li      t0, 0xFEDCBA9876543210
    bne     a4, t0, fail_1

    /* 1d. Odd-aligned {INT, MA} with DIFFERENT rd after long L1D-miss MA */
    li      t5, 0x80080000
    li      t6, 64
evict4:
    ld      a1, 0(t5)
    add     t5, t5, a5
    addi    t6, t6, -1
    bnez    t6, evict4

    li      a2, 0
    li      a4, 0
    .balign 8
    nop
    ld      a1, 0(t3)
    nop
    addi    a2, a3, 4           /* odd PC (slot 1): INT -> a2 */
    ld      a4, 0(t4)           /* even PC (slot 0): MA -> a4 */
    li      t0, 0x7B
    bne     a2, t0, fail_1
    li      t0, 0xFEDCBA9876543210
    bne     a4, t0, fail_1

    li      t0, 1
    sd      t0, 0(s11)

    /* ======================================================================
     * Group 2: BEQ / BNE with imm[1]=1 (taken vs not-taken)
     *   0x00628363 = beq t0, t1, +6
     *   0x00629363 = bne t0, t1, +6
     * ====================================================================== */

    /* 2a. BEQ imm[1]=1 NOT TAKEN (must NOT trap, even with in-flight MA) */
    li      s5, -1
    li      t0, 1
    li      t1, 2
    .balign 8
    ld      a1, 0(s10)
    .word   0x00628363          /* beq t0, t1, +6 (not taken) */
    li      t2, 0x111
    bne     s5, zero, 1f
    j       fail_2
1:  li      t0, -1
    bne     s5, t0, fail_2

    /* 2b. BEQ imm[1]=1 TAKEN (must trap with cause 0, mtval = pc + 6) */
    li      s5, -1
    lla     s7, ret_2b
    li      t0, 5
    li      t1, 5
    .balign 8
    ld      a1, 0(s10)
pc_2b:
    .word   0x00628363          /* beq t0, t1, +6 (taken -> misaligned) */
    j       fail_2
ret_2b:
    lla     t0, pc_2b
    bne     s4, t0, fail_2
    bne     s5, zero, fail_2
    addi    t0, t0, 6
    bne     s6, t0, fail_2

    /* 2c. BNE imm[1]=1 NOT TAKEN (must NOT trap) */
    li      s5, -1
    li      t0, 7
    li      t1, 7
    .balign 8
    ld      a1, 0(s10)
    .word   0x00629363          /* bne t0, t1, +6 (not taken) */
    li      t0, -1
    bne     s5, t0, fail_2

    /* 2d. BNE imm[1]=1 TAKEN (must trap with cause 0, mtval = pc + 6) */
    li      s5, -1
    lla     s7, ret_2d
    li      t0, 7
    li      t1, 8
    .balign 8
    ld      a1, 0(s10)
pc_2d:
    .word   0x00629363          /* bne t0, t1, +6 (taken -> misaligned) */
    j       fail_2
ret_2d:
    lla     t0, pc_2d
    bne     s4, t0, fail_2
    bne     s5, zero, fail_2
    addi    t0, t0, 6
    bne     s6, t0, fail_2

    li      t0, 2
    sd      t0, 0(s11)

    /* ======================================================================
     * Group 3: JALR forwarding (load, ALU, WB) + bit-0 carry + back-to-back
     * ====================================================================== */

    /* 3a. Load-followed-by-JALR (rs1 from load) */
    lla     t0, tgt_3a
    sd      t0, 0x0100(s10)
    fence   rw, rw
    ld      t1, 0x0100(s10)
    jalr    ra, t1, 0
    j       fail_3
tgt_3a:

    /* 3b. ALU-followed-by-JALR (rs1 from ALU) */
    lla     t0, tgt_3b
    addi    t1, t0, -4
    addi    t1, t1, 4
    jalr    ra, t1, 0
    j       fail_3
tgt_3b:

    /* 3c. WB-followed-by-JALR (rs1 from WB) */
    lla     t0, tgt_3c
    addi    t1, t0, 0
    nop
    jalr    ra, t1, 0
    j       fail_3
tgt_3c:

    /* 3d. Carry test: rs1[1:0]=01 + imm=1 -> bit1=1 (MUST trap cause 0!) */
    li      s5, -1
    lla     s7, ret_3d
    lla     t0, ret_3d
    addi    t0, t0, 1           /* bit[1:0] = 01 */
    .balign 8
    ld      a1, 0(s10)          /* force in-flight MA so jalr_chk_q captures */
pc_3d:
    jalr    zero, t0, 1         /* (t0 + 1) & ~1 has bit[1]=1 -> misaligned */
    j       fail_3
ret_3d:
    lla     t0, pc_3d
    bne     s4, t0, fail_3
    bne     s5, zero, fail_3
    lla     t0, ret_3d
    addi    t0, t0, 2
    bne     s6, t0, fail_3

    /* 3e. Carry test: rs1[1:0]=11 + imm=1 -> bit1=0 (aligned, MUST NOT trap!) */
    li      s5, -1
    lla     t0, tgt_3e
    addi    t0, t0, -1          /* tgt_3e is 4-aligned -> t0[1:0] = 11 */
    .balign 8
    ld      a1, 0(s10)          /* force in-flight MA so jalr_chk_q captures */
    jalr    zero, t0, 1         /* (t0 + 1) & ~1 == tgt_3e -> aligned! */
    j       fail_3
.balign 4
tgt_3e:
    li      t0, -1
    bne     s5, t0, fail_3

    /* 3f. Misaligned JALR (bit1=1) WITH preceding faulting MA -> MA fault wins */
    li      s5, -1
    lla     s7, ret_3f
    lla     t0, ret_3f
    addi    t0, t0, 2
    addi    s8, s10, 1          /* misaligned load address */
    .balign 8
pc_3f:
    ld      a1, 0(s8)           /* cause 4 load address misaligned */
    jalr    zero, t0, 0         /* misaligned JALR */
    j       fail_3
ret_3f:
    lla     t0, pc_3f
    bne     s4, t0, fail_3
    li      t0, 4
    bne     s5, t0, fail_3
    bne     s6, s8, fail_3

    /* 3g. Misaligned JALR (bit1=1) WITHOUT preceding faulting MA -> JALR traps */
    li      s5, -1
    lla     s7, ret_3g
    lla     t0, ret_3g
    addi    t0, t0, 2
    .balign 8
    ld      a1, 0(s10)          /* valid load */
pc_3g:
    jalr    zero, t0, 0         /* cause 0 */
    j       fail_3
ret_3g:
    lla     t0, pc_3g
    bne     s4, t0, fail_3
    bne     s5, zero, fail_3
    lla     t0, ret_3g
    addi    t0, t0, 2
    bne     s6, t0, fail_3

    /* 3h. Two back-to-back JALRs entering EX (aligned -> misaligned, then aligned -> aligned) */
    li      s5, -1
    lla     s7, ret_3h_1
    lla     t0, jalr_chain_1
    lla     t1, ret_3h_1
    addi    t1, t1, 2           /* misaligned target for second JALR */
    .balign 8
    ld      a1, 0(s10)
    jalr    zero, t0, 0         /* JALR #1 (aligned) -> jumps to JALR #2 */
    j       fail_3
.balign 8
jalr_chain_1:
    jalr    zero, t1, 0         /* JALR #2 (misaligned) -> must trap cause 0 */
    j       fail_3
ret_3h_1:
    lla     t0, jalr_chain_1
    bne     s4, t0, fail_3
    bne     s5, zero, fail_3

    /* Back-to-back aligned JALR #1 -> aligned JALR #2 with preceding MA */
    li      s5, -1
    lla     t0, jalr_chain_2
    lla     t1, ret_3h_2
    .balign 8
    ld      a1, 0(s10)
    jalr    zero, t0, 0         /* JALR #1 (aligned) */
    j       fail_3
.balign 8
jalr_chain_2:
    jalr    zero, t1, 0         /* JALR #2 (aligned) */
    j       fail_3
ret_3h_2:
    li      t0, -1
    bne     s5, t0, fail_3

    /* ======================================================================
     * Group 4: JALR whose rs1 comes from a multi-cycle integer instruction,
     *          while an older load is still in flight
     * ====================================================================== */

    /* aligned target: must jump, must not trap */
.macro jalr_ok op, mk, sh, line
    li      s5, -1
    lla     t0, 2f
    li      t3, \sh
    \mk     t2, t0, t3
    li      t4, 0x80090000 + \line * 64
    .balign 8
    ld      a1, 0(t4)           /* cold line */
    \op     t1, t2, t3
    jalr    zero, t1, 0
    j       fail_4
    .balign 4
2:  li      t0, -1
    bne     s5, t0, fail_4
.endm

    /* misaligned target after a load that ends well: the JALR traps */
.macro jalr_mis op, mk, sh, line
    li      s5, -1
    lla     s7, 2f
    addi    t0, s7, 2
    li      t3, \sh
    \mk     t2, t0, t3
    li      t4, 0x80090000 + \line * 64
    .balign 8
    ld      a1, 0(t4)
    \op     t1, t2, t3
1:  jalr    zero, t1, 0
    j       fail_4
    .balign 4
2:  lla     t5, 1b
    bne     s4, t5, fail_4
    bne     s5, zero, fail_4
    bne     s6, t0, fail_4
.endm

    /* misaligned target after a load that faults late: the load traps */
.macro jalr_err op, mk, sh
    li      s5, -1
    lla     s7, 2f
    addi    t0, s7, 2
    li      t3, \sh
    \mk     t2, t0, t3
    .balign 8
1:  ld      a1, 0(s9)           /* cause 5 */
    \op     t1, t2, t3
    jalr    zero, t1, 0
    j       fail_4
    .balign 4
2:  lla     t5, 1b
    bne     s4, t5, fail_4
    li      t5, 5
    bne     s5, t5, fail_4
    bne     s6, s9, fail_4
.endm

    jalr_ok  srl,  sll, 4,  0
    jalr_ok  sll,  srl, 2,  1
    jalr_ok  mul,  div, 1,  2
    jalr_ok  divu, mul, 3,  3
    jalr_mis srl,  sll, 4,  4
    jalr_mis sll,  srl, 1,  5
    jalr_mis mul,  div, 1,  6
    jalr_mis divu, mul, 3,  7
    jalr_err srl,  sll, 4
    jalr_err sll,  srl, 1
    jalr_err mul,  div, 1
    jalr_err divu, mul, 3

    /* Exit PASS */
    li      t0, 3
    sd      t0, 0(s11)
    sd      zero, 8(s11)
    j       park_hart1

fail_1:
    li      t0, 0x301
    sd      t0, 8(s11)
    j       park_hart1
fail_2:
    li      t0, 0x302
    sd      t0, 8(s11)
    j       park_hart1
fail_3:
    li      t0, 0x303
    sd      t0, 8(s11)
    j       park_hart1
fail_4:
    li      t0, 0x304
    sd      t0, 8(s11)
    j       park_hart1

.balign 8
trap_handler:
    csrr    s4, mepc
    csrr    s5, mcause
    csrr    s6, mtval
    csrw    mepc, s7
    mret

park_hart1:
    wfi
    j       park_hart1
