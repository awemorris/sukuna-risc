/*
 * Minimal 2-Hart AMO + LR/SC contention test.
 * Both harts execute interleaved amoadd.d and lr.d/addi/sc.d loops on shared
 * cache lines, then Hart 0 verifies exact totals and signals pass to TB MMIO.
 */
.section .text.init
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, h1_start

h0_start:
    li      s11, 0x10000100
    li      s0,  0x80050000
    sd      zero, 0x00(s0)      /* start barrier */
    sd      zero, 0x40(s0)      /* amo_cnt */
    sd      zero, 0x80(s0)      /* lrsc_cnt */
    sd      zero, 0xC0(s0)      /* h1_done */
    fence   rw, rw

    li      t0, 1
    sd      t0, 0x00(s0)
    fence   rw, rw

    addi    s1, s0, 0x40
    addi    s2, s0, 0x80
    li      t0, 0
    li      t1, 256
h0_loop:
    li      t2, 1
    amoadd.d.aqrl t3, t2, (s1)
1:  lr.d.aq t4, (s2)
    addi    t4, t4, 1
    sc.d.rl t5, t4, (s2)
    bnez    t5, 1b
    addi    t0, t0, 1
    blt     t0, t1, h0_loop

2:  ld      t0, 0xC0(s0)
    beqz    t0, 2b
    fence   rw, rw

    ld      t0, 0x40(s0)
    li      t1, 512
    bne     t0, t1, h0_fail
    ld      t0, 0x80(s0)
    bne     t0, t1, h0_fail

    sd      t1, 0(s11)
    sd      zero, 8(s11)
h0_done:
    j       h0_done

h0_fail:
    li      t0, 1
    sd      t0, 8(s11)
    j       h0_done

h1_start:
    li      s0, 0x80050000
1:  ld      t0, 0x00(s0)
    beqz    t0, 1b
    fence   r, rw

    addi    s1, s0, 0x40
    addi    s2, s0, 0x80
    li      t0, 0
    li      t1, 256
h1_loop:
    li      t2, 1
    amoadd.d.aqrl t3, t2, (s1)
2:  lr.d.aq t4, (s2)
    addi    t4, t4, 1
    sc.d.rl t5, t4, (s2)
    bnez    t5, 2b
    addi    t0, t0, 1
    blt     t0, t1, h1_loop

    fence   rw, w
    li      t0, 1
    sd      t0, 0xC0(s0)
    fence   rw, rw
h1_done:
    j       h1_done
