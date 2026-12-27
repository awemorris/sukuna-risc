/*
 * 2-Hart coherence, memory ordering (CoRR/MP/SB/LB), LR/SC & AMO counter,
 * and cross-hart store-vs-miss stress test.
 */
.section .text.init
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, h1_start

/* ================= HART 0 ================= */
h0_start:
    li      s11, 0x10000100     /* TB MMIO */
    li      s0,  0x80050000     /* shared coherence page */
    /* Layout at s0:
     * +0x00: phase / barrier
     * +0x40: x (line 1)
     * +0x80: y (line 2)
     * +0xC0: amo_cnt (line 3)
     * +0x100: lrsc_cnt (line 4)
     * +0x140: sb_r0, +0x148: sb_r1
     * +0x180: lb_r0, +0x188: lb_r1
     * +0x1C0: h1_done
     */
    li      t0, 0
    li      t1, 0x200
1:  add     t2, s0, t0
    sd      zero, 0(t2)
    addi    t0, t0, 8
    blt     t0, t1, 1b
    fence   rw, rw

    /* Release Hart 1 */
    li      t0, 1
    sd      t0, 0(s0)
    fence   rw, rw

    /* ---- 1. MP (Message Passing) x 64 iterations ---- */
    li      t0, 1
    li      t1, 65
mp_h0:
    sd      t0, 0x40(s0)        /* data = i */
    fence   rw, w
    sd      t0, 0x80(s0)        /* flag = i */
    /* Wait for h1 ack in +0x140 == i */
1:  ld      t2, 0x140(s0)
    bne     t2, t0, 1b
    addi    t0, t0, 1
    blt     t0, t1, mp_h0

    /* ---- 2. SB (Store Buffering with fence rw,rw) x 64 iterations ---- */
    li      t0, 2
    sd      t0, 0(s0)
    fence   rw, rw
    li      t0, 1
    li      t1, 65
sb_h0:
    /* Wait h1 ready at +0x148 == t0 */
1:  ld      t2, 0x148(s0)
    bne     t2, t0, 1b
    sd      zero, 0x40(s0)
    sd      zero, 0x80(s0)
    fence   rw, rw
    sd      t0, 0x140(s0)       /* go */
    /* SB body */
    sd      t0, 0x40(s0)
    fence   rw, rw
    ld      t3, 0x80(s0)
    sd      t3, 0x180(s0)       /* save h0's observed y */
    fence   rw, w
    sd      t0, 0x188(s0)       /* h0 sb result ready */
    /* Wait h1 finishes (+0x150 == t0) */
2:  ld      t2, 0x150(s0)
    bne     t2, t0, 2b
    addi    t0, t0, 1
    blt     t0, t1, sb_h0

    /* ---- 3. AMO + LR/SC shared counters mixed with ordinary ld/sd (64 iters each) ---- */
    li      t0, 3
    sd      t0, 0(s0)
    fence   rw, rw
    addi    s1, s0, 0xC0
    addi    s2, s0, 0x100
    li      t0, 0
    li      t1, 64
amo_h0:
    li      t2, 1
    amoadd.d.aqrl t3, t2, (s1)
    /* Mix ordinary ld/sd on adjacent word */
    sd      t0, 0xC8(s0)
    ld      t4, 0xC8(s0)
    /* LR/SC increment on +0x100 */
1:  lr.d.aq t5, (s2)
    addi    t5, t5, 1
    sc.d.rl t6, t5, (s2)
    bnez    t6, 1b
    addi    t0, t0, 1
    blt     t0, t1, amo_h0

    /* Wait for Hart 1 done */
1:  ld      t0, 0x1C0(s0)
    beqz    t0, 1b
    fence   rw, rw

    /* Verify exact counters: 64 + 64 = 128 */
    ld      t0, 0xC0(s0)
    li      t1, 128
    bne     t0, t1, h0_fail
    ld      t0, 0x100(s0)
    bne     t0, t1, h0_fail

    /* Check h1 error flag (+0x1C8) == 0 */
    ld      t0, 0x1C8(s0)
    bnez    t0, h0_fail

    li      t0, 128
    sd      t0, 0(s11)
    li      t0, 0
    sd      t0, 8(s11)
h0_done:
    wfi
    j       h0_done

h0_fail:
    li      t0, 1
    sd      t0, 8(s11)
    j       h0_done

/* ================= HART 1 ================= */
h1_start:
    li      s0, 0x80050000
1:  ld      t0, 0(s0)
    beqz    t0, 1b

    /* ---- 1. MP consumer ---- */
    li      t0, 1
    li      t1, 65
mp_h1:
1:  ld      t2, 0x80(s0)        /* poll flag */
    bne     t2, t0, 1b
    fence   r, rw
    ld      t3, 0x40(s0)        /* must see data == i! */
    bne     t3, t0, h1_err
    sd      t0, 0x140(s0)       /* ack */
    addi    t0, t0, 1
    blt     t0, t1, mp_h1

    /* ---- 2. SB consumer ---- */
2:  ld      t0, 0(s0)
    li      t1, 2
    bne     t0, t1, 2b
    li      t0, 1
    li      t1, 65
sb_h1:
    sd      t0, 0x148(s0)       /* ready */
1:  ld      t2, 0x140(s0)
    bne     t2, t0, 1b
    /* SB body */
    sd      t0, 0x80(s0)
    fence   rw, rw
    ld      t3, 0x40(s0)        /* h1's observed x */
    /* Wait for h0's observed y at +0x180 */
2:  ld      t5, 0x188(s0)
    bne     t5, t0, 2b
    fence   r, r
    ld      t4, 0x180(s0)
    /* Both zero violates SC under fence rw,rw! */
    or      t5, t3, t4
    beqz    t5, h1_err
    sd      t0, 0x150(s0)       /* h1 done */
    addi    t0, t0, 1
    blt     t0, t1, sb_h1

    /* ---- 3. AMO + LR/SC ---- */
3:  ld      t0, 0(s0)
    li      t1, 3
    bne     t0, t1, 3b
    addi    s1, s0, 0xC0
    addi    s2, s0, 0x100
    li      t0, 0
    li      t1, 64
amo_h1:
    li      t2, 1
    amoadd.d.aqrl t3, t2, (s1)
    sd      t0, 0xD0(s0)
    ld      t4, 0xD0(s0)
1:  lr.d.aq t5, (s2)
    addi    t5, t5, 1
    sc.d.rl t6, t5, (s2)
    bnez    t6, 1b
    addi    t0, t0, 1
    blt     t0, t1, amo_h1

    fence   rw, rw
    li      t0, 1
    sd      t0, 0x1C0(s0)
h1_done:
    wfi
    j       h1_done

h1_err:
    li      t0, 1
    sd      t0, 0x1C8(s0)
    sd      t0, 0x1C0(s0)
    j       h1_done
