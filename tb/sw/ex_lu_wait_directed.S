/*
 * Directed test for EX-stage load-use waiting:
 * - Dual-source staggered load arrivals (a hit/b miss, a miss/b hit, both miss)
 * - Non-load ALU source combined with load-waiting source
 * - FMA with 3 separate load sources
 * - Dual-issue pair with both slots or one slot waiting
 * - Load -> JALR, Load -> branch (taken/not-taken), Load -> store (base & data)
 * - Faulting load followed by consumer, branch flush during wait, IRQ during wait
 * - Load -> AMO, AMO -> use, LR/SC -> use (success & fail), uncached load -> use
 * - DIV / FDIV freeze overlapped with load-use wait
 * - WAW overwrite (GPR & FPR, 0..2 intervening ops, cached miss / uncached / AMO)
 * - Two loads to same rd (prior miss, later miss, both miss) -> younger wins
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, park_hart1

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO */
    li      s10, 0x80060000     /* scratch line 0 */
    li      s9,  0x80061000     /* scratch line 1 */
    li      s8,  0x80062000     /* scratch line 2 */
    li      s7,  0x80F00000     /* DECERR fault address */

    lla     t0, trap_handler
    csrw    mtvec, t0

    /* Enable FP */
    li      t0, (1 << 13)
    csrs    mstatus, t0
    csrw    fcsr, zero

    /* Seed data in distinct cache lines */
    li      t0, 100
    sd      t0, 0(s10)
    li      t0, 200
    sd      t0, 0(s9)
    li      t0, 300
    sd      t0, 0(s8)
    /* FP constants: 2.0d, 3.0d, 5.0d -> 2*3+5 = 11.0d (0x4026000000000000) */
    li      t0, 0x4000000000000000  /* 2.0d */
    sd      t0, 8(s10)
    li      t0, 0x4008000000000000  /* 3.0d */
    sd      t0, 8(s9)
    li      t0, 0x4014000000000000  /* 5.0d */
    sd      t0, 8(s8)
    /* Store target pointer & JALR target */
    addi    t0, s10, 0x80
    sd      t0, 16(s10)
    lla     t0, jalr_target
    sd      t0, 24(s10)
    fence   rw, rw

    li      s6, 0               /* pass counter */

.macro EVICT_ALL
    li      t5, 0x80080000
    li      t6, 64
    li      a5, 4096
101:
    ld      a1, 0(t5)
    add     t5, t5, a5
    addi    t6, t6, -1
    bnez    t6, 101b
    fence   rw, rw
.endm

    /* 1. ld a (hit); ld b (hit); add a, b */
    ld      t1, 0(s10)
    ld      t2, 0(s9)
    add     t3, t1, t2
    li      t0, 300
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 2. ld a (hit); ld b (miss); add a, b */
    EVICT_ALL
    ld      a1, 0(s10)
    fence   rw, rw
    ld      t1, 0(s10)
    ld      t2, 0(s9)
    add     t3, t1, t2
    li      t0, 300
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 3. ld a (miss); ld b (hit); add a, b */
    EVICT_ALL
    ld      a1, 0(s9)
    fence   rw, rw
    ld      t1, 0(s10)
    ld      t2, 0(s9)
    add     t3, t1, t2
    li      t0, 300
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 4. ld a (miss); ld b (miss); add a, b */
    EVICT_ALL
    ld      t1, 0(s10)
    ld      t2, 0(s9)
    add     t3, t1, t2
    li      t0, 300
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 5. Non-load ALU source b + load-waiting source a */
    EVICT_ALL
    li      a2, 40
    li      a3, 15
    ld      t1, 0(s10)
    add     t2, a2, a3
    add     t3, t1, t2
    li      t0, 155
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 6. FMA with 3 separate loads (staggered hit/miss/miss) */
    EVICT_ALL
    ld      a1, 8(s9)
    fence   rw, rw
    fld     f1, 8(s10)
    fld     f2, 8(s9)
    fld     f3, 8(s8)
    fmadd.d f4, f1, f2, f3
    fmv.x.d t3, f4
    li      t0, 0x4026000000000000
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 7. Dual-issue pair: both slots wait on different loads + one slot waits */
    EVICT_ALL
    ld      t1, 0(s10)
    ld      t2, 16(s10)
    .balign 8
    addi    t3, t1, 7
    sd      t1, 0(t2)
    ld      t4, 0x80(s10)
    li      t0, 107
    bne     t3, t0, fail
    li      t0, 100
    bne     t4, t0, fail
    /* One slot waits only */
    EVICT_ALL
    li      a2, 50
    ld      t1, 0(s10)
    .balign 8
    addi    t3, a2, 5
    sd      t1, 0x80(s10)
    ld      t4, 0x80(s10)
    li      t0, 55
    bne     t3, t0, fail
    li      t0, 100
    bne     t4, t0, fail
    addi    s6, s6, 1

    /* 8. Load -> JALR */
    EVICT_ALL
    li      t3, 0
    ld      t1, 24(s10)
    jalr    ra, t1, 0
    j       fail
jalr_target:
    addi    t3, t3, 1
    li      t0, 1
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 9. Load -> branch (taken & not-taken) + branch flush during wait */
    EVICT_ALL
    li      t0, 100
    ld      t1, 0(s10)
    beq     t1, t0, br_taken_ok
    j       fail
br_taken_ok:
    EVICT_ALL
    li      t0, 999
    ld      t1, 0(s10)
    beq     t1, t0, fail
    /* Taken branch flushes following load-wait */
    EVICT_ALL
    li      t4, 0x7777
    ld      t1, 0(s10)
    beq     zero, zero, br_flush_skip
    addi    t4, t1, 1
br_flush_skip:
    li      t0, 0x7777
    bne     t4, t0, fail
    addi    s6, s6, 1

    /* 10. Load -> store (base addr AND store data from separate loads) */
    EVICT_ALL
    sd      zero, 0x80(s10)
    fence   rw, rw
    EVICT_ALL
    ld      t1, 16(s10)
    ld      t2, 0(s9)
    sd      t2, 0(t1)
    ld      t3, 0x80(s10)
    li      t0, 200
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 11. Faulting load -> consumer (zero side effects) */
    li      s5, 0
    lla     s4, after_fault
    li      t4, 0xCAFE
    sd      t4, 0x90(s10)
    fence   rw, rw
    ld      t1, 0(s7)
    addi    t1, t1, 1
    sd      zero, 0x90(s10)
after_fault:
    li      t0, 1
    bne     s5, t0, fail
    ld      t3, 0x90(s10)
    bne     t3, t4, fail
    addi    s6, s6, 1

    /* 12. Load -> AMO, AMO -> use */
    li      t0, 50
    sd      t0, 0xA0(s10)
    fence   rw, rw
    EVICT_ALL
    ld      t1, 0(s10)
    addi    t2, s10, 0xA0
    amoadd.d t3, t1, (t2)
    addi    t4, t3, 5
    li      t0, 55
    bne     t4, t0, fail
    ld      t5, 0xA0(s10)
    li      t0, 150
    bne     t5, t0, fail
    addi    s6, s6, 1

    /* 13. LR/SC -> use (success & fail) */
    addi    t2, s10, 0xA8
    li      t0, 77
    sd      t0, 0(t2)
    fence   rw, rw
    lr.d    t1, (t2)
    addi    t3, t1, 1
    sc.d    t4, t3, (t2)
    addi    t5, t4, 10
    li      t0, 10
    bne     t5, t0, fail
    sc.d    t4, t3, (t2)
    beqz    t4, fail
    addi    s6, s6, 1

    /* 14. DIV & FDIV freeze overlapped with load-use wait */
    EVICT_ALL
    li      a1, 1000
    li      a2, 7
    ld      t1, 0(s10)
    div     t2, a1, a2
    add     t3, t1, t2
    li      t0, 242
    bne     t3, t0, fail
    EVICT_ALL
    fld     f1, 8(s10)          /* 2.0d */
    fld     f2, 8(s9)           /* 3.0d */
    fdiv.d  f5, f2, f1          /* 1.5d = 0x3FF8000000000000 */
    fadd.d  f6, f5, f1          /* 3.5d = 0x400C000000000000 */
    fmv.x.d t3, f6
    li      t0, 0x400C000000000000
    bne     t3, t0, fail
    addi    s6, s6, 1

    /* 15. WAW overwrite GPR (0, 1, 2 intervening ops; cached miss, uncached, AMO) */
    /* 15a: cached miss, 0 intervening */
    EVICT_ALL
    ld      t1, 0(s10)          /* miss -> 100 */
    li      t1, 999             /* WAW overwrite */
    addi    t2, t1, 1           /* must see 999 -> 1000 */
    li      t0, 1000
    bne     t2, t0, fail
    /* 15b: cached miss, 1 intervening */
    EVICT_ALL
    ld      t1, 0(s10)
    li      t1, 888
    nop
    addi    t2, t1, 1
    li      t0, 889
    bne     t2, t0, fail
    /* 15c: cached miss, 2 intervening */
    EVICT_ALL
    ld      t1, 0(s10)
    li      t1, 777
    nop
    nop
    addi    t2, t1, 1
    li      t0, 778
    bne     t2, t0, fail
    /* 15d: uncached load WAW overwrite */
    li      a4, 0x10000000
    ld      t1, 0(a4)           /* uncached load */
    li      t1, 555
    addi    t2, t1, 2
    li      t0, 557
    bne     t2, t0, fail
    /* 15e: AMO WAW overwrite */
    addi    t3, s10, 0xA0
    li      a4, 1
    amoadd.d t1, a4, (t3)
    li      t1, 444
    addi    t2, t1, 3
    li      t0, 447
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* 16. WAW overwrite FPR (0, 1, 2 intervening ops, cached miss) */
    li      t0, 0x4014000000000000  /* 5.0d */
    fmv.d.x f10, t0
    li      t0, 0x3FF0000000000000  /* 1.0d */
    fmv.d.x f11, t0
    /* 0 intervening */
    EVICT_ALL
    fld     f1, 8(s10)          /* miss -> 2.0d */
    fadd.d  f1, f10, f11        /* WAW overwrite -> 6.0d */
    fadd.d  f2, f1, f11         /* must see 6.0d -> 7.0d (0x401C000000000000) */
    fmv.x.d t2, f2
    li      t0, 0x401C000000000000
    bne     t2, t0, fail
    /* 1 intervening */
    EVICT_ALL
    fld     f1, 8(s10)
    fadd.d  f1, f10, f11
    nop
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    li      t0, 0x401C000000000000
    bne     t2, t0, fail
    /* 2 intervening */
    EVICT_ALL
    fld     f1, 8(s10)
    fadd.d  f1, f10, f11
    nop
    nop
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    li      t0, 0x401C000000000000
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* 17. Two loads to SAME rd (prior miss, later miss, both miss) -> younger wins */
    /* 17a: prior miss (100), later hit (200) -> 200 */
    EVICT_ALL
    ld      a1, 0(s9)
    fence   rw, rw
    ld      t1, 0(s10)
    ld      t1, 0(s9)
    addi    t2, t1, 1
    li      t0, 201
    bne     t2, t0, fail
    /* 17b: prior hit (100), later miss (200) -> 200 */
    EVICT_ALL
    ld      a1, 0(s10)
    fence   rw, rw
    ld      t1, 0(s10)
    ld      t1, 0(s9)
    addi    t2, t1, 1
    li      t0, 201
    bne     t2, t0, fail
    /* 17c: both miss (100 then 200) -> 200 */
    EVICT_ALL
    ld      t1, 0(s10)
    ld      t1, 0(s9)
    addi    t2, t1, 1
    li      t0, 201
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* 18. Software IRQ during load-use wait (CLINT MSIP hart 0 at 0x02000000) */
    li      s5, 0
    lla     s4, irq_ret_dummy
    li      t0, (1 << 3)        /* MIE.MSIE */
    csrs    mie, t0
    li      t0, (1 << 3)        /* mstatus.MIE */
    csrs    mstatus, t0
    EVICT_ALL
    li      a4, 0x02000000      /* CLINT MSIP hart 0 */
    li      t0, 1
    sw      t0, 0(a4)           /* trigger MSIP */
    ld      t1, 0(s10)          /* miss -> 100 */
    addi    t2, t1, 11          /* waits on t1 while MSIP pending -> 111 */
    li      t0, 111
    bne     t2, t0, fail
    beqz    s5, fail            /* IRQ must have been taken */
    csrci   mstatus, (1 << 3)
    addi    s6, s6, 1

    /* Total = 19 checks */
    /* 19. Uncached load -> direct use + uncached/AMO WAW with 1..2 intervening ops + FPR uncached WAW */
    li      a4, 0x02004000          /* CLINT mtimecmp (uncached R/W) */
    li      t0, 0x7FFFFFFFFFFFFFF0
    sd      t0, 0(a4)
    fence   rw, rw
    ld      t1, 0(a4)               /* uncached load */
    addi    t2, t1, 5               /* direct use */
    li      t0, 0x7FFFFFFFFFFFFFF5
    bne     t2, t0, fail
    /* uncached WAW: 1 intervening */
    ld      t1, 0(a4)
    li      t1, 611
    nop
    addi    t2, t1, 1
    li      t0, 612
    bne     t2, t0, fail
    /* uncached WAW: 2 intervening */
    ld      t1, 0(a4)
    li      t1, 622
    nop
    nop
    addi    t2, t1, 1
    li      t0, 623
    bne     t2, t0, fail
    /* AMO WAW: 1 intervening */
    addi    t3, s10, 0xA0
    li      a5, 1
    amoadd.d t1, a5, (t3)
    li      t1, 455
    nop
    addi    t2, t1, 1
    li      t0, 456
    bne     t2, t0, fail
    /* AMO WAW: 2 intervening */
    amoadd.d t1, a5, (t3)
    li      t1, 466
    nop
    nop
    addi    t2, t1, 1
    li      t0, 467
    bne     t2, t0, fail
    /* FPR uncached load WAW: 0, 1, 2 intervening */
    fld     f1, 0(a4)
    fadd.d  f1, f10, f11
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    li      t0, 0x401C000000000000
    bne     t2, t0, fail
    fld     f1, 0(a4)
    fadd.d  f1, f10, f11
    nop
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    bne     t2, t0, fail
    fld     f1, 0(a4)
    fadd.d  f1, f10, f11
    nop
    nop
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* 20. Two FPR loads to SAME rd (prior miss, later miss, both miss) -> younger wins */
    /* 20a: prior miss (2.0d), later hit (3.0d) -> 3.0d + 1.0d = 4.0d (0x4010000000000000) */
    EVICT_ALL
    ld      a1, 8(s9)
    fence   rw, rw
    fld     f1, 8(s10)
    fld     f1, 8(s9)
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    li      t0, 0x4010000000000000
    bne     t2, t0, fail
    /* 20b: prior hit (2.0d), later miss (3.0d) -> 3.0d + 1.0d = 4.0d */
    EVICT_ALL
    ld      a1, 8(s10)
    fence   rw, rw
    fld     f1, 8(s10)
    fld     f1, 8(s9)
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    li      t0, 0x4010000000000000
    bne     t2, t0, fail
    /* 20c: both miss (2.0d then 3.0d) -> 3.0d + 1.0d = 4.0d */
    EVICT_ALL
    fld     f1, 8(s10)
    fld     f1, 8(s9)
    fadd.d  f2, f1, f11
    fmv.x.d t2, f2
    li      t0, 0x4010000000000000
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* 21. FDIV executing while another source waits on load */
    EVICT_ALL
    fld     f3, 8(s8)               /* miss -> 5.0d */
    fdiv.d  f5, f10, f11            /* 5.0d / 1.0d = 5.0d (ready operands, starts executing!) */
    fadd.d  f6, f5, f3              /* waits on fdiv freeze AND f3 load */
    fmv.x.d t2, f6
    li      t0, 0x4024000000000000  /* 10.0d */
    bne     t2, t0, fail
    /* Also FDIV executing while next op depends only on a pending miss load */
    EVICT_ALL
    fld     f3, 8(s8)               /* miss -> 5.0d */
    fdiv.d  f5, f10, f11            /* 5.0d / 1.0d = 5.0d */
    fadd.d  f6, f3, f11             /* 5.0d + 1.0d = 6.0d (0x4018000000000000) */
    fmv.x.d t2, f6
    li      t0, 0x4018000000000000
    bne     t2, t0, fail
    addi    s6, s6, 1

    /* 22. SC waiting on load (both base and data) with Hart 1 contending via AMO/SC */
    sd      zero, 0xC0(s10)         /* h1 start flag = 0 */
    sd      zero, 0xC8(s10)         /* h1 done flag = 0 */
    sd      zero, 0xD0(s10)         /* h1 AMO counter */
    addi    t0, s10, 0xE0
    sd      t0, 0xD8(s10)           /* pointer to SC target */
    sd      t0, 0x40(s9)            /* pointer on distinct line for base-miss SC */
    li      t0, 42
    sd      t0, 0xE0(s10)           /* SC target initial value */
    fence   rw, rw
    /* Wake Hart 1 to contend with AMO & SC */
    li      t0, 1
    sd      t0, 0xC0(s10)
    fence   rw, rw
    /* 22a: SC waiting on load for DATA (miss) */
    EVICT_ALL
    addi    a2, s10, 0xE0
221:
    lr.d    t1, (a2)
    ld      t2, 0(s9)               /* miss -> 200 */
    sc.d    t3, t2, (a2)            /* SC waits in EX on data t2 */
    bnez    t3, 221b
    ld      t4, 0(a2)
    li      t0, 200
    bne     t4, t0, fail
    /* 22b: SC waiting on load for BASE (miss) */
    EVICT_ALL
222:
    ld      a2, 0xD8(s10)           /* -> &0xE0(s10) */
    lr.d    t1, (a2)
    ld      a3, 0x40(s9)            /* miss -> &0xE0(s10) */
    li      t2, 333
    sc.d    t3, t2, (a3)            /* SC waits in EX on base a3 */
    bnez    t3, 222b
    ld      t4, 0xE0(s10)
    li      t0, 333
    bne     t4, t0, fail
    /* Wait for Hart 1 to finish contending */
223:
    ld      t0, 0xC8(s10)
    beqz    t0, 223b
    fence   rw, rw
    ld      t0, 0xD0(s10)
    li      t1, 32
    bne     t0, t1, fail
    addi    s6, s6, 1

    li      t0, 22
    bne     s6, t0, fail
    sd      s6, 0(s11)
    sd      zero, 8(s11)
1:  wfi
    j       1b

trap_handler:
    addi    s5, s5, 1
    csrr    t0, mcause
    bltz    t0, handle_irq
    csrw    mepc, s4
    mret
handle_irq:
    li      t0, 0x02000000
    sw      zero, 0(t0)         /* clear MSIP */
    mret

irq_ret_dummy:
    j       fail

fail:
    li      t0, 0xDEAD0000
    or      t0, t0, s6
    sd      t0, 0(s11)
    li      t0, 2
    sd      t0, 8(s11)
2:  wfi
    j       2b

park_hart1:
    li      s10, 0x80060000
1:  ld      t0, 0xC0(s10)
    beqz    t0, 1b
    addi    s1, s10, 0xD0
    addi    s2, s10, 0xE8
    sd      zero, 0(s2)
    li      t0, 0
    li      t1, 32
2:  li      t2, 1
    amoadd.d t3, t2, (s1)
3:  lr.d    t4, (s2)
    addi    t4, t4, 1
    sc.d    t5, t4, (s2)
    bnez    t5, 3b
    addi    t0, t0, 1
    blt     t0, t1, 2b
    fence   rw, rw
    li      t0, 1
    sd      t0, 0xC8(s10)
4:  wfi
    j       4b
