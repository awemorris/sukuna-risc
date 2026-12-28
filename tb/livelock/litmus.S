/*
 * The order of the own stores of a hart, seen in values, while the other hart
 * stores without a pause.  A wrong value ends with exit code 1.
 *
 * -DK=<n>  1 new code, FENCE.I, run it
 *          2 new PTE, SFENCE.VMA, load through it
 *          3 data, FENCE, IPI: the handler sees the data
 *          4 store, CBO.CLEAN or CBO.FLUSH: the memory behind the L2 has it
 *          5 store, AMO on the same doubleword
 *          6 store, LR/SC on the same doubleword
 *          7 SB with fences     8 MP
 *          9 AMO counter       10 LR/SC counter
 *         11 hart 1 writes code and raises a flag, hart 0 runs FENCE.I only
 *         12 hart 1 writes a PTE and raises a flag, hart 0 runs SFENCE.VMA only
 *          (1, 2, 4..6: hart 0 checks, hart 1 is a store loop; 3: hart 1 sends;
 *           7..12: both harts take part and store between their steps)
 * -DA=<n>  the other stores: 0 none, 1 the same doubleword again and again,
 *          2 many lines, 3 the lines under test, 4 AMO and stores (K = 1, 2,
 *          4..6)
 */

#define ROUNDS  150
#define FLAG    0x80108000

    /* older stores of the own hart, in the store buffer before the tested one */
    .macro PRE
    sd   s0, 512(s4)
    sd   s0, 576(s4)
    sd   s0, 640(s4)
    .endm

    /* stores of a participant of K = 7..10 */
    .macro DENSE
#if A == 1
    .rept 4
    sd   t0, 0(s3)
    .endr
#elif A == 2
    .irp o,0,64,128,192,256,320,384,448
    sd   zero, \o(s3)
    .endr
#elif A == 3
    sd   t0, 0(s7)
    sd   t0, 8(s7)
    sd   t0, 0(s7)
#endif
    .endm

.section .text
.globl _start
_start:
    csrr a0, mhartid
    li   s2, FLAG
    li   s3, 0x80200000
    slli t1, a0, 16
    add  s3, s3, t1                /* private region of this hart */
    li   s4, 0x80140000            /* data under test */
    li   s11, 0x10000100           /* report and end */
    li   t0, 1
    li   s0, ROUNDS

#if K >= 7
    /* ---------------- both harts take part ---------------- */
    slli t1, a0, 3                 /* A = 3: other doublewords of a line under test */
#if K == 8
    addi s7, s4, 272
#else
    addi s7, s4, 32
#endif
    add  s7, s7, t1
    li   s5, 1                     /* round */
    li   s6, ROUNDS
#if K == 11
    lla  s1, slot
#elif K == 12
    li   s9, 0x80121050            /* entry 10: VA 0x81400000 */
    li   s10, 0x81400000
    li   a5, (0x80400000 >> 2) | 0xcf
    li   a6, (0x80600000 >> 2) | 0xcf
    bnez a0, 2f
    li   a1, 0x80120000            /* root table */
    li   a2, 0x80121000            /* level 1 */
    srli t1, a2, 2
    ori  t1, t1, 1
    sd   t1, 16(a1)                /* VA 0x80000000..0xbfffffff */
    li   a3, 0x80400000
    sd   a3, 0(a3)
    li   a4, 0x80600000
    sd   a4, 0(a4)
    sd   a5, 0(s9)
    li   t1, 0x1800
    csrc mstatus, t1
    li   t1, 0x0800                /* MPP = S */
    csrs mstatus, t1
    li   t1, 8 << 60 | 0x80120
    csrw satp, t1
    sfence.vma
    fence rw, rw
    sd   t0, 512(s4)               /* the tables are ready */
    j    3f
2:  ld   t1, 512(s4)
    beqz t1, 2b
3:
#endif
round:
#if K == 7
    /* barrier */
    addi a1, s4, 704
    addi a2, s4, 768
    beqz a0, 1f
    mv   t1, a1
    mv   a1, a2
    mv   a2, t1
1:  sd   s5, 0(a1)
2:  ld   t1, 0(a2)
    blt  t1, s5, 2b
    /* vary the timing of the two harts */
    beqz a0, 4f
    andi t1, s5, 7
3:  addi t1, t1, -1
    bgez t1, 3b
4:  addi a1, s4, 0                 /* x */
    addi a2, s4, 256               /* y */
    beqz a0, 5f
    mv   t1, a1
    mv   a1, a2
    mv   a2, t1
5:  DENSE
    sd   s5, 0(a1)
    fence rw, rw
    ld   a3, 0(a2)
    DENSE
    bnez a0, 7f
6:  ld   t1, 1024(s4)              /* result of hart 1 ready */
    blt  t1, s5, 6b
    fence r, rw
    bge  a3, s5, 8f
    ld   a4, 960(s4)
    bge  a4, s5, 8f
    j    bad                       /* both loads saw the old value */
7:  sd   a3, 960(s4)
    fence w, w
    sd   s5, 1024(s4)
8:
#elif K == 8
    beqz a0, 4f
    DENSE                          /* writer */
    sd   s5, 256(s4)               /* data */
    fence w, w
    sd   s5, 320(s4)               /* flag */
    DENSE
1:  ld   t1, 960(s4)
    blt  t1, s5, 1b
    j    8f
4:  DENSE                          /* reader */
2:  ld   t1, 320(s4)
    blt  t1, s5, 2b
    fence r, rw
    ld   a3, 256(s4)
    bne  a3, s5, bad
    DENSE
    fence rw, w
    sd   s5, 960(s4)
8:
#elif K == 11 || K == 12
    beqz a0, 4f
    DENSE                          /* writer: hart 1 */
#if K == 11
    andi a1, s5, 0x7ff
    slli a1, a1, 20
    li   a2, 0x00000693            /* addi a3, x0, imm */
    or   a1, a1, a2
    sw   a1, 0(s1)
#else
    andi a1, s5, 1
    mv   a2, a5
    beqz a1, 1f
    mv   a2, a6
1:  sd   a2, 0(s9)
#endif
    fence w, w
    sd   s5, 320(s4)               /* flag */
3:  DENSE
    ld   t1, 960(s4)
    blt  t1, s5, 3b
    j    8f
4:  DENSE                          /* reader: hart 0 */
2:  ld   t1, 320(s4)
    blt  t1, s5, 2b
    fence r, rw
#if K == 11
    fence.i
    jalr ra, 0(s1)
    andi a4, s5, 0x7ff
    bne  a3, a4, bad
#else
    sfence.vma
    li   t2, 0x20000               /* MPRV */
    csrs mstatus, t2
    ld   a3, 0(s10)
    csrc mstatus, t2
    andi a1, s5, 1
    li   a4, 0x80400000
    beqz a1, 1f
    li   a4, 0x80600000
1:  bne  a3, a4, bad
#endif
    DENSE
    fence rw, w
    sd   s5, 960(s4)
8:
#elif K == 9
    DENSE
    amoadd.d x0, t0, (s4)
    DENSE
#elif K == 10
    addi a1, s4, 128
    DENSE
1:  lr.d a3, (a1)
    addi a3, a3, 1
    sc.d a4, a3, (a1)
    bnez a4, 1b
    DENSE
#endif
    addi s5, s5, 1
    ble  s5, s6, round

    /* end barrier */
    addi t1, s4, 1088
    amoadd.d x0, t0, (t1)
    bnez a0, halt
    li   t2, 2
1:  ld   t3, 0(t1)
    bne  t3, t2, 1b
    fence r, rw
#if K == 9
    ld   a2, 0(s4)
    li   a3, 2 * ROUNDS
    bne  a2, a3, bad
#elif K == 10
    ld   a2, 128(s4)
    li   a3, 2 * ROUNDS
    bne  a2, a3, bad
#endif
    j    good

#else
    /* ---------------- hart 0 checks ---------------- */
    bnez a0, other

#if K == 2
    li   a0, 0x80120000            /* root table */
    li   a1, 0x80121000            /* level 1 */
    srli t1, a1, 2
    ori  t1, t1, 1
    sd   t1, 16(a0)                /* VA 0x80000000..0xbfffffff */
    li   s5, 0x80400000
    li   s6, 0x80600000
    srli t1, s5, 2
    ori  s7, t1, 0xcf
    srli t1, s6, 2
    ori  s8, t1, 0xcf
    sd   s5, 0(s5)
    sd   s6, 0(s6)
    addi s9, a1, 0x50              /* entry 10: VA 0x81400000 */
    li   s10, 0x81400000
    sd   s7, 0(s9)
    li   a6, 0x20000               /* MPRV */
    li   t1, 0x1800
    csrc mstatus, t1
    li   t1, 0x0800                /* MPP = S */
    csrs mstatus, t1
    li   t1, 8 << 60 | 0x80120
    csrw satp, t1
    sfence.vma
#endif
#if K == 3
    lla  t1, ipi
    csrw mtvec, t1
    li   t1, 8
    csrw mie, t1
    csrsi mstatus, 8
    li   s5, 0x02000000
    li   s6, 0
#endif
    li   t2, 0                     /* run the lines behind the loop first: */
    j    behind                    /* a fetch past its end must not miss   */
warmed:                            /* in the L1I once hart 1 stores        */
    li   t2, 1
    sd   t0, 0(s2)                 /* release hart 1 */
    li   t1, 500
1:  addi t1, t1, -1
    bnez t1, 1b
    lla  s1, slot
    .balign 64
loop:
#if K == 1
    andi a1, s0, 0x7ff
    slli a1, a1, 20
    li   a2, 0x00000513            /* addi a0, x0, imm */
    or   a1, a1, a2
    andi a4, s0, 7
    slli a4, a4, 2
    add  a4, a4, s1
    li   a5, 0x00008067            /* ret */
    PRE
    sw   a5, 4(a4)
    sw   a1, 0(a4)
    fence.i
    jalr ra, 0(a4)
    andi a3, s0, 0x7ff
    bne  a0, a3, bad
#elif K == 2
    andi a1, s0, 1
    mv   a2, s7
    mv   a3, s5
    beqz a1, 2f
    mv   a2, s8
    mv   a3, s6
2:  PRE
    sd   a2, 0(s9)
    sfence.vma
    csrs mstatus, a6
    ld   a4, 0(s10)
    csrc mstatus, a6
    bne  a4, a3, bad
#elif K == 3
    csrr a1, mscratch              /* the loop that the IPI interrupts */
    addi a2, a2, 1
    fence rw, rw
    j    3f
    .balign 64
ipi:
    addi s6, s6, 1
    ld   a4, 0(s4)
    bne  a4, s6, bad
    ld   a4, 256(s4)
    bne  a4, s6, bad
    sw   zero, 0(s5)
    lw   a4, 0(s5)
    fence iorw, iorw
    sd   s6, 320(s4)
    li   a4, ROUNDS
    beq  s6, a4, good
    mret
3:  j    loop
#elif K == 4
    PRE
    sd   s0, 0(s4)
    andi a2, s0, 1
    beqz a2, 4f
    cbo.clean (s4)
    j    5f
4:  cbo.flush (s4)
5:  fence iorw, iorw
    li   a1, 0x10000420
    sd   s4, 0(a1)                 /* the testbench compares the memory */
    sd   s0, 8(a1)
#elif K == 5
    PRE
    sd   s0, 128(s4)
    addi a1, s4, 128
    amoadd.d.aq a3, t0, (a1)
    bne  a3, s0, bad
    ld   a3, 128(s4)
    addi a4, s0, 1
    bne  a3, a4, bad
#elif K == 6
    PRE
    sd   s0, 128(s4)
    addi a1, s4, 128
4:  lr.d.aq a3, (a1)
    bne  a3, s0, bad
    addi a4, a3, 1
    sc.d a5, a4, (a1)
    bnez a5, 4b
    ld   a3, 128(s4)
    bne  a3, a4, bad
#endif
    addi s0, s0, -1
    bnez s0, loop
behind:
    .rept 32
    nop
    .endr
    .balign 64                     /* the end of hart 0, in one line */
    beqz t2, warmed
    sd   zero, 8(s11)
9:  j    9b

    .balign 64
slot:
    .rept 16
    .word 0x00100073               /* ebreak */
    .endr

    .balign 64
other:
    ld   t1, 0(s2)
    beqz t1, other
    li   t1, 1500                  /* hart 0 runs a few rounds: its code is */
9:  addi t1, t1, -1                /* then in the L1I when the stores start */
    bnez t1, 9b
#if K == 3
    li   s5, 0x02000000
    li   s6, 0
1:  addi s6, s6, 1
    sd   s6, 0(s4)
#if A == 1
    .rept 16
    sd   s6, 64(s4)
    .endr
#elif A == 2
    .irp o,0,64,128,192,256,320,384,448,512,576,640,704,768,832,896,960
    sd   s6, \o(s3)
    .endr
#elif A == 3
    .rept 8
    sd   s6, 8(s4)
    sd   s6, 264(s4)
    .endr
#endif
    sd   s6, 256(s4)
    fence rw, o
    sw   t0, 0(s5)
2:  ld   a4, 320(s4)
    bne  a4, s6, 2b
    j    1b
#elif A == 0
1:  wfi
    j    1b
#elif A == 1
    .balign 64
1:  sd   t0, 0(s3)
    sd   t0, 0(s3)
    j    1b
#elif A == 2                       /* 1 MiB: lines of the L2 are written back */
1:  mv   t1, s3
    li   t2, 0x100000
    add  t2, t1, t2
2:  sd   zero, 0(t1)
    sd   zero, 8(t1)
    sd   zero, 16(t1)
    sd   zero, 24(t1)
    addi t1, t1, 64
    bltu t1, t2, 2b
    j    1b
#elif A == 3                       /* other doublewords of the lines of hart 0 */
#if K == 1
    lla  a2, slot
    addi a2, a2, 56
#elif K == 2
    li   a2, 0x80121070
#elif K == 5
    addi a2, s4, 184
#else
    addi a2, s4, 56                /* not the line of an LR/SC loop */
#endif
    .balign 64
1:  sd   t0, 0(a2)
    sd   t0, 0(a2)
    sd   t0, 0(a2)
    j    1b
#elif A == 4
    addi a2, s3, 64
1:  amoswap.w.aq a0, t0, (a2)
    sd   t0, 0(s3)
    j    1b
#endif
#endif

good:
    sd   zero, 8(s11)
    j    halt
bad:
    sd   t0, 8(s11)
halt:
    j    halt

#if K == 11
    .balign 64
slot:
    .word 0x00000693
    ret
#endif
