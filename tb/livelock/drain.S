/*
 * Two harts: hart 1 stores without a pause, hart 0 runs one operation again
 * and again.  Each operation must finish: waiting for the own stores of a hart
 * is bounded, waiting for those of the other hart is not.
 *
 * -DV=<n>   operation of hart 0 (see drain.sh)
 * -DA=<n>   hart 1: 0 asleep, 1 two stores and a jump, 2 memset of 4 KiB,
 *           3 stores to the line that hart 0 uses
 *
 * The time of one operation is measured with loads of mtime, which are not
 * cached and are not a CSR instruction.  The longest one goes to 0x10000100.
 */

#define FLAG    0x80108000
#define WARM    4
#define ROUNDS  32

.section .text
.globl _start
_start:
    csrr a0, mhartid
    li   s2, FLAG
    li   s3, 0x80200000
    li   s9, 0x80100000            /* data of the operations */
    li   s11, 0x10000100           /* report and end */
    li   a6, 0x0200bff8            /* mtime */
    li   t0, 1
    bnez a0, aggressor

    csrw satp, zero
#if V == 4 || V == 5
    lla  t1, trapped
    csrw mtvec, t1
#endif
#if V == 8
    /* a software interrupt that is pending and not taken (mstatus.MIE = 0) */
    li   t1, 8
    csrw mie, t1
    li   t1, 0x02000000
    sw   t0, 0(t1)
#endif
    li   s0, WARM
    li   s10, 0                    /* 0 = warm up, 1 = measured */
    li   s1, 0                     /* longest operation */
    lla  s5, warm_line
    li   s6, 0
    j    loop

    .balign 64
loop:
#if V == 6
    lla  t1, back
    csrw mepc, t1
    li   t1, 0x1800                /* MPP = M */
    csrs mstatus, t1
#elif V == 7
    lla  t1, back
    csrw sepc, t1
    li   t1, 0x100                 /* SPP = S */
    csrs mstatus, t1
    lla  t1, machine
    csrw mtvec, t1
#endif
    ld   a1, 0(a6)
#if V == 1
    csrr t4, mscratch
#elif V == 2
    csrw mscratch, t4
#elif V == 3
    csrr t4, mcycle
#elif V == 4
    ecall
trapped:
#elif V == 5
    ebreak
trapped:
#elif V == 6
    mret
back:
#elif V == 7
    sret
back:
#elif V == 8
    wfi
#elif V == 9
    fence rw, rw
#elif V == 10
    fence.i
#elif V == 11
    sfence.vma
#elif V == 12
    amoadd.d t4, t0, (s9)
#elif V == 13
    lr.d t4, (s9)
#elif V == 14
    lr.d t4, (s9)
    sc.d t5, t0, (s9)
#elif V == 15
    cbo.clean (s9)
#elif V == 16
    cbo.flush (s9)
#elif V == 17
    cbo.inval (s9)
#elif V == 18
    sd   t0, 0(s9)
#elif V == 19
    ld   t4, 0(s9)
#elif V == 20
    ld   t4, 0(s11)                /* not cached */
#elif V == 21
    /* a line that is not in the L1I: a new one in every measured round */
    jalr ra, 0(s5)
#endif
    ld   a2, 0(a6)
#if V == 7
    ecall                          /* back to M mode */
    .balign 4
machine:
#endif
    sub  a2, a2, a1
    bleu a2, s1, 1f
    mv   s1, a2
1:  add  s5, s5, s6
    addi s0, s0, -1
    bnez s0, loop

    /* A fetch past the end of the loop must not miss in the L1I once hart 1
       stores: the lines behind the loop are run in the warm up */
report:
    beqz s10, pad
    sd   s1, 0(s11)
    sd   zero, 8(s11)
3:  j    3b
pad:
    .rept 32
    nop
    .endr
    li   s10, 1
    li   s0, ROUNDS
    li   s1, 0
    lla  s5, cold_lines
    li   s6, 256
    li   t1, 1000
    sd   t0, 0(s2)                 /* release hart 1 */
    j    delay

    /* in one line: a fetch past the jump stays in it */
    .balign 64
delay:
    addi t1, t1, -1
    bnez t1, delay
    j    loop

    .balign 64
aggressor:
    ld   t1, 0(s2)
    beqz t1, aggressor
    li   t1, 200                   /* hart 0 fetches its code first */
1:  addi t1, t1, -1
    bnez t1, 1b
#if A == 0
4:  wfi
    j    4b
#elif A == 1
    .balign 64
4:  sd   t0, 0(s3)
    sd   t0, 0(s3)
    j    4b
#elif A == 2
    .balign 64
4:  mv   t1, s3
    li   t2, 0x1000
    add  t2, t1, t2
5:  sd   zero, 0(t1)
    sd   zero, 8(t1)
    sd   zero, 16(t1)
    sd   zero, 24(t1)
    sd   zero, 32(t1)
    sd   zero, 40(t1)
    sd   zero, 48(t1)
    sd   zero, 56(t1)
    addi t1, t1, 64
    bltu t1, t2, 5b
    j    4b
#elif A == 3
    .balign 64
4:  sd   t0, 8(s9)
    sd   t0, 16(s9)
    sd   t0, 24(s9)
    j    4b
#endif

    .balign 256
warm_line:
    ret
    .balign 256
cold_lines:
    .rept ROUNDS
    ret
    .balign 256
    .endr
