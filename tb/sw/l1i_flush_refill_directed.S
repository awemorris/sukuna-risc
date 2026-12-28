/*
 * Directed test for a flush during an L1I refill:
 *   1. A taken branch in the last word of a line leaves the next line's miss
 *      behind; the next line is then called, after 0..9 instructions
 *   2. A line is rewritten and fence.i runs while the old contents are on their
 *      way: they must not stay in the cache
 *   3. The next line answers with an error: no exception unless it is executed
 *   4. A loop whose backward branch ends a line must not miss in every round
 * Both harts run parts 1 and 4 at once.
 *
 * On a failure the exit code is the part, plus 0x100 for hart 1.
 */

.section .text.start
.globl _start
_start:
    csrr    s0, mhartid
    li      t0, 2
    bgeu    s0, t0, park
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80100000     /* flags */
    lla     t0, unexpected
    csrw    mtvec, t0
    j       part1

/* The first line leaves through its last word; the second one returns \id */
.macro LINES id, n, dw
    .balign 64
    j       79f
78:                             /* the target of the branch, in this line */
    .rept   \n
    nop
    .endr
    jal     ra, 77f
    j       76f
    .fill   12 - \n, 4, 0x13
79:
    beq     x0, x0, 78b         /* resolved in EX, after the next line has missed */
77:
    .rept   \dw
    nop
    .endr
    li      a0, \id
    ret
    .balign 64
76:
    li      t0, \id
    beq     a0, t0, 75f
    j       fail
75:
.endm

    .balign 64
part1:
    li      s1, 1
    .irp    dw, 0, 5, 12
    .irp    n, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9
    LINES   (100 + \dw * 16 + \n), \n, \dw
    .endr
    .endr

    li      s1, 4
    .balign 64
    li      s3, 200
    csrr    s4, mcycle
    j       41f
    .balign 64
    .fill   12, 4, 0x13
41:
    nop
    nop
    addi    s3, s3, -1
    bnez    s3, 41b
    nop
    csrr    s5, mcycle
    sub     s5, s5, s4
    li      t0, 2000
    bltu    s5, t0, 42f
    j       fail
42:
    beqz    s0, part2
    li      t0, 1
    fence   rw, rw
    sd      t0, 0(s10)
    j       park

/* The line behind a store and a fence.i is already being fetched when the store
   rewrites it: li a0, 1 becomes li a0, 2 */
.macro REWRITE n, dw, own
    lla     s6, 77f
    lla     s7, two
    lw      s7, 0(s7)
    li      a0, 0
    .if     \own                /* the store hits, so it is done early */
    lw      t0, 0(s6)
    sw      t0, 0(s6)
    fence
    .endif
    .balign 64
    .fill   14 - \n, 4, 0x13
    sw      s7, (\dw * 4)(s6)
    fence.i
    .rept   \n
    nop
    .endr
77:                             /* on a line boundary */
    .rept   \dw
    nop
    .endr
    li      a0, 1
    .balign 64
    li      t0, 2
    beq     a0, t0, 75f
    j       fail
75:
.endm

two:
    li      a0, 2

    .balign 64
part2:
    li      s1, 2
    .irp    dw, 0, 5, 12
    .irp    n, 0, 1, 2, 3, 4, 5, 6, 7
    REWRITE \n, \dw, 0
    REWRITE \n, \dw, 1
    .endr
    .endr

/* A copy of this line ends right below the window that answers with an error */
    j       part3
    .balign 64
edge:
    addi    s8, s8, 1
    ret
    .fill   13, 4, 0x13
    beq     x0, x0, edge

part3:
    li      s1, 3
    li      s9, 0x80F00000
    addi    t1, s9, -64
    lla     t0, edge
    li      t2, 8
31:
    ld      t3, 0(t0)
    sd      t3, 0(t1)
    addi    t0, t0, 8
    addi    t1, t1, 8
    addi    t2, t2, -1
    bnez    t2, 31b
    fence.i
    li      s8, 0
    li      s2, 10
32:
    addi    t1, s9, -4
    jalr    ra, 0(t1)
    addi    s2, s2, -1
    bnez    s2, 32b
    li      t0, 10
    bne     s8, t0, fail
    lla     t0, expected
    csrw    mtvec, t0
    jr      s9                  /* executed: instruction access fault */
    .balign 4
expected:
    csrr    t0, mcause
    li      t1, 1
    bne     t0, t1, fail
    csrr    t0, mepc
    bne     t0, s9, fail

    li      s1, 5               /* hart 1 did not finish */
    li      t2, 200000
33:
    ld      t0, 0(s10)
    bnez    t0, 34f
    addi    t2, t2, -1
    bnez    t2, 33b
    j       fail
34:
    sd      zero, 8(s11)
    j       park

    .balign 4
unexpected:
fail:
    slli    t0, s0, 8
    or      t0, t0, s1
    sd      t0, 8(s11)
park:
    wfi
    j       park
