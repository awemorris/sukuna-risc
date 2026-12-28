/*
 * Directed test for the reads of minstret while the other hart stores in a
 * tight loop.  The read waits until the store buffers are empty, and the stores
 * of the other hart leave gaps of one or two cycles only: the read must finish
 * all the same.  Hart 1 goes through loops of S stores and N dependent
 * additions, hart 0 reads and measures the longest read.
 *
 * On a failure the exit code is 1.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    li      s10, 0x80100000     /* the line hart 1 stores to */
    li      s9,  0x80100200     /* set when hart 1 is done */
    beqz    a0, reader
    li      a2, 1
    bne     a0, a2, park

.macro LOOP s, n
    li      t3, 1500 * \n
    .balign 64
1:
    .rept   \s
    sd      a0, 0(s10)
    .endr
    .rept   \n
    addi    t3, t3, -1
    .endr
    beqz    t3, 2f
    j       1b
2:
.endm

    LOOP    2, 1
    LOOP    3, 3
    LOOP    3, 4
    LOOP    4, 6
    LOOP    4, 7
    LOOP    2, 2
    LOOP    3, 2
    LOOP    3, 5
    LOOP    4, 4
    LOOP    4, 8
    li      a2, 1
    sd      a2, 0(s9)
    j       park

reader:
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s2, 0               /* longest read */
    sd      zero, 0(s9)
    .balign 64
3:
    csrr    a3, mcycle
    csrr    a1, minstret
    csrr    a4, mcycle
    sub     a4, a4, a3
    bgeu    s2, a4, 4f
    mv      s2, a4
4:
    ld      a5, 0(s9)
    beqz    a5, 3b
    sd      s2, 0(s11)
    li      a5, 1000
    sltu    a5, a5, s2
    sd      a5, 8(s11)
park:
    wfi
    j       park
