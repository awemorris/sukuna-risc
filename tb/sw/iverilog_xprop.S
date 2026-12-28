/*
 * Dual-hart RV64G smoke test for 4-state Icarus Verilog X-propagation check.
 * Every architectural register is initialized before read; exercises ALU,
 * shifts, branches, MUL/DIV/REM, cached loads/stores, FP arithmetic, and
 * cross-hart DDR communication.
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, hart1_entry

    /* Hart 0 */
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s0,  0x80010000     /* shared DDR sync area */
    li      s1,  0x80010100     /* hart 0 scratch */

    /* Integer ALU & shifts */
    li      t0, 1234
    li      t1, 567
    add     t2, t0, t1          /* 1801 */
    sub     t3, t0, t1          /* 667  */
    xor     t4, t2, t3          /* 1426 */
    slli    t5, t4, 3           /* 11408 */
    srli    t6, t5, 2           /* 2852 */

    /* Branch loop: sum 4..1 = 10 */
    li      a0, 4
    li      a1, 0
1:
    add     a1, a1, a0
    addi    a0, a0, -1
    bnez    a0, 1b

    /* MUL / DIV / REM */
    li      a2, 97
    li      a3, 13
    mul     a4, a2, a3          /* 1261 */
    div     a5, a4, a3          /* 97   */
    rem     a6, a2, a3          /* 6    */

    /* Cached store + load-use */
    add     s2, t6, a1          /* 2862 */
    add     s2, s2, a4          /* 4123 */
    add     s2, s2, a5          /* 4220 */
    add     s2, s2, a6          /* 4226 */
    sd      s2, 0(s1)
    ld      s3, 0(s1)
    addi    s3, s3, 1           /* 4227 */

    /* FP enable + double-precision add/mul */
    li      t0, 0x2000
    csrs    mstatus, t0
    li      t0, 15
    li      t1, 7
    fcvt.d.l f1, t0             /* 15.0  */
    fcvt.d.l f2, t1             /* 7.0   */
    fadd.d  f3, f1, f2          /* 22.0  */
    fmul.d  f4, f3, f2          /* 154.0 */
    fcvt.l.d s4, f4, rtz        /* 154   */
    add     s3, s3, s4          /* 4381  */

    /* Wait for hart 1 result */
2:
    ld      t0, 0(s0)
    beqz    t0, 2b
    fence
    ld      s5, 8(s0)           /* 957   */
    add     s3, s3, s5          /* 5338  */

    sd      s3, 0(s11)
    li      t0, 5338
    bne     s3, t0, fail
    sd      zero, 8(s11)
    j       park

fail:
    li      t1, 1
    sd      t1, 8(s11)
park:
    j       park

hart1_entry:
    li      s0, 0x80010000
    li      t0, 17
    li      t1, 29
    mul     t2, t0, t1          /* 493  */
    slli    t3, t2, 4           /* 7888 */
    divu    t4, t3, t0          /* 464  */
    add     t5, t2, t4          /* 957  */
    sd      t5, 8(s0)
    fence
    li      t6, 1
    sd      t6, 0(s0)
3:
    j       3b
