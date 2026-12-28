#!/usr/bin/python3
"""turns.py S0 S1 LINES STRIDE CBO PASSES: both harts run a loop larger than
the L1I (LINES lines of 16 instructions) with stores mixed in, so that L1I
refills and store-buffer writes wait for the arbiter all the time.

  S0      stores in each line of hart 0
  S1      hart 1 has one store in every S1-th line
  STRIDE  0: the stores of hart 0 go to one line, else the step between them
  CBO     each hart ends every CBO-th line with a cbo.clean (0: none)
  PASSES  passes of hart 0; it ends the run and checks its count of additions
"""
import sys

s0, s1, lines, stride, cbo, passes = map(int, sys.argv[1:7])


def body(stores, every, reg, stride, cbo):
    out, adds = [], 0
    for line in range(lines):
        n = stores if line % every == 0 else 0
        ins = ['addi t3, t3, 1'] * 16
        for k in range(n):
            word = line * stores + k
            off = (stride * word) % 2048 if stride else 8 * (word % 8)
            ins[(k * 16) // n] = 'sd t0, %d(%s)' % (off, reg)
        if cbo and line % cbo == 0 and ins[15].startswith('addi'):
            ins[15] = 'cbo.clean (%s)' % reg
        adds += sum(i.startswith('addi') for i in ins)
        out += ins
    return '\n    '.join(out), adds


code0, adds = body(s0, 1, 's2', stride, cbo)
code1, _ = body(1, s1, 's3', 0, cbo)
print('''.section .text
.globl _start
_start:
    csrr a0, mhartid
    li   s2, 0x80500000
    li   s3, 0x80600000
    li   s11, 0x10000100
    li   t0, 1
    li   t3, 0
    li   t6, %d
    bnez a0, h1
    .balign 64
h0:
    %s
    li   t1, 2048
    add  s2, s2, t1
    li   t1, 0x805f0000
    bltu s2, t1, 1f
    li   s2, 0x80500000
1:  addi t6, t6, -1
    bnez t6, 2f
    li   t4, %d
    bne  t3, t4, bad
    sd   zero, 8(s11)
3:  j    3b
2:  j    h0
bad:
    sd   t0, 8(s11)
4:  j    4b
    .balign 64
h1:
    %s
    j    h1''' % (passes, code0, passes * adds, code1))
