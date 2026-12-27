#!/usr/bin/env python3
# SPDX-License-Identifier: Zlib
# Copyright (C) 2026 Awe Morris
"""Random RV64FD + integer instruction stream for the comparison with qemu.

Usage: gen_fp_stream.py <seed> <instructions>
Writes an assembly function body(uint64_t *state).  It loads f0-f31 and the
integer pool from state, runs the stream, adds the registers and fcsr into a
checksum every 40 instructions, and stores the checksum in state[0].
"""
import random
import sys

R = random.Random(int(sys.argv[1]))
COUNT = int(sys.argv[2])
POOL = ['x%d' % i for i in list(range(10, 18)) + [28, 29, 30, 31]]
RM = ['rne', 'rtz', 'rdn', 'rup', 'rmm', 'dyn']
SLOTS = 32
label = [0]


def x():
    return R.choice(POOL)


def f():
    # A small set makes dependences between neighbours frequent.
    return 'f%d' % (R.randrange(8) if R.random() < 0.8 else R.randrange(32))


def rm():
    return R.choice(RM)


def slot(size):
    return '%d(s0)' % (R.randrange(SLOTS * 8 // size) * size)


def fp():
    t = R.choice('sd')
    q = R.random()
    if q < 0.34:
        op = R.choices(['fadd', 'fsub', 'fmul', 'fdiv'], [4, 4, 4, 1])[0]
        return '%s.%s %s,%s,%s,%s' % (op, t, f(), f(), f(), rm())
    if q < 0.46:
        op = R.choice(['fmadd', 'fmsub', 'fnmsub', 'fnmadd'])
        return '%s.%s %s,%s,%s,%s,%s' % (op, t, f(), f(), f(), f(), rm())
    if q < 0.49:
        return 'fsqrt.%s %s,%s,%s' % (t, f(), f(), rm())
    if q < 0.64:
        i = R.choice(['w', 'wu', 'l', 'lu'])
        exact = t == 'd' and i in ('w', 'wu')
        return 'fcvt.%s.%s %s,%s%s' % (t, i, f(), x(), '' if exact else ',' + rm())
    if q < 0.76:
        return 'fcvt.%s.%s %s,%s,%s' % (R.choice(['w', 'wu', 'l', 'lu']), t, x(), f(), rm())
    if q < 0.80:
        return R.choice(['fcvt.s.d %s,%s,' % (f(), f()) + rm(), 'fcvt.d.s %s,%s' % (f(), f())])
    if q < 0.88:
        op = R.choice(['fmin', 'fmax', 'fsgnj', 'fsgnjn', 'fsgnjx'])
        return '%s.%s %s,%s,%s' % (op, t, f(), f(), f())
    if q < 0.94:
        return '%s.%s %s,%s,%s' % (R.choice(['feq', 'flt', 'fle']), t, x(), f(), f())
    if q < 0.96:
        return 'fclass.%s %s,%s' % (t, x(), f())
    return R.choice(['fmv.x.d %s,%s' % (x(), f()), 'fmv.x.w %s,%s' % (x(), f()),
                     'fmv.d.x %s,%s' % (f(), x()), 'fmv.w.x %s,%s' % (f(), x())])


def simple():
    q = R.random()
    if q < 0.50:
        return fp()
    if q < 0.68:
        op = R.choice(['add', 'sub', 'xor', 'and', 'or', 'sltu', 'addw', 'sll', 'mul'])
        return '%s %s,%s,%s' % (op, x(), x(), x())
    if q < 0.72:
        return R.choice(['divu', 'rem', 'mulhu']) + ' %s,%s,%s' % (x(), x(), x())
    if q < 0.76:
        return 'addi %s,%s,%d' % (x(), x(), R.randrange(-2048, 2048))
    if q < 0.90:
        op, size = R.choice([('fld', 8), ('flw', 4), ('fsd', 8), ('fsw', 4)])
        return '%s %s,%s' % (op, f(), slot(size))
    if q < 0.97:
        op, size = R.choice([('ld', 8), ('lw', 4), ('lwu', 4), ('sd', 8), ('sw', 4)])
        return '%s %s,%s' % (op, x(), slot(size))
    return R.choice(['frflags %s' % x(), 'fsflags x0', 'fsrmi x0,%d' % R.randrange(5),
                     'frcsr %s' % x()])


def one():
    if R.random() < 0.06:
        label[0] += 1
        n = label[0]
        skipped = [simple() for _ in range(R.randrange(1, 5))]
        branch = '%s %s,%s,8%df' % (R.choice(['beq', 'bne', 'blt', 'bgeu']), x(), x(), n)
        return [branch] + skipped + ['8%d:' % n]
    return [simple()]


def checksum():
    out = []
    for i in range(32):
        out += ['fmv.x.d t0,f%d' % i, 'xor s1,s1,t0', 'mul s1,s1,s2']
    for r in POOL:
        out += ['xor s1,s1,%s' % r, 'mul s1,s1,s2']
    return out + ['frcsr t0', 'xor s1,s1,t0', 'mul s1,s1,s2']


SAVED = ['ra', 's0', 's1', 's2']
out = ['.option norvc', '.text', '.globl body', 'body:', 'addi sp,sp,-160']
out += ['sd %s,%d(sp)' % (r, i * 8) for i, r in enumerate(SAVED)]
out += ['fsd fs%d,%d(sp)' % (i, 32 + i * 8) for i in range(12)]
out += ['mv s0,a0', 'li s1,0x6a09e667f3bcc909', 'li s2,0x9e3779b97f4a7c15', 'fscsr x0,x0']
out += ['fld f%d,%d(s0)' % (i, i * 8) for i in range(32)]
out += ['ld %s,%d(s0)' % (r, i * 8 + 3 * 8) for i, r in enumerate(POOL)]
done = 0
while done < COUNT:
    lines = one()
    if done // 40 != (done + len(lines)) // 40:
        lines += checksum()
    out += lines
    done += len(lines) if len(lines) < 40 else 1
out += checksum()
out += ['sd s1,0(s0)', 'fscsr x0,x0']
out += ['fld fs%d,%d(sp)' % (i, 32 + i * 8) for i in range(12)]
out += ['ld %s,%d(sp)' % (r, i * 8) for i, r in enumerate(SAVED)]
out += ['addi sp,sp,160', 'ret']
print('\n'.join(out))
