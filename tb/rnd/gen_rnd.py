import sys, random

seed = int(sys.argv[1])
n = int(sys.argv[2])
R = random.Random(seed)
irq = R.random() < 0.6
hart1 = R.random() < 0.6
# half of the seeds mix in many FP operations; its own generator keeps the
# other programs unchanged
F = random.Random(seed * 7919 + 1)
fp_dense = F.random() < 0.5
D = [5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15]   # data registers
B = [18, 19, 20, 21, 22]                      # bases in the data pages
o = []
e = o.append

e('''.section .text.init
.globl _start
_start: csrr a0,mhartid
 bnez a0,hart1
 lla t0,trap
 csrw mtvec,t0
 li t0,(1<<13)
 csrs mstatus,t0
 li t0,0x80070000
 csrw mscratch,t0
 sd zero,0(t0)
 li t1,%d
 sd t1,8(t0)
 # tables: root 80030000, l1 80031000, l0 80032000
 li s0,0x80030000
 li t1,(0xCF)
 sd t1,0(s0)                 # 0..1G identity, V R W X A D
 li t1,(0x80031<<10)|1
 sd t1,16(s0)
 li s0,0x80031000
 li t1,(0x80032<<10)|1
 sd t1,0(s0)
 li t1,(0x80E00<<10)|0xCF
 sd t1,56(s0)
 li s0,0x80032000
 li t0,0
 li t2,0x180
1: li t1,0x80000
 add t1,t1,t0
 slli t1,t1,10
 li t3,0x170
 ori t4,t1,0xCF
 blt t0,t3,2f
 ori t4,t1,0x43              # read only
2: slli t5,t0,3
 add t5,t5,s0
 sd t4,0(t5)
 addi t0,t0,1
 blt t0,t2,1b
 li t0,(8<<60)|0x80030
 csrw satp,t0
 sfence.vma
 li t0,0xf0
 csrw 0x30a,t0
 li t0,0x3000
 li t1,0x80100000
 add t2,t1,t0
 li t3,0x9E3779B97F4A7C15
 li t4,1
3: mul t4,t4,t3
 addi t4,t4,12
 sd t4,0(t1)
 addi t1,t1,8
 blt t1,t2,3b
 li t0,-1
 csrw 0x3b0,t0
 li t0,0x1f
 csrw 0x3a0,t0
 fence rw,rw
 li t0,0x80070100
 li t1,1
 sd t1,0(t0)                 # hart 1 may start
''' % (seed * 2654435761 % (1 << 31) | 1))

if irq:
    e(''' li t0,0x80
 csrw mie,t0
 li t0,0x02004000
 li t1,200
 sd t1,0(t0)''')

e(''' li t0,(3<<11)
 csrc mstatus,t0
 li t0,(1<<11)
 csrs mstatus,t0
 lla t0,body
 csrw mepc,t0''')
for i in D:
    e(' li x%d,0x%x' % (i, R.getrandbits(64)))
for i, b in enumerate(B):
    e(' li x%d,0x%x' % (b, 0x80100000 + 0x400 + R.choice([0, 0x1000, 0x2000]) + R.randrange(0, 16) * 64))
e(''' li x24,0x80180000
 li x25,0x80F00400
 li x23,0x80170400
 li x26,0x02004008
 li x27,0x80100000
 li x28,0x80102C00''')
for i in range(8):
    e(' fcvt.d.l f%d,x%d' % (i, R.choice(D)))
e(' mret\nbody:')

ld = ['ld', 'lw', 'lwu', 'lh', 'lhu', 'lb', 'lbu']
sz = dict(ld=8, lw=4, lwu=4, lh=2, lhu=2, lb=1, lbu=1, sd=8, sw=4, sh=2, sb=1)
lab = [0]
hot = [R.randrange(-128, 128) * 8 for _ in range(12)]

def off(op):
    q = R.random()
    x = R.choice(hot) if q < 0.7 else R.randrange(-128, 127) * 8
    if R.random() < 0.5:
        x += R.randrange(0, 8 // sz[op]) * sz[op]
    if R.random() < 0.02:
        x += 1
    return x

def own(x):
    # hart 1 writes the dwords whose bits 5:3 are 7
    return x if not hart1 or ((x >> 3) & 7) != 7 else x - 8

def fp_one():
    f = lambda: F.randrange(8)
    d = lambda: F.choice(D)
    p = lambda: F.choice(['s', 'd'])
    q = F.random()
    if q < 0.07:
        return ' fdiv.%s f%d,f%d,f%d' % (p(), f(), f(), f())
    if q < 0.10:
        return ' fsqrt.%s f%d,f%d' % (p(), f(), f())
    if q < 0.24:
        return ' %s.%s f%d,f%d,f%d' % (F.choice(['fadd', 'fsub', 'fmul']), p(), f(), f(), f())
    if q < 0.30:
        return ' %s.%s f%d,f%d,f%d,f%d' % (F.choice(['fmadd', 'fmsub', 'fnmadd', 'fnmsub']), p(), f(), f(), f(), f())
    if q < 0.38:
        return ' %s.%s f%d,f%d,f%d' % (F.choice(['fsgnj', 'fsgnjx', 'fmin', 'fmax']), p(), f(), f(), f())
    if q < 0.43:
        return F.choice([' fcvt.s.d f%d,f%d', ' fcvt.d.s f%d,f%d']) % (f(), f())
    if q < 0.47:
        return ' %s f%d,x%d' % (F.choice(['fcvt.d.l', 'fcvt.s.w', 'fcvt.d.wu', 'fcvt.s.lu']), f(), d())
    if q < 0.50:
        return ' %s x%d,f%d' % (F.choice(['fcvt.l.d', 'fcvt.w.s', 'fcvt.wu.d']), d(), f())
    if q < 0.58:
        return ' %s f%d,x%d' % (F.choice(['fmv.d.x', 'fmv.w.x']), f(), d())
    if q < 0.62:
        return ' %s x%d,f%d' % (F.choice(['fmv.x.d', 'fmv.x.w', 'fclass.d']), d(), f())
    if q < 0.66:
        return ' %s.%s x%d,f%d,f%d' % (F.choice(['feq', 'flt', 'fle']), p(), d(), f(), f())
    if q < 0.82:
        op = F.choice(['fld', 'flw'])
        return ' %s f%d,%d(x%d)' % (op, f(), own(F.choice(hot)), F.choice(B))
    if q < 0.90:
        op = F.choice(['fsd', 'fsw'])
        return ' %s f%d,%d(x%d)' % (op, f(), own(F.choice(hot)), F.choice(B))
    if q < 0.95:
        return ' csrr x%d,%s' % (d(), F.choice(['fflags', 'frm', 'fcsr']))
    if q < 0.98:
        return ' fsrmi %d' % F.randrange(5)
    return ' csrw fflags,x%d' % d()

def one(pf):
    if fp_dense and F.random() < 0.4:
        return fp_one()
    q = R.random()
    d = lambda: R.choice(D)
    f = lambda: R.randrange(8)
    fb = R.random()
    if q < 0.30:
        op = R.choices(ld, [8, 3, 1, 1, 1, 1, 1])[0]
        if fb < pf:
            return ' %s x%d,%d(x%d)' % (op, d(), R.randrange(0, 64) * 8, R.choice([24, 25]))
        return ' %s x%d,%d(x%d)' % (op, d(), own(off(op)), R.choice(B))
    if q < 0.52:
        op = R.choices(['sd', 'sw', 'sh', 'sb'], [8, 3, 1, 1])[0]
        if fb < pf:
            return ' %s x%d,%d(x%d)' % (op, d(), R.randrange(0, 64) * 8, R.choice([24, 23]))
        return ' %s x%d,%d(x%d)' % (op, d(), own(off(op)), R.choice(B))
    if q < 0.72:
        op = R.choice(['add', 'xor', 'sub', 'addw', 'sll', 'sltu', 'and', 'or'])
        return ' %s x%d,x%d,x%d' % (op, d(), d(), d())
    if q < 0.76:
        return ' addi x%d,x%d,%d' % (d(), d(), R.randrange(-2048, 2048))
    if q < 0.775:
        return ' %s x%d,x%d,x%d' % (R.choice(['mul', 'mulh', 'divu', 'rem']), d(), d(), d())
    if q < 0.82:
        a = d()
        return ' andi x29,x%d,0x3f0\n add x29,x29,x28\n %s x%d,-0x200(x29)' % (a, R.choice(['ld', 'lw']), d())
    if q < 0.85:
        return ' fld f%d,%d(x%d)' % (f(), own(R.choice(hot)), R.choice(B))
    if q < 0.88:
        return ' fsd f%d,%d(x%d)' % (f(), own(R.choice(hot)), R.choice(B))
    if q < 0.90:
        return ' %s f%d,f%d,f%d' % (R.choice(['fadd.d', 'fmul.d', 'fsgnj.d']), f(), f(), f())
    if q < 0.91:
        return ' fmv.x.d x%d,f%d' % (d(), f())
    if q < 0.93:
        return ' %s x%d,x%d,(x28)' % (R.choice(['amoadd.d', 'amoswap.w', 'amoxor.d', 'amomax.w', 'amominu.d']), d(), d())
    if q < 0.94:
        lab[0] += 1
        l = lab[0]
        return '7%d: lr.d x29,(x28)\n addi x29,x29,%d\n sc.d x30,x29,(x28)\n bnez x30,7%db' % (l, R.randrange(1, 99), l)
    if q < 0.95:
        return R.choice([' fence rw,rw', ' fence', ' fence.i', ' sfence.vma'])
    if q < 0.965:
        return R.choice([' sd x%d,0(x26)' % d(), ' ld x%d,0(x26)' % d()])
    if q < 0.975:
        # Zicbom CBO: cbo.clean (imm=1) and cbo.flush (imm=2) on data bases (avoid cbo.inval discarding dirty data)
        return ' .insn i 0x0F,2,x0,x%d,%d' % (R.choice(B), R.choice([1, 2]))
    lab[0] += 1
    l = lab[0]
    k = R.randrange(1, 5)
    s = ' %s x%d,x%d,8%df' % (R.choice(['beq', 'bne', 'blt', 'bgeu']), d(), d(), l)
    return s + '\n' + '\n'.join(simple() for _ in range(k)) + '\n8%d:' % l

def simple():
    while 1:
        s = one(0.03)
        if '\n' not in s and ':' not in s:
            return s

i = 0
while i < n:
    if R.random() < 0.15:
        k = R.randrange(3, 12)
        m = R.random()
        for _ in range(k):
            op = 'ld' if m < 0.4 else 'sd' if m < 0.6 else R.choice(['ld', 'sd'])
            pf = R.random() < 0.03
            e(' %s x%d,%d(x%d)' % (
                op, R.choice(D),
                (R.randrange(64) * 8) if pf else own(R.choice(hot)),
                (R.choice([24, 25]) if op == 'ld' else R.choice([24, 23])) if pf else R.choice(B)
            ))
        i += k
    else:
        e(one(0.02))
        i += 1

e(' ecall\n.align 3\ntrap: csrrw x31,mscratch,x31\n sd x30,16(x31)\n sd x29,24(x31)\n csrr x30,mcause\n bltz x30,timer\n li x29,9\n beq x30,x29,finish')
e(''' ld x29,0(x31)
 slli x29,x29,5
 add x29,x29,x30
 csrr x30,mtval
 xor x29,x29,x30
 csrr x30,mepc
 add x29,x29,x30
 addi x30,x30,4
 csrw mepc,x30
 ld x30,0(x31)
 srli x30,x30,59
 xor x29,x29,x30
 sd x29,0(x31)
out: ld x30,16(x31)
 ld x29,24(x31)
 csrrw x31,mscratch,x31
 mret
timer: ld x30,8(x31)
 slli x29,x30,13
 xor x30,x30,x29
 srli x29,x30,7
 xor x30,x30,x29
 slli x29,x30,17
 xor x30,x30,x29
 sd x30,8(x31)
 andi x30,x30,0x1ff
 addi x30,x30,30
 sd x28,32(x31)
 li x28,0x0200BFF8
 ld x29,0(x28)
 add x30,x30,x29
 li x28,0x02004000
 sd x30,0(x28)
 ld x30,40(x31)
 addi x30,x30,1
 sd x30,40(x31)
 ld x28,32(x31)
 j out
finish: csrw mie,zero
 ld x29,24(x31)
 li x30,0x10000100''')
for r in D:
    e(' sd x%d,0(x30)\n fence' % r)
for f in range(8):
    e(' fsd f%d,0(x30)\n fence' % f)
e(''' ld x29,0(x31)
 sd x29,0(x30)
 fence
 csrr x29,fflags
 sd x29,0(x30)
 fence
 li x5,0x80100000
 li x6,0x80103000
 li x7,0
 li x8,0
1: ld x9,0(x5)''')
if hart1:
    e(' andi x10,x5,0x38\n li x11,0x38\n beq x10,x11,2f')
e(''' slli x10,x7,7
 srli x11,x7,57
 or x7,x10,x11
 xor x7,x7,x9
 add x7,x7,x5
2: addi x5,x5,8
 blt x5,x6,1b
 sd x7,0(x30)
 fence
 sd zero,8(x30)
3: wfi
 j 3b
hart1: li s0,0x80070100
1: ld t0,0(s0)
 beqz t0,1b''')
if hart1:
    e(' li s0,0x80100038\n li s1,0x80103000\n li t2,0\n mv t0,s0')
    e('''2: ld t1,%d(t0)
 sd t2,0(t0)
 addi t2,t2,1
 %s
 addi t0,t0,%d
 blt t0,s1,2b
 li t3,0xfff
 mv t0,s0
 j 2b''' % (R.choice([-8, -32, 0]), R.choice(['nop', 'fence', 'nop;nop;nop', 'ld t4,-24(t0)']), R.choice([64, 64 * 3, 0x440])))
e('4: wfi\n j 4b')
print('\n'.join(o))
