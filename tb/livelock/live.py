#!/usr/bin/python3
"""Two harts: one repeats an operation without a pause, the other must still
finish each of its own operations.  live.py AGGRESSOR GAP VICTIM > x.S
The program sends the longest time of one operation (cycles) to 0x10000100
and then ends the simulation.  Hart 0 is the victim."""
import sys
A = {
 # s2: the line both use; s3: another line of the same L1 set; s4: 16 lines of the same L1 set
 'store-line':  ' sd t0,8(s2)\n',
 'store-set':   ' sd t0,8(s3)\n',
 'store-sweep': ' sd t0,8(s5)\n add s5,s5,s6\n bltu s5,s7,3f\n mv s5,s3\n3:',
 'load-line':   ' ld t1,8(s2)\n',
 'load-sweep':  ' ld t1,8(s5)\n add s5,s5,s6\n bltu s5,s7,3f\n mv s5,s3\n3:',
 'amo-line':    ' amoadd.d t1,t0,8(s2)\n'.replace('8(s2)', '(s8)'),
 'lrsc-line':   ' lr.d t1,(s8)\n sc.d t1,t0,(s8)\n',
 'flush-line':  ' sd t0,8(s2)\n cbo.flush (s2)\n',
 'fence-store': ' sd t0,8(s2)\n fence rw,rw\n',
 'count-line':  ' addi t0,t0,1\n sd t0,8(s2)\n',
 'irq-pulse':   ' sw t0,0(a4)\n sw zero,0(a4)\n',
 'none':        '',
}
V = {
 'load':    ' ld t1,0(s2)\n ld t1,0(s9)\n ld t1,0(s10)\n ld t1,0(s2)\n',
 'store':   ' sd t0,16(s2)\n fence rw,rw\n',
 'amo':     ' addi t2,s2,16\n amoadd.d t1,t0,(t2)\n',
 'lrsc':    ' addi t2,s9,16\n4: lr.d t1,(t2)\n sc.d t1,t0,(t2)\n bnez t1,4b\n',
 'lr-line': ' lr.d t1,(s8)\n',
 'fence':   ' fence iorw,iorw\n',
 'fetch':   ' fence.i\n jalr ra,0(s11)\n',
 'walk':    ' sfence.vma\n csrs mstatus,a6\n ld t1,0(s9)\n csrc mstatus,a6\n',
 # waits until a new value of the busy hart is seen (only with count-line)
 'see':     ' ld t2,8(s2)\n4: ld t1,8(s2)\n beq t1,t2,4b\n',
 'irq-pulse': ' ld t1,0(s2)\n sd t0,16(s2)\n ld t1,0(s9)\n csrc mie,a7\n addi t1,t1,1\n csrs mie,a7\n',
 'uncached':' ld t1,0(a5)\n',
}
a, gap, v = sys.argv[1], int(sys.argv[2]), sys.argv[3]
# the walk: the root table is the shared line, so the aggressor writes next to the entry
print('''.section .text.init
.globl _start
_start:
 li s2,0x80050000
 li s3,0x80051000
 li s6,0x1000
 li s7,0x80061000
 mv s5,s3
 addi s8,s2,8
 li s9,0x80062000
 li s10,0x80063000
 lla s11,far
 li a5,0x10000100
 li a4,0x02000000
 li a6,0x20000
 li a7,8
 li t0,1
 csrr a0,mhartid
 bnez a0,aggressor
 csrw satp,zero
 li t1,0x1800
 csrc mstatus,t1
 li t1,0x0800
 csrs mstatus,t1
 li t1,0x200000cf
 sd t1,16(s2)
 fence
%s
 li s0,100
 li s1,0
 li t1,1
 lla t2,go
 sd t1,0(t2)
 fence
 li t3,300
6: addi t3,t3,-1
 bnez t3,6b
1: rdcycle a1
%s rdcycle a2
 sub a2,a2,a1
 bleu a2,s1,2f
 mv s1,a2
2: addi s0,s0,-1
 bnez s0,1b
 li t1,0x10000100
 sd s1,0(t1)
 fence
 sd zero,8(t1)
 fence
9: wfi
 j 9b
irq_handler:
 sw zero,0(a4)
 mret
aggressor:
 lla t2,go
7: ld t1,0(t2)
 beqz t1,7b
5:
%s%s j 5b
 .balign 64
go: .dword 0
 .balign 4096
far: ret
''' % (' li t1,8<<60|0x80050\n csrw satp,t1\n' if v == 'walk' else
       ' lla t1,irq_handler\n csrw mtvec,t1\n csrw mie,a7\n csrsi mstatus,8\n' if v == 'irq-pulse' else '',
       V[v], A[a],
       '' if gap == 0 else ' li t3,%d\n8: addi t3,t3,-1\n bnez t3,8b\n' % gap))
