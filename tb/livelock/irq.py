#!/usr/bin/python3
"""Software interrupts against an integer loop: irq.py M N > x.S
Hart 1 raises and clears hart 0's software interrupt with M nops between the
two uncached stores and N nops after them, a fixed number of times.  Hart 0
runs integer instructions only, so that nothing but the interrupts delays its
commits.  The testbench (+irqchk=1) checks latency and forward progress."""
import sys
m, n = int(sys.argv[1]), int(sys.argv[2])
nops = lambda k: ' addi t4,t4,1\n' * k
print('''.section .text.init
.globl _start
_start:
 li a4,0x02000000
 li a7,8
 li t0,1
 csrr a0,mhartid
 bnez a0,aggressor
 call warm
 lla t1,irq_handler
 csrw mtvec,t1
 csrw mie,a7
 csrsi mstatus,8
 li t1,1
 lla t2,go
 sd t1,0(t2)
 fence
 li s0,4000
1: addi t3,t3,3
 xor t5,t5,t3
 add t6,t6,t5
 slli a1,t6,1
 addi s0,s0,-1
 bnez s0,1b
 csrci mstatus,8
 li t1,0x10000100
 sd s0,0(t1)
 fence
 sd zero,8(t1)
 fence
9: wfi
 j 9b
.balign 64
irq_handler:
 sw zero,0(a4)
 mret
# run once: the lines that are fetched past the mret are then in the
# instruction cache, and the refetch of the return address does not wait
warm:
 .rept 32
 nop
 .endr
 ret
aggressor:
 lla t2,go
7: ld t1,0(t2)
 beqz t1,7b
 li t5,200
5: sw t0,0(a4)
%s sw zero,0(a4)
%s addi t5,t5,-1
 bnez t5,5b
9: wfi
 j 9b
 .balign 64
go: .dword 0''' % (nops(m), nops(n)))
