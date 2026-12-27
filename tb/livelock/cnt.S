.section .text.init
.globl _start
_start: csrr a0,mhartid
 li s0,0x80050000
 li s1,1000
 bnez a0,h1
 sd zero,0(s0)
 sd zero,8(s0)
 sd zero,16(s0)
 sd zero,24(s0)
 li t0,1
 fence
 lla t1,go
 sd t0,0(t1)
h1: lla t1,go
1: ld t0,0(t1)
 beqz t0,1b
 li t5,0
2: lr.d t0,0(s0)
 addi t0,t0,1
 sc.d t2,t0,0(s0)
 bnez t2,2b
 slli t4,a0,3
 add t4,t4,s0
 sd s1,16(t4)
 addi t4,s0,8
 li t3,1
 amoadd.d t0,t3,(t4)
 # lock (lr/sc) around a plain counter in another line
 addi t4,s0,0x40
3: lr.w.aq t0,(t4)
 bnez t0,3b
 sc.w t0,t3,(t4)
 bnez t0,3b
 fence rw,rw
 ld t0,0x80(s0)
 addi t0,t0,1
 sd t0,0x80(s0)
 fence rw,rw
 amoswap.w.rl zero,zero,(t4)
 addi s1,s1,-1
 bnez s1,2b
 li t3,1
 addi t4,s0,0xc0
 amoadd.d t0,t3,(t4)
 bnez a0,9f
4: ld t0,0xc0(s0)
 li t1,2
 bne t0,t1,4b
 fence
 li t1,2000
 li t2,0x10000100
 li t3,1
 ld t0,0(s0)
 bne t0,t1,5f
 ld t0,8(s0)
 bne t0,t1,5f
 ld t0,0x80(s0)
 bne t0,t1,5f
 li t3,0
5: sd t3,8(t2)
9: wfi
 j 9b
 .balign 64
go: .dword 0
