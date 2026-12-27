.section .text.init
.globl _start
_start: csrr a0,mhartid
 li s0,0x80050000
 li s1,3000
 li s3,1
 bnez a0,h1
 sd zero,0(s0)
 sd zero,0xc0(s0)
 lla t1,go
 fence
 sd s3,0(t1)
h1: lla t1,go
1: ld t0,0(t1)
 beqz t0,1b
2: lr.d t0,0(s0)
 addi t0,t0,1
 sc.d t2,t0,0(s0)
 bnez t2,2b
 .rept PAD
 nop
 .endr
 beqz a0,3f
 .rept PAD1
 nop
 .endr
3: addi s1,s1,-1
 bnez s1,2b
 addi t4,s0,0xc0
 amoadd.d t0,s3,(t4)
 bnez a0,9f
4: ld t0,0xc0(s0)
 li t1,2
 bne t0,t1,4b
 fence
 li t1,6000
 li t2,0x10000100
 li t3,1
 ld t0,0(s0)
 bne t0,t1,5f
 li t3,0
5: sd t3,8(t2)
9: wfi
 j 9b
 .balign 64
go: .dword 0
