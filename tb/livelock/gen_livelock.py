#!/usr/bin/env python3
"""Generate 2-hart L1D refill/WCB livelock progress tests for Sukuna MPU."""
import sys

def gen_same_line(idle_n: int, mode: str) -> str:
    # mode: same_line | same_idx | amo_writer | lrsc_writer | lr_reader
    if mode == "same_line":
        h0_write = "  addi t0, t0, 1\n  sd t0, 0x40(s0)"
        h1_loop  = "  ld t0, 0x40(s0)\n  li t4, 500\n  bltu t0, t4, 2b"
    elif mode == "same_idx":
        # 64-set L1D => +0x1000 shares the exact same 6-bit index with different tag
        h0_write = "  addi t0, t0, 1\n  sd t0, 0x40(s0)"
        h1_loop  = "  ld t0, 0x40(s1)\n  addi t5, t5, 1\n  li t4, 500\n  bltu t5, t4, 2b"
    elif mode == "amo_writer":
        h0_write = "  li t5, 1\n  amoadd.d t0, t5, 0(s2)\n  addi t0, t0, 1"
        h1_loop  = "  ld t0, 0x40(s0)\n  li t4, 500\n  bltu t0, t4, 2b"
    elif mode == "lrsc_writer":
        h0_write = (
            "6:\n"
            "  lr.d t0, (s2)\n"
            "  addi t0, t0, 1\n"
            "  sc.d t5, t0, (s2)\n"
            "  bnez t5, 6b"
        )
        h1_loop  = "  ld t0, 0x40(s0)\n  li t4, 500\n  bltu t0, t4, 2b"
    elif mode == "lr_reader":
        # Same-index different-line LR reader must not starve under peer writes
        h0_write = "  addi t0, t0, 1\n  sd t0, 0x40(s0)"
        h1_loop  = "  addi t6, s1, 0x40\n  lr.d t0, (t6)\n  addi t5, t5, 1\n  li t4, 500\n  bltu t5, t4, 2b"
    else:
        raise ValueError(mode)

    return f""".section .text.init
.globl _start
_start:
  csrr a0, mhartid
  li s0, 0x80050000
  li s1, 0x80051000
  addi s2, s0, 0x40
  bnez a0, h1
  sd zero, 0x40(s0)
  sd zero, 0x80(s0)
  li t0, 0x12345678
  sd t0, 0x40(s1)
  fence
  li t0, 1
  sd t0, 0(s0)
  fence
  li t0, 0
1:
  li t3, {idle_n}
5:
  addi t3, t3, -1
  bgtz t3, 5b
{h0_write}
  ld t1, 0x80(s0)
  beqz t1, 1b
  li t1, 0x10000100
  sd t0, 0(t1)
  fence
  sd zero, 8(t1)
9:
  wfi
  j 9b

h1:
  li t2, 3000
0:
  addi t2, t2, -1
  bnez t2, 0b
  li t5, 0
2:
{h1_loop}
  li t0, 1
  sd t0, 0x80(s0)
  fence
3:
  wfi
  j 3b
"""

def gen_mutual_rw(idle_n: int) -> str:
    return f""".section .text.init
.globl _start
_start:
  csrr a0, mhartid
  li s0, 0x80050000
  bnez a0, h1
  sd zero, 0x40(s0)
  sd zero, 0x80(s0)
  sd zero, 0xc0(s0)
  fence
  li t0, 1
  sd t0, 0(s0)
  fence
  li t0, 0
  li t4, 500
1:
  li t3, {idle_n}
5:
  addi t3, t3, -1
  bgtz t3, 5b
  addi t0, t0, 1
  sd t0, 0x40(s0)
  ld t1, 0x80(s0)
  bltu t0, t4, 1b
  bltu t1, t4, 1b
  ld t2, 0xc0(s0)
  beqz t2, 1b
  li t1, 0x10000100
  sd t0, 0(t1)
  fence
  sd zero, 8(t1)
9:
  wfi
  j 9b

h1:
  li t2, 3000
0:
  addi t2, t2, -1
  bnez t2, 0b
  li t0, 0
  li t4, 500
2:
  li t3, {idle_n}
6:
  addi t3, t3, -1
  bgtz t3, 6b
  addi t0, t0, 1
  sd t0, 0x80(s0)
  ld t1, 0x40(s0)
  bltu t0, t4, 2b
  bltu t1, t4, 2b
  li t5, 1
  sd t5, 0xc0(s0)
  fence
3:
  wfi
  j 3b
"""

def main():
    mode = sys.argv[1]
    idle_n = int(sys.argv[2])
    if mode == "mutual_rw":
        sys.stdout.write(gen_mutual_rw(idle_n))
    else:
        sys.stdout.write(gen_same_line(idle_n, mode))

if __name__ == "__main__":
    main()
