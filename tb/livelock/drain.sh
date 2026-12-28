#!/bin/bash
# drain.sh VRETIRE_TOP WORK [LIMIT]: every operation of hart 0 (drain.S) against
# every store loop of hart 1; an operation that needs more than LIMIT cycles is
# a failure.
top=$1; w=$2; limit=${3:-1000}; top=$(readlink -f "$top"); here=$(cd "$(dirname "$0")" && pwd); bad=0; n=0
ops=(- csrr csrw csrr-mcycle ecall ebreak mret sret wfi fence fence.i sfence.vma amoadd lr lr+sc
     cbo.clean cbo.flush cbo.inval sd ld ld-uncached jump-cold)
stores=(none two-sd memset line)
mkdir -p "$w"
# the failures of the drain (B1) and arbiter (B2) monitors of the testbench
monitors() { echo "B1=$(grep -c 'ASSERT FAIL \[B1' $1) B2=$(grep -c 'ASSERT FAIL \[B2' $1)"; }
for v in $(seq 1 $((${#ops[@]} - 1))); do
 for a in 0 1 2 3; do
  f=$w/drain-$v-$a
  riscv64-linux-gnu-gcc -march=rv64g_zicbom_zifencei -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static \
    -Wl,--build-id=none -Wl,-Ttext=0x80000000 -DV=$v -DA=$a -o $f.elf "$here/drain.S" 2>$f.err \
    && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
  timeout 120 "$top" +bin=$f.bin +rdelay=30 +wdelay=20 +max=200000 +check_harts=0 > $f.out 2> $f.log; rc=$?
  max=$(grep '^R ' $f.out | head -1)
  n=$((n+1))
  if [ -n "$max" ]; then cyc=$((16#$(echo "$max" | cut -d' ' -f2))); else cyc=stuck; fi
  if [ $rc = 0 ] && [ $cyc -le $limit ]; then r=ok
  else r=BAD; bad=$((bad+1)); fi
  echo "$r ${ops[$v]} ${stores[$a]} rc=$rc cycles=$cyc $(monitors $f.log)"
 done
done
echo "drain runs $n bad $bad"; [ $bad = 0 ]
