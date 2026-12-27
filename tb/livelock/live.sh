#!/bin/bash
# live.sh VRETIRE_TOP WORK [LIMIT]: every pair of a busy hart and an operation of the other; an operation
# that needs more than LIMIT cycles is a failure.
top=$1; w=$2; limit=${3:-1000}; top=$(readlink -f "$top"); here=$(cd "$(dirname "$0")" && pwd); bad=0; n=0
mkdir -p "$w"
for v in load store amo lrsc lr-line fence fetch walk uncached see irq-pulse; do
 for a in none store-line store-set store-sweep load-line load-sweep amo-line lrsc-line flush-line fence-store count-line irq-pulse; do
  for g in 0 1 2 4; do
   [ $a = none ] && [ $g != 0 ] && continue
   [ $v = see ] && [ $a != count-line ] && continue
   [ $v = irq-pulse ] && [ $a != irq-pulse ] && continue
   [ $a = irq-pulse ] && [ $v != irq-pulse ] && continue
   f=$w/$v-$a-$g
   /usr/bin/python3 -I "$here/live.py" $a $g $v > $f.S
   riscv64-linux-gnu-gcc -march=rv64gc_zicbom -Wa,-march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static \
     -Wl,--build-id=none -Wl,-Ttext=0x80000000 -o $f.elf $f.S 2>$f.err && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
   timeout 120 $top +bin=$f.bin +rdelay=9 +wdelay=5 +max=150000 > $f.out 2> $f.log; rc=$?
   max=$(grep '^R ' $f.out | head -1)
   n=$((n+1)); cyc=$((16#$(echo "${max:-R ffffff}" | cut -d' ' -f2)))
   if [ $rc = 0 ] && [ $cyc -le $limit ]; then r=ok; else r=BAD; bad=$((bad+1)); fi
   echo "$r $v $a $g rc=$rc cycles=$cyc"
  done
 done
done
for pair in 0:0 0:1 1:0 3:2 7:1 20:3; do
 p0=${pair%:*}; p1=${pair#*:}
 f=$w/sc-contend-$p0-$p1
 riscv64-linux-gnu-gcc -march=rv64gc_zicbom -Wa,-march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static \
   -Wl,--build-id=none -Wl,-Ttext=0x80000000 -DPAD=$p0 -DPAD1=$p1 -x assembler-with-cpp -o $f.elf "$here/sc_contend.S" 2>$f.err \
   && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
 for mode in fix rnd; do
  if [ $mode = fix ]; then dly="+rdelay=9 +wdelay=5"; else dly="+rand_axi=7"; fi
  timeout 120 $top +bin=$f.bin $dly +max=3000000 > $f-$mode.out 2> $f-$mode.log; rc=$?
  n=$((n+1))
  if [ $rc = 0 ]; then r=ok; else r=BAD; bad=$((bad+1)); fi
  echo "$r sc-contend $p0:$p1 $mode rc=$rc"
 done
done
echo "runs $n bad $bad"; [ $bad = 0 ]
