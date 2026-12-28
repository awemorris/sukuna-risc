#!/bin/bash
# litmus.sh VRETIRE_TOP WORK: the value checks of litmus.S, with each load of
# the other hart and fixed and random AXI latencies.
top=$1; w=$2; top=$(readlink -f "$top"); here=$(cd "$(dirname "$0")" && pwd); bad=0; n=0
names=(- fence.i sfence.vma ipi cbo amo lrsc SB MP amo-counter lrsc-counter remote-fence.i remote-sfence.vma)
mkdir -p "$w"
for k in $(seq 1 $((${#names[@]} - 1))); do
 case $k in 1|2|4|5|6) loads="0 1 2 3 4" ;; *) loads="0 1 2 3" ;; esac
 for a in $loads; do
  f=$w/litmus-$k-$a
  riscv64-linux-gnu-gcc -march=rv64g_zicbom_zicsr_zifencei -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static \
    -Wl,--build-id=none -Wl,-Ttext=0x80000000 -DK=$k -DA=$a -o $f.elf "$here/litmus.S" 2>$f.err \
    && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
  i=0
  for dly in "+rdelay=30 +wdelay=20" "+rdelay=3 +wdelay=2" "+rand_axi=7" "+rand_axi=13"; do
   i=$((i+1))
   timeout 120 "$top" +bin=$f.bin $dly +max=400000 +check_harts=0 > $f-$i.out 2> $f-$i.log; rc=$?
   n=$((n+1))
   if [ $rc = 0 ]; then r=ok; else r=BAD; bad=$((bad+1)); fi
   echo "$r ${names[$k]} load=$a $dly rc=$rc B1=$(grep -c 'ASSERT FAIL \[B1' $f-$i.log) B2=$(grep -c 'ASSERT FAIL \[B2' $f-$i.log) $(grep -m1 -E 'memory check|TIMEOUT|TEST EXIT' $f-$i.log | cut -c1-80)"
  done
 done
done
echo "litmus runs $n bad $bad"; [ $bad = 0 ]
