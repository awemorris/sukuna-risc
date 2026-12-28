#!/bin/bash
# irqlat.sh VRETIRE_TOP WORK [TRAP] [CLEAR]: interrupt latency of hart 0 while
# hart 1 stores (irqlat.S): at most TRAP cycles from the request to the trap and
# CLEAR cycles to the end of the request in the handler.
top=$1; w=$2; trap=${3:-200}; clear=${4:-1500}; top=$(readlink -f "$top"); here=$(cd "$(dirname "$0")" && pwd)
bad=0; n=0
stores=(none memset-4K memset-64K two-sd)
mkdir -p "$w"
for a in 0 1 2 3; do
 for sw in 0 1; do
  for cold in 0 1; do
   for csr in 0 1; do
    f=$w/irqlat-$a-$sw-$cold-$csr
    riscv64-linux-gnu-gcc -march=rv64g_zicbom_zicsr -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static \
      -Wl,--build-id=none -Wl,-Ttext=0x80000000 -DA=$a -DSW=$sw -DCOLD=$cold -DCSR=$csr -o $f.elf "$here/irqlat.S" 2>$f.err \
      && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
    timeout 300 "$top" +bin=$f.bin +rdelay=30 +wdelay=20 +max=3000000 +check_harts=0 +irqlat=$trap,$clear,40 > $f.out 2> $f.log; rc=$?
    n=$((n+1))
    if [ $rc = 0 ]; then r=ok; else r=BAD; bad=$((bad+1)); fi
    k=timer; [ $sw = 1 ] && k=software
    h=warm; [ $cold = 1 ] && h=cold
    l=loop; [ $csr = 1 ] && l=loop-csr
    echo "$r ${stores[$a]} $k $h $l rc=$rc $(grep '^IRQLAT' $f.out | cut -d' ' -f2-) B1=$(grep -c 'ASSERT FAIL \[B1' $f.log) B2=$(grep -c 'ASSERT FAIL \[B2' $f.log) $(grep -m1 -E 'interrupt late|TIMEOUT' $f.log | cut -c1-90)"
   done
  done
 done
done
echo "irqlat runs $n bad $bad"; [ $bad = 0 ]
