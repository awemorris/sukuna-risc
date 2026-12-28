#!/bin/bash
# turns.sh VRETIRE_TOP WORK: programs of turns.py, where both harts wait for
# L1I refills while they store.  The turn monitor of the testbench (B2) bounds
# how often each requester of the arbiter is passed over.
top=$1; w=$2; top=$(readlink -f "$top"); here=$(cd "$(dirname "$0")" && pwd); bad=0; n=0
mkdir -p "$w"
# S0 S1 LINES STRIDE CBO PASSES
for c in "3 1 300 64 0 20" "3 4 300 64 0 20" "5 1 448 64 0 20" "5 4 448 64 0 20" "8 2 384 0 0 20" \
         "1 1 384 64 2 20" "4 4 384 64 2 20" "8 1 384 64 3 20" "4 1 448 64 16 20"; do
  f=$w/turns-${c// /-}
  /usr/bin/python3 -I "$here/turns.py" $c > $f.S || exit 1
  riscv64-linux-gnu-gcc -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static \
    -Wl,--build-id=none -Wl,-Ttext=0x80000000 -o $f.elf $f.S 2>$f.err \
    && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
  timeout 300 "$top" +bin=$f.bin +rdelay=30 +wdelay=20 +max=1000000 +check_harts=0 > $f.out 2> $f.log; rc=$?
  n=$((n+1))
  if [ $rc = 0 ]; then r=ok; else r=BAD; bad=$((bad+1)); fi
  echo "$r turns $c rc=$rc B1=$(grep -c 'ASSERT FAIL \[B1' $f.log) B2=$(grep -c 'ASSERT FAIL \[B2' $f.log) $(grep -a '^TURNMAX' $f.out)"
done
echo "turns runs $n bad $bad"; [ $bad = 0 ]
