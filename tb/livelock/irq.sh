#!/bin/bash
# irq.sh VRETIRE_TOP WORK: the interrupt latency and progress checks over
# aggressor paddings M = 0..8 and N = 0..40.  Each bound must be reached at
# least once, and interrupt periods both inside and beyond the I2 bound must
# occur.  (A fixed bound on one operation depends on how the interrupt period
# lines up with the trap latency, so it is not used.)
top=$1; w=$2; top=$(readlink -f "$top"); here=$(cd "$(dirname "$0")" && pwd); bad=0; runs=0
mkdir -p "$w"
: > "$w/all.out"
for m in 0 1 2 3 4 5 6 7 8; do
 for n in $(seq 0 40); do
  f=$w/irq-$m-$n
  /usr/bin/python3 -I "$here/irq.py" $m $n > $f.S
  riscv64-linux-gnu-gcc -march=rv64g_zicsr -mabi=lp64d -Wa,-mno-relax -nostdlib -nostartfiles -static \
    -Wl,--build-id=none -Wl,-Ttext=0x80000000 -o $f.elf $f.S 2>$f.err && riscv64-linux-gnu-objcopy -O binary $f.elf $f.bin || { echo "ASM $f"; head -3 $f.err; exit 1; }
  h=$(riscv64-linux-gnu-nm $f.elf | awk '$3 == "irq_handler" {print $1}')
  timeout 120 "$top" +bin=$f.bin +rdelay=9 +wdelay=5 +max=400000 +irqchk=1 +irq_handler=0x$h > $f.out 2> $f.log; rc=$?
  runs=$((runs+1))
  if [ $rc != 0 ]; then bad=$((bad+1)); echo "BAD m=$m n=$n rc=$rc $(grep -m1 'ASSERT FAIL' $f.log)"; fi
  sed "s/^/$m $n /" $f.out >> "$w/all.out"
 done
done
/usr/bin/python3 -I "$here/irq_sum.py" "$w/all.out" || bad=$((bad+1))
echo "irq runs $runs bad $bad"; [ $bad = 0 ]
