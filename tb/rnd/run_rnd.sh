#!/usr/bin/env bash
# Random instruction stream retire-checker alongside retire-test.
# Usage: run_rnd.sh <first_seed> <last_seed> <inst_count> <dut_bin> <work_dir> [ref_bin]
set -euo pipefail

FIRST=${1:?first seed}
LAST=${2:?last seed}
COUNT=${3:?inst count}
DUT_BIN=${4:?Vretire_top path}
WORK=${5:?work dir}
REF_BIN=${6:-$DUT_BIN}

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
TB_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
mkdir -p "$WORK/rnd"

ok=0
bad=0
for s in $(seq "$FIRST" "$LAST"); do
  python3 -I "$SCRIPT_DIR/gen_rnd.py" "$s" "$COUNT" > "$WORK/rnd/p${s}.S"
  riscv64-linux-gnu-gcc -march=rv64gc_zicbom -Wa,-march=rv64g_zicbom -Wa,-mno-relax \
    -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
    -Wl,-T"$TB_DIR/sw/link.ld" -o "$WORK/rnd/p${s}.elf" "$WORK/rnd/p${s}.S"
  riscv64-linux-gnu-objcopy -O binary "$WORK/rnd/p${s}.elf" "$WORK/rnd/p${s}.bin"

  set +e
  timeout 300 "$REF_BIN" +bin="$WORK/rnd/p${s}.bin" +rdelay=1 +wdelay=1 +max=3000000 \
    > "$WORK/rnd/ref${s}.out" 2> "$WORK/rnd/ref${s}.log"
  rc_ref=$?
  timeout 300 "$DUT_BIN" +bin="$WORK/rnd/p${s}.bin" +rand_axi="$s" +max=3000000 \
    > "$WORK/rnd/dut${s}.out" 2> "$WORK/rnd/dut${s}.log"
  rc_dut=$?
  set -e

  grep '^R ' "$WORK/rnd/ref${s}.out" > "$WORK/rnd/ref${s}.R" || true
  grep '^R ' "$WORK/rnd/dut${s}.out" > "$WORK/rnd/dut${s}.R" || true

  if [ "$rc_ref" -eq 0 ] && [ "$rc_dut" -eq 0 ] && \
     [ "$(wc -l < "$WORK/rnd/dut${s}.R")" -eq 22 ] && \
     cmp -s "$WORK/rnd/ref${s}.R" "$WORK/rnd/dut${s}.R"; then
    ok=$((ok + 1))
  else
    bad=$((bad + 1))
    echo "BAD seed=$s rc_ref=$rc_ref rc_dut=$rc_dut lines=$(wc -l < "$WORK/rnd/ref${s}.R")/$(wc -l < "$WORK/rnd/dut${s}.R")"
    tail -5 "$WORK/rnd/dut${s}.log" || true
  fi
done
echo "retire-rnd: ok=$ok bad=$bad (seeds ${FIRST}..${LAST}, n=${COUNT})"
[ "$bad" -eq 0 ]
