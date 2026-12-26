#!/usr/bin/env bash
# 2-hart L1D refill / WCB livelock progress test suite.
# Usage: run_livelock.sh <Vretire_top> <work_dir> [max_cycles]
set -euo pipefail

DUT_BIN=${1:?Vretire_top path}
WORK=${2:?work dir}
MAX_CYC=${3:-200000}

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
TB_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
OUT="$WORK/livelock"
mkdir -p "$OUT"

pass=0
fail=0

run_case() {
  local mode=$1
  local idle=$2
  local tag="${mode}_i${idle}"
  local bin="$OUT/${tag}.bin"

  if [ ! -f "$bin" ]; then
    python3 -I "$SCRIPT_DIR/gen_livelock.py" "$mode" "$idle" > "$OUT/${tag}.S"
    riscv64-linux-gnu-gcc -march=rv64gc_zicbom -Wa,-march=rv64g_zicbom -Wa,-mno-relax \
      -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
      -Wl,-T"$TB_DIR/sw/link.ld" -o "$OUT/${tag}.elf" "$OUT/${tag}.S"
    riscv64-linux-gnu-objcopy -O binary "$OUT/${tag}.elf" "$bin"
  fi

  for combo in "1:1" "3:2" "9:5"; do
    local rd=${combo%%:*}
    local wd=${combo##*:}
    local log="$OUT/${tag}_r${rd}_w${wd}.out"
    set +e
    timeout 60 "$DUT_BIN" +bin="$bin" +rdelay="$rd" +wdelay="$wd" +max="$MAX_CYC" +check_harts=3 \
      > "$log" 2>&1
    local rc=$?
    set -e
    if [ "$rc" -eq 0 ] && grep -q "PASS self-check" "$log" && grep -q "asserts=0" "$log"; then
      pass=$((pass + 1))
    else
      fail=$((fail + 1))
      echo "FAIL ${tag} rdelay=${rd} wdelay=${wd} rc=${rc}"
      tail -3 "$log" || true
    fi
  done
}

# 1. Same-line writer: idle 0..8 x 3 delay combos (27 cases)
for idle in 0 1 2 3 4 5 6 7 8; do
  run_case same_line "$idle"
done

# 2. Same-index different-line writer: idle 0..3 x 3 delay combos (12 cases)
for idle in 0 1 2 3; do
  run_case same_idx "$idle"
done

# 3. Mutual R/W: idle 0, 2 x 3 delay combos (6 cases)
for idle in 0 2; do
  run_case mutual_rw "$idle"
done

# 4. AMO writer: idle 0, 2 x 3 delay combos (6 cases)
for idle in 0 2; do
  run_case amo_writer "$idle"
done

# 5. LR/SC writer: idle 0, 2 x 3 delay combos (6 cases)
for idle in 0 2; do
  run_case lrsc_writer "$idle"
done

# 6. LR reader under continuous peer writes: idle 0, 2 x 3 delay combos (6 cases)
for idle in 0 2; do
  run_case lr_reader "$idle"
done

echo "retire-livelock: pass=${pass} fail=${fail} (max_cycles=${MAX_CYC})"
[ "$fail" -eq 0 ]
