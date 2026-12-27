#!/usr/bin/env bash
# SPDX-License-Identifier: Zlib
# Copyright (C) 2026 Awe Morris
#
# Compares every RV64FD instruction, and random FP streams, with qemu.
# Usage: run_fp.sh <Vsukuna_top> <work dir> [first seed] [last seed] [length]
# The two paths must be absolute.
set -euo pipefail

DUT=${1:?Vsukuna_top path}
WORK=${2:?work dir}
FIRST=${3:-1}
LAST=${4:-10}
LENGTH=${5:-1500}
QEMU=${QEMU_RISCV64:-qemu-riscv64-static}
CC=${RISCV_CC:-riscv64-linux-gnu-gcc}
OBJCOPY=${RISCV_OBJCOPY:-riscv64-linux-gnu-objcopy}
MAX=100000000

cd "$(dirname "$0")"
mkdir -p "$WORK"
CFLAGS="-O2 -march=rv64g -mabi=lp64d -mcmodel=medany -mno-relax -ffreestanding
  -fno-builtin -nostdlib -static -Wall -Wextra -Werror -Wl,--build-id=none"
bad=0
streams=0

# compare <name> <further compiler arguments>...
compare() {
  local name=$1
  shift
  "$CC" $CFLAGS -DHOSTED "$@" start_hosted.S fp_check.c -o "$WORK/$name.host"
  "$CC" $CFLAGS "$@" -Wl,-Tlink.ld start.S fp_check.c -o "$WORK/$name.elf"
  "$OBJCOPY" -O binary "$WORK/$name.elf" "$WORK/$name.bin"
  "$QEMU" "$WORK/$name.host" > "$WORK/$name.ref"
  local rc=0
  timeout 900 "$DUT" +bin="$WORK/$name.bin" +max=$MAX > "$WORK/$name.log" 2>&1 || rc=$?
  grep -v '^EQ_MON\|^EXIT' "$WORK/$name.log" > "$WORK/$name.out" || true
  if [ "$rc" -eq 0 ] && grep -q '^DONE$' "$WORK/$name.ref" && \
     cmp -s "$WORK/$name.out" "$WORK/$name.ref"; then
    return 0
  fi
  bad=$((bad + 1))
  echo "BAD $name rc=$rc (RTL, then qemu)"
  diff "$WORK/$name.out" "$WORK/$name.ref" | head -${SHOW:-20} || true
}

compare rows
echo "fp-check: rows done, bad=$bad"
for ((seed = FIRST; seed <= LAST; seed++)); do
  /usr/bin/python3 -I gen_fp_stream.py "$seed" "$LENGTH" > "$WORK/stream$seed.S"
  compare "stream$seed" -DSTREAM -Wno-unused "$WORK/stream$seed.S"
  streams=$((streams + 1))
done
echo "fp-check: bad=$bad (rows, $streams streams)"
[ "$bad" -eq 0 ] && [ "$streams" -gt 0 ]
