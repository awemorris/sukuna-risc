# Sukuna RISC: lint and simulation of the CPU
SHELL := /bin/bash

JOBS ?= 2
MPU  := rtl/mpu-ultrascale+

.PHONY: all help lint sim fp-check fp-pipe retire check clean

all: help

help:
	@echo "make lint      Verilator lint of the CPU for UltraScale+"
	@echo "make sim       directed tests of the whole CPU, the PLIC and the L2 cache"
	@echo "make fp-check  RV64FD instructions compared with qemu-riscv64-static"
	@echo "make fp-pipe   the floating-point unit alone, compared with sukuna_fp_unit"
	@echo "make retire    retired instructions of one and two harts, directed programs"
	@echo "make check     all of the above"
	@echo "make clean     delete the simulation output"
	@echo "tb/Makefile has more targets (lockstep, livelock and random programs)."

lint:
	verilator --lint-only -Wno-fatal -Wno-lint -Wno-PINMISSING -DSYNTH_KINTEX_ULTRASCALE \
	  -I$(MPU)/include --top-module sukuna_top \
	  rtl/sukuna_top.v $$(find $(MPU) -name '*.v' | sort)

sim:
	$(MAKE) -C tb run JOBS=$(JOBS)

fp-check:
	$(MAKE) -C tb fp-check JOBS=$(JOBS)

fp-pipe:
	$(MAKE) -C tb fp-pipe JOBS=$(JOBS)

retire:
	$(MAKE) -C tb retire-test retire-directed JOBS=$(JOBS)

check: lint sim fp-check retire

clean:
	$(MAKE) -C tb clean
