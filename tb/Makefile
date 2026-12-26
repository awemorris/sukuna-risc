# Consolidated Sukuna RISC Regression Suite
ROOT := $(abspath $(CURDIR)/../../../../..)
MPU  := $(ROOT)/rtl/soc/mp1/mpu/mpu-ultrascale+
LIB  := $(ROOT)/rtl/lib/lib-v003-ultrascale+
LIBY := $(shell find $(LIB) -type d | sed 's/^/-y /')
WORK := $(ROOT)/build/mp1-mpu-tb
JOBS ?= 1

GCC  := riscv64-linux-gnu-gcc
OBJC := riscv64-linux-gnu-objcopy

.PHONY: all clean run

all: run

$(WORK)/obj_audit/Vsukuna_top: tb_sukuna_audit.cpp $(MPU)/../sukuna_top.v
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_audit -CFLAGS "-O2" \
	  $(MPU)/../sukuna_top.v tb_sukuna_audit.cpp

$(WORK)/obj_plic/Vsukuna_plic: tb_plic_atomic.cpp $(MPU)/interrupt/sukuna_plic.v
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_plic --Mdir $(WORK)/obj_plic \
	  $(MPU)/interrupt/sukuna_plic.v tb_plic_atomic.cpp

$(WORK)/obj_l2_scrub/Vtb_l2_reset_scrub: tb_l2_reset_scrub.v $(MPU)/../sukuna_top.v $(MPU)/cache/sukuna_l2_cache.v
	@mkdir -p $(WORK)
	verilator --binary -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt -y $(MPU)/.. $(LIBY) \
	  --top-module tb_l2_reset_scrub --Mdir $(WORK)/obj_l2_scrub \
	  tb_l2_reset_scrub.v

$(WORK)/audit_suite.bin: sw/audit_suite.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/audit_suite.elf sw/audit_suite.S
	$(OBJC) -O binary $(WORK)/audit_suite.elf $(WORK)/audit_suite.bin

$(WORK)/uncached_amo.bin: sw/uncached_amo.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/uncached_amo.elf sw/uncached_amo.S
	$(OBJC) -O binary $(WORK)/uncached_amo.elf $(WORK)/uncached_amo.bin

$(WORK)/sc_spec_test.bin: sw/sc_spec_test.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/sc_spec_test.elf sw/sc_spec_test.S
	$(OBJC) -O binary $(WORK)/sc_spec_test.elf $(WORK)/sc_spec_test.bin

$(WORK)/lr_fault_reservation.bin: sw/lr_fault_reservation.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/lr_fault_reservation.elf sw/lr_fault_reservation.S
	$(OBJC) -O binary $(WORK)/lr_fault_reservation.elf $(WORK)/lr_fault_reservation.bin

run: $(WORK)/obj_audit/Vsukuna_top $(WORK)/obj_plic/Vsukuna_plic $(WORK)/obj_l2_scrub/Vtb_l2_reset_scrub $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	@echo "=== [1/8] audit_suite (normal AXI4) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/audit_suite.bin +max=4000000
	@echo "=== [2/8] audit_suite (+scramble AXI4 RDATA check) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/audit_suite.bin +scramble +max=4000000
	@echo "=== [3/8] uncached_amo (uncached AMO/LR/SC access fault & priority) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/uncached_amo.bin +max=4000000
	@echo "=== [4/8] sc_spec_test (normal AXI4) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/sc_spec_test.bin +max=4000000
	@echo "=== [5/8] sc_spec_test (+scramble AXI4 RDATA check) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/sc_spec_test.bin +scramble +max=4000000
	@echo "=== [6/8] lr_fault_reservation (faulting LR must not leave reservation) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/lr_fault_reservation.bin +max=4000000
	@echo "=== [7/8] tb_plic_atomic (atomic claim & complete enable) ==="
	$(WORK)/obj_plic/Vsukuna_plic
	@echo "=== [8/8] tb_l2_reset_scrub (always-on L2 tag scrub) ==="
	$(WORK)/obj_l2_scrub/Vtb_l2_reset_scrub

clean:
	rm -rf $(WORK)
