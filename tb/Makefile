# Consolidated Sukuna RISC Regression Suite
ROOT := $(abspath $(CURDIR)/../../../../..)
MPU  := $(ROOT)/rtl/soc/mp1/mpu/mpu-ultrascale+
LIB  := $(ROOT)/rtl/lib/lib-v003-ultrascale+
LIBY := $(shell find $(LIB) -type d | sed 's/^/-y /')
WORK := $(ROOT)/build/mp1-mpu-tb

GCC  := riscv64-linux-gnu-gcc
OBJC := riscv64-linux-gnu-objcopy

.PHONY: all clean run

all: run

$(WORK)/obj_audit/Vsukuna_top: tb_sukuna_audit.cpp $(MPU)/../sukuna_top.v
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j 4 -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_audit -CFLAGS "-O2" \
	  $(MPU)/../sukuna_top.v tb_sukuna_audit.cpp

$(WORK)/obj_plic/Vsukuna_plic: tb_plic_atomic.cpp $(MPU)/interrupt/sukuna_plic.v
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j 4 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_plic --Mdir $(WORK)/obj_plic \
	  $(MPU)/interrupt/sukuna_plic.v tb_plic_atomic.cpp

$(WORK)/audit_suite.bin: sw/audit_suite.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/audit_suite.elf sw/audit_suite.S
	$(OBJC) -O binary $(WORK)/audit_suite.elf $(WORK)/audit_suite.bin

run: $(WORK)/obj_audit/Vsukuna_top $(WORK)/obj_plic/Vsukuna_plic $(WORK)/audit_suite.bin
	@echo "=== [1/3] audit_suite (normal AXI4) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/audit_suite.bin +max=4000000
	@echo "=== [2/3] audit_suite (+scramble AXI4 RDATA check) ==="
	$(WORK)/obj_audit/Vsukuna_top +bin=$(WORK)/audit_suite.bin +scramble +max=4000000
	@echo "=== [3/3] tb_plic_atomic (atomic claim & complete enable) ==="
	$(WORK)/obj_plic/Vsukuna_plic

clean:
	rm -rf $(WORK)
