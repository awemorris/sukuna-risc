# Consolidated Sukuna RISC Regression Suite
ROOT := $(abspath $(CURDIR)/../../../../..)
MPU  := $(ROOT)/rtl/soc/mp1/mpu/mpu-ultrascale+
LIB  := $(ROOT)/rtl/lib/lib-v003-ultrascale+
LIBY := $(shell find $(LIB) -type d | sed 's/^/-y /')
WORK := $(ROOT)/build/mp1-mpu-tb
JOBS ?= 1

GCC  := riscv64-linux-gnu-gcc
OBJC := riscv64-linux-gnu-objcopy

.PHONY: all clean run lockstep-mmu lockstep-uncached lockstep-l2-biu lockstep-wb lockstep-csr lockstep-top lockstep-all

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

BASE_REV ?= 5bcc0e2e
BASE_DIR := $(WORK)/base_$(BASE_REV)
BASE_MPU := $(BASE_DIR)/rtl/soc/mp1/mpu/mpu-ultrascale+
BASE_LIB := $(BASE_DIR)/rtl/lib/lib-v003-ultrascale+
VERILATOR_EXTRA ?=

$(BASE_DIR)/.extracted:
	@mkdir -p $(BASE_DIR)
	git -C $(ROOT) archive $(BASE_REV) rtl/soc/mp1/mpu rtl/lib/lib-v003-ultrascale+ | tar -x -C $(BASE_DIR)
	@touch $@

$(WORK)/obj_mmu_gold/Vmmu_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vmmu_gold \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/mmu -y $(BASE_LIB)/mem -y $(BASE_LIB)/arith \
	  --top-module sukuna_mmu --Mdir $(WORK)/obj_mmu_gold \
	  $(BASE_MPU)/mmu/sukuna_mmu.v

$(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a: $(MPU)/mmu/sukuna_mmu.v $(MPU)/mmu/sukuna_l1_tlb.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vmmu_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/mmu $(LIBY) \
	  --top-module sukuna_mmu --Mdir $(WORK)/obj_mmu_dut \
	  $(MPU)/mmu/sukuna_mmu.v

$(WORK)/lockstep_mmu: tb_lockstep_mmu.cpp $(WORK)/obj_mmu_gold/Vmmu_gold__ALL.a $(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_mmu_gold -I$(WORK)/obj_mmu_dut \
	  tb_lockstep_mmu.cpp \
	  $(WORK)/obj_mmu_gold/Vmmu_gold__ALL.a $(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-mmu: $(WORK)/lockstep_mmu
	$(WORK)/lockstep_mmu +seed=1001 +cycles=250000

$(WORK)/obj_top_gold/Vtop_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vtop_gold \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/core -y $(BASE_MPU)/mmu -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus -y $(BASE_MPU)/interrupt \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_top --Mdir $(WORK)/obj_top_gold \
	  $(BASE_MPU)/../sukuna_top.v

$(WORK)/obj_top_dut/Vtop_dut__ALL.a: $(MPU)/../sukuna_top.v $(MPU)/mmu/sukuna_l1_tlb.v $(MPU)/mmu/sukuna_mmu.v $(MPU)/core/sukuna_agu_eu.v $(MPU)/core/sukuna_csr_unit.v $(MPU)/core/sukuna_stage_wb.v $(MPU)/core/sukuna_regfile.v $(MPU)/cache/sukuna_l2_cache.v $(MPU)/bus/sukuna_uncached_ctrl.v $(MPU)/bus/sukuna_biu_axi4.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vtop_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_top_dut \
	  $(MPU)/../sukuna_top.v

$(WORK)/lockstep_top: tb_lockstep_top.cpp $(WORK)/obj_top_gold/Vtop_gold__ALL.a $(WORK)/obj_top_dut/Vtop_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_top_gold -I$(WORK)/obj_top_dut \
	  tb_lockstep_top.cpp \
	  $(WORK)/obj_top_gold/Vtop_gold__ALL.a $(WORK)/obj_top_dut/Vtop_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

LOCKSTEP_SEEDS  ?= 200
LOCKSTEP_CYCLES ?= 6000
lockstep-top: $(WORK)/lockstep_top $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	$(WORK)/lockstep_top +seeds=$(LOCKSTEP_SEEDS) +cycles=$(LOCKSTEP_CYCLES) \
	  +prog=$(WORK)/audit_suite.bin +prog=$(WORK)/uncached_amo.bin \
	  +prog=$(WORK)/sc_spec_test.bin +prog=$(WORK)/lr_fault_reservation.bin

# Module-level lockstep: sukuna_uncached_ctrl (NUM_HARTS = 1, 2, 3)
define UNC_LS_RULE
$(WORK)/obj_unc_gold_$(1)/Vunc_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vunc_gold -GNUM_HARTS=$(1) \
	  -I$(BASE_MPU)/include --top-module sukuna_uncached_ctrl --Mdir $(WORK)/obj_unc_gold_$(1) \
	  $(BASE_MPU)/bus/sukuna_uncached_ctrl.v

$(WORK)/obj_unc_dut_$(1)/Vunc_dut__ALL.a: $(MPU)/bus/sukuna_uncached_ctrl.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vunc_dut -GNUM_HARTS=$(1) $(VERILATOR_EXTRA) \
	  -I$(MPU)/include --top-module sukuna_uncached_ctrl --Mdir $(WORK)/obj_unc_dut_$(1) \
	  $(MPU)/bus/sukuna_uncached_ctrl.v

$(WORK)/lockstep_unc_$(1): tb_lockstep_uncached.cpp $(WORK)/obj_unc_gold_$(1)/Vunc_gold__ALL.a $(WORK)/obj_unc_dut_$(1)/Vunc_dut__ALL.a
	g++ -O2 -std=c++17 -DNH=$(1) -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_unc_gold_$(1) -I$(WORK)/obj_unc_dut_$(1) \
	  tb_lockstep_uncached.cpp \
	  $(WORK)/obj_unc_gold_$(1)/Vunc_gold__ALL.a $(WORK)/obj_unc_dut_$(1)/Vunc_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $$@
endef
$(eval $(call UNC_LS_RULE,1))
$(eval $(call UNC_LS_RULE,2))
$(eval $(call UNC_LS_RULE,3))

lockstep-uncached: $(WORK)/lockstep_unc_1 $(WORK)/lockstep_unc_2 $(WORK)/lockstep_unc_3
	$(WORK)/lockstep_unc_1 +cycles=100000
	$(WORK)/lockstep_unc_2 +cycles=100000
	$(WORK)/lockstep_unc_3 +cycles=100000

# Module-level lockstep: sukuna_l2_cache + sukuna_biu_axi4 pair
$(WORK)/obj_l2biu_gold/Vl2biu_gold__ALL.a: $(BASE_DIR)/.extracted tb_l2_biu_wrap.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vl2biu_gold -DGOLD_L2_BIU \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module tb_l2_biu_wrap --Mdir $(WORK)/obj_l2biu_gold \
	  tb_l2_biu_wrap.v

$(WORK)/obj_l2biu_dut/Vl2biu_dut__ALL.a: tb_l2_biu_wrap.v $(MPU)/cache/sukuna_l2_cache.v $(MPU)/bus/sukuna_biu_axi4.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vl2biu_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/cache -y $(MPU)/bus $(LIBY) \
	  --top-module tb_l2_biu_wrap --Mdir $(WORK)/obj_l2biu_dut \
	  tb_l2_biu_wrap.v

$(WORK)/lockstep_l2_biu: tb_lockstep_l2_biu.cpp $(WORK)/obj_l2biu_gold/Vl2biu_gold__ALL.a $(WORK)/obj_l2biu_dut/Vl2biu_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_l2biu_gold -I$(WORK)/obj_l2biu_dut \
	  tb_lockstep_l2_biu.cpp \
	  $(WORK)/obj_l2biu_gold/Vl2biu_gold__ALL.a $(WORK)/obj_l2biu_dut/Vl2biu_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-l2-biu: $(WORK)/lockstep_l2_biu
	$(WORK)/lockstep_l2_biu +cycles=120000

# Module-level lockstep: sukuna_stage_wb
$(WORK)/obj_wb_gold/Vwb_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vwb_gold \
	  -I$(BASE_MPU)/include --top-module sukuna_stage_wb --Mdir $(WORK)/obj_wb_gold \
	  $(BASE_MPU)/core/sukuna_stage_wb.v

$(WORK)/obj_wb_dut/Vwb_dut__ALL.a: $(MPU)/core/sukuna_stage_wb.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vwb_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include --top-module sukuna_stage_wb --Mdir $(WORK)/obj_wb_dut \
	  $(MPU)/core/sukuna_stage_wb.v

$(WORK)/lockstep_wb: tb_lockstep_wb.cpp $(WORK)/obj_wb_gold/Vwb_gold__ALL.a $(WORK)/obj_wb_dut/Vwb_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_wb_gold -I$(WORK)/obj_wb_dut \
	  tb_lockstep_wb.cpp \
	  $(WORK)/obj_wb_gold/Vwb_gold__ALL.a $(WORK)/obj_wb_dut/Vwb_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-wb: $(WORK)/lockstep_wb
	$(WORK)/lockstep_wb +cycles=200000

# Module-level lockstep: sukuna_csr_unit (satp replica cycle-exact check)
$(WORK)/obj_csr_gold/Vcsr_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vcsr_gold \
	  -I$(BASE_MPU)/include $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_csr_unit --Mdir $(WORK)/obj_csr_gold \
	  $(BASE_MPU)/core/sukuna_csr_unit.v

$(WORK)/obj_csr_dut/Vcsr_dut__ALL.a: $(MPU)/core/sukuna_csr_unit.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vcsr_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_csr_unit --Mdir $(WORK)/obj_csr_dut \
	  $(MPU)/core/sukuna_csr_unit.v

$(WORK)/lockstep_csr: tb_lockstep_csr.cpp $(WORK)/obj_csr_gold/Vcsr_gold__ALL.a $(WORK)/obj_csr_dut/Vcsr_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_csr_gold -I$(WORK)/obj_csr_dut \
	  tb_lockstep_csr.cpp \
	  $(WORK)/obj_csr_gold/Vcsr_gold__ALL.a $(WORK)/obj_csr_dut/Vcsr_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-csr: $(WORK)/lockstep_csr
	$(WORK)/lockstep_csr +cycles=150000

lockstep-all: lockstep-mmu lockstep-uncached lockstep-l2-biu lockstep-wb lockstep-csr lockstep-top
