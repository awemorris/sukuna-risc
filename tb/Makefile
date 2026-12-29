# Consolidated Sukuna RISC Regression Suite
ROOT := $(abspath $(CURDIR)/..)
MPU  := $(ROOT)/rtl/mpu-ultrascale+
LIB  := $(MPU)/lib
LIBY := $(shell find $(LIB) -type d | sed 's/^/-y /')
WORK := $(ROOT)/build/tb
JOBS ?= 1

GCC  := riscv64-linux-gnu-gcc
OBJC := riscv64-linux-gnu-objcopy

.PHONY: all clean run fp-check agu-lr-snoop l1-tlb-refill ptw-directed retire-test retire-directed retire-rnd retire-drain retire-irqlat retire-litmus retire-turns mmu-oracle lockstep-mmu lockstep-uncached lockstep-l2-biu lockstep-wb lockstep-csr lockstep-top lockstep-all fp-pipe fp-pipe-self run-rand retire-test-rand retire-directed-rand lockstep-top-rand run-rand-base retire-test-rand-base retire-directed-rand-base lockstep-top-rand-base mid-reset-test iverilog-xprop

all: run fp-check

DUT_SRCS := $(MPU)/../sukuna_top.v $(shell find $(MPU) -name '*.v' -o -name '*.vh')

$(WORK)/obj_audit/Vsukuna_top: tb_sukuna_audit.cpp $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_audit -CFLAGS "-O2" \
	  $(MPU)/../sukuna_top.v tb_sukuna_audit.cpp

$(WORK)/obj_plic/Vsukuna_plic: tb_plic_atomic.cpp $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_plic --Mdir $(WORK)/obj_plic \
	  $(MPU)/interrupt/sukuna_plic.v tb_plic_atomic.cpp

$(WORK)/obj_l2_scrub/Vtb_l2_reset_scrub: tb_l2_reset_scrub.v $(DUT_SRCS)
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

# L1 TLB refill against satp changes and SFENCE.VMA.
$(WORK)/obj_l1_tlb_refill/Vtb_l1_tlb_refill: tb_l1_tlb_refill.v $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --binary --timing -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING --assert \
	  -I$(MPU)/include -y $(MPU)/mmu -y $(MPU)/core $(LIBY) \
	  --top-module tb_l1_tlb_refill --Mdir $(WORK)/obj_l1_tlb_refill \
	  tb_l1_tlb_refill.v

l1-tlb-refill: $(WORK)/obj_l1_tlb_refill/Vtb_l1_tlb_refill
	$(WORK)/obj_l1_tlb_refill/Vtb_l1_tlb_refill

$(WORK)/obj_ptw_directed/Vtb_ptw_directed: tb_ptw_directed.v $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --binary --timing -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING --assert \
	  -I$(MPU)/include -y $(MPU)/mmu -y $(MPU)/core $(LIBY) \
	  --top-module tb_ptw_directed --Mdir $(WORK)/obj_ptw_directed \
	  tb_ptw_directed.v

ptw-directed: $(WORK)/obj_ptw_directed/Vtb_ptw_directed
	$(WORK)/obj_ptw_directed/Vtb_ptw_directed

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

$(WORK)/obj_agu_lr_snoop/Vtb_agu_lr_snoop: tb_agu_lr_snoop.v $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --binary --timing -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING --assert \
	  -I$(MPU)/include -y $(MPU)/core $(LIBY) \
	  --top-module tb_agu_lr_snoop --Mdir $(WORK)/obj_agu_lr_snoop \
	  tb_agu_lr_snoop.v

# Every RV64FD instruction (all rounding modes, flags) and random FP streams
# against qemu-riscv64-static.  Run it after every change of the CPU.
FP_FIRST ?= 1
FP_LAST  ?= 10
fp-check: $(WORK)/obj_audit/Vsukuna_top
	bash fp/run_fp.sh $< $(WORK)/fp $(FP_FIRST) $(FP_LAST)

agu-lr-snoop: $(WORK)/obj_agu_lr_snoop/Vtb_agu_lr_snoop
	$(WORK)/obj_agu_lr_snoop/Vtb_agu_lr_snoop

clean:
	rm -rf $(WORK)

# The lockstep targets compare the working tree with BASE_REV, a commit of
# this repository with the same directory layout.
BASE_REV ?= HEAD
BASE_SHA := $(shell git -C $(ROOT) rev-parse --short=12 $(BASE_REV)^{commit} 2>/dev/null || echo $(BASE_REV) | tr '/: ' '___')
BASE_DIR := $(WORK)/base_$(BASE_SHA)
BASE_MPU := $(BASE_DIR)/rtl/mpu-ultrascale+
BASE_LIB := $(BASE_MPU)/lib
VERILATOR_EXTRA ?=

$(BASE_DIR)/.extracted:
	@mkdir -p $(BASE_DIR)
	git -C $(ROOT) archive $(BASE_REV) rtl | tar -x -C $(BASE_DIR)
	@touch $@

$(WORK)/obj_mmu_gold_$(BASE_SHA)/Vmmu_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vmmu_gold \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/mmu -y $(BASE_LIB)/mem -y $(BASE_LIB)/arith \
	  --top-module sukuna_mmu --Mdir $(WORK)/obj_mmu_gold_$(BASE_SHA) \
	  $(BASE_MPU)/mmu/sukuna_mmu.v

$(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a: $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vmmu_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/mmu $(LIBY) \
	  --top-module sukuna_mmu --Mdir $(WORK)/obj_mmu_dut \
	  $(MPU)/mmu/sukuna_mmu.v

$(WORK)/lockstep_mmu_$(BASE_SHA): tb_lockstep_mmu.cpp $(WORK)/obj_mmu_gold_$(BASE_SHA)/Vmmu_gold__ALL.a $(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_mmu_gold_$(BASE_SHA) -I$(WORK)/obj_mmu_dut \
	  tb_lockstep_mmu.cpp \
	  $(WORK)/obj_mmu_gold_$(BASE_SHA)/Vmmu_gold__ALL.a $(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

# sukuna_mmu against reference page tables, with satp, privilege, SUM and MXR
# changing under walks and SFENCE.VMA
$(WORK)/mmu_oracle: tb_mmu_oracle.cpp $(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_mmu_dut tb_mmu_oracle.cpp $(WORK)/obj_mmu_dut/Vmmu_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

mmu-oracle: $(WORK)/mmu_oracle
	$(WORK)/mmu_oracle

# The directed phases map one page both as global and per ASID (+tlb_alias)
lockstep-mmu: $(WORK)/lockstep_mmu_$(BASE_SHA)
	$(WORK)/lockstep_mmu_$(BASE_SHA) +seed=1001 +cycles=250000 +tlb_alias

$(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vtop_gold \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/core -y $(BASE_MPU)/mmu -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus -y $(BASE_MPU)/interrupt \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_top --Mdir $(WORK)/obj_top_gold_$(BASE_SHA) \
	  $(BASE_MPU)/../sukuna_top.v

$(WORK)/obj_top_dut/Vtop_dut__ALL.a: $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vtop_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_top_dut \
	  $(MPU)/../sukuna_top.v

$(WORK)/lockstep_top_$(BASE_SHA): tb_lockstep_top.cpp $(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a $(WORK)/obj_top_dut/Vtop_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_top_gold_$(BASE_SHA) -I$(WORK)/obj_top_dut \
	  tb_lockstep_top.cpp \
	  $(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a $(WORK)/obj_top_dut/Vtop_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

LOCKSTEP_SEEDS  ?= 200
LOCKSTEP_CYCLES ?= 6000
# lockstep-top compares the top outputs every cycle: use it only between
# revisions with the same pipeline stages
lockstep-top: $(WORK)/lockstep_top_$(BASE_SHA) $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	$(WORK)/lockstep_top_$(BASE_SHA) +seeds=$(LOCKSTEP_SEEDS) +cycles=$(LOCKSTEP_CYCLES) \
	  +prog=$(WORK)/audit_suite.bin +prog=$(WORK)/uncached_amo.bin \
	  +prog=$(WORK)/sc_spec_test.bin +prog=$(WORK)/lr_fault_reservation.bin

# Module-level lockstep: sukuna_uncached_ctrl (NUM_HARTS = 1, 2, 3)
define UNC_LS_RULE
$(WORK)/obj_unc_gold_$(1)_$(BASE_SHA)/Vunc_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vunc_gold -GNUM_HARTS=$(1) \
	  -I$(BASE_MPU)/include --top-module sukuna_uncached_ctrl --Mdir $(WORK)/obj_unc_gold_$(1)_$(BASE_SHA) \
	  $(BASE_MPU)/bus/sukuna_uncached_ctrl.v

$(WORK)/obj_unc_dut_$(1)/Vunc_dut__ALL.a: $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vunc_dut -GNUM_HARTS=$(1) $(VERILATOR_EXTRA) \
	  -I$(MPU)/include --top-module sukuna_uncached_ctrl --Mdir $(WORK)/obj_unc_dut_$(1) \
	  $(MPU)/bus/sukuna_uncached_ctrl.v

$(WORK)/lockstep_unc_$(1)_$(BASE_SHA): tb_lockstep_uncached.cpp $(WORK)/obj_unc_gold_$(1)_$(BASE_SHA)/Vunc_gold__ALL.a $(WORK)/obj_unc_dut_$(1)/Vunc_dut__ALL.a
	g++ -O2 -std=c++17 -DNH=$(1) -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_unc_gold_$(1)_$(BASE_SHA) -I$(WORK)/obj_unc_dut_$(1) \
	  tb_lockstep_uncached.cpp \
	  $(WORK)/obj_unc_gold_$(1)_$(BASE_SHA)/Vunc_gold__ALL.a $(WORK)/obj_unc_dut_$(1)/Vunc_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $$@
endef
$(eval $(call UNC_LS_RULE,1))
$(eval $(call UNC_LS_RULE,2))
$(eval $(call UNC_LS_RULE,3))

lockstep-uncached: $(WORK)/lockstep_unc_1_$(BASE_SHA) $(WORK)/lockstep_unc_2_$(BASE_SHA) $(WORK)/lockstep_unc_3_$(BASE_SHA)
	$(WORK)/lockstep_unc_1_$(BASE_SHA) +cycles=100000
	$(WORK)/lockstep_unc_2_$(BASE_SHA) +cycles=100000
	$(WORK)/lockstep_unc_3_$(BASE_SHA) +cycles=100000

# Module-level lockstep: sukuna_l2_cache + sukuna_biu_axi4 pair
$(WORK)/obj_l2biu_gold_$(BASE_SHA)/Vl2biu_gold__ALL.a: $(BASE_DIR)/.extracted tb_l2_biu_wrap.v
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vl2biu_gold \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module tb_l2_biu_wrap --Mdir $(WORK)/obj_l2biu_gold_$(BASE_SHA) \
	  tb_l2_biu_wrap.v

$(WORK)/obj_l2biu_dut/Vl2biu_dut__ALL.a: tb_l2_biu_wrap.v $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vl2biu_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/cache -y $(MPU)/bus $(LIBY) \
	  --top-module tb_l2_biu_wrap --Mdir $(WORK)/obj_l2biu_dut \
	  tb_l2_biu_wrap.v

$(WORK)/lockstep_l2_biu_$(BASE_SHA): tb_lockstep_l2_biu.cpp $(WORK)/obj_l2biu_gold_$(BASE_SHA)/Vl2biu_gold__ALL.a $(WORK)/obj_l2biu_dut/Vl2biu_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_l2biu_gold_$(BASE_SHA) -I$(WORK)/obj_l2biu_dut \
	  tb_lockstep_l2_biu.cpp \
	  $(WORK)/obj_l2biu_gold_$(BASE_SHA)/Vl2biu_gold__ALL.a $(WORK)/obj_l2biu_dut/Vl2biu_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-l2-biu: $(WORK)/lockstep_l2_biu_$(BASE_SHA)
	$(WORK)/lockstep_l2_biu_$(BASE_SHA) +cycles=120000

# Module-level lockstep: sukuna_stage_wb
$(WORK)/obj_wb_gold_$(BASE_SHA)/Vwb_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vwb_gold \
	  -I$(BASE_MPU)/include --top-module sukuna_stage_wb --Mdir $(WORK)/obj_wb_gold_$(BASE_SHA) \
	  $(BASE_MPU)/core/sukuna_stage_wb.v

$(WORK)/obj_wb_dut/Vwb_dut__ALL.a: $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vwb_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include --top-module sukuna_stage_wb --Mdir $(WORK)/obj_wb_dut \
	  $(MPU)/core/sukuna_stage_wb.v

$(WORK)/lockstep_wb_$(BASE_SHA): tb_lockstep_wb.cpp $(WORK)/obj_wb_gold_$(BASE_SHA)/Vwb_gold__ALL.a $(WORK)/obj_wb_dut/Vwb_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_wb_gold_$(BASE_SHA) -I$(WORK)/obj_wb_dut \
	  tb_lockstep_wb.cpp \
	  $(WORK)/obj_wb_gold_$(BASE_SHA)/Vwb_gold__ALL.a $(WORK)/obj_wb_dut/Vwb_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-wb: $(WORK)/lockstep_wb_$(BASE_SHA)
	$(WORK)/lockstep_wb_$(BASE_SHA) +cycles=200000

# Module-level lockstep: sukuna_csr_unit (satp replica cycle-exact check)
$(WORK)/obj_csr_gold_$(BASE_SHA)/Vcsr_gold__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vcsr_gold \
	  -I$(BASE_MPU)/include $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_csr_unit --Mdir $(WORK)/obj_csr_gold_$(BASE_SHA) \
	  $(BASE_MPU)/core/sukuna_csr_unit.v

$(WORK)/obj_csr_dut/Vcsr_dut__ALL.a: $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vcsr_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_csr_unit --Mdir $(WORK)/obj_csr_dut \
	  $(MPU)/core/sukuna_csr_unit.v

$(WORK)/lockstep_csr_$(BASE_SHA): tb_lockstep_csr.cpp $(WORK)/obj_csr_gold_$(BASE_SHA)/Vcsr_gold__ALL.a $(WORK)/obj_csr_dut/Vcsr_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_csr_gold_$(BASE_SHA) -I$(WORK)/obj_csr_dut \
	  tb_lockstep_csr.cpp \
	  $(WORK)/obj_csr_gold_$(BASE_SHA)/Vcsr_gold__ALL.a $(WORK)/obj_csr_dut/Vcsr_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-csr: $(WORK)/lockstep_csr_$(BASE_SHA)
	$(WORK)/lockstep_csr_$(BASE_SHA) +cycles=150000

lockstep-all: lockstep-mmu lockstep-uncached lockstep-l2-biu lockstep-wb lockstep-csr lockstep-top

# Cycle-independent retire-stream comparison & live pipeline assertions
$(WORK)/obj_retire/Vretire_top: tb_retire_trace.cpp tb_retire_trace.vlt $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 --prefix Vretire_top $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_retire -CFLAGS "-std=c++17 -O2 -Wall -Wextra -Werror" \
	  tb_retire_trace.vlt $(MPU)/../sukuna_top.v tb_retire_trace.cpp

$(WORK)/retire_stress.bin: sw/retire_stress.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/retire_stress.elf sw/retire_stress.S
	$(OBJC) -O binary $(WORK)/retire_stress.elf $(WORK)/retire_stress.bin

$(WORK)/retire_2hart.bin: sw/retire_2hart.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/retire_2hart.elf sw/retire_2hart.S
	$(OBJC) -O binary $(WORK)/retire_2hart.elf $(WORK)/retire_2hart.bin

$(WORK)/min_sc.bin: sw/min_sc.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/min_sc.elf sw/min_sc.S
	$(OBJC) -O binary $(WORK)/min_sc.elf $(WORK)/min_sc.bin

retire-test: $(WORK)/obj_retire/Vretire_top $(WORK)/retire_stress.bin $(WORK)/retire_2hart.bin $(WORK)/min_sc.bin
	@echo "=== [retire-test 1/7] Record golden retire stream (+rdelay=1) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +record=$(WORK)/retire_stress.gold
	@echo "=== [retire-test 2/7] Compare cycle-independently (+rdelay=9 +wdelay=5) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rdelay=9 +wdelay=5 +check=$(WORK)/retire_stress.gold
	@echo "=== [retire-test 3/7] Compare cycle-independently (+rand_axi=42) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rand_axi=42 +check=$(WORK)/retire_stress.gold
	@echo "=== [retire-test 4/7] Compare cycle-independently (+rand_axi=99) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rand_axi=99 +check=$(WORK)/retire_stress.gold
	@echo "=== [retire-test 5/7] 2-Hart coherence/litmus/AMO/LR-SC (+rdelay=1) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_2hart.bin +rdelay=1 +wdelay=1 +check_harts=3
	@echo "=== [retire-test 6/7] 2-Hart coherence/litmus/AMO/LR-SC (+rand_axi=7, +rand_axi=13) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_2hart.bin +rand_axi=7 +check_harts=3
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_2hart.bin +rand_axi=13 +check_harts=3
	@echo "=== [retire-test 7/7] 2-Hart minimal AMO+LR/SC contention (min_sc) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/min_sc.bin +rdelay=1 +wdelay=1 +check_harts=3
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/min_sc.bin +rdelay=9 +wdelay=5 +check_harts=3
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/min_sc.bin +rand_axi=42 +check_harts=3
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/min_sc.bin +rand_axi=99 +check_harts=3

$(WORK)/fp_gpr_lu_directed.bin: sw/fp_gpr_lu_directed.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/fp_gpr_lu_directed.elf sw/fp_gpr_lu_directed.S
	$(OBJC) -O binary $(WORK)/fp_gpr_lu_directed.elf $(WORK)/fp_gpr_lu_directed.bin

$(WORK)/l1d_err_follow_directed.bin: sw/l1d_err_follow_directed.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/l1d_err_follow_directed.elf sw/l1d_err_follow_directed.S
	$(OBJC) -O binary $(WORK)/l1d_err_follow_directed.elf $(WORK)/l1d_err_follow_directed.bin

$(WORK)/ex_lu_wait_directed.bin: sw/ex_lu_wait_directed.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/ex_lu_wait_directed.elf sw/ex_lu_wait_directed.S
	$(OBJC) -O binary $(WORK)/ex_lu_wait_directed.elf $(WORK)/ex_lu_wait_directed.bin

DIRECTED_EXTRA := exc_order issue_directed itlb_stall_directed wb_jalr_directed ma4_directed \
                  fp_overtake_directed fp_load_exc_directed instret_directed l1i_flush_refill_directed branch_lu_directed \
                  instret_2hart_directed branch_l1i_directed mmu_2hart_directed

$(WORK)/fp_overtake_2hart.bin: sw/fp_overtake_directed.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -DTWO_HART -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/fp_overtake_2hart.elf sw/fp_overtake_directed.S
	$(OBJC) -O binary $(WORK)/fp_overtake_2hart.elf $@

$(DIRECTED_EXTRA:%=$(WORK)/%.bin): $(WORK)/%.bin: sw/%.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/$*.elf $<
	$(OBJC) -O binary $(WORK)/$*.elf $@

retire-directed: $(WORK)/obj_retire/Vretire_top $(WORK)/fp_gpr_lu_directed.bin $(WORK)/l1d_err_follow_directed.bin $(WORK)/ex_lu_wait_directed.bin $(DIRECTED_EXTRA:%=$(WORK)/%.bin) $(WORK)/fp_overtake_2hart.bin
	@for b in fp_gpr_lu_directed l1d_err_follow_directed ex_lu_wait_directed $(DIRECTED_EXTRA); do \
	  echo "=== [retire-directed] $$b ==="; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rdelay=0 +wdelay=0 +max=4000000 || exit 1; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rdelay=1 +wdelay=1 +max=4000000 || exit 1; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rdelay=7 +wdelay=3 +max=4000000 || exit 1; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rdelay=0 +wdelay=20 +max=4000000 || exit 1; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rand_axi=1 +max=4000000 || exit 1; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rand_axi=2 +max=4000000 || exit 1; \
	  $(WORK)/obj_retire/Vretire_top +bin=$(WORK)/$$b.bin +rand_axi=3 +max=4000000 || exit 1; \
	done
	# Both harts at once, sharing the FPU
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/fp_overtake_2hart.bin +rdelay=0 +wdelay=0 +max=8000000
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/fp_overtake_2hart.bin +rand_axi=5 +max=8000000
	# The write port conflicts of loads must have been reached
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/fp_overtake_directed.bin +rdelay=0 +wdelay=0 +need_port_block
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/fp_overtake_directed.bin +rand_axi=1 +need_port_block

RND_FIRST ?= 1
RND_LAST  ?= 20
RND_COUNT ?= 400
# REF_BIN (required): retire binary of a reference RTL to compare with
REF_BIN ?=
retire-rnd: $(WORK)/obj_retire/Vretire_top
	@test -x "$(REF_BIN)" || { echo "usage: make retire-rnd REF_BIN=<retire binary of a reference RTL>"; exit 1; }
	bash rnd/run_rnd.sh $(RND_FIRST) $(RND_LAST) $(RND_COUNT) $(WORK)/obj_retire/Vretire_top $(WORK) $(REF_BIN)

LIVELOCK_MAX ?= 200000
retire-livelock: $(WORK)/obj_retire/Vretire_top
	bash livelock/run_livelock.sh $(WORK)/obj_retire/Vretire_top $(WORK) $(LIVELOCK_MAX)

$(WORK)/retire_cnt.bin: livelock/cnt.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g_zicbom -Wa,-mno-relax -mabi=lp64d \
	  -nostdlib -nostartfiles -static -Wl,--build-id=none -Wl,-Ttext=0x80000000 \
	  -o $(WORK)/retire_cnt.elf livelock/cnt.S
	$(OBJC) -O binary $(WORK)/retire_cnt.elf $(WORK)/retire_cnt.bin

# Two harts, one storing without a pause: the other must finish each operation
# and take its interrupts in bounded time, and see its own stores in order.
# Every retire run also checks the store drain status and the L2 arbiter.
DRAIN_LIMIT  ?= 1000
IRQ_TRAP_MAX ?= 200
IRQ_DONE_MAX ?= 1500
retire-drain: $(WORK)/obj_retire/Vretire_top
	bash livelock/drain.sh $(WORK)/obj_retire/Vretire_top $(WORK)/drain $(DRAIN_LIMIT)

retire-irqlat: $(WORK)/obj_retire/Vretire_top
	bash livelock/irqlat.sh $(WORK)/obj_retire/Vretire_top $(WORK)/irqlat $(IRQ_TRAP_MAX) $(IRQ_DONE_MAX)

retire-litmus: $(WORK)/obj_retire/Vretire_top
	bash livelock/litmus.sh $(WORK)/obj_retire/Vretire_top $(WORK)/litmus

retire-turns: $(WORK)/obj_retire/Vretire_top
	bash livelock/turns.sh $(WORK)/obj_retire/Vretire_top $(WORK)/turns

LIVE_LIMIT ?= 1000
retire-live: $(WORK)/obj_retire/Vretire_top $(WORK)/retire_cnt.bin retire-drain retire-irqlat retire-litmus retire-turns
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_cnt.bin +rdelay=1 +wdelay=1 +max=1000000 +check_harts=3
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_cnt.bin +rdelay=9 +wdelay=5 +max=1000000 +check_harts=3
	bash livelock/live.sh $(WORK)/obj_retire/Vretire_top $(WORK)/live $(LIVE_LIMIT)
	bash livelock/irq.sh $(WORK)/obj_retire/Vretire_top $(WORK)/irq

# Unit comparison of the floating-point unit: every instruction is also run on
# sukuna_fp_unit, one at a time.  fp-pipe-self compares that unit with itself,
# and its last two runs flip one bit on purpose and must fail.
FP_PIPE_VFLAGS := -O3 -Wno-fatal -Wno-lint -Wno-PINMISSING --x-assign 0 --x-initial 0 \
	-CFLAGS "-O2"
FP_PIPE_PER    ?= 500
FP_PIPE_COUNT  ?= 200000
FP_PIPE_SEED   ?= 1
# Extra options of tb_fp_pipe for the pipelined unit.
FP_PIPE_ARGS   ?=
VINC           := -isystem /usr/share/verilator/include -isystem /usr/share/verilator/include/vltstd

$(WORK)/obj_fp_ref/Vfp_ref__ALL.a: $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --build -j $(JOBS) $(FP_PIPE_VFLAGS) --prefix Vfp_ref \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_fp_unit --Mdir $(WORK)/obj_fp_ref \
	  $(MPU)/core/sukuna_fp_unit.v

$(WORK)/obj_fp_pipe/Vfp_pipe_top__ALL.a: tb_fp_pipe_top.v $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --build -j $(JOBS) $(FP_PIPE_VFLAGS) --prefix Vfp_pipe_top \
	  -I$(MPU)/include -y $(MPU)/core $(LIBY) \
	  --top-module tb_fp_pipe_top --Mdir $(WORK)/obj_fp_pipe tb_fp_pipe_top.v

$(WORK)/tb_fp_pipe.o: tb_fp_pipe.cpp $(WORK)/obj_fp_ref/Vfp_ref__ALL.a $(WORK)/obj_fp_pipe/Vfp_pipe_top__ALL.a
	g++ -O2 -std=c++17 -Wall -Wextra -Werror -DFP_PIPE_DUT $(VINC) \
	  -I$(WORK)/obj_fp_ref -I$(WORK)/obj_fp_pipe -c tb_fp_pipe.cpp -o $@

$(WORK)/tb_fp_pipe: $(WORK)/tb_fp_pipe.o
	g++ -O2 -std=c++17 $(VINC) $(WORK)/tb_fp_pipe.o \
	  $(WORK)/obj_fp_ref/Vfp_ref__ALL.a $(WORK)/obj_fp_pipe/Vfp_pipe_top__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

fp-pipe: $(WORK)/tb_fp_pipe
	$(WORK)/tb_fp_pipe +dut=pipe +mode=dir +per=$(FP_PIPE_PER) +seed=$(FP_PIPE_SEED) $(FP_PIPE_ARGS)
	$(WORK)/tb_fp_pipe +dut=pipe +mode=rand +count=$(FP_PIPE_COUNT) +seed=$(FP_PIPE_SEED) $(FP_PIPE_ARGS)
	$(WORK)/tb_fp_pipe +dut=pipe +mode=rand +count=$(FP_PIPE_COUNT) +seed=$(FP_PIPE_SEED) +block=30 $(FP_PIPE_ARGS)

fp-pipe-self: $(WORK)/tb_fp_pipe
	$(WORK)/tb_fp_pipe +dut=ref +mode=dir +per=$(FP_PIPE_PER) +seed=$(FP_PIPE_SEED)
	$(WORK)/tb_fp_pipe +dut=ref +mode=rand +count=$(FP_PIPE_COUNT) +seed=$(FP_PIPE_SEED)
	! $(WORK)/tb_fp_pipe +dut=ref +count=1000 +breakin=500 > $(WORK)/fp_pipe_break.txt
	! $(WORK)/tb_fp_pipe +dut=ref +count=1000 +break=500 >> $(WORK)/fp_pipe_break.txt
	@grep -E "^(DIFF|FAIL|dut=)" $(WORK)/fp_pipe_break.txt

# ----------------------------------------------------------------------------
# Random initial-state verification (--x-initial unique --x-assign unique),
# mid-run reset test, and 4-state Icarus Verilog X-propagation test.
# Default targets above remain unchanged (--x-assign 0 --x-initial 0).
# ----------------------------------------------------------------------------
RAND_SEEDS ?= 1 2 3 4 5

$(WORK)/obj_audit_rand/Vsukuna_top: tb_sukuna_audit.cpp $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_audit_rand -CFLAGS "-O2" \
	  $(MPU)/../sukuna_top.v tb_sukuna_audit.cpp

$(WORK)/obj_plic_rand/Vsukuna_plic: tb_plic_atomic.cpp $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique \
	  -I$(MPU)/include $(LIBY) \
	  --top-module sukuna_plic --Mdir $(WORK)/obj_plic_rand \
	  $(MPU)/interrupt/sukuna_plic.v tb_plic_atomic.cpp

$(WORK)/obj_l2_scrub_rand/Vtb_l2_reset_scrub: tb_l2_reset_scrub.v $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --binary -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt -y $(MPU)/.. $(LIBY) \
	  --top-module tb_l2_reset_scrub --Mdir $(WORK)/obj_l2_scrub_rand \
	  tb_l2_reset_scrub.v

run-rand: $(WORK)/obj_audit_rand/Vsukuna_top $(WORK)/obj_plic_rand/Vsukuna_plic $(WORK)/obj_l2_scrub_rand/Vtb_l2_reset_scrub $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	@for s in $(RAND_SEEDS); do \
	  echo "=== [run-rand] seed=$$s ==="; \
	  rf="+verilator+rand+reset+2 +verilator+seed+$$s"; \
	  $(WORK)/obj_audit_rand/Vsukuna_top $$rf +bin=$(WORK)/audit_suite.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand/Vsukuna_top $$rf +bin=$(WORK)/audit_suite.bin +scramble +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand/Vsukuna_top $$rf +bin=$(WORK)/uncached_amo.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand/Vsukuna_top $$rf +bin=$(WORK)/sc_spec_test.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand/Vsukuna_top $$rf +bin=$(WORK)/sc_spec_test.bin +scramble +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand/Vsukuna_top $$rf +bin=$(WORK)/lr_fault_reservation.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_plic_rand/Vsukuna_plic $$rf || exit 1; \
	  $(WORK)/obj_l2_scrub_rand/Vtb_l2_reset_scrub $$rf || exit 1; \
	done

$(WORK)/obj_retire_rand/Vretire_top: tb_retire_trace.cpp tb_retire_trace.vlt $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique --prefix Vretire_top $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_retire_rand -CFLAGS "-std=c++17 -O2 -Wall -Wextra -Werror" \
	  tb_retire_trace.vlt $(MPU)/../sukuna_top.v tb_retire_trace.cpp

retire-test-rand: $(WORK)/obj_retire/Vretire_top $(WORK)/obj_retire_rand/Vretire_top $(WORK)/retire_stress.bin $(WORK)/retire_2hart.bin $(WORK)/min_sc.bin
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +record=$(WORK)/retire_stress_randref.gold
	@for s in $(RAND_SEEDS); do \
	  echo "=== [retire-test-rand] seed=$$s ==="; \
	  rf="+verilator+rand+reset+2 +verilator+seed+$$s"; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rdelay=9 +wdelay=5 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rand_axi=42 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rand_axi=99 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_2hart.bin +rdelay=1 +wdelay=1 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_2hart.bin +rand_axi=7 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/retire_2hart.bin +rand_axi=13 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rdelay=1 +wdelay=1 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rdelay=9 +wdelay=5 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rand_axi=42 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rand_axi=99 +check_harts=3 || exit 1; \
	done

retire-directed-rand: $(WORK)/obj_retire_rand/Vretire_top $(WORK)/fp_gpr_lu_directed.bin $(WORK)/l1d_err_follow_directed.bin $(WORK)/ex_lu_wait_directed.bin $(DIRECTED_EXTRA:%=$(WORK)/%.bin) $(WORK)/fp_overtake_2hart.bin
	@for s in $(RAND_SEEDS); do \
	  echo "=== [retire-directed-rand] seed=$$s ==="; \
	  rf="+verilator+rand+reset+2 +verilator+seed+$$s"; \
	  for b in fp_gpr_lu_directed l1d_err_follow_directed ex_lu_wait_directed $(DIRECTED_EXTRA); do \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=0 +wdelay=0 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=1 +wdelay=1 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=7 +wdelay=3 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=0 +wdelay=20 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rand_axi=1 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rand_axi=2 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rand_axi=3 +max=4000000 || exit 1; \
	  done; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/fp_overtake_2hart.bin +rdelay=0 +wdelay=0 +max=8000000 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/fp_overtake_2hart.bin +rand_axi=5 +max=8000000 || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/fp_overtake_directed.bin +rdelay=0 +wdelay=0 +need_port_block || exit 1; \
	  $(WORK)/obj_retire_rand/Vretire_top $$rf +bin=$(WORK)/fp_overtake_directed.bin +rand_axi=1 +need_port_block || exit 1; \
	done

$(WORK)/obj_top_dut_rand/Vtop_dut__ALL.a: $(DUT_SRCS)
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique --prefix Vtop_dut $(VERILATOR_EXTRA) \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj_top_dut_rand \
	  $(MPU)/../sukuna_top.v

$(WORK)/lockstep_top_rand_$(BASE_SHA): tb_lockstep_top.cpp $(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a $(WORK)/obj_top_dut_rand/Vtop_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_top_gold_$(BASE_SHA) -I$(WORK)/obj_top_dut_rand \
	  tb_lockstep_top.cpp \
	  $(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a $(WORK)/obj_top_dut_rand/Vtop_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-top-rand: $(WORK)/lockstep_top_rand_$(BASE_SHA) $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	@for s in $(RAND_SEEDS); do \
	  echo "=== [lockstep-top-rand] seed=$$s ==="; \
	  $(WORK)/lockstep_top_rand_$(BASE_SHA) +verilator+rand+reset+2 +verilator+seed+$$s \
	    +seeds=$(LOCKSTEP_SEEDS) +cycles=$(LOCKSTEP_CYCLES) \
	    +prog=$(WORK)/audit_suite.bin +prog=$(WORK)/uncached_amo.bin \
	    +prog=$(WORK)/sc_spec_test.bin +prog=$(WORK)/lr_fault_reservation.bin || exit 1; \
	done

# Baseline (BASE_REV) random initial-state targets for side-by-side comparison
$(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top: tb_sukuna_audit.cpp $(BASE_DIR)/.extracted
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/core -y $(BASE_MPU)/mmu -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus -y $(BASE_MPU)/interrupt \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_top --Mdir $(WORK)/obj_audit_rand_base_$(BASE_SHA) -CFLAGS "-O2" \
	  $(BASE_MPU)/../sukuna_top.v tb_sukuna_audit.cpp

$(WORK)/obj_plic_rand_base_$(BASE_SHA)/Vsukuna_plic: tb_plic_atomic.cpp $(BASE_DIR)/.extracted
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique \
	  -I$(BASE_MPU)/include $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_plic --Mdir $(WORK)/obj_plic_rand_base_$(BASE_SHA) \
	  $(BASE_MPU)/interrupt/sukuna_plic.v tb_plic_atomic.cpp

$(WORK)/obj_l2_scrub_rand_base_$(BASE_SHA)/Vtb_l2_reset_scrub: tb_l2_reset_scrub.v $(BASE_DIR)/.extracted
	@mkdir -p $(WORK)
	verilator --binary -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/core -y $(BASE_MPU)/mmu -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus -y $(BASE_MPU)/interrupt -y $(BASE_MPU)/.. \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module tb_l2_reset_scrub --Mdir $(WORK)/obj_l2_scrub_rand_base_$(BASE_SHA) \
	  tb_l2_reset_scrub.v

run-rand-base: $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $(WORK)/obj_plic_rand_base_$(BASE_SHA)/Vsukuna_plic $(WORK)/obj_l2_scrub_rand_base_$(BASE_SHA)/Vtb_l2_reset_scrub $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	@for s in $(RAND_SEEDS); do \
	  echo "=== [run-rand-base $(BASE_SHA)] seed=$$s ==="; \
	  rf="+verilator+rand+reset+2 +verilator+seed+$$s"; \
	  $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $$rf +bin=$(WORK)/audit_suite.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $$rf +bin=$(WORK)/audit_suite.bin +scramble +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $$rf +bin=$(WORK)/uncached_amo.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $$rf +bin=$(WORK)/sc_spec_test.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $$rf +bin=$(WORK)/sc_spec_test.bin +scramble +max=4000000 || exit 1; \
	  $(WORK)/obj_audit_rand_base_$(BASE_SHA)/Vsukuna_top $$rf +bin=$(WORK)/lr_fault_reservation.bin +max=4000000 || exit 1; \
	  $(WORK)/obj_plic_rand_base_$(BASE_SHA)/Vsukuna_plic $$rf || exit 1; \
	  $(WORK)/obj_l2_scrub_rand_base_$(BASE_SHA)/Vtb_l2_reset_scrub $$rf || exit 1; \
	done

$(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top: tb_retire_trace.cpp tb_retire_trace.vlt $(BASE_DIR)/.extracted
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique --prefix Vretire_top $(VERILATOR_EXTRA) \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/core -y $(BASE_MPU)/mmu -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus -y $(BASE_MPU)/interrupt \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_top --Mdir $(WORK)/obj_retire_rand_base_$(BASE_SHA) -CFLAGS "-std=c++17 -O2 -Wall -Wextra -Werror" \
	  tb_retire_trace.vlt $(BASE_MPU)/../sukuna_top.v tb_retire_trace.cpp

retire-test-rand-base: $(WORK)/obj_retire/Vretire_top $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $(WORK)/retire_stress.bin $(WORK)/retire_2hart.bin $(WORK)/min_sc.bin
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +record=$(WORK)/retire_stress_randref.gold
	@for s in $(RAND_SEEDS); do \
	  echo "=== [retire-test-rand-base $(BASE_SHA)] seed=$$s ==="; \
	  rf="+verilator+rand+reset+2 +verilator+seed+$$s"; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rdelay=9 +wdelay=5 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rand_axi=42 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_stress.bin +rand_axi=99 +check=$(WORK)/retire_stress_randref.gold || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_2hart.bin +rdelay=1 +wdelay=1 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_2hart.bin +rand_axi=7 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/retire_2hart.bin +rand_axi=13 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rdelay=1 +wdelay=1 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rdelay=9 +wdelay=5 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rand_axi=42 +check_harts=3 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/min_sc.bin +rand_axi=99 +check_harts=3 || exit 1; \
	done

retire-directed-rand-base: $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $(WORK)/fp_gpr_lu_directed.bin $(WORK)/l1d_err_follow_directed.bin $(WORK)/ex_lu_wait_directed.bin $(DIRECTED_EXTRA:%=$(WORK)/%.bin) $(WORK)/fp_overtake_2hart.bin
	@for s in $(RAND_SEEDS); do \
	  echo "=== [retire-directed-rand-base $(BASE_SHA)] seed=$$s ==="; \
	  rf="+verilator+rand+reset+2 +verilator+seed+$$s"; \
	  for b in fp_gpr_lu_directed l1d_err_follow_directed ex_lu_wait_directed $(DIRECTED_EXTRA); do \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=0 +wdelay=0 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=1 +wdelay=1 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=7 +wdelay=3 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rdelay=0 +wdelay=20 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rand_axi=1 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rand_axi=2 +max=4000000 || exit 1; \
	    $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/$$b.bin +rand_axi=3 +max=4000000 || exit 1; \
	  done; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/fp_overtake_2hart.bin +rdelay=0 +wdelay=0 +max=8000000 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/fp_overtake_2hart.bin +rand_axi=5 +max=8000000 || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/fp_overtake_directed.bin +rdelay=0 +wdelay=0 +need_port_block || exit 1; \
	  $(WORK)/obj_retire_rand_base_$(BASE_SHA)/Vretire_top $$rf +bin=$(WORK)/fp_overtake_directed.bin +rand_axi=1 +need_port_block || exit 1; \
	done

$(WORK)/obj_top_dut_rand_base_$(BASE_SHA)/Vtop_dut__ALL.a: $(BASE_DIR)/.extracted
	verilator --cc --build -j $(JOBS) -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign unique --x-initial unique --prefix Vtop_dut $(VERILATOR_EXTRA) \
	  -I$(BASE_MPU)/include -y $(BASE_MPU)/core -y $(BASE_MPU)/mmu -y $(BASE_MPU)/cache -y $(BASE_MPU)/bus -y $(BASE_MPU)/interrupt \
	  $$(find $(BASE_LIB) -type d | sed 's/^/-y /') \
	  --top-module sukuna_top --Mdir $(WORK)/obj_top_dut_rand_base_$(BASE_SHA) \
	  $(BASE_MPU)/../sukuna_top.v

$(WORK)/lockstep_top_rand_base_$(BASE_SHA): tb_lockstep_top.cpp $(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a $(WORK)/obj_top_dut_rand_base_$(BASE_SHA)/Vtop_dut__ALL.a
	g++ -O2 -std=c++17 -I/usr/share/verilator/include -I/usr/share/verilator/include/vltstd \
	  -I$(WORK)/obj_top_gold_$(BASE_SHA) -I$(WORK)/obj_top_dut_rand_base_$(BASE_SHA) \
	  tb_lockstep_top.cpp \
	  $(WORK)/obj_top_gold_$(BASE_SHA)/Vtop_gold__ALL.a $(WORK)/obj_top_dut_rand_base_$(BASE_SHA)/Vtop_dut__ALL.a \
	  /usr/share/verilator/include/verilated.cpp /usr/share/verilator/include/verilated_threads.cpp \
	  -lpthread -o $@

lockstep-top-rand-base: $(WORK)/lockstep_top_rand_base_$(BASE_SHA) $(WORK)/audit_suite.bin $(WORK)/uncached_amo.bin $(WORK)/sc_spec_test.bin $(WORK)/lr_fault_reservation.bin
	@for s in $(RAND_SEEDS); do \
	  echo "=== [lockstep-top-rand-base $(BASE_SHA)] seed=$$s ==="; \
	  $(WORK)/lockstep_top_rand_base_$(BASE_SHA) +verilator+rand+reset+2 +verilator+seed+$$s \
	    +seeds=$(LOCKSTEP_SEEDS) +cycles=$(LOCKSTEP_CYCLES) \
	    +prog=$(WORK)/audit_suite.bin +prog=$(WORK)/uncached_amo.bin \
	    +prog=$(WORK)/sc_spec_test.bin +prog=$(WORK)/lr_fault_reservation.bin || exit 1; \
	done

mid-reset-test: $(WORK)/obj_retire/Vretire_top $(WORK)/obj_retire_rand/Vretire_top $(WORK)/retire_stress.bin $(WORK)/retire_2hart.bin $(WORK)/fp_overtake_2hart.bin
	@echo "=== [mid-reset-test] Record cold-boot golden trace ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +record=$(WORK)/retire_stress_midrst.gold
	@echo "=== [mid-reset-test 1/6] retire_stress 0-init mid_reset=5000 ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +mid_reset=5000 +check=$(WORK)/retire_stress_midrst.gold
	@echo "=== [mid-reset-test 2/6] retire_stress 0-init mid_reset=15000 (+rand_axi=42) ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_stress.bin +rand_axi=42 +mid_reset=15000 +check=$(WORK)/retire_stress_midrst.gold
	@echo "=== [mid-reset-test 3/6] retire_2hart 0-init mid_reset=6000 ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/retire_2hart.bin +rdelay=1 +wdelay=1 +mid_reset=6000 +check_harts=3
	@echo "=== [mid-reset-test 4/6] fp_overtake_2hart 0-init mid_reset=3000 ==="
	$(WORK)/obj_retire/Vretire_top +bin=$(WORK)/fp_overtake_2hart.bin +rdelay=0 +wdelay=0 +mid_reset=3000 +max=8000000
	@echo "=== [mid-reset-test 5/6] retire_stress rand-init seed=1 mid_reset=5000 ==="
	$(WORK)/obj_retire_rand/Vretire_top +verilator+rand+reset+2 +verilator+seed+1 +bin=$(WORK)/retire_stress.bin +rdelay=1 +wdelay=1 +mid_reset=5000 +check=$(WORK)/retire_stress_midrst.gold
	@echo "=== [mid-reset-test 6/6] fp_overtake_2hart rand-init seed=2 mid_reset=3000 ==="
	$(WORK)/obj_retire_rand/Vretire_top +verilator+rand+reset+2 +verilator+seed+2 +bin=$(WORK)/fp_overtake_2hart.bin +rand_axi=5 +mid_reset=3000 +max=8000000

$(WORK)/iverilog_xprop.bin: sw/iverilog_xprop.S sw/link.ld
	@mkdir -p $(WORK)
	$(GCC) -march=rv64g -mabi=lp64d -nostdlib -nostartfiles -static -Wl,--build-id=none \
	  -Wl,-Tsw/link.ld -o $(WORK)/iverilog_xprop.elf sw/iverilog_xprop.S
	$(OBJC) -O binary $(WORK)/iverilog_xprop.elf $@

$(WORK)/iverilog_xprop.hex: $(WORK)/iverilog_xprop.bin
	python3 -c 'import struct,sys; d=open(sys.argv[1],"rb").read(); d+=b"\x00"*((4-len(d)%4)%4); print("\n".join(f"{w:08x}" for (w,) in struct.iter_unpack("<I", d)))' $< > $@

$(WORK)/iverilog_xprop.vvp: tb_iverilog_xprop.v $(DUT_SRCS)
	@mkdir -p $(WORK)
	iverilog -g2012 -o $@ -I$(MPU)/include -s tb_iverilog_xprop \
	  tb_iverilog_xprop.v $(MPU)/../sukuna_top.v $$(find $(MPU) -name '*.v' | sort)

iverilog-xprop: $(WORK)/iverilog_xprop.vvp $(WORK)/iverilog_xprop.hex
	vvp $(WORK)/iverilog_xprop.vvp +hex=$(WORK)/iverilog_xprop.hex +max=15000
