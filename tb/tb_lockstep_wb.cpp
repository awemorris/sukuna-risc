/*
 * Module-level before/after lockstep verification for sukuna_stage_wb.
 * Exhaustively randomizes all control/exception/interrupt/ma_busy/force_irq
 * combinations and compares every output of Vwb_gold (baseline) vs Vwb_dut.
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Vwb_gold.h"
#include "Vwb_dut.h"
#include "verilated.h"

static uint64_t rng_s = 0xdeadbeef01234567ull;
static uint64_t xrand() {
  uint64_t x = rng_s;
  x ^= x << 13; x ^= x >> 7; x ^= x << 17;
  rng_s = x; return x;
}

static void check_eq(Vwb_gold *g, Vwb_dut *d, uint64_t cyc) {
  auto fail = [&](const char *sig, uint64_t gv, uint64_t dv) {
    fprintf(stderr, "LOCKSTEP WB MISMATCH cyc=%lu sig=%s gold=0x%lx dut=0x%lx\n",
            (unsigned long)cyc, sig, (unsigned long)gv, (unsigned long)dv);
    std::exit(1);
  };
  if (g->rf_wen_p0_o         != d->rf_wen_p0_o)         fail("rf_wen_p0_o", g->rf_wen_p0_o, d->rf_wen_p0_o);
  if (g->rf_waddr_p0_o       != d->rf_waddr_p0_o)       fail("rf_waddr_p0_o", g->rf_waddr_p0_o, d->rf_waddr_p0_o);
  if (g->rf_wdata_p0_o       != d->rf_wdata_p0_o)       fail("rf_wdata_p0_o", g->rf_wdata_p0_o, d->rf_wdata_p0_o);
  if (g->rf_wen_p1_o         != d->rf_wen_p1_o)         fail("rf_wen_p1_o", g->rf_wen_p1_o, d->rf_wen_p1_o);
  if (g->rf_waddr_p1_o       != d->rf_waddr_p1_o)       fail("rf_waddr_p1_o", g->rf_waddr_p1_o, d->rf_waddr_p1_o);
  if (g->rf_wdata_p1_o       != d->rf_wdata_p1_o)       fail("rf_wdata_p1_o", g->rf_wdata_p1_o, d->rf_wdata_p1_o);
  if (g->csr_commit_wen_o    != d->csr_commit_wen_o)    fail("csr_commit_wen_o", g->csr_commit_wen_o, d->csr_commit_wen_o);
  if (g->csr_commit_flushes_o!= d->csr_commit_flushes_o)fail("csr_commit_flushes_o", g->csr_commit_flushes_o, d->csr_commit_flushes_o);
  if (g->csr_commit_addr_o   != d->csr_commit_addr_o)   fail("csr_commit_addr_o", g->csr_commit_addr_o, d->csr_commit_addr_o);
  if (g->csr_commit_wdata_o  != d->csr_commit_wdata_o)  fail("csr_commit_wdata_o", g->csr_commit_wdata_o, d->csr_commit_wdata_o);
  if (g->retired_cnt_o       != d->retired_cnt_o)       fail("retired_cnt_o", g->retired_cnt_o, d->retired_cnt_o);
  if (g->trap_valid_o        != d->trap_valid_o)        fail("trap_valid_o", g->trap_valid_o, d->trap_valid_o);
  if (g->trap_is_irq_o       != d->trap_is_irq_o)       fail("trap_is_irq_o", g->trap_is_irq_o, d->trap_is_irq_o);
  if (g->trap_irq_deleg_o    != d->trap_irq_deleg_o)    fail("trap_irq_deleg_o", g->trap_irq_deleg_o, d->trap_irq_deleg_o);
  if (g->trap_irq_cause_o    != d->trap_irq_cause_o)    fail("trap_irq_cause_o", g->trap_irq_cause_o, d->trap_irq_cause_o);
  if (g->trap_exc_code_o     != d->trap_exc_code_o)     fail("trap_exc_code_o", g->trap_exc_code_o, d->trap_exc_code_o);
  if (g->trap_cause_o        != d->trap_cause_o)        fail("trap_cause_o", g->trap_cause_o, d->trap_cause_o);
  if (g->trap_pc_o           != d->trap_pc_o)           fail("trap_pc_o", g->trap_pc_o, d->trap_pc_o);
  if (g->trap_tval_o         != d->trap_tval_o)         fail("trap_tval_o", g->trap_tval_o, d->trap_tval_o);
  if (g->mret_valid_o        != d->mret_valid_o)        fail("mret_valid_o", g->mret_valid_o, d->mret_valid_o);
  if (g->sret_valid_o        != d->sret_valid_o)        fail("sret_valid_o", g->sret_valid_o, d->sret_valid_o);
  if (g->wfi_valid_o         != d->wfi_valid_o)         fail("wfi_valid_o", g->wfi_valid_o, d->wfi_valid_o);
  if (g->sfence_valid_o      != d->sfence_valid_o)      fail("sfence_valid_o", g->sfence_valid_o, d->sfence_valid_o);
  if (g->fence_i_valid_o     != d->fence_i_valid_o)     fail("fence_i_valid_o", g->fence_i_valid_o, d->fence_i_valid_o);
  if (g->fpr_wen_o           != d->fpr_wen_o)           fail("fpr_wen_o", g->fpr_wen_o, d->fpr_wen_o);
  if (g->fpr_waddr_o         != d->fpr_waddr_o)         fail("fpr_waddr_o", g->fpr_waddr_o, d->fpr_waddr_o);
  if (g->fpr_wdata_o         != d->fpr_wdata_o)         fail("fpr_wdata_o", g->fpr_wdata_o, d->fpr_wdata_o);
  if (g->fp_fflags_wen_o     != d->fp_fflags_wen_o)     fail("fp_fflags_wen_o", g->fp_fflags_wen_o, d->fp_fflags_wen_o);
  if (g->fp_fflags_o         != d->fp_fflags_o)         fail("fp_fflags_o", g->fp_fflags_o, d->fp_fflags_o);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t cycles = 200000;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+cycles=", 8)) cycles = strtoull(argv[i] + 8, 0, 0);
  }
  Vwb_gold *g = new Vwb_gold;
  Vwb_dut  *d = new Vwb_dut;
  g->clk_i = d->clk_i = 0; g->rst_ni = d->rst_ni = 0;
  for (int i = 0; i < 4; i++) {
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
  }
  g->rst_ni = d->rst_ni = 1;

  uint64_t cnt_irq_busy = 0, cnt_force_irq = 0, cnt_l1_and_irq = 0;
  for (uint64_t cyc = 0; cyc < cycles; cyc++) {
    uint64_t r0 = xrand(), r1 = xrand();
    uint8_t ma_busy        = (r1 >> 15) & 1;
    uint8_t l0_hold_cap    = (r0 >> 47) & 1;
    uint8_t l0_rd_hold     = (r0 >> 48) & 31;
    uint8_t l0_rd_nonhold  = (r0 >> 1) & 31;
    uint8_t l0_hold        = ma_busy ? ((r0 >> 53) & 1) : 0;
    uint8_t l0_force_irq   = (r0 >> 39) & 1;
    uint8_t l0_exc         = l0_force_irq ? 0 : ((r0 >> 6) & 1);
    uint8_t l1_exc         = (l0_force_irq || l0_exc) ? 0 : ((r1 >> 6) & 1);

    g->l0_valid_i           = d->l0_valid_i           = (r0 >> 0) & 1;
    g->l0_hold_i            = d->l0_hold_i            = l0_hold;
    g->l0_pc_i              = d->l0_pc_i              = xrand();
    g->l0_rd_i              = d->l0_rd_i              = l0_hold_cap ? l0_rd_hold : l0_rd_nonhold;
    g->l0_hold_cap_i        = d->l0_hold_cap_i        = l0_hold_cap;
    g->l0_rd_hold_i         = d->l0_rd_hold_i         = l0_rd_hold;
    g->l0_rd_nonhold_i      = d->l0_rd_nonhold_i      = l0_rd_nonhold;
    g->l0_data_i            = d->l0_data_i            = xrand();
    g->l0_exc_i             = d->l0_exc_i             = l0_exc;
    g->l0_cause_i           = d->l0_cause_i           = (r0 >> 7) & 63;
    g->l0_tval_i            = d->l0_tval_i            = xrand();
    g->l0_csr_wen_i         = d->l0_csr_wen_i         = (r0 >> 13) & 1;
    g->l0_csr_flushes_i     = d->l0_csr_flushes_i     = (r0 >> 14) & 1;
    g->l0_csr_addr_i        = d->l0_csr_addr_i        = (r0 >> 15) & 0xfff;
    g->l0_csr_wdata_i       = d->l0_csr_wdata_i       = xrand();
    g->l0_mret_i            = d->l0_mret_i            = (r0 >> 27) & 1;
    g->l0_sret_i            = d->l0_sret_i            = (r0 >> 28) & 1;
    g->l0_wfi_i             = d->l0_wfi_i             = (r0 >> 29) & 1;
    g->l0_sfence_i          = d->l0_sfence_i          = (r0 >> 30) & 1;
    g->l0_fence_i_i         = d->l0_fence_i_i         = (r0 >> 31) & 1;
    g->l0_writes_fpr_i      = d->l0_writes_fpr_i      = (r0 >> 32) & 1;
    g->l0_fp_fflags_wen_i   = d->l0_fp_fflags_wen_i   = (r0 >> 33) & 1;
    g->l0_fp_fflags_i       = d->l0_fp_fflags_i       = (r0 >> 34) & 31;
    g->l0_force_irq_i       = d->l0_force_irq_i       = l0_force_irq;
    g->l0_force_irq_cause_i = d->l0_force_irq_cause_i = (r0 >> 40) & 63;
    g->l0_force_irq_deleg_i = d->l0_force_irq_deleg_i = (r0 >> 46) & 1;

    g->l1_valid_i           = d->l1_valid_i           = (r1 >> 0) & 1;
    g->l1_pc_i              = d->l1_pc_i              = xrand();
    g->l1_rd_i              = d->l1_rd_i              = (r1 >> 1) & 31;
    g->l1_data_i            = d->l1_data_i            = xrand();
    g->l1_exc_i             = d->l1_exc_i             = l1_exc;
    g->l1_cause_i           = d->l1_cause_i           = (r1 >> 7) & 63;
    g->l1_tval_i            = d->l1_tval_i            = xrand();
    g->l1_writes_fpr_i      = d->l1_writes_fpr_i      = (r1 >> 13) & 1;
    g->slot1_older_i        = d->slot1_older_i        = (r1 >> 14) & 1;
    g->ma_busy_i            = d->ma_busy_i            = ma_busy;
    g->interrupt_pending_i  = d->interrupt_pending_i  = (r1 >> 16) & 1;
    g->interrupt_cause_i    = d->interrupt_cause_i    = (r1 >> 17) & 63;
    g->interrupt_deleg_i    = d->interrupt_deleg_i    = (r1 >> 23) & 1;

    if (g->interrupt_pending_i && g->ma_busy_i) cnt_irq_busy++;
    if (g->l0_force_irq_i) cnt_force_irq++;
    if (g->l1_valid_i && g->interrupt_pending_i) cnt_l1_and_irq++;

    g->clk_i = d->clk_i = 0; g->eval(); d->eval(); check_eq(g, d, cyc);
    g->clk_i = d->clk_i = 1; g->eval(); d->eval(); check_eq(g, d, cyc);
  }
  g->final(); d->final(); delete g; delete d;
  printf("LOCKSTEP WB PASS: cycles=%lu irq_busy=%lu force_irq=%lu l1_and_irq=%lu\n",
         (unsigned long)cycles, (unsigned long)cnt_irq_busy,
         (unsigned long)cnt_force_irq, (unsigned long)cnt_l1_and_irq);
  return 0;
}
