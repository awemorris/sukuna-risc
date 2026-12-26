/*
 * Module-level before/after lockstep verification for sukuna_csr_unit.
 * Compares baseline (5bcc0e2e) Vcsr_gold against Vcsr_dut on BOTH clock phases
 * for all CSR outputs, and checks satp_itlb_ma_o and satp_dtlb_ma_o against
 * gold satp_o[63:44] on every cycle.
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Vcsr_gold.h"
#include "Vcsr_dut.h"
#include "verilated.h"

static uint64_t rng_s = 0x13579bdf2468ace0ull;
static uint64_t xrand() {
  uint64_t x = rng_s;
  x ^= x << 13; x ^= x >> 7; x ^= x << 17;
  rng_s = x; return x;
}

static void check_csr_eq(Vcsr_gold *g, Vcsr_dut *d, uint64_t cyc, int phase) {
  auto fail = [&](const char *sig, uint64_t gv, uint64_t dv) {
    fprintf(stderr, "LOCKSTEP CSR MISMATCH cyc=%lu phase=%d sig=%s gold=0x%lx dut=0x%lx\n",
            (unsigned long)cyc, phase, sig, (unsigned long)gv, (unsigned long)dv);
    std::exit(1);
  };
  if (g->csr_rdata_o         != d->csr_rdata_o)         fail("csr_rdata_o", g->csr_rdata_o, d->csr_rdata_o);
  if (g->csr_illegal_o       != d->csr_illegal_o)       fail("csr_illegal_o", g->csr_illegal_o, d->csr_illegal_o);
  if (g->trap_flush_o        != d->trap_flush_o)        fail("trap_flush_o", g->trap_flush_o, d->trap_flush_o);
  if (g->trap_target_pc_o    != d->trap_target_pc_o)    fail("trap_target_pc_o", g->trap_target_pc_o, d->trap_target_pc_o);
  if (g->satp_o              != d->satp_o)              fail("satp_o", g->satp_o, d->satp_o);
  uint32_t exp_ma = (uint32_t)((g->satp_o >> 44) & 0xfffffull);
  if (exp_ma                 != d->satp_itlb_ma_o)      fail("satp_itlb_ma_o", exp_ma, d->satp_itlb_ma_o);
  if (exp_ma                 != d->satp_dtlb_ma_o)      fail("satp_dtlb_ma_o", exp_ma, d->satp_dtlb_ma_o);
  if (g->priv_mode_o         != d->priv_mode_o)         fail("priv_mode_o", g->priv_mode_o, d->priv_mode_o);
  if (g->mstatus_mprv_o      != d->mstatus_mprv_o)      fail("mstatus_mprv_o", g->mstatus_mprv_o, d->mstatus_mprv_o);
  if (g->mstatus_mpp_o       != d->mstatus_mpp_o)       fail("mstatus_mpp_o", g->mstatus_mpp_o, d->mstatus_mpp_o);
  if (g->mstatus_sum_o       != d->mstatus_sum_o)       fail("mstatus_sum_o", g->mstatus_sum_o, d->mstatus_sum_o);
  if (g->mstatus_mxr_o       != d->mstatus_mxr_o)       fail("mstatus_mxr_o", g->mstatus_mxr_o, d->mstatus_mxr_o);
  if (g->mstatus_fs_o        != d->mstatus_fs_o)        fail("mstatus_fs_o", g->mstatus_fs_o, d->mstatus_fs_o);
  if (g->mstatus_tvm_o       != d->mstatus_tvm_o)       fail("mstatus_tvm_o", g->mstatus_tvm_o, d->mstatus_tvm_o);
  if (g->mstatus_tsr_o       != d->mstatus_tsr_o)       fail("mstatus_tsr_o", g->mstatus_tsr_o, d->mstatus_tsr_o);
  if (g->mip_seip_sw_o       != d->mip_seip_sw_o)       fail("mip_seip_sw_o", g->mip_seip_sw_o, d->mip_seip_sw_o);
  if (g->fcsr_frm_o          != d->fcsr_frm_o)          fail("fcsr_frm_o", g->fcsr_frm_o, d->fcsr_frm_o);
  if (g->menvcfg_cbie_o      != d->menvcfg_cbie_o)      fail("menvcfg_cbie_o", g->menvcfg_cbie_o, d->menvcfg_cbie_o);
  if (g->menvcfg_cbcfe_o     != d->menvcfg_cbcfe_o)     fail("menvcfg_cbcfe_o", g->menvcfg_cbcfe_o, d->menvcfg_cbcfe_o);
  if (g->senvcfg_cbie_o      != d->senvcfg_cbie_o)      fail("senvcfg_cbie_o", g->senvcfg_cbie_o, d->senvcfg_cbie_o);
  if (g->senvcfg_cbcfe_o     != d->senvcfg_cbcfe_o)     fail("senvcfg_cbcfe_o", g->senvcfg_cbcfe_o, d->senvcfg_cbcfe_o);
  if (g->sfence_flush_o      != d->sfence_flush_o)      fail("sfence_flush_o", g->sfence_flush_o, d->sfence_flush_o);
  if (g->wfi_sleep_o         != d->wfi_sleep_o)         fail("wfi_sleep_o", g->wfi_sleep_o, d->wfi_sleep_o);
  if (g->interrupt_pending_o != d->interrupt_pending_o) fail("interrupt_pending_o", g->interrupt_pending_o, d->interrupt_pending_o);
  if (g->interrupt_cause_o   != d->interrupt_cause_o)   fail("interrupt_cause_o", g->interrupt_cause_o, d->interrupt_cause_o);
  if (g->interrupt_deleg_o   != d->interrupt_deleg_o)   fail("interrupt_deleg_o", g->interrupt_deleg_o, d->interrupt_deleg_o);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t cycles = 150000;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+cycles=", 8)) cycles = strtoull(argv[i] + 8, 0, 0);
  }
  Vcsr_gold *g = new Vcsr_gold;
  Vcsr_dut  *d = new Vcsr_dut;

  auto zero_inputs = [&]() {
    g->csr_req_valid_i = d->csr_req_valid_i = 0;
    g->csr_raddr_i = d->csr_raddr_i = 0;
    g->csr_rwen_i = d->csr_rwen_i = 0;
    g->csr_commit_wen_i = d->csr_commit_wen_i = 0;
    g->csr_commit_flushes_i = d->csr_commit_flushes_i = 0;
    g->csr_commit_addr_i = d->csr_commit_addr_i = 0;
    g->csr_commit_wdata_i = d->csr_commit_wdata_i = 0;
    g->mtime_i = d->mtime_i = 0;
    g->retired_cnt_i = d->retired_cnt_i = 0;
    g->fpr_wen_i = d->fpr_wen_i = 0;
    g->fp_fflags_wen_i = d->fp_fflags_wen_i = 0;
    g->fp_fflags_i = d->fp_fflags_i = 0;
    g->meip_i = d->meip_i = 0; g->seip_i = d->seip_i = 0;
    g->mtip_i = d->mtip_i = 0; g->msip_i = d->msip_i = 0;
    g->exception_valid_i = d->exception_valid_i = 0;
    g->exception_is_irq_i = d->exception_is_irq_i = 0;
    g->exception_irq_deleg_i = d->exception_irq_deleg_i = 0;
    g->exception_irq_cause_i = d->exception_irq_cause_i = 0;
    g->exception_exc_code_i = d->exception_exc_code_i = 0;
    g->exception_cause_i = d->exception_cause_i = 0;
    g->exception_pc_i = d->exception_pc_i = 0x80000000ull;
    g->flush_next_pc_i = d->flush_next_pc_i = 0x80000004ull;
    g->exception_tval_i = d->exception_tval_i = 0;
    g->mret_valid_i = d->mret_valid_i = 0;
    g->sret_valid_i = d->sret_valid_i = 0;
    g->wfi_valid_i = d->wfi_valid_i = 0;
    g->sfence_valid_i = d->sfence_valid_i = 0;
    g->fence_i_valid_i = d->fence_i_valid_i = 0;
  };

  zero_inputs();
  g->clk_i = d->clk_i = 0; g->rst_ni = d->rst_ni = 0;
  for (int i = 0; i < 4; i++) {
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
  }
  g->rst_ni = d->rst_ni = 1;

  const uint16_t csr_pool[8] = {0x180, 0x180, 0x180, 0x180, 0x300, 0x100, 0x305, 0x340};
  const uint8_t  mode_pool[6] = {0, 8, 8, 9, 1, 15};

  uint64_t cnt_b2b_satp = 0, cnt_illegal_mode = 0, cnt_sfence_satp = 0;
  uint64_t cnt_trap_mret_sret_satp = 0, cnt_flush_overlap = 0, cnt_mid_reset = 0;
  bool prev_satp_wr = false;
  bool prev_trap_or_ret = false;

  for (uint64_t cyc = 0; cyc < cycles; cyc++) {
    uint64_t r0 = xrand(), r1 = xrand();
    uint8_t rst_n = ((r0 & 0xfffu) == 0) ? 0 : 1;
    if (!rst_n) cnt_mid_reset++;

    uint16_t caddr = csr_pool[(r0 >> 12) & 7];
    uint8_t  cwen  = ((r0 >> 15) & 3) != 0 ? 1 : 0;
    uint8_t  mode  = mode_pool[(r0 >> 17) % 6];
    uint16_t asid  = (uint16_t)((r0 >> 20) & 0xffffu);
    uint64_t wdata = ((uint64_t)mode << 60) | ((uint64_t)asid << 44) | (r1 & 0x00000fffffffffffull);

    uint8_t exc_v   = ((r0 >> 36) & 15) == 0 ? 1 : 0;
    uint8_t mret_v  = (!exc_v && ((r0 >> 40) & 15) == 0) ? 1 : 0;
    uint8_t sret_v  = (!exc_v && !mret_v && ((r0 >> 44) & 15) == 0) ? 1 : 0;
    uint8_t sfence  = ((r0 >> 48) & 15) == 0 ? 1 : 0;
    uint8_t fence_i = ((r0 >> 52) & 31) == 0 ? 1 : 0;
    uint8_t cflush  = (caddr == 0x180 || caddr == 0x300 || caddr == 0x100) ? 1 : 0;
    uint64_t pc     = 0x80000000ull + ((r1 & 0xfffu) << 2);

    bool satp_wr_now = rst_n && cwen && (caddr == 0x180);
    if (satp_wr_now && prev_satp_wr) cnt_b2b_satp++;
    if (satp_wr_now && !exc_v && mode != 0 && mode != 8) cnt_illegal_mode++;
    if (satp_wr_now && sfence) cnt_sfence_satp++;
    if (satp_wr_now && prev_trap_or_ret) cnt_trap_mret_sret_satp++;
    if (satp_wr_now && (exc_v || mret_v || sret_v || sfence || fence_i)) cnt_flush_overlap++;

    g->rst_ni = d->rst_ni = rst_n;
    g->csr_req_valid_i = d->csr_req_valid_i = 1;
    g->csr_raddr_i = d->csr_raddr_i = caddr;
    g->csr_rwen_i = d->csr_rwen_i = cwen;
    g->csr_commit_wen_i = d->csr_commit_wen_i = cwen;
    g->csr_commit_flushes_i = d->csr_commit_flushes_i = cflush;
    g->csr_commit_addr_i = d->csr_commit_addr_i = caddr;
    g->csr_commit_wdata_i = d->csr_commit_wdata_i = wdata;
    g->mtime_i = d->mtime_i = cyc;
    g->retired_cnt_i = d->retired_cnt_i = (r1 >> 12) & 3;
    g->meip_i = d->meip_i = (r1 >> 14) & 1;
    g->seip_i = d->seip_i = (r1 >> 15) & 1;
    g->mtip_i = d->mtip_i = (r1 >> 16) & 1;
    g->msip_i = d->msip_i = (r1 >> 17) & 1;
    g->exception_valid_i = d->exception_valid_i = exc_v;
    g->exception_is_irq_i = d->exception_is_irq_i = (r1 >> 18) & 1;
    g->exception_irq_deleg_i = d->exception_irq_deleg_i = (r1 >> 19) & 1;
    g->exception_irq_cause_i = d->exception_irq_cause_i = (r1 >> 20) & 15;
    g->exception_exc_code_i = d->exception_exc_code_i = (r1 >> 24) & 15;
    g->exception_cause_i = d->exception_cause_i = (r1 >> 28) & 63;
    g->exception_pc_i = d->exception_pc_i = pc;
    g->flush_next_pc_i = d->flush_next_pc_i = pc + 4;
    g->exception_tval_i = d->exception_tval_i = pc;
    g->mret_valid_i = d->mret_valid_i = mret_v;
    g->sret_valid_i = d->sret_valid_i = sret_v;
    g->sfence_valid_i = d->sfence_valid_i = sfence;
    g->fence_i_valid_i = d->fence_i_valid_i = fence_i;

    g->clk_i = d->clk_i = 0; g->eval(); d->eval(); check_csr_eq(g, d, cyc, 0);
    g->clk_i = d->clk_i = 1; g->eval(); d->eval(); check_csr_eq(g, d, cyc, 1);

    prev_satp_wr = satp_wr_now && !exc_v;
    prev_trap_or_ret = rst_n && (exc_v || mret_v || sret_v);
  }

  g->final(); d->final(); delete g; delete d;
  printf("LOCKSTEP CSR PASS: cycles=%lu\n", (unsigned long)cycles);
  printf("  SCEN b2b_satp_writes     = %lu\n", (unsigned long)cnt_b2b_satp);
  printf("  SCEN illegal_mode_writes = %lu\n", (unsigned long)cnt_illegal_mode);
  printf("  SCEN sfence_satp_overlap = %lu\n", (unsigned long)cnt_sfence_satp);
  printf("  SCEN trap_ret_then_satp  = %lu\n", (unsigned long)cnt_trap_mret_sret_satp);
  printf("  SCEN flush_satp_overlap  = %lu\n", (unsigned long)cnt_flush_overlap);
  printf("  SCEN mid_reset           = %lu\n", (unsigned long)cnt_mid_reset);
  return 0;
}
