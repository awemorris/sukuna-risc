/*
 * Cycle-independent retire-stream comparator & live pipeline invariant monitor
 * for Sukuna-RISC (sukuna_top). Zero RTL edits required (uses tb_retire_trace.vlt).
 *
 * Modes:
 *   +bin=<file>                Binary loaded at 0x8000_0000
 *   +max=<cycles>              Cycle limit (default 4000000)
 *   +rdelay=<n>                Fixed AXI read latency (default 3)
 *   +wdelay=<n>                Fixed AXI write B latency (default 2)
 *   +rand_axi=<seed>           Randomize AXI AR/R/AW/W/B latencies (overrides fixed)
 *   +record=<path>             Write ordered retire stream (pc/rd/val/fpr/store/trap)
 *   +check=<path>              Compare ordered retire stream against golden (cycle-independent)
 *   +check_harts=<mask>        Bitmask of harts to record/compare (default 1 = hart 0)
 *
 * Live assertions checked every cycle for all harts:
 *   A1. No sbuf overflow: sbuf_count_q <= 4 and !(sbuf_push && sbuf_full)
 *   A2. S1 exit exclusivity: s1_valid_q && s1_clear_now => exact 1 of {exc, launch_s2, cbo, sc}
 *   A3. No younger Lane-0 commit when older Lane-1 traps: !(l0_can_commit && older_is_l1 && l1_exc_i)
 *   A4. No forbidden guard MMIO store (0x1000_0300) ever reaches AXI AW
 *   A5. MA conservation at test completion: accepted_ma == resp_ma (when idle)
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vretire_top.h"
#include "Vretire_top___024root.h"
#include "Vretire_top_sukuna_stage_ex.h"
#include "verilated.h"

namespace {

constexpr uint64_t RAM_BASE   = 0x80000000ULL;
constexpr uint64_t RAM_SIZE   = 15ULL << 20;
constexpr uint64_t FAULT_BASE = 0x80F00000ULL;
constexpr uint64_t FAULT_END  = 0x81000000ULL;

enum EventKind : uint8_t {
  EV_INST  = 1,
  EV_STORE = 2,
  EV_TRAP  = 3
};

struct RetireEvent {
  uint8_t  kind;
  uint8_t  hart;
  uint8_t  rd;
  uint8_t  is_fpr;
  uint8_t  fflags;
  uint8_t  strb;
  uint8_t  is_irq;
  uint8_t  suppressed;
  uint64_t pc;
  uint64_t val;
  uint64_t addr;

  bool same_core(const RetireEvent &o) const {
    return kind == o.kind && hart == o.hart && rd == o.rd && is_fpr == o.is_fpr &&
           fflags == o.fflags && strb == o.strb && is_irq == o.is_irq &&
           pc == o.pc && val == o.val && addr == o.addr;
  }

  bool operator==(const RetireEvent &o) const {
    return same_core(o) && suppressed == o.suppressed;
  }
};

uint64_t g_rng = 1;
uint64_t xrand() {
  uint64_t x = g_rng;
  x ^= x << 13;
  x ^= x >> 7;
  x ^= x << 17;
  g_rng = x;
  return x;
}

struct HartObs {
  uint64_t ma_accepted = 0;
  uint64_t ma_resp     = 0;
  uint64_t ma_killed   = 0;
  uint64_t retired     = 0;
  uint64_t stores      = 0;
  uint64_t traps       = 0;
};

} // namespace

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  std::string bin, record_path, check_path;
  uint64_t maxc = 4000000;
  int rdelay = 3, wdelay = 2;
  bool rand_axi = false;
  uint64_t rand_seed = 1;
  uint32_t check_harts = 1;

  for (int i = 1; i < argc; i++) {
    if (!std::strncmp(argv[i], "+bin=", 5)) bin = argv[i] + 5;
    else if (!std::strncmp(argv[i], "+max=", 5)) maxc = std::strtoull(argv[i] + 5, nullptr, 0);
    else if (!std::strncmp(argv[i], "+rdelay=", 8)) rdelay = std::atoi(argv[i] + 8);
    else if (!std::strncmp(argv[i], "+wdelay=", 8)) wdelay = std::atoi(argv[i] + 8);
    else if (!std::strncmp(argv[i], "+rand_axi=", 10)) {
      rand_axi = true;
      rand_seed = std::strtoull(argv[i] + 10, nullptr, 0);
      if (rand_seed == 0) rand_seed = 1;
    } else if (!std::strncmp(argv[i], "+record=", 8)) record_path = argv[i] + 8;
    else if (!std::strncmp(argv[i], "+check=", 7)) check_path = argv[i] + 7;
    else if (!std::strncmp(argv[i], "+check_harts=", 13)) check_harts = static_cast<uint32_t>(std::strtoul(argv[i] + 13, nullptr, 0));
  }
  g_rng = rand_seed;

  std::vector<uint8_t> ram(RAM_SIZE, 0);
  FILE *f = std::fopen(bin.c_str(), "rb");
  if (!f) {
    std::fprintf(stderr, "ERROR: cannot open %s\n", bin.c_str());
    return 2;
  }
  size_t n = std::fread(ram.data(), 1, RAM_SIZE, f);
  std::fclose(f);
  (void)n;

  auto rd8 = [&](uint64_t a) -> uint8_t {
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE) return ram[a - RAM_BASE];
    return 0;
  };

  Vretire_top *u = new Vretire_top;
  Vretire_top___024root *r = u->rootp;

  bool arready = true, rvalid = false, rlast = false;
  bool awready = true, wready = false, bvalid = false;
  int rresp = 0, bresp = 0;
  uint64_t rbeat[2] = {0, 0};
  int rstate = 0, rcnt = 0, rlen = 0, rsize = 0, rbeatno = 0;
  uint64_t raddr = 0;
  int wstate = 0, wsize = 0, wbeatno = 0, wwait = 0;
  uint64_t waddr = 0;
  bool done = false;
  uint64_t exit_code = 0;
  uint64_t cycles = 0;
  uint64_t assert_fails = 0;

  HartObs obs[2];
  std::vector<RetireEvent> trace;
  trace.reserve(65536);

  u->clk_i = 0; u->rst_ni = 0; u->enable_i = 1; u->ext_irq_i = 0;
  u->m_axi_arready = 0; u->m_axi_rvalid = 0; u->m_axi_awready = 0; u->m_axi_wready = 0; u->m_axi_bvalid = 0;
  for (int i = 0; i < 8; i++) {
    u->clk_i = 1; u->eval();
    u->clk_i = 0; u->eval();
  }
  u->rst_ni = 1;

  uint64_t l1d_err_kill_cnt[2] = {0, 0};
  uint64_t l1d_err_kill_younger_cnt[2] = {0, 0};
  uint64_t l1d_err_kill_req_cnt[2] = {0, 0};

  auto observe_hart = [&](int h) {
    /* Extract WB signals */
    bool l0_c, l1_c, rf_w0, rf_w1, l1_wfpr, fpr_w, ffl_w, tr_v, tr_irq, old_l1, l1_exc;
    uint8_t rd0, rd1, l1_rd, frd, ffl, tr_cause, ret_cnt;
    uint64_t pc0, pc1, wd0, wd1, l1_data, fwd, tr_pc, tr_tval;

    /* Extract AGU & L1D signals */
    bool agu_accept, s1_v, s1_clr, s1_exc, s1_s2, s1_cbo, s1_sc;
    uint8_t killed_cnt;
    bool agu_resp, unc_v, unc_rdy, unc_wr;
    uint64_t unc_addr, unc_wdata;
    uint8_t unc_wstrb;
    bool sb_push, sb_full;
    uint8_t sb_cnt, req_be, agu_inflight;
    uint64_t req_pa_w, req_wd;

    if (h == 0) {
      l0_c     = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l0_can_commit;
      l1_c     = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l1_can_commit;
      pc0      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l0_pc_i;
      pc1      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l1_pc_i;
      rf_w0    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wen_p0_o;
      rd0      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__rf_waddr_p0_o;
      wd0      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wdata_p0_o;
      rf_w1    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wen_p1_o;
      rd1      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__rf_waddr_p1_o;
      wd1      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wdata_p1_o;
      fpr_w    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__fpr_wen_o;
      frd      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__fpr_waddr_o;
      fwd      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__fpr_wdata_o;
      ffl_w    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__fp_fflags_wen_o;
      ffl      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__fp_fflags_o;
      ret_cnt  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__retired_cnt_o;
      tr_v     = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__trap_valid_o;
      tr_irq   = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__trap_is_irq_o;
      tr_cause = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__trap_cause_o;
      tr_pc    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__trap_pc_o;
      tr_tval  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__trap_tval_o;
      old_l1   = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__older_is_l1;
      l1_exc   = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l1_exc_i;
      l1_rd    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l1_rd_i;
      l1_data  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l1_data_i;
      l1_wfpr  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__l1_writes_fpr_i;

      auto *ex = r->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_stage_ex;
      agu_accept = ex->u_agu_eu__DOT__ex_accept_now;
      s1_v       = ex->u_agu_eu__DOT__s1_valid_q;
      s1_clr     = ex->u_agu_eu__DOT__s1_clear_now;
      s1_exc     = ex->u_agu_eu__DOT__s1_has_exc;
      s1_s2      = ex->u_agu_eu__DOT__s1_launch_s2;
      s1_cbo     = 0;
      s1_sc      = 0;
      killed_cnt = ex->u_agu_eu__DOT__killed_younger_cnt;
      agu_resp  = ex->u_agu_eu__DOT__resp_valid_o;
      if (ex->u_agu_eu__DOT__s2b_l1d_err_kill) {
        l1d_err_kill_cnt[h]++;
        if (ex->u_agu_eu__DOT__s0_valid_q || ex->u_agu_eu__DOT__s1_valid_q || ex->u_agu_eu__DOT__s2a_valid_q)
          l1d_err_kill_younger_cnt[h]++;
        if (ex->u_agu_eu__DOT__l1d_req_valid_o)
          l1d_err_kill_req_cnt[h]++;
      }
      if ((ex->u_agu_eu__DOT__s2b_l1d_err_kill ? 1 : 0) !=
          ((ex->u_agu_eu__DOT__l1d_resp_valid_i && ex->u_agu_eu__DOT__l1d_resp_err_i) ? 1 : 0)) {
        std::fprintf(stderr, "ASSERT FAIL [L1D err kill eq] h=%d cyc=%llu\n", h, (unsigned long long)cycles);
        assert_fails++;
      }
      {
        uint8_t st = ex->u_agu_eu__DOT__agu_state_q;
        uint8_t sc_amo = (st == 1 || st == 2 || st == 3) ? 1 : 0;
        agu_inflight = (ex->u_agu_eu__DOT__s0_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s1_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2a_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2b_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2a_exc_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__buf_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__cbo_active_q ? 1 : 0) +
                       sc_amo;
      }
      unc_v     = ex->u_agu_eu__DOT__uncached_req_valid_o;
      unc_rdy   = ex->u_agu_eu__DOT__uncached_req_ready_i;
      unc_wr    = ex->u_agu_eu__DOT__uncached_req_write_o;
      unc_addr  = static_cast<uint64_t>(ex->u_agu_eu__DOT__uncached_req_paddr_w_o) << 2;
      unc_wdata = ex->u_agu_eu__DOT__uncached_req_wdata_o;
      unc_wstrb = ex->u_agu_eu__DOT__uncached_req_byte_en_o;

      sb_push  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__0__KET____DOT__u_l1d__DOT__sbuf_push;
      sb_full  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__0__KET____DOT__u_l1d__DOT__sbuf_full;
      sb_cnt   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__0__KET____DOT__u_l1d__DOT__sbuf_count_q;
      req_pa_w = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__0__KET____DOT__u_l1d__DOT__req_paddr_w_q;
      req_wd   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__0__KET____DOT__u_l1d__DOT__req_wdata_q;
      req_be   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__0__KET____DOT__u_l1d__DOT__req_byte_en_q;
    } else {
      l0_c     = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l0_can_commit;
      l1_c     = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l1_can_commit;
      pc0      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l0_pc_i;
      pc1      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l1_pc_i;
      rf_w0    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wen_p0_o;
      rd0      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__rf_waddr_p0_o;
      wd0      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wdata_p0_o;
      rf_w1    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wen_p1_o;
      rd1      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__rf_waddr_p1_o;
      wd1      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__rf_wdata_p1_o;
      fpr_w    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__fpr_wen_o;
      frd      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__fpr_waddr_o;
      fwd      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__fpr_wdata_o;
      ffl_w    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__fp_fflags_wen_o;
      ffl      = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__fp_fflags_o;
      ret_cnt  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__retired_cnt_o;
      tr_v     = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__trap_valid_o;
      tr_irq   = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__trap_is_irq_o;
      tr_cause = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__trap_cause_o;
      tr_pc    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__trap_pc_o;
      tr_tval  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__trap_tval_o;
      old_l1   = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__older_is_l1;
      l1_exc   = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l1_exc_i;
      l1_rd    = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l1_rd_i;
      l1_data  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l1_data_i;
      l1_wfpr  = r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_wb__DOT__l1_writes_fpr_i;

      auto *ex = r->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_stage_ex;
      agu_accept = ex->u_agu_eu__DOT__ex_accept_now;
      s1_v       = ex->u_agu_eu__DOT__s1_valid_q;
      s1_clr     = ex->u_agu_eu__DOT__s1_clear_now;
      s1_exc     = ex->u_agu_eu__DOT__s1_has_exc;
      s1_s2      = ex->u_agu_eu__DOT__s1_launch_s2;
      s1_cbo     = 0;
      s1_sc      = 0;
      killed_cnt = ex->u_agu_eu__DOT__killed_younger_cnt;
      agu_resp  = ex->u_agu_eu__DOT__resp_valid_o;
      if (ex->u_agu_eu__DOT__s2b_l1d_err_kill) {
        l1d_err_kill_cnt[h]++;
        if (ex->u_agu_eu__DOT__s0_valid_q || ex->u_agu_eu__DOT__s1_valid_q || ex->u_agu_eu__DOT__s2a_valid_q)
          l1d_err_kill_younger_cnt[h]++;
        if (ex->u_agu_eu__DOT__l1d_req_valid_o)
          l1d_err_kill_req_cnt[h]++;
      }
      if ((ex->u_agu_eu__DOT__s2b_l1d_err_kill ? 1 : 0) !=
          ((ex->u_agu_eu__DOT__l1d_resp_valid_i && ex->u_agu_eu__DOT__l1d_resp_err_i) ? 1 : 0)) {
        std::fprintf(stderr, "ASSERT FAIL [L1D err kill eq] h=%d cyc=%llu\n", h, (unsigned long long)cycles);
        assert_fails++;
      }
      {
        uint8_t st = ex->u_agu_eu__DOT__agu_state_q;
        uint8_t sc_amo = (st == 1 || st == 2 || st == 3) ? 1 : 0;
        agu_inflight = (ex->u_agu_eu__DOT__s0_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s1_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2a_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2b_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2a_exc_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__buf_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__cbo_active_q ? 1 : 0) +
                       sc_amo;
      }
      unc_v     = ex->u_agu_eu__DOT__uncached_req_valid_o;
      unc_rdy   = ex->u_agu_eu__DOT__uncached_req_ready_i;
      unc_wr    = ex->u_agu_eu__DOT__uncached_req_write_o;
      unc_addr  = static_cast<uint64_t>(ex->u_agu_eu__DOT__uncached_req_paddr_w_o) << 2;
      unc_wdata = ex->u_agu_eu__DOT__uncached_req_wdata_o;
      unc_wstrb = ex->u_agu_eu__DOT__uncached_req_byte_en_o;

      sb_push  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__1__KET____DOT__u_l1d__DOT__sbuf_push;
      sb_full  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__1__KET____DOT__u_l1d__DOT__sbuf_full;
      sb_cnt   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__1__KET____DOT__u_l1d__DOT__sbuf_count_q;
      req_pa_w = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__1__KET____DOT__u_l1d__DOT__req_paddr_w_q;
      req_wd   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__1__KET____DOT__u_l1d__DOT__req_wdata_q;
      req_be   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__gen_l1_caches__BRA__1__KET____DOT__u_l1d__DOT__req_byte_en_q;
    }

    /* Live assertions */
    if (sb_cnt > 4 || (sb_push && sb_full)) {
      std::fprintf(stderr, "ASSERT FAIL [A1 sbuf overflow] h=%d cyc=%llu cnt=%u push=%d full=%d\n",
                   h, (unsigned long long)cycles, sb_cnt, sb_push, sb_full);
      assert_fails++;
    }
    if (s1_v && s1_clr) {
      int targets = (s1_exc ? 1 : 0) + (s1_s2 ? 1 : 0) + (s1_cbo ? 1 : 0) + ((!s1_exc && s1_sc) ? 1 : 0);
      if (targets != 1) {
        std::fprintf(stderr, "ASSERT FAIL [A2 S1 exit] h=%d cyc=%llu targets=%d (exc=%d s2=%d cbo=%d sc=%d)\n",
                     h, (unsigned long long)cycles, targets, s1_exc, s1_s2, s1_cbo, s1_sc);
        assert_fails++;
      }
    }
    if (l0_c && old_l1 && l1_exc) {
      std::fprintf(stderr, "ASSERT FAIL [A3 commit on older trap] h=%d cyc=%llu pc0=0x%llx\n",
                   h, (unsigned long long)cycles, (unsigned long long)pc0);
      assert_fails++;
    }
    if (ret_cnt != (uint8_t)((l0_c ? 1 : 0) + (l1_c ? 1 : 0))) {
      std::fprintf(stderr, "ASSERT FAIL [A6 retired_cnt] h=%d cyc=%llu cnt=%u l0=%d l1=%d\n",
                   h, (unsigned long long)cycles, ret_cnt, l0_c, l1_c);
      assert_fails++;
    }

    if (l1_c && !l1_wfpr && l1_rd != 0 && !rf_w1) {
      /* A7: Suppressed lane-1 GPR write is only valid when a younger lane-0 write targets the same rd */
      if (!(l0_c && old_l1 && rf_w0 && (rd0 == l1_rd))) {
        std::fprintf(stderr, "ASSERT FAIL [A7 suppressed lane-1 write] h=%d cyc=%llu l1_rd=%u l0_c=%d old_l1=%d rf_w0=%d rd0=%u\n",
                     h, (unsigned long long)cycles, l1_rd, l0_c, old_l1, rf_w0, rd0);
        assert_fails++;
      }
    }

    /* A5: Per-cycle exact MA conservation */
    {
      int64_t diff = static_cast<int64_t>(obs[h].ma_accepted) -
                     static_cast<int64_t>(obs[h].ma_resp) -
                     static_cast<int64_t>(obs[h].ma_killed);
      if (diff != static_cast<int64_t>(agu_inflight)) {
        std::fprintf(stderr, "ASSERT FAIL [A5 MA conservation] h=%d cyc=%llu accepted=%llu resp=%llu killed=%llu diff=%lld inflight=%u\n",
                     h, (unsigned long long)cycles,
                     (unsigned long long)obs[h].ma_accepted,
                     (unsigned long long)obs[h].ma_resp,
                     (unsigned long long)obs[h].ma_killed,
                     (long long)diff, (unsigned)agu_inflight);
        assert_fails++;
      }
    }

    if (agu_accept) obs[h].ma_accepted++;
    if (agu_resp)   obs[h].ma_resp++;
    obs[h].ma_killed += killed_cnt;
    obs[h].retired += ret_cnt;

    if (((check_harts >> h) & 1U) == 0U)
      return;

    /* Record retire events in architectural order */
    auto emit_l0 = [&]() {
      if (!l0_c) return;
      RetireEvent ev{};
      ev.kind   = EV_INST;
      ev.hart   = static_cast<uint8_t>(h);
      ev.pc     = pc0;
      ev.fflags = ffl_w ? ffl : 0;
      if (rf_w0) {
        ev.rd  = rd0;
        ev.val = wd0;
      } else if (fpr_w && !(l1_c && !rf_w1)) {
        ev.rd     = frd;
        ev.is_fpr = 1;
        ev.val    = fwd;
      }
      trace.push_back(ev);
    };
    auto emit_l1 = [&]() {
      if (!l1_c) return;
      RetireEvent ev{};
      ev.kind = EV_INST;
      ev.hart = static_cast<uint8_t>(h);
      ev.pc   = pc1;
      if (rf_w1) {
        ev.rd  = rd1;
        ev.val = wd1;
      } else if (!l1_wfpr && l1_rd != 0) {
        ev.rd         = l1_rd;
        ev.val        = l1_data;
        ev.suppressed = 1;
      } else if (fpr_w) {
        ev.rd     = frd;
        ev.is_fpr = 1;
        ev.val    = fwd;
      }
      trace.push_back(ev);
    };
    if (old_l1) { emit_l1(); emit_l0(); }
    else        { emit_l0(); emit_l1(); }

    if (sb_push) {
      RetireEvent ev{};
      ev.kind = EV_STORE;
      ev.hart = static_cast<uint8_t>(h);
      ev.addr = (req_pa_w << 2) & ~7ULL;
      ev.val  = req_wd;
      ev.strb = req_be;
      trace.push_back(ev);
      obs[h].stores++;
    }
    if (unc_v && unc_rdy && unc_wr) {
      RetireEvent ev{};
      ev.kind = EV_STORE;
      ev.hart = static_cast<uint8_t>(h);
      ev.addr = unc_addr;
      ev.val  = unc_wdata;
      ev.strb = unc_wstrb;
      trace.push_back(ev);
      obs[h].stores++;
    }
    if (tr_v) {
      RetireEvent ev{};
      ev.kind   = EV_TRAP;
      ev.hart   = static_cast<uint8_t>(h);
      ev.is_irq = tr_irq ? 1 : 0;
      ev.rd     = tr_cause;
      ev.pc     = tr_pc;
      ev.addr   = tr_tval;
      trace.push_back(ev);
      obs[h].traps++;
    }
  };

  while (!done && cycles < maxc) {
    bool ar_hs = u->m_axi_arvalid && arready;
    bool r_hs  = rvalid && u->m_axi_rready;
    bool aw_hs = u->m_axi_awvalid && awready;
    bool w_hs  = u->m_axi_wvalid && wready;
    bool b_hs  = bvalid && u->m_axi_bready;

    bool n_arready = arready, n_rvalid = rvalid, n_rlast = rlast;
    int n_rresp = rresp;
    uint64_t n_rbeat[2] = {rbeat[0], rbeat[1]};

    /* A4: forbidden uncached guard MMIO must never be written */
    if (aw_hs && (u->m_axi_awaddr & ~0xffULL) == 0x10000300ULL) {
      std::fprintf(stderr, "ASSERT FAIL [A4 forbidden uncached guard write] cyc=%llu addr=0x%llx\n",
                   (unsigned long long)cycles, (unsigned long long)u->m_axi_awaddr);
      assert_fails++;
    }

    if (ar_hs) {
      raddr = u->m_axi_araddr; rlen = u->m_axi_arlen; rsize = u->m_axi_arsize;
      rcnt = rand_axi ? static_cast<int>(xrand() % 11ULL) : rdelay;
      rbeatno = 0; rstate = 1; n_arready = false;
    }
    if (r_hs) { n_rvalid = false; n_rlast = false; if (rbeatno > rlen) { rstate = 0; n_arready = true; } }
    if (rstate == 1 && !ar_hs && (!rvalid || r_hs) && rbeatno <= rlen) {
      if (rcnt > 0) rcnt--;
      else {
        uint64_t base = (rsize == 4 ? (raddr & ~15ULL) + 16ULL * rbeatno : (raddr & ~15ULL));
        for (int k = 0; k < 2; k++) {
          uint64_t v = 0;
          for (int b = 0; b < 8; b++) v |= static_cast<uint64_t>(rd8(base + 8 * k + b)) << (8 * b);
          n_rbeat[k] = v;
        }
        bool is_slverr = ((raddr & ~0xffULL) == 0x10000200ULL);
        bool is_decerr = ((raddr >= FAULT_BASE && raddr < FAULT_END) ||
                          (raddr >= 0xC0000000ULL && raddr < 0xC0001000ULL));
        n_rresp = is_slverr ? 2 : (is_decerr ? 3 : 0);
        n_rvalid = true;
        n_rlast = (rbeatno == rlen);
        rbeatno++;
        if (rand_axi && rbeatno <= rlen)
          rcnt = static_cast<int>(xrand() % 4ULL);
      }
    }

    bool n_awready = awready, n_wready = wready, n_bvalid = bvalid;
    int n_bresp = bresp;
    if (aw_hs) {
      waddr = u->m_axi_awaddr; wsize = u->m_axi_awsize; wbeatno = 0;
      wstate = 1; n_awready = false; n_wready = true;
    }
    if (w_hs) {
      uint64_t base = (wsize == 4 ? (waddr & ~15ULL) + 16ULL * wbeatno : (waddr & ~15ULL));
      uint16_t strb = u->m_axi_wstrb;
      uint64_t lo = (static_cast<uint64_t>(u->m_axi_wdata[1]) << 32) | u->m_axi_wdata[0];
      uint64_t hi = (static_cast<uint64_t>(u->m_axi_wdata[3]) << 32) | u->m_axi_wdata[2];
      for (int b = 0; b < 16; b++) {
        if (strb & (1U << b)) {
          uint8_t byte = static_cast<uint8_t>(((b < 8) ? (lo >> (8 * b)) : (hi >> (8 * (b - 8)))) & 0xffU);
          uint64_t pa = base + b;
          if (pa >= RAM_BASE && pa < RAM_BASE + RAM_SIZE) ram[pa - RAM_BASE] = byte;
        }
      }
      if ((waddr & ~15ULL) == 0x10000100ULL && (strb & 0x00ffU)) {
        std::printf("R %016llx\n", (unsigned long long)lo);
      }
      if ((waddr & ~15ULL) == 0x10000100ULL && (strb & 0xff00U)) {
        exit_code = hi;
        done = true;
      }
      wbeatno++;
      if (u->m_axi_wlast) {
        wstate = 2; n_wready = false;
        wwait = rand_axi ? static_cast<int>(xrand() % 9ULL) : wdelay;
      }
    }
    if (b_hs) { n_bvalid = false; wstate = 0; n_awready = true; }
    if (wstate == 2 && !bvalid) {
      if (wwait > 0) wwait--;
      else {
        n_bvalid = true;
        bool is_slverr = ((waddr & ~0xffULL) == 0x10000200ULL);
        bool is_decerr = ((waddr >= FAULT_BASE && waddr < FAULT_END) ||
                          (waddr >= 0xC0000000ULL && waddr < 0xC0001000ULL));
        n_bresp = is_slverr ? 2 : (is_decerr ? 3 : 0);
      }
    }

    /* Observe pipeline right before rising clock edge */
    observe_hart(0);
    observe_hart(1);

    u->m_axi_arready = arready; u->m_axi_rvalid = rvalid; u->m_axi_rlast = rlast;
    u->m_axi_rresp = rresp; u->m_axi_rid = 0;
    u->m_axi_rdata[0] = static_cast<uint32_t>(rbeat[0]);
    u->m_axi_rdata[1] = static_cast<uint32_t>(rbeat[0] >> 32);
    u->m_axi_rdata[2] = static_cast<uint32_t>(rbeat[1]);
    u->m_axi_rdata[3] = static_cast<uint32_t>(rbeat[1] >> 32);
    u->m_axi_awready = awready; u->m_axi_wready = wready;
    u->m_axi_bvalid = bvalid; u->m_axi_bresp = bresp; u->m_axi_bid = 0;

    u->clk_i = 1; u->eval();
    u->clk_i = 0; u->eval();

    arready = n_arready; rvalid = n_rvalid; rlast = n_rlast; rresp = n_rresp;
    rbeat[0] = n_rbeat[0]; rbeat[1] = n_rbeat[1];
    awready = n_awready; wready = n_wready; bvalid = n_bvalid; bresp = n_bresp;
    cycles++;
  }

  uint8_t exit_inflight[2];
  for (int h = 0; h < 2; h++) {
    auto *ex = (h == 0)
      ? u->rootp->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_stage_ex
      : u->rootp->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_stage_ex;
    uint8_t st = ex->u_agu_eu__DOT__agu_state_q;
    uint8_t sc_amo = (st == 1 || st == 2 || st == 3) ? 1 : 0;
    exit_inflight[h] = (ex->u_agu_eu__DOT__s0_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s1_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2a_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2b_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2a_exc_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__buf_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__cbo_active_q ? 1 : 0) +
                       sc_amo;
  }

  uint64_t l1d_err_tot = l1d_err_kill_cnt[0] + l1d_err_kill_cnt[1];
  uint64_t l1d_err_yng = l1d_err_kill_younger_cnt[0] + l1d_err_kill_younger_cnt[1];
  uint64_t l1d_err_req = l1d_err_kill_req_cnt[0] + l1d_err_kill_req_cnt[1];
  if (l1d_err_tot > 0) {
    std::printf("L1D_ERR_KILL_MON: total=%llu with_younger=%llu with_l1d_req=%llu\n",
                (unsigned long long)l1d_err_tot, (unsigned long long)l1d_err_yng,
                (unsigned long long)l1d_err_req);
  }

  u->final();
  delete u;

  if (!done) {
    std::fprintf(stderr, "TIMEOUT after %llu cycles (events=%zu); last inst PCs:",
                 (unsigned long long)cycles, trace.size());
    int shown = 0;
    for (size_t i = trace.size(); i > 0 && shown < 10; i--) {
      if (trace[i - 1].kind == EV_INST) {
        std::fprintf(stderr, " 0x%llx", (unsigned long long)trace[i - 1].pc);
        shown++;
      }
    }
    std::fprintf(stderr, "\n");
    return 3;
  }
  if (exit_code != 0) {
    std::fprintf(stderr, "TEST EXIT %llu after %llu cycles (events=%zu); last 15 events:\n",
                 (unsigned long long)exit_code, (unsigned long long)cycles, trace.size());
    size_t start = trace.size() > 15 ? trace.size() - 15 : 0;
    for (size_t i = start; i < trace.size(); i++) {
      const auto &e = trace[i];
      std::fprintf(stderr, "  [%zu] kind=%u pc=0x%llx rd=%u val=0x%llx addr=0x%llx\n",
                   i, e.kind, (unsigned long long)e.pc, e.rd,
                   (unsigned long long)e.val, (unsigned long long)e.addr);
    }
    return static_cast<int>(exit_code);
  }
  /* A5: Exit exact MA conservation */
  for (int h = 0; h < 2; h++) {
    int64_t diff = static_cast<int64_t>(obs[h].ma_accepted) -
                   static_cast<int64_t>(obs[h].ma_resp) -
                   static_cast<int64_t>(obs[h].ma_killed);
    if (diff != static_cast<int64_t>(exit_inflight[h])) {
      std::fprintf(stderr, "ASSERT FAIL [A5 MA conservation exit] h=%d accepted=%llu resp=%llu killed=%llu diff=%lld inflight=%u\n",
                   h, (unsigned long long)obs[h].ma_accepted,
                   (unsigned long long)obs[h].ma_resp,
                   (unsigned long long)obs[h].ma_killed,
                   (long long)diff, (unsigned)exit_inflight[h]);
      assert_fails++;
    }
  }
  if (assert_fails != 0) {
    std::fprintf(stderr, "FAIL: %llu pipeline assertion failures\n", (unsigned long long)assert_fails);
    return 4;
  }

  if (!record_path.empty()) {
    FILE *out = std::fopen(record_path.c_str(), "wb");
    if (!out) { std::fprintf(stderr, "ERROR: cannot write %s\n", record_path.c_str()); return 5; }
    uint64_t cnt = trace.size();
    std::fwrite(&cnt, sizeof(cnt), 1, out);
    if (cnt > 0) std::fwrite(trace.data(), sizeof(RetireEvent), cnt, out);
    std::fclose(out);
    std::printf("RECORDED %llu retire events (cycles=%llu, h0_ret=%llu h0_st=%llu h0_tr=%llu)\n",
                (unsigned long long)cnt, (unsigned long long)cycles,
                (unsigned long long)obs[0].retired, (unsigned long long)obs[0].stores,
                (unsigned long long)obs[0].traps);
  }

  if (!check_path.empty()) {
    FILE *in = std::fopen(check_path.c_str(), "rb");
    if (!in) { std::fprintf(stderr, "ERROR: cannot read %s\n", check_path.c_str()); return 5; }
    uint64_t gcnt = 0;
    if (std::fread(&gcnt, sizeof(gcnt), 1, in) != 1) { std::fclose(in); return 5; }
    std::vector<RetireEvent> gold(gcnt);
    if (gcnt > 0 && std::fread(gold.data(), sizeof(RetireEvent), gcnt, in) != gcnt) {
      std::fclose(in); return 5;
    }
    std::fclose(in);

    size_t lim = std::min(gold.size(), trace.size());
    for (size_t i = 0; i < lim; i++) {
      const auto &g = gold[i];
      const auto &d = trace[i];
      bool ok = (g == d);
      if (!ok && g.same_core(d) && g.suppressed != d.suppressed) {
        /* Suppressed lane-1 write may differ from baseline ONLY if the next event is a younger write to the same GPR */
        if (d.kind == EV_INST && !d.is_fpr && d.rd != 0 && (i + 1) < trace.size()) {
          const auto &nxt = trace[i + 1];
          if (nxt.kind == EV_INST && nxt.hart == d.hart && !nxt.is_fpr && nxt.rd == d.rd) {
            ok = true;
          }
        }
      }
      if (!ok) {
        std::fprintf(stderr,
          "RETIRE TRACE MISMATCH at event %zu:\n"
          "  GOLD: kind=%u h=%u pc=0x%llx rd=%u fpr=%u ffl=%u strb=0x%x irq=%u sup=%u val=0x%llx addr=0x%llx\n"
          "  DUT : kind=%u h=%u pc=0x%llx rd=%u fpr=%u ffl=%u strb=0x%x irq=%u sup=%u val=0x%llx addr=0x%llx\n",
          i,
          g.kind, g.hart, (unsigned long long)g.pc, g.rd, g.is_fpr, g.fflags, g.strb, g.is_irq, g.suppressed,
          (unsigned long long)g.val, (unsigned long long)g.addr,
          d.kind, d.hart, (unsigned long long)d.pc, d.rd, d.is_fpr, d.fflags, d.strb, d.is_irq, d.suppressed,
          (unsigned long long)d.val, (unsigned long long)d.addr);
        return 6;
      }
    }
    if (gold.size() != trace.size()) {
      std::fprintf(stderr, "RETIRE TRACE LENGTH MISMATCH: gold=%zu dut=%zu\n",
                   gold.size(), trace.size());
      return 6;
    }
    std::printf("PASS retire-trace MATCH: %zu events identical (cycles=%llu, asserts=0)\n",
                trace.size(), (unsigned long long)cycles);
  } else if (record_path.empty()) {
    std::printf("PASS self-check (cycles=%llu, h0_ret=%llu h1_ret=%llu, asserts=0)\n",
                (unsigned long long)cycles,
                (unsigned long long)obs[0].retired, (unsigned long long)obs[1].retired);
  }

  return 0;
}
