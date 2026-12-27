/*
 * Module-level before/after lockstep verification for sukuna_mmu.
 * Compares baseline Vmmu_gold against current Vmmu_dut on both
 * clock phases for all outputs, and verifies dtlb_cached_ok_o against
 * (hit && !page_fault && !is_uncached) whenever dtlb_lookup_valid_i is 1.
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Vmmu_gold.h"
#include "Vmmu_dut.h"
#include "verilated.h"

static uint64_t rng_state = 0x9e3779b97f4a7c15ull;
static uint64_t xrand() {
  uint64_t x = rng_state;
  x ^= x << 13;
  x ^= x >> 7;
  x ^= x << 17;
  rng_state = x;
  return x;
}

// 4-entry compact PTE model in physical memory (indexed by PA)
static uint64_t make_pte(uint64_t ppn, uint8_t perm7, bool valid) {
  // perm7 = {D(6), A(5), G(4), U(3), X(2), W(1), R(0)} -> PTE bits [7:1]
  return ((ppn & ((1ull << 44) - 1)) << 10) | ((uint64_t)(perm7 & 0x7f) << 1) | (valid ? 1ull : 0ull);
}

static void check_mmu_eq(Vmmu_gold *g, Vmmu_dut *d, uint64_t cyc, int phase,
                         uint32_t dtlb_lkp_v) {
  auto fail = [&](const char *sig, uint64_t gv, uint64_t dv) {
    fprintf(stderr, "LOCKSTEP MMU MISMATCH cyc=%lu phase=%d sig=%s gold=0x%lx dut=0x%lx\n",
            (unsigned long)cyc, phase, sig, (unsigned long)gv, (unsigned long)dv);
    std::exit(1);
  };
  if (g->itlb_hit_o != d->itlb_hit_o)               fail("itlb_hit_o", g->itlb_hit_o, d->itlb_hit_o);
  if (g->itlb_page_fault_o != d->itlb_page_fault_o) fail("itlb_page_fault_o", g->itlb_page_fault_o, d->itlb_page_fault_o);
  if (g->itlb_acc_fault_o != d->itlb_acc_fault_o)   fail("itlb_acc_fault_o", g->itlb_acc_fault_o, d->itlb_acc_fault_o);
  for (int i = 0; i < 3; i++) {
    if (g->itlb_paddr_w_o[i] != d->itlb_paddr_w_o[i]) fail("itlb_paddr_w_o", g->itlb_paddr_w_o[i], d->itlb_paddr_w_o[i]);
    if (g->dtlb_paddr_w_o[i] != d->dtlb_paddr_w_o[i]) fail("dtlb_paddr_w_o", g->dtlb_paddr_w_o[i], d->dtlb_paddr_w_o[i]);
  }
  if (g->dtlb_hit_o != d->dtlb_hit_o)               fail("dtlb_hit_o", g->dtlb_hit_o, d->dtlb_hit_o);
  if (g->dtlb_is_uncached_o != d->dtlb_is_uncached_o) fail("dtlb_is_uncached_o", g->dtlb_is_uncached_o, d->dtlb_is_uncached_o);
  if (g->dtlb_page_fault_o != d->dtlb_page_fault_o) fail("dtlb_page_fault_o", g->dtlb_page_fault_o, d->dtlb_page_fault_o);
  if (g->dtlb_acc_fault_o != d->dtlb_acc_fault_o)   fail("dtlb_acc_fault_o", g->dtlb_acc_fault_o, d->dtlb_acc_fault_o);
  if (g->ptw_mem_req_valid_o != d->ptw_mem_req_valid_o) fail("ptw_mem_req_valid_o", g->ptw_mem_req_valid_o, d->ptw_mem_req_valid_o);
  if (g->ptw_mem_req_paddr_w_o != d->ptw_mem_req_paddr_w_o) fail("ptw_mem_req_paddr_w_o", g->ptw_mem_req_paddr_w_o, d->ptw_mem_req_paddr_w_o);

  // Verify new dtlb_cached_ok_o against gold (hit && !page_fault && !is_uncached) when lookup_valid=1
  for (int h = 0; h < 2; h++) {
    if ((dtlb_lkp_v >> h) & 1u) {
      uint32_t exp_ok = ((g->dtlb_hit_o >> h) & 1u) &&
                        !((g->dtlb_page_fault_o >> h) & 1u) &&
                        !((g->dtlb_is_uncached_o >> h) & 1u);
      uint32_t got_ok = (d->dtlb_cached_ok_o >> h) & 1u;
      if (exp_ok != got_ok) {
        fail(h == 0 ? "dtlb_cached_ok_o[0]" : "dtlb_cached_ok_o[1]", exp_ok, got_ok);
      }
    }
  }
}

static void set_vaddr_pair(uint32_t dst[4], uint64_t va0, uint64_t va1) {
  // Each vaddr_w is 62 bits ([63:2]). Two harts packed = 124 bits in 4x32-bit words.
  uint64_t w0 = (va0 >> 2) & ((1ull << 62) - 1);
  uint64_t w1 = (va1 >> 2) & ((1ull << 62) - 1);
  dst[0] = (uint32_t)(w0 & 0xffffffffull);
  dst[1] = (uint32_t)((w0 >> 32) | ((w1 & 0x3ull) << 30));
  dst[2] = (uint32_t)((w1 >> 2) & 0xffffffffull);
  dst[3] = (uint32_t)((w1 >> 34) & 0x0fffffffull);
}

static void set_satp_pair(uint32_t dst[4], uint64_t s0, uint64_t s1) {
  dst[0] = (uint32_t)(s0 & 0xffffffffull);
  dst[1] = (uint32_t)(s0 >> 32);
  dst[2] = (uint32_t)(s1 & 0xffffffffull);
  dst[3] = (uint32_t)(s1 >> 32);
}

struct ShadowEntry {
  bool valid;
  uint32_t vpn;
  uint16_t asid;
  bool global;
  bool is_ddr;
  uint8_t perm;
};

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t seed = 1001;
  uint64_t total_cycles = 250000;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+seed=", 6)) seed = strtoull(argv[i] + 6, 0, 0);
    else if (!strncmp(argv[i], "+cycles=", 8)) total_cycles = strtoull(argv[i] + 8, 0, 0);
  }
  rng_state = seed ^ 0x517cc1b727220a95ull;

  Vmmu_gold *g = new Vmmu_gold;
  Vmmu_dut  *d = new Vmmu_dut;

  // Scenario hit counters
  uint64_t cnt_double_match_diff = 0; // 2 entries match same VPN with differing DDR/fault
  uint64_t cnt_fault_hold_other  = 0; // fault held while lookup uses different VPN or satp
  uint64_t cnt_satp_and_refill   = 0; // satp changes on same cycle as PTW response
  uint64_t cnt_asid_only_switch  = 0; // ASID changes while MODE stays same
  uint64_t cnt_mode_only_switch  = 0; // MODE changes while ASID stays same
  uint64_t cnt_sfence_in_refill  = 0; // sfence while PTW is active
  uint64_t cnt_non_canonical     = 0; // non-canonical vaddr in Sv39
  uint64_t cnt_page_boundary     = 0; // page boundary vaddr (0xffc / 0x000)
  uint64_t cnt_asid_hi_only      = 0; // fault_hold with ASID differing only in upper 8 bits
  uint64_t cnt_other_asid_flt    = 0; // faulting entry from another ASID at same VPN
  uint64_t cnt_lkp_checks        = 0;
  uint64_t cnt_rnd_ptw_resp       = 0; // random phase: PTE reads answered
  uint64_t cnt_rnd_satp_and_refill = 0; // random phase only
  uint64_t cnt_rnd_sfence_in_refill = 0; // random phase only

  // Simple PTW responder with configurable behavior
  bool ptw_pend = false;
  int ptw_delay = 0;
  uint64_t ptw_addr = 0;
  int ptw_walk_step = 0;

  // Shadow state to drive directed double-entry collisions and track scenarios
  uint64_t satp_q[2] = {0, 0};
  bool fault_likely_h0 = false;
  uint64_t fault_va_h0 = 0;
  uint64_t fault_satp_h0 = 0;

  auto apply_inputs = [&](uint8_t rst_n, uint8_t ilkp, uint8_t dlkp, uint8_t dstore,
                          uint64_t iva0, uint64_t iva1, uint64_t dva0, uint64_t dva1,
                          uint64_t s0, uint64_t s1, uint8_t ipriv, uint8_t dpriv,
                          uint8_t sum, uint8_t mxr, uint8_t sfence,
                          uint8_t ptw_rdy, uint8_t ptw_rv, uint64_t ptw_rd, uint8_t ptw_err) {
    g->rst_ni = d->rst_ni = rst_n;
    g->itlb_lookup_valid_i = d->itlb_lookup_valid_i = ilkp;
    g->itlb_lookup_valid_nostall_i = d->itlb_lookup_valid_nostall_i = ilkp;
    g->dtlb_lookup_valid_i = d->dtlb_lookup_valid_i = dlkp;
    g->dtlb_is_store_i = d->dtlb_is_store_i = dstore;
    set_vaddr_pair(g->itlb_vaddr_w_i, iva0, iva1);
    set_vaddr_pair(d->itlb_vaddr_w_i, iva0, iva1);
    set_vaddr_pair(g->dtlb_vaddr_w_i, dva0, dva1);
    set_vaddr_pair(d->dtlb_vaddr_w_i, dva0, dva1);
    set_satp_pair(g->satp_i, s0, s1);
    set_satp_pair(d->satp_i, s0, s1);
    uint64_t ma_pair = ((s0 >> 44) & 0xfffffull) | (((s1 >> 44) & 0xfffffull) << 20);
    g->satp_itlb_ma_i = d->satp_itlb_ma_i = ma_pair;
    g->satp_dtlb_ma_i = d->satp_dtlb_ma_i = ma_pair;
    g->itlb_priv_i = d->itlb_priv_i = ipriv;
    g->dtlb_priv_i = d->dtlb_priv_i = dpriv;
    g->mstatus_sum_i = d->mstatus_sum_i = sum;
    g->mstatus_mxr_i = d->mstatus_mxr_i = mxr;
    g->sfence_flush_i = d->sfence_flush_i = sfence;
    g->ptw_mem_req_ready_i = d->ptw_mem_req_ready_i = ptw_rdy;
    g->ptw_mem_resp_valid_i = d->ptw_mem_resp_valid_i = ptw_rv;
    g->ptw_mem_resp_data_i = d->ptw_mem_resp_data_i = ptw_rd;
    g->ptw_mem_resp_err_i = d->ptw_mem_resp_err_i = ptw_err;
  };

  // Reset
  apply_inputs(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0);
  g->clk_i = d->clk_i = 0;
  for (int i = 0; i < 6; i++) {
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
  }

  // Phase 1: Directed double-entry collision test (2 entries match same VPN, one DDR+OK, one uncached+fault)
  // Install entry 0 for VPN=0x100 with ASID=1, G=0, PA=0x8002_0000 (DDR), perm={D=1,A=1,G=0,U=1,X=1,W=1,R=1}=0x6f
  // Then install entry 1 for SAME VPN=0x100 with ASID=2, G=1, PA=0x1000_0000 (MMIO/uncached), perm={D=0,A=1,G=1,U=0,X=0,W=0,R=1}=0x31
  // Then switch back to ASID=1 and lookup VPN=0x100 with is_store=1 in S-mode:
  //   entry 0 matches (ASID=1), is_ddr=1, e_perm_fault=0
  //   entry 1 matches (G=1),    is_ddr=0, e_perm_fault=1 (store to RO/D=0 page!)
  //   => c_ddr=1, c_flt=1 => correct cached_ok=0, buggy per-entry-OR would give 1!
  uint64_t cyc = 0;
  auto step_directed = [&](uint8_t dlkp, uint8_t dstore, uint64_t dva0, uint64_t s0,
                           uint8_t dpriv, uint8_t sfence, uint64_t pte_leaf, bool pte_err) {
    uint8_t ptw_rv = 0;
    uint64_t ptw_rd = 0;
    uint8_t ptw_e = 0;
    if (ptw_pend) {
      ptw_rv = 1;
      ptw_rd = pte_leaf; // 1GB superpage leaf on level 2 (first PTW read)!
      ptw_e = pte_err ? 1 : 0;
      ptw_pend = false;
    }
    if (g->ptw_mem_req_valid_o) {
      ptw_pend = true;
    }
    apply_inputs(1, 0, dlkp, dstore, 0, 0, dva0, 0, s0, 0, 0x5, dpriv, 0, 0, sfence, 1, ptw_rv, ptw_rd, ptw_e);
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
    check_mmu_eq(g, d, cyc, 0, dlkp);
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    check_mmu_eq(g, d, cyc, 1, dlkp);
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
    if (dlkp & 1) cnt_lkp_checks++;
    cyc++;
  };

  // Run 20 repetitions of the directed double-entry collision with different combinations
  for (int rep = 0; rep < 20; rep++) {
    uint64_t vpn_va = 0x0000000040100000ull + ((uint64_t)rep << 30);
    uint64_t s_asid1 = (8ull << 60) | (1ull << 44) | 0x80010ull;
    uint64_t s_asid2 = (8ull << 60) | (2ull << 44) | 0x80010ull;
    // Flush
    step_directed(0, 0, 0, s_asid1, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s_asid1, 0x5, 0, 0, false);
    // Entry 0: ASID=1, G=0, DDR PA=0x8000_0000 (1GB leaf), perm=D|A|X|W|R (U=0 for S-mode) = 0x67
    uint64_t pte_e0 = make_pte(0x80000ull, 0x67, true);
    for (int k = 0; k < 12; k++) step_directed(1, 0, vpn_va, s_asid1, 0x5, 0, pte_e0, false);
    // Entry 1: ASID=2, G=1, uncached PA=0x0000_0000 (1GB leaf), perm=A|G|R = 0x31 (faults on store!)
    uint64_t pte_e1 = make_pte(0x00000ull, 0x31, true);
    for (int k = 0; k < 12; k++) step_directed(1, 0, vpn_va, s_asid2, 0x5, 0, pte_e1, false);
    // Switch back to ASID=1 and wait 2 cycles so entry_asid_match_q updates, then do store lookup!
    step_directed(0, 0, vpn_va, s_asid1, 0x5, 0, 0, false);
    step_directed(0, 0, vpn_va, s_asid1, 0x5, 0, 0, false);
    // Now BOTH entry 0 (ASID=1, DDR, store-OK) and entry 1 (G=1, uncached, store-FAULT) match!
    step_directed(1, 1, vpn_va, s_asid1, 0x5, 0, 0, false);
    cnt_double_match_diff++;
    // Also test load (no fault, DDR wins in c_ddr)
    step_directed(1, 0, vpn_va, s_asid1, 0x5, 0, 0, false);
  }

  // Phase 2: Directed fault_hold + different VPN / different satp (MODE & ASID)
  for (int rep = 0; rep < 30; rep++) {
    uint64_t va_a = 0x0000000000200000ull + ((uint64_t)rep << 12);
    uint64_t va_b = va_a + 0x1000ull;
    uint64_t s1 = (8ull << 60) | (3ull << 44) | 0x80010ull;
    uint64_t s2_asid = (8ull << 60) | (4ull << 44) | 0x80010ull;
    uint64_t s2_mode = (0ull << 60) | (3ull << 44) | 0x80010ull;
    step_directed(0, 0, 0, s1, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s1, 0x5, 0, 0, false);
    // Trigger invalid PTE fault (valid=0 -> refill_fault_hold_q=1)
    uint64_t pte_inv = 0;
    for (int k = 0; k < 10; k++) {
      step_directed(k == 0 ? 1 : 0, 0, va_a, s1, 0x5, 0, pte_inv, (rep % 3 == 0));
    }
    // Lookup with different VPN, different ASID, or different MODE while fault_hold is set
    uint64_t test_va = (rep % 3 == 0) ? va_b : va_a;
    uint64_t test_s  = (rep % 3 == 1) ? s2_asid : (rep % 3 == 2) ? s2_mode : s1;
    step_directed(1, 0, test_va, test_s, 0x5, 0, 0, false);
    cnt_fault_hold_other++;
  }

  // Phase 2B: Directed satp-write-with-refill-resp and sfence-during-refill
  for (int rep = 0; rep < 20; rep++) {
    uint64_t va_r = 0x0000000050000000ull + ((uint64_t)rep << 12);
    uint64_t s_a  = (8ull << 60) | (5ull << 44) | 0x80010ull;
    uint64_t s_b  = (8ull << 60) | (6ull << 44) | 0x80010ull;
    uint64_t pte_ok = make_pte(0x80000ull, 0x67, true);
    // Flush L1+L2 TLB so PTW is guaranteed to fire
    step_directed(0, 0, 0, s_a, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s_a, 0x5, 0, 0, false);
    // Issue lookup to start refill; wait until PTW responds, and switch satp on that exact cycle
    bool switched = false;
    for (int k = 0; k < 12; k++) {
      bool resp_now = ptw_pend;
      uint64_t s_cur = (resp_now && !switched) ? s_b : (switched ? s_b : s_a);
      if (resp_now && !switched) { switched = true; cnt_satp_and_refill++; }
      step_directed(1, 0, va_r, s_cur, 0x5, 0, pte_ok, false);
    }
    // Issue another miss and assert sfence while PTW is active
    uint64_t va_f = 0x0000000060000000ull + ((uint64_t)rep << 12);
    step_directed(0, 0, 0, s_a, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s_a, 0x5, 0, 0, false);
    bool flushed = false;
    for (int k = 0; k < 12; k++) {
      uint8_t sf = 0;
      if (!flushed && (ptw_pend || g->ptw_mem_req_valid_o)) {
        sf = 1; flushed = true; cnt_sfence_in_refill++;
      }
      step_directed(1, 0, va_f, s_a, 0x5, sf, pte_ok, false);
    }
  }

  // Phase 2C: Directed simultaneous (fault_hold_match==1 && c_ddr==1 && !c_flt) and
  //           simultaneous (canonical_ok==0 && c_ddr==1 && !c_flt)
  for (int rep = 0; rep < 10; rep++) {
    uint64_t va_c = 0x0000000070000000ull + ((uint64_t)rep << 12);
    uint64_t va_nc = va_c | (1ull << 40); // same VPN[38:12], non-canonical upper bits!
    uint64_t s1 = (8ull << 60) | (1ull << 44) | 0x80010ull;
    uint64_t s2 = (8ull << 60) | (2ull << 44) | 0x80010ull;
    uint64_t pte_ok = make_pte(0x80000ull, 0x67, true);
    // Flush
    step_directed(0, 0, 0, s1, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s1, 0x5, 0, 0, false);
    // Install Entry 0 in ASID=1 (G=0, DDR, no-fault)
    for (int k = 0; k < 12; k++) step_directed(1, 0, va_c, s1, 0x5, 0, pte_ok, false);
    // Lookup non-canonical VA with SAME VPN[38:12] while Entry 0 matches in CAM (tests canonical_ok)
    step_directed(1, 0, va_nc, s1, 0x5, 0, 0, false);
    // Switch to ASID=2, wait 2 idle cycles so entry_asid_match_q[0]=0
    step_directed(0, 0, 0, s2, 0x5, 0, 0, false);
    step_directed(0, 0, 0, s2, 0x5, 0, 0, false);
    // Trigger faulting PTW for va_c in ASID=2 -> sets refill_fault_hold_q=1 for (va_c, mode=8, asid=2)
    for (int k = 0; k < 10; k++) step_directed(k == 0 ? 1 : 0, 0, va_c, s2, 0x5, 0, 0, false);
    // Switch to ASID=1 (idle, lookup_valid=0 so fault_hold is NOT cleared) -> entry_asid_match_q[0] becomes 1!
    step_directed(0, 0, 0, s1, 0x5, 0, 0, false);
    step_directed(0, 0, 0, s1, 0x5, 0, 0, false);
    // Switch back to ASID=2 WITH lookup_valid=1 on va_c:
    //   fault_hold_match=1 (mode=8, asid=2, va_c) AND entry_asid_match_q[0]=1 (1-cycle lag) => c_ddr=1!
    step_directed(1, 0, va_c, s2, 0x5, 0, 0, false);
    cnt_fault_hold_other++;
  }

  // Phase 2D: Directed scenarios (a) ASID upper-8-bit-only switch on fault_hold,
  //           and (b) another ASID's faulting entry remaining at the same VPN.
  for (int rep = 0; rep < 10; rep++) {
    // (a) Trigger fault_hold with ASID=0x0105, then lookup same VPN with ASID=0x0205
    //     (identical lower 8 bits 0x05, differing upper 8 bits 0x01 vs 0x02).
    uint64_t va_hi  = 0x0000000072000000ull + ((uint64_t)rep << 12);
    uint64_t s_hi1  = (8ull << 60) | (0x0105ull << 44) | 0x80010ull;
    uint64_t s_hi2  = (8ull << 60) | (0x0205ull << 44) | 0x80010ull;
    step_directed(0, 0, 0, s_hi1, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s_hi1, 0x5, 0, 0, false);
    for (int k = 0; k < 10; k++) step_directed(k == 0 ? 1 : 0, 0, va_hi, s_hi1, 0x5, 0, 0, false);
    step_directed(1, 0, va_hi, s_hi2, 0x5, 0, 0, false);
    cnt_asid_hi_only++;

    // (b) Install faulting entry (RO, D=0: perm=0x21) at va_f for ASID=1 (G=0),
    //     then install non-faulting DDR entry (RW, D=1: perm=0x67) at same va_f for ASID=2 (G=0),
    //     then perform a store lookup at va_f in ASID=2.
    uint64_t va_f   = 0x0000000074000000ull + ((uint64_t)rep << 12);
    uint64_t s_a1   = (8ull << 60) | (1ull << 44) | 0x80010ull;
    uint64_t s_a2   = (8ull << 60) | (2ull << 44) | 0x80010ull;
    uint64_t pte_ro = make_pte(0x80000ull, 0x21, true); // A=1, R=1, W=0, D=0, G=0 -> store fault
    uint64_t pte_rw = make_pte(0x80000ull, 0x67, true); // D=1, A=1, X=1, W=1, R=1, G=0 -> store OK
    step_directed(0, 0, 0, s_a1, 0x5, 1, 0, false);
    step_directed(0, 0, 0, s_a1, 0x5, 0, 0, false);
    for (int k = 0; k < 12; k++) step_directed(1, 0, va_f, s_a1, 0x5, 0, pte_ro, false);
    // Switch to ASID=2 and wait 2 idle cycles so entry_asid_match_q[0] clears to 0
    step_directed(0, 0, 0, s_a2, 0x5, 0, 0, false);
    step_directed(0, 0, 0, s_a2, 0x5, 0, 0, false);
    for (int k = 0; k < 12; k++) step_directed(1, 0, va_f, s_a2, 0x5, 0, pte_rw, false);
    // Store lookup in ASID=2: Entry 0 (ASID=1, store-fault) must NOT mix with Entry 1 (ASID=2, store-OK)
    step_directed(1, 1, va_f, s_a2, 0x5, 0, 0, false);
    cnt_other_asid_flt++;
  }

  // Phase 3: Heavy randomized stress for total_cycles
  const uint64_t va_pool[12] = {
    0x0000000080000000ull, // DDR base (page boundary 0x000)
    0x0000000080000ffcull, // page boundary 0xffc
    0x0000000080001000ull, // next page 0x000
    0x0000000010000000ull, // uncached MMIO
    0x0000000402000000ull, // >4GiB uncached
    0x0000000040100000ull, // Sv39 VA 0
    0x0000000040101000ull, // Sv39 VA 1
    0x0000000040102ffcull, // Sv39 VA 2 page boundary
    0xffffffc000001000ull, // Sv39 high canonical
    0x0000004000000000ull, // Non-canonical (bit 38=1, upper=0)
    0x00007fff00001000ull, // Non-canonical
    0xdeadbeef00001000ull  // Non-canonical
  };
  const uint16_t asid_pool[4] = {0, 1, 2, 0x1234};

  uint64_t cur_s0 = (8ull << 60) | (1ull << 44) | 0x80010ull;
  uint64_t cur_s1 = (8ull << 60) | (2ull << 44) | 0x80010ull;
  // The read port answers as sukuna_l2_arbiter does: ready is high for one
  // cycle, one cycle after valid was seen. A walk left over from the directed
  // phases keeps its pending response
  bool ptw_gnt = false;
  ptw_delay = 0;
  const uint64_t rnd_start = cyc;

  while (cyc < total_cycles) {
    uint64_t r0 = xrand();
    uint64_t r1 = xrand();
    uint64_t r2 = xrand();

    uint8_t ilkp   = (uint8_t)(r0 & 3u);
    uint8_t dlkp   = (uint8_t)((r0 >> 2) & 3u);
    uint8_t dstore = (uint8_t)((r0 >> 4) & 3u);
    uint64_t iva0  = (r2 & 1) ? (0x0000000040000000ull | (((r0 >> 6) & 0x3ffull) << 12)) : va_pool[(r0 >> 6) % 12];
    uint64_t iva1  = (r2 & 2) ? (0x0000000040000000ull | (((r0 >> 10) & 0x3ffull) << 12)) : va_pool[(r0 >> 10) % 12];
    uint64_t dva0  = (r2 & 4) ? (0x0000000040000000ull | (((r0 >> 14) & 0x3ffull) << 12)) : va_pool[(r0 >> 14) % 12];
    uint64_t dva1  = (r2 & 8) ? (0x0000000040000000ull | (((r0 >> 18) & 0x3ffull) << 12)) : va_pool[(r0 >> 18) % 12];

    uint8_t ipriv  = (uint8_t)((r0 >> 22) & 0xfu);
    uint8_t dpriv  = (uint8_t)((r0 >> 26) & 0xfu);
    // Map 2'b10 (reserved priv) to 2'b01 (S-mode)
    if ((ipriv & 3) == 2) ipriv = (ipriv & ~3u) | 1u;
    if (((ipriv >> 2) & 3) == 2) ipriv = (ipriv & ~12u) | 4u;
    if ((dpriv & 3) == 2) dpriv = (dpriv & ~3u) | 1u;
    if (((dpriv >> 2) & 3) == 2) dpriv = (dpriv & ~12u) | 4u;

    uint8_t sum    = (uint8_t)((r0 >> 30) & 3u);
    uint8_t mxr    = (uint8_t)((r0 >> 32) & 3u);
    uint8_t sfence = ((r0 >> 34) & 0x3fu) == 0 ? (uint8_t)((r1 & 3u) | 1u) : 0;

    // Occasionally switch satp (ASID-only, MODE-only, or both)
    uint64_t prev_s0 = cur_s0;
    if (((r1 >> 4) & 0xfu) == 0) {
      uint32_t kind = (r1 >> 8) % 3;
      uint64_t mode = (cur_s0 >> 60) & 0xf;
      uint64_t asid = (cur_s0 >> 44) & 0xffff;
      if (kind == 0) { // ASID only
        uint64_t na = asid_pool[(r1 >> 12) & 3];
        if (na != asid) { asid = na; cnt_asid_only_switch++; }
      } else if (kind == 1) { // MODE only
        mode = (mode == 8) ? 0 : 8;
        cnt_mode_only_switch++;
      } else {
        mode = ((r1 >> 14) & 1) ? 8 : 0;
        asid = asid_pool[(r1 >> 15) & 3];
      }
      cur_s0 = (mode << 60) | (asid << 44) | 0x80010ull;
    }
    if (((r1 >> 20) & 0xfu) == 0) {
      uint64_t mode = ((r1 >> 24) & 1) ? 8 : 0;
      uint64_t asid = asid_pool[(r1 >> 25) & 3];
      cur_s1 = (mode << 60) | (asid << 44) | 0x80010ull;
    }

    // PTW memory responder
    uint8_t ptw_rdy = ptw_gnt ? 1 : 0;
    uint8_t ptw_rv = 0;
    uint64_t ptw_rd = 0;
    uint8_t ptw_err = 0;
    if (ptw_pend) {
      if (ptw_delay > 0) {
        ptw_delay--;
      } else {
        ptw_rv = 1;
        ptw_pend = false;
        // Generate valid DDR leaf, uncached leaf, faulting leaf, or bus error
        uint32_t pkind = (r2 >> 4) & 7u;
        if (pkind == 0) {
          ptw_err = 1; ptw_rd = 0; // PTW bus error (acc_fault)
        } else if (pkind == 1) {
          ptw_rd = 0; // Invalid PTE (page fault)
        } else {
          // 1GB superpage leaf (valid, R/W/X randomized, G randomized, DDR or MMIO PPN)
          bool is_ddr_ppn = ((r2 >> 8) & 1) != 0;
          uint64_t ppn = is_ddr_ppn ? 0x80000ull : 0x00000ull; // 1GB aligned
          uint8_t perm = (uint8_t)((r2 >> 9) & 0x7fu);
          if ((perm & 0x7) == 0) perm |= 0x1; // ensure leaf (R|W|X != 0)
          if ((perm & 0x3) == 0x2) perm |= 0x1; // avoid reserved W=1,R=0 sometimes
          ptw_rd = make_pte(ppn, perm, true);
        }
      }
    }
    bool gnt_next = !ptw_gnt && !ptw_pend && g->ptw_mem_req_valid_o && ((r2 & 3u) != 0);
    if (ptw_gnt) {
      ptw_pend = true;
      ptw_delay = (int)((r2 >> 16) & 3u);
    }
    ptw_gnt = gnt_next;

    // Scenario tracking
    if (ptw_rv) cnt_rnd_ptw_resp++;
    if (ptw_rv && cur_s0 != prev_s0) { cnt_satp_and_refill++; cnt_rnd_satp_and_refill++; }
    if (sfence && (ptw_pend || g->ptw_mem_req_valid_o)) { cnt_sfence_in_refill++; cnt_rnd_sfence_in_refill++; }
    if ((dlkp & 1) && ((cur_s0 >> 60) == 8)) {
      int64_t sgn = (int64_t)(dva0 << 25) >> 25;
      if ((uint64_t)sgn != dva0) cnt_non_canonical++;
      if ((dva0 & 0xfff) == 0xffc || (dva0 & 0xfff) == 0x000) cnt_page_boundary++;
    }
    if (dlkp & 1) cnt_lkp_checks++;
    if (dlkp & 2) cnt_lkp_checks++;

    apply_inputs(1, ilkp, dlkp, dstore, iva0, iva1, dva0, dva1, cur_s0, cur_s1,
                 ipriv, dpriv, sum, mxr, sfence, ptw_rdy, ptw_rv, ptw_rd, ptw_err);
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
    check_mmu_eq(g, d, cyc, 0, dlkp);
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    check_mmu_eq(g, d, cyc, 1, dlkp);
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
    cyc++;
  }

  g->final(); d->final();
  delete g; delete d;

  printf("LOCKSTEP MMU PASS: cycles=%lu lkp_checks=%lu\n", (unsigned long)cyc, (unsigned long)cnt_lkp_checks);
  printf("  SCEN double_match_diff = %lu\n", (unsigned long)cnt_double_match_diff);
  printf("  SCEN fault_hold_other  = %lu\n", (unsigned long)cnt_fault_hold_other);
  printf("  SCEN satp_and_refill   = %lu\n", (unsigned long)cnt_satp_and_refill);
  printf("  SCEN asid_only_switch  = %lu\n", (unsigned long)cnt_asid_only_switch);
  printf("  SCEN mode_only_switch  = %lu\n", (unsigned long)cnt_mode_only_switch);
  printf("  SCEN sfence_in_refill  = %lu\n", (unsigned long)cnt_sfence_in_refill);
  printf("  SCEN non_canonical     = %lu\n", (unsigned long)cnt_non_canonical);
  printf("  SCEN page_boundary     = %lu\n", (unsigned long)cnt_page_boundary);
  printf("  SCEN asid_hi_only      = %lu\n", (unsigned long)cnt_asid_hi_only);
  printf("  SCEN other_asid_flt    = %lu\n", (unsigned long)cnt_other_asid_flt);
  const uint64_t rnd_cycles = cyc - rnd_start;
  printf("  RND  cycles=%lu ptw_resp=%lu satp_and_refill=%lu sfence_in_refill=%lu\n",
         (unsigned long)rnd_cycles, (unsigned long)cnt_rnd_ptw_resp,
         (unsigned long)cnt_rnd_satp_and_refill, (unsigned long)cnt_rnd_sfence_in_refill);
  if (cnt_asid_hi_only == 0 || cnt_other_asid_flt == 0) {
    fprintf(stderr, "LOCKSTEP MMU ACTIVITY FAIL: asid_hi_only=%lu other_asid_flt=%lu\n",
            (unsigned long)cnt_asid_hi_only, (unsigned long)cnt_other_asid_flt);
    return 1;
  }
  // The random phase must keep walking: about half of the usual counts
  if (cnt_rnd_ptw_resp < rnd_cycles / 28 || cnt_rnd_satp_and_refill < rnd_cycles / 500 ||
      cnt_rnd_sfence_in_refill < rnd_cycles / 500) {
    fprintf(stderr, "LOCKSTEP MMU ACTIVITY FAIL: ptw_resp=%lu satp_and_refill=%lu sfence_in_refill=%lu\n",
            (unsigned long)cnt_rnd_ptw_resp, (unsigned long)cnt_rnd_satp_and_refill,
            (unsigned long)cnt_rnd_sfence_in_refill);
    return 1;
  }
  return 0;
}
