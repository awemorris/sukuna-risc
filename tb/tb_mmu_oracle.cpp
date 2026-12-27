/*
 * sukuna_mmu against its own reference page tables.
 *
 * Two harts look up through their ITLB and DTLB while satp (ASID, root and
 * MODE), the effective privilege, SUM and MXR change, also in the middle of
 * walks, and SFENCE.VMA flushes one or both harts. Every hit is checked
 * against the page table of the current satp: physical address, page fault,
 * access fault, uncached and cacheable-hit outputs.
 *
 * Each root table has its own ASID, as the rules for SFENCE.VMA require, and
 * the tables change only together with an SFENCE.VMA of both harts.
 *
 *   +seeds=N  number of seeds (default 8)
 *   +cycles=N cycles per seed (default 500000)
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Vmmu_dut.h"
#include "verilated.h"

typedef uint64_t u64;

static u64 rs;
static u64 rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return rs; }

static const u64 asids[4] = {0x1, 0x2, 0x101, 0x1234};
static u64 ver[4];  // version of each root table

static u64 mix(u64 x) {
  x *= 0x9e3779b97f4a7c15ull; x ^= x >> 31;
  x *= 0xbf58476d1ce4e5b9ull; x ^= x >> 29;
  return x;
}

enum { PTE_V = 1, PTE_R = 2, PTE_W = 4, PTE_X = 8, PTE_U = 16, PTE_G = 32,
       PTE_A = 64, PTE_D = 128 };

// The 4 KiB leaf PTE of a page under root table idx
static u64 leaf(int idx, u64 vpn) {
  bool g = (vpn % 5) == 0;  // global pages are the same under every root
  int k = g ? 0 : idx;
  u64 v = g ? (ver[0] + ver[1] + ver[2] + ver[3]) : ver[idx];
  u64 h = mix((vpn << 20) ^ ((u64)k << 16) ^ v ^ (g ? 1ull << 60 : 0));
  if (!g && (h & 7) == 0) return 0;  // invalid
  u64 ppn = (h >> 8) & 0xfffffff;
  if (h & 0x100000000000ull) ppn = 0x80000 | (ppn & 0x3ffff);  // in DDR
  u64 f = PTE_V;
  u64 p = h >> 48;
  if (p & 15) f |= PTE_A;
  if ((p >> 3) & 3) f |= PTE_D;
  if ((p >> 5) & 1) f |= PTE_U;
  if ((p >> 6) & 7) f |= PTE_R;
  if ((p >> 9) & 3) f |= PTE_W;
  if ((p >> 11) & 3) f |= PTE_X;
  return (ppn << 10) | (g ? PTE_G : 0) | f;
}

// Physical memory holding the three-level tables
static u64 mem(u64 pa) {
  u64 ppn = pa >> 12, i = (pa >> 3) & 511;
  if (ppn >= (1u << 27)) {  // level 1 table
    u64 x = ppn & 0x7ffffff; int idx = x >> 9; u64 v2 = x & 511;
    return ((((u64)1 << 26) | ((u64)idx << 18) | (v2 << 9) | i) << 10) | PTE_V;
  }
  if (ppn >= (1u << 26)) {  // level 0 table
    u64 x = ppn & 0x3ffffff; int idx = x >> 18;
    return leaf(idx, ((x & 0x3ffff) << 9) | i);
  }
  int idx = ppn - 0x80010;  // root table
  return ((((u64)1 << 27) | ((u64)idx << 9) | i) << 10) | PTE_V;
}

static u64 get(const uint32_t *w, int lsb, int n) {
  u64 r = 0;
  for (int i = 0; i < n; i++)
    r |= (u64)((w[(lsb + i) / 32] >> ((lsb + i) % 32)) & 1) << i;
  return r;
}

static void put(uint32_t *w, int lsb, int n, u64 v) {
  for (int i = 0; i < n; i++) {
    int b = lsb + i;
    w[b / 32] = (w[b / 32] & ~(1u << (b % 32))) | ((uint32_t)((v >> i) & 1) << (b % 32));
  }
}

static bool in_ddr(u64 pa) { return pa >= 0x80000000ull && pa < 0xc0000000ull; }

static int rnd_priv() {
  u64 r = rnd() % 8;
  return r < 3 ? 0 : (r < 7 ? 1 : 3);  // U, S, M
}

struct Stats {
  u64 hits, faults, perm_faults, walks, satp_in_walk, sfences, max_miss_age, bad;
};

static bool run(u64 seed, u64 cycles) {
  rs = mix(seed) | 1;
  memset(ver, 0, sizeof ver);
  Vmmu_dut *m = new Vmmu_dut;

  u64 va[4];
  int age[4] = {0};
  int ix[2] = {0, 1};          // root table of each hart
  bool sv[2] = {true, true};   // satp.MODE is Sv39
  int ipriv[2] = {1, 1}, dpriv[2] = {1, 1};
  int sum[2] = {0, 0}, mxr[2] = {0, 0};
  int since_satp[2] = {9, 9};  // cycles since satp changed
  Stats st = {};
  int pst = 0, pd = 0, sfp = 0;
  u64 pa = 0;
  bool rdy = false;

  auto new_va = [&] {
    u64 r = rnd();
    return ((r & 1) ? 0x40000000ull : 0xffffffc000000000ull) |
           (((r >> 8) % 7) << 12) | ((r >> 20) & 0xffc);
  };
  for (auto &v : va) v = new_va();

  m->rst_ni = 0;
  for (int i = 0; i < 4; i++) {
    m->clk_i = 0; m->eval(); m->clk_i = 1; m->eval();
  }
  m->clk_i = 0; m->eval();

  for (u64 c = 0; c < cycles; c++) {
    m->rst_ni = 1;
    int sfe = 0;
    if (rnd() % 400 == 0) {
      sfe = 3;
      if (rnd() & 1) ver[rnd() & 3]++;
    } else if (rnd() % 600 == 0) {
      sfe = 1 + (rnd() & 1);
    }
    if (sfe) st.sfences++;

    for (int h = 0; h < 2; h++) {
      if (since_satp[h] < 9) since_satp[h]++;
      if (rnd() % 80 == 0) {
        int o = ix[h];
        bool s = sv[h];
        if (rnd() % 8 == 0) sv[h] = !sv[h];
        else ix[h] = rnd() & 3;
        if (o != ix[h] || s != sv[h]) {
          since_satp[h] = 0;
          if (pst) st.satp_in_walk++;
        }
      }
      if (rnd() % 60 == 0) ipriv[h] = rnd_priv();
      if (rnd() % 60 == 0) dpriv[h] = rnd_priv();
      if (rnd() % 50 == 0) sum[h] ^= 1;
      if (rnd() % 50 == 0) mxr[h] ^= 1;
    }

    // Lookups stop on the cycle satp changes and around SFENCE.VMA, as the
    // pipeline does
    uint8_t lv = 0;
    for (int k = 0; k < 4; k++) {
      int h = k & 1;
      if (rnd() % 60 == 0) { va[k] = new_va(); age[k] = 0; }
      if (since_satp[h] > 0 && !(((sfe | sfp) >> h) & 1) && rnd() % 8) lv |= 1 << k;
    }
    uint8_t is_store = rnd() & 3;

    m->itlb_lookup_valid_i = m->itlb_lookup_valid_nostall_i = lv & 3;
    m->dtlb_lookup_valid_i = lv >> 2;
    m->dtlb_is_store_i = is_store;
    m->itlb_priv_i = ipriv[0] | (ipriv[1] << 2);
    m->dtlb_priv_i = dpriv[0] | (dpriv[1] << 2);
    m->mstatus_sum_i = sum[0] | (sum[1] << 1);
    m->mstatus_mxr_i = mxr[0] | (mxr[1] << 1);
    m->sfence_flush_i = sfe;
    u64 ma = 0;
    for (int h = 0; h < 2; h++) {
      put(&m->itlb_vaddr_w_i[0], h * 62, 62, va[h] >> 2);
      put(&m->dtlb_vaddr_w_i[0], h * 62, 62, va[2 + h] >> 2);
      put(&m->satp_i[0], h * 64, 64,
          ((u64)(sv[h] ? 8 : 0) << 60) | (asids[ix[h]] << 44) | (0x80010 + ix[h]));
      ma |= (((u64)(sv[h] ? 8 : 0) << 16) | asids[ix[h]]) << (20 * h);
    }
    m->satp_itlb_ma_i = m->satp_dtlb_ma_i = ma;
    bool rv = pst == 2 && pd == 0;
    m->ptw_mem_req_ready_i = rdy;
    m->ptw_mem_resp_valid_i = rv;
    m->ptw_mem_resp_data_i = rv ? mem(pa) : 0;
    m->ptw_mem_resp_err_i = 0;
    m->eval();

    for (int k = 0; k < 4; k++) {
      if (!((lv >> k) & 1)) continue;
      int h = k & 1;
      bool fetch = k < 2;
      bool store = !fetch && ((is_store >> h) & 1);
      int priv = fetch ? ipriv[h] : dpriv[h];
      bool hit = ((fetch ? m->itlb_hit_o : m->dtlb_hit_o) >> h) & 1;
      bool pf = ((fetch ? m->itlb_page_fault_o : m->dtlb_page_fault_o) >> h) & 1;
      bool af = ((fetch ? m->itlb_acc_fault_o : m->dtlb_acc_fault_o) >> h) & 1;
      bool cok = !fetch && ((m->dtlb_cached_ok_o >> h) & 1);
      if (!hit) {
        if ((u64)++age[k] > st.max_miss_age) st.max_miss_age = age[k];
        if (cok) {
          if (st.bad++ < 5)
            printf("BAD seed=%lu c=%lu k=%d va=%lx cached_ok on a miss\n",
                   (unsigned long)seed, (unsigned long)c, k, (unsigned long)va[k]);
        }
        continue;
      }
      u64 p = get(fetch ? &m->itlb_paddr_w_o[0] : &m->dtlb_paddr_w_o[0], h * 38, 38) << 2;

      bool fault = false;
      u64 exp_pa = va[k] & 0xffffffffffull;  // bare mode and M-mode
      if (sv[h] && priv != 3) {
        u64 e = leaf(ix[h], (va[k] >> 12) & 0x7ffffff);
        bool invalid = !(e & PTE_V) || ((e & PTE_W) && !(e & PTE_R)) ||
                       !(e & (PTE_R | PTE_X));
        bool priv_bad = priv == 0 ? !(e & PTE_U)
                                  : ((e & PTE_U) && (fetch || !sum[h]));
        bool acc_bad = fetch ? !(e & PTE_X)
                     : store ? !((e & PTE_W) && (e & PTE_D))
                             : !((e & PTE_R) || (mxr[h] && (e & PTE_X)));
        fault = invalid || !(e & PTE_A) || priv_bad || acc_bad;
        exp_pa = ((e >> 10) << 12) | (va[k] & 0xfff);
        st.hits++;
        if (fault) {
          st.faults++;
          if (!invalid) st.perm_faults++;
        }
      }
      bool bad = pf != fault || af || (!fault && p != exp_pa);
      if (!fetch) {
        bool unc = (m->dtlb_is_uncached_o >> h) & 1;
        bad = bad || (!fault && unc != !in_ddr(exp_pa)) ||
              cok != (!fault && in_ddr(exp_pa));
      }
      if (bad) {
        if (st.bad++ < 5)
          printf("BAD seed=%lu c=%lu k=%d va=%lx root=%d sv=%d priv=%d sum=%d mxr=%d st=%d "
                 "pa=%lx exp=%lx pf=%d exp_pf=%d af=%d cached_ok=%d\n",
                 (unsigned long)seed, (unsigned long)c, k, (unsigned long)va[k], ix[h], sv[h],
                 priv, sum[h], mxr[h], store, (unsigned long)p, (unsigned long)exp_pa,
                 pf, fault, af, cok);
      }
      if (rnd() % 3 == 0) va[k] = new_va();
      age[k] = 0;
    }

    // The read port answers as sukuna_l2_arbiter does: ready is high for one
    // cycle, one cycle after valid was seen
    bool next_rdy = false;
    if (pst == 2) {
      if (pd == 0) pst = 0; else pd--;
    } else if (pst == 1) {
      pst = 2;
      pd = 1 + rnd() % 6;
    } else if (m->ptw_mem_req_valid_o && rnd() % 3) {
      next_rdy = true;
      pst = 1;
      pa = (u64)m->ptw_mem_req_paddr_w_o << 2;
      st.walks++;
    }
    sfp = sfe;
    m->clk_i = 1; m->eval();
    m->clk_i = 0;
    rdy = next_rdy;
  }

  printf("seed=%lu cycles=%lu sv39_hits=%lu faults=%lu perm_faults=%lu ptw_reads=%lu "
         "satp_change_in_walk=%lu sfence=%lu max_miss_age=%lu bad=%lu\n",
         (unsigned long)seed, (unsigned long)cycles, (unsigned long)st.hits,
         (unsigned long)st.faults, (unsigned long)st.perm_faults, (unsigned long)st.walks,
         (unsigned long)st.satp_in_walk, (unsigned long)st.sfences,
         (unsigned long)st.max_miss_age, (unsigned long)st.bad);
  m->final();
  delete m;

  // The walker must keep running and every kind of outcome must be seen
  bool active = st.walks > cycles / 28 && st.hits > cycles / 66 &&
                st.perm_faults > cycles / 200 && st.faults > st.perm_faults &&
                st.hits > st.faults && st.satp_in_walk > cycles / 250 &&
                st.sfences > cycles / 500 && st.max_miss_age < 2000;
  if (!active) printf("ACTIVITY FAIL seed=%lu\n", (unsigned long)seed);
  return st.bad == 0 && active;
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  u64 seeds = 8, cycles = 500000;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+seeds=", 7)) seeds = strtoull(argv[i] + 7, 0, 0);
    else if (!strncmp(argv[i], "+cycles=", 8)) cycles = strtoull(argv[i] + 8, 0, 0);
  }
  bool ok = true;
  for (u64 s = 1; s <= seeds; s++) ok = run(s, cycles) && ok;
  printf("MMU ORACLE %s\n", ok ? "PASS" : "FAIL");
  return ok ? 0 : 1;
}
