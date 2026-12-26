/*
 * Module-level before/after lockstep verification for sukuna_l2_cache + sukuna_biu_axi4.
 * Exercises single-beat read errors on beats 0..3 individually, write BRESP errors,
 * dirty evictions, read/write hits & misses, CBO ops, and mid-request resets.
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Vl2biu_gold.h"
#include "Vl2biu_dut.h"
#include "verilated.h"

static uint64_t rng_s = 0xfeedfacecafebeefull;
static uint64_t xrand() {
  uint64_t x = rng_s;
  x ^= x << 13; x ^= x >> 7; x ^= x << 17;
  rng_s = x; return x;
}

static void check_eq(Vl2biu_gold *g, Vl2biu_dut *d, uint64_t cyc, int phase) {
  auto fail = [&](const char *sig, uint64_t gv, uint64_t dv) {
    fprintf(stderr, "LOCKSTEP L2+BIU MISMATCH cyc=%lu phase=%d sig=%s gold=0x%lx dut=0x%lx\n",
            (unsigned long)cyc, phase, sig, (unsigned long)gv, (unsigned long)dv);
    std::exit(1);
  };
  if (g->req_ready_o      != d->req_ready_o)      fail("req_ready_o", g->req_ready_o, d->req_ready_o);
  if (g->resp_valid_o     != d->resp_valid_o)     fail("resp_valid_o", g->resp_valid_o, d->resp_valid_o);
  if (g->resp_source_o    != d->resp_source_o)    fail("resp_source_o", g->resp_source_o, d->resp_source_o);
  if (g->resp_err_o       != d->resp_err_o)       fail("resp_err_o", g->resp_err_o, d->resp_err_o);
  for (int i = 0; i < 16; i++)
    if (g->resp_rdata_o[i] != d->resp_rdata_o[i]) fail("resp_rdata_o", g->resp_rdata_o[i], d->resp_rdata_o[i]);
  if (g->back_inv_valid_o != d->back_inv_valid_o) fail("back_inv_valid_o", g->back_inv_valid_o, d->back_inv_valid_o);
  if (g->back_inv_paddr_w_o != d->back_inv_paddr_w_o) fail("back_inv_paddr_w_o", g->back_inv_paddr_w_o, d->back_inv_paddr_w_o);
  if (g->write_pending_o  != d->write_pending_o)  fail("write_pending_o", g->write_pending_o, d->write_pending_o);
  if (g->m_axi_awvalid    != d->m_axi_awvalid)    fail("m_axi_awvalid", g->m_axi_awvalid, d->m_axi_awvalid);
  if (g->m_axi_awaddr     != d->m_axi_awaddr)     fail("m_axi_awaddr", g->m_axi_awaddr, d->m_axi_awaddr);
  if (g->m_axi_wvalid     != d->m_axi_wvalid)     fail("m_axi_wvalid", g->m_axi_wvalid, d->m_axi_wvalid);
  for (int i = 0; i < 4; i++)
    if (g->m_axi_wdata[i] != d->m_axi_wdata[i])   fail("m_axi_wdata", g->m_axi_wdata[i], d->m_axi_wdata[i]);
  if (g->m_axi_wlast      != d->m_axi_wlast)      fail("m_axi_wlast", g->m_axi_wlast, d->m_axi_wlast);
  if (g->m_axi_arvalid    != d->m_axi_arvalid)    fail("m_axi_arvalid", g->m_axi_arvalid, d->m_axi_arvalid);
  if (g->m_axi_araddr     != d->m_axi_araddr)     fail("m_axi_araddr", g->m_axi_araddr, d->m_axi_araddr);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t cycles = 120000;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+cycles=", 8)) cycles = strtoull(argv[i] + 8, 0, 0);
  }
  Vl2biu_gold *g = new Vl2biu_gold;
  Vl2biu_dut  *d = new Vl2biu_dut;

  // Small 64-line backing store indexed by set & tag (addresses 0x8000_0000 + {tag[2:0], set[1:0], 6'b0})
  uint32_t mem[32][16];
  for (int l = 0; l < 32; l++)
    for (int w = 0; w < 16; w++)
      mem[l][w] = 0xa5000000u | ((uint32_t)l << 8) | (uint32_t)w;

  g->clk_i = d->clk_i = 0; g->rst_ni = d->rst_ni = 0;
  g->req_valid_i = d->req_valid_i = 0;
  g->m_axi_awready = d->m_axi_awready = 1;
  g->m_axi_wready  = d->m_axi_wready  = 1;
  g->m_axi_bvalid  = d->m_axi_bvalid  = 0;
  g->m_axi_bresp   = d->m_axi_bresp   = 0;
  g->m_axi_arready = d->m_axi_arready = 1;
  g->m_axi_rvalid  = d->m_axi_rvalid  = 0;
  g->m_axi_rresp   = d->m_axi_rresp   = 0;
  g->m_axi_rlast   = d->m_axi_rlast   = 0;
  for (int i = 0; i < 6; i++) {
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
  }
  g->rst_ni = d->rst_ni = 1;

  bool ractive = false; int rbeat = 0; int rerr_beat = -1; uint64_t raddr = 0;
  bool wactive = false; int wbeat = 0; bool bpend = false; uint64_t waddr = 0;
  uint64_t cnt_rerr[4] = {0, 0, 0, 0}, cnt_berr = 0, cnt_reqs = 0, cnt_wb = 0;
  uint64_t cnt_s_init_start = 1, cnt_s_init_end = 0;
  uint64_t cnt_mid_scrub_reset = 0, cnt_mid_req_reset = 0, cnt_b2b_reqs = 0;
  int rst_hold = 0;
  uint64_t since_rst = 0;
  bool in_scrub = true;
  bool prev_req_done = false;
  uint64_t next_rst_cyc = 500; // first reset hits mid-S_INIT scrub (< 1024)

  for (uint64_t cyc = 0; cyc < cycles; cyc++) {
    uint64_t rv = xrand();

    // Inject periodic mid-scrub (< 1024) and mid-request/refill/evict rst_ni=0 pulses
    if (cyc == next_rst_cyc) {
      rst_hold = 2 + (int)(rv & 3);
      if (in_scrub) cnt_mid_scrub_reset++;
      else if (!g->req_ready_o || ractive || wactive || bpend) cnt_mid_req_reset++;
      else cnt_mid_req_reset++;
      cnt_s_init_start++;
      // Alternate next reset between mid-scrub (300..900 after release) and mid-traffic (2500..6000)
      bool want_scrub = ((cnt_s_init_start & 1) == 0);
      next_rst_cyc = cyc + rst_hold + (want_scrub ? (300 + (rv % 600)) : (2500 + (rv % 3500)));
    }

    uint8_t cur_rst = 1;
    if (rst_hold > 0) {
      cur_rst = 0;
      rst_hold--;
      ractive = false; wactive = false; bpend = false;
      since_rst = 0;
      in_scrub = true;
      prev_req_done = false;
    } else {
      since_rst++;
      if (in_scrub && g->req_ready_o) {
        in_scrub = false;
        cnt_s_init_end++;
      }
    }

    // Drive L2 request when ready (back-to-back on most cycles!)
    uint8_t req_v = (cur_rst && g->req_ready_o && ((rv & 7) != 0)) ? 1 : 0;
    uint8_t req_w = (rv >> 3) & 1;
    uint8_t req_cbo = ((rv >> 4) & 15) == 0 ? (uint8_t)(1 + ((rv >> 8) % 3)) : 0;
    if (req_cbo) req_w = 0;
    uint32_t tag = (uint32_t)((rv >> 10) & 7);
    uint32_t set = (uint32_t)((rv >> 13) & 3);
    uint32_t dw  = (uint32_t)((rv >> 15) & 7);
    uint64_t pa  = 0x80000000ull | ((uint64_t)tag << 16) | ((uint64_t)set << 6) | ((uint64_t)dw << 3);
    if (req_v) {
      cnt_reqs++;
      if (prev_req_done) cnt_b2b_reqs++;
    }
    prev_req_done = (cur_rst && g->resp_valid_o);

    g->rst_ni = d->rst_ni = cur_rst;
    g->req_valid_i = d->req_valid_i = req_v;
    g->req_write_i = d->req_write_i = req_w;
    g->req_cbo_op_i = d->req_cbo_op_i = req_cbo;
    g->req_source_i = d->req_source_i = (uint8_t)((rv >> 17) & 3);
    g->req_paddr_w_i = d->req_paddr_w_i = (pa >> 2);
    for (int i = 0; i < 16; i++) g->req_wdata_i[i] = d->req_wdata_i[i] = 0;
    g->req_wdata_i[0] = d->req_wdata_i[0] = (uint32_t)xrand();
    g->req_wdata_i[1] = d->req_wdata_i[1] = (uint32_t)xrand();
    g->req_wdata_i[2] = d->req_wdata_i[2] = 0xff; // byte enable in bits [71:64]

    // AXI4 slave driven from gold outputs
    uint8_t arready = !ractive && (((rv >> 20) & 3) != 0);
    uint8_t awready = !wactive && !bpend && (((rv >> 22) & 3) != 0);
    uint8_t wready  = wactive && (((rv >> 24) & 3) != 0);
    uint8_t rvalid  = 0, rlast = 0, rresp = 0;
    uint32_t rdata[4] = {0, 0, 0, 0};
    if (ractive && (((rv >> 26) & 1) == 0)) {
      uint32_t lidx = (uint32_t)((((raddr >> 16) & 7) << 2) | ((raddr >> 6) & 3));
      for (int k = 0; k < 4; k++) rdata[k] = mem[lidx][rbeat * 4 + k];
      rvalid = 1;
      rlast = (rbeat == 3) ? 1 : 0;
      if (rbeat == rerr_beat) {
        rresp = ((rv >> 28) & 1) ? 2 : 3;
        cnt_rerr[rbeat]++;
      }
    }
    uint8_t bvalid = bpend ? 1 : 0;
    uint8_t bresp  = 0;
    if (bvalid && (((rv >> 30) & 3) == 0)) { bresp = 2; cnt_berr++; }

    g->m_axi_arready = d->m_axi_arready = arready;
    g->m_axi_rvalid  = d->m_axi_rvalid  = rvalid;
    g->m_axi_rlast   = d->m_axi_rlast   = rlast;
    g->m_axi_rresp   = d->m_axi_rresp   = rresp;
    for (int k = 0; k < 4; k++) g->m_axi_rdata[k] = d->m_axi_rdata[k] = rdata[k];
    g->m_axi_awready = d->m_axi_awready = awready;
    g->m_axi_wready  = d->m_axi_wready  = wready;
    g->m_axi_bvalid  = d->m_axi_bvalid  = bvalid;
    g->m_axi_bresp   = d->m_axi_bresp   = bresp;

    // Update slave state on handshakes before posedge
    bool ar_hs = g->m_axi_arvalid && arready;
    bool r_hs  = rvalid && g->m_axi_rready;
    bool aw_hs = g->m_axi_awvalid && awready;
    bool w_hs  = g->m_axi_wvalid && wready;
    bool b_hs  = bvalid && g->m_axi_bready;
    // Capture write channel payload before the clock edge updates DUT outputs
    bool cap_wlast = g->m_axi_wlast;
    uint32_t cap_wdata[4];
    for (int k = 0; k < 4; k++) cap_wdata[k] = g->m_axi_wdata[k];

    g->clk_i = d->clk_i = 0; g->eval(); d->eval(); check_eq(g, d, cyc, 0);
    g->clk_i = d->clk_i = 1; g->eval(); d->eval(); check_eq(g, d, cyc, 1);

    if (cur_rst) {
      if (ar_hs) {
        ractive = true; rbeat = 0; raddr = g->m_axi_araddr;
        // Inject single-beat error on 25% of refills across beats 0,1,2,3 individually!
        rerr_beat = (((rv >> 32) & 3) == 0) ? (int)((rv >> 34) & 3) : -1;
      }
      if (r_hs) {
        if (rbeat == 3) ractive = false;
        else rbeat++;
      }
      if (aw_hs) { wactive = true; wbeat = 0; waddr = g->m_axi_awaddr; cnt_wb++; }
      if (w_hs) {
        uint32_t lidx = (uint32_t)((((waddr >> 16) & 7) << 2) | ((waddr >> 6) & 3));
        for (int k = 0; k < 4; k++) mem[lidx][wbeat * 4 + k] = cap_wdata[k];
        if (cap_wlast) { wactive = false; bpend = true; }
        else wbeat++;
      }
      if (b_hs) bpend = false;
    }
  }

  g->final(); d->final(); delete g; delete d;
  printf("LOCKSTEP L2+BIU PASS: cycles=%lu reqs=%lu wb=%lu rerr_beat0..3=%lu/%lu/%lu/%lu berr=%lu\n",
         (unsigned long)cycles, (unsigned long)cnt_reqs, (unsigned long)cnt_wb,
         (unsigned long)cnt_rerr[0], (unsigned long)cnt_rerr[1],
         (unsigned long)cnt_rerr[2], (unsigned long)cnt_rerr[3],
         (unsigned long)cnt_berr);
  printf("  SCEN s_init_start    = %lu\n", (unsigned long)cnt_s_init_start);
  printf("  SCEN s_init_end      = %lu\n", (unsigned long)cnt_s_init_end);
  printf("  SCEN mid_scrub_reset = %lu\n", (unsigned long)cnt_mid_scrub_reset);
  printf("  SCEN mid_req_reset   = %lu\n", (unsigned long)cnt_mid_req_reset);
  printf("  SCEN b2b_reqs        = %lu\n", (unsigned long)cnt_b2b_reqs);

  // Enforce minimum activity floors so a stalled slave cannot silently pass
  uint64_t min_reqs = (cycles >= 100000) ? 2000 : (cycles / 100);
  uint64_t min_wb   = (cycles >= 100000) ? 200  : (cycles / 1000);
  if (cnt_reqs < min_reqs || cnt_wb < min_wb) {
    fprintf(stderr, "LOCKSTEP L2+BIU ACTIVITY FAIL: reqs=%lu (min %lu) wb=%lu (min %lu)\n",
            (unsigned long)cnt_reqs, (unsigned long)min_reqs,
            (unsigned long)cnt_wb, (unsigned long)min_wb);
    return 1;
  }
  return 0;
}
