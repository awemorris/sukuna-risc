/*
 * Module-level before/after lockstep verification for sukuna_uncached_ctrl
 * across NUM_HARTS = 1, 2, 3 (compile with -DNH=1/2/3).
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Vunc_gold.h"
#include "Vunc_dut.h"
#include "verilated.h"

#ifndef NH
#define NH 2
#endif

static uint64_t rng_s = 0x123456789abcdef1ull;
static uint64_t xrand() {
  uint64_t x = rng_s;
  x ^= x << 13; x ^= x >> 7; x ^= x << 17;
  rng_s = x; return x;
}

template <typename T>
static void set_pa_vec(T &dst, const uint64_t pa[NH]) {
#if NH == 1
  dst = (pa[0] >> 2) & ((1ull << 38) - 1);
#else
  uint32_t words[4] = {0, 0, 0, 0};
  for (int h = 0; h < NH; h++) {
    uint64_t w = (pa[h] >> 2) & ((1ull << 38) - 1);
    int bit = h * 38;
    for (int b = 0; b < 38; b++) {
      if ((w >> b) & 1ull) words[(bit + b) / 32] |= (1u << ((bit + b) % 32));
    }
  }
  for (int i = 0; i < (NH * 38 + 31) / 32; i++) dst[i] = words[i];
#endif
}

template <typename T>
static void set_wdata_vec(T &dst, const uint64_t wd[NH]) {
#if NH == 1
  dst = wd[0];
#else
  for (int h = 0; h < NH; h++) {
    dst[2 * h]     = (uint32_t)(wd[h] & 0xffffffffull);
    dst[2 * h + 1] = (uint32_t)(wd[h] >> 32);
  }
#endif
}

static void check_eq(Vunc_gold *g, Vunc_dut *d, uint64_t cyc, int phase) {
  auto fail = [&](const char *sig, uint64_t gv, uint64_t dv) {
    fprintf(stderr, "LOCKSTEP UNC(NH=%d) MISMATCH cyc=%lu phase=%d sig=%s gold=0x%lx dut=0x%lx\n",
            NH, (unsigned long)cyc, phase, sig, (unsigned long)gv, (unsigned long)dv);
    std::exit(1);
  };
  if (g->core_req_ready_o  != d->core_req_ready_o)  fail("core_req_ready_o", g->core_req_ready_o, d->core_req_ready_o);
  if (g->core_resp_valid_o != d->core_resp_valid_o) fail("core_resp_valid_o", g->core_resp_valid_o, d->core_resp_valid_o);
  if (g->core_resp_err_o   != d->core_resp_err_o)   fail("core_resp_err_o", g->core_resp_err_o, d->core_resp_err_o);
#if NH == 1
  if (g->core_resp_rdata_o != d->core_resp_rdata_o) fail("core_resp_rdata_o", g->core_resp_rdata_o, d->core_resp_rdata_o);
#else
  for (int i = 0; i < NH * 2; i++)
    if (g->core_resp_rdata_o[i] != d->core_resp_rdata_o[i]) fail("core_resp_rdata_o", g->core_resp_rdata_o[i], d->core_resp_rdata_o[i]);
#endif
  if (g->mmio_req_valid_o != d->mmio_req_valid_o) fail("mmio_req_valid_o", g->mmio_req_valid_o, d->mmio_req_valid_o);
  if (g->mmio_req_write_o != d->mmio_req_write_o) fail("mmio_req_write_o", g->mmio_req_write_o, d->mmio_req_write_o);
  if (g->mmio_req_addr_o  != d->mmio_req_addr_o)  fail("mmio_req_addr_o",  g->mmio_req_addr_o,  d->mmio_req_addr_o);
  if (g->mmio_req_wdata_o != d->mmio_req_wdata_o) fail("mmio_req_wdata_o", g->mmio_req_wdata_o, d->mmio_req_wdata_o);
  if (g->mmio_req_wstrb_o != d->mmio_req_wstrb_o) fail("mmio_req_wstrb_o", g->mmio_req_wstrb_o, d->mmio_req_wstrb_o);
  if (g->ext_req_valid_o  != d->ext_req_valid_o)  fail("ext_req_valid_o",  g->ext_req_valid_o,  d->ext_req_valid_o);
  if (g->ext_req_write_o  != d->ext_req_write_o)  fail("ext_req_write_o",  g->ext_req_write_o,  d->ext_req_write_o);
  if (g->ext_req_addr_o   != d->ext_req_addr_o)   fail("ext_req_addr_o",   g->ext_req_addr_o,   d->ext_req_addr_o);
  if (g->ext_req_wdata_o  != d->ext_req_wdata_o)  fail("ext_req_wdata_o",  g->ext_req_wdata_o,  d->ext_req_wdata_o);
  if (g->ext_req_wstrb_o  != d->ext_req_wstrb_o)  fail("ext_req_wstrb_o",  g->ext_req_wstrb_o,  d->ext_req_wstrb_o);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t cycles = 100000;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+cycles=", 8)) cycles = strtoull(argv[i] + 8, 0, 0);
  }
  const uint64_t addr_pool[8] = {
    0x000000000200bff8ull, // CLINT (on-chip)
    0x000000000c000004ull, // PLIC (on-chip)
    0x0000000010000000ull, // UART (ext)
    0x0000000060000000ull, // Ext MMIO
    0x0000000402000000ull, // >4GiB with low32=0x0200_0000 (MUST be ext!)
    0x000000040c000000ull, // >4GiB with low32=0x0c00_0000 (MUST be ext!)
    0x000000010200bff8ull, // >4GiB bit32=1 (MUST be ext!)
    0x0000000000000000ull  // 0 (ext)
  };

  Vunc_gold *g = new Vunc_gold;
  Vunc_dut  *d = new Vunc_dut;
  g->clk_i = d->clk_i = 0; g->rst_ni = d->rst_ni = 0;
  for (int i = 0; i < 4; i++) {
    g->clk_i = d->clk_i = 1; g->eval(); d->eval();
    g->clk_i = d->clk_i = 0; g->eval(); d->eval();
  }
  g->rst_ni = d->rst_ni = 1;

  uint64_t cnt_both_valid = 0, cnt_over4g = 0, cnt_zero_valid = 0;
  for (uint64_t cyc = 0; cyc < cycles; cyc++) {
    uint64_t r0 = xrand(), r1 = xrand();
    uint8_t vmask = (uint8_t)(r0 & ((1u << NH) - 1));
    uint8_t wmask = (uint8_t)((r0 >> 4) & ((1u << NH) - 1));
    uint64_t pa[NH], wd[NH];
    uint32_t be = 0;
    for (int h = 0; h < NH; h++) {
      pa[h] = addr_pool[(r0 >> (8 + 3 * h)) & 7];
      wd[h] = xrand();
      be |= ((uint32_t)(1u << ((r1 >> (3 * h)) & 7))) << (8 * h);
      if (((vmask >> h) & 1) && pa[h] >= 0x100000000ull) cnt_over4g++;
    }
    if (NH >= 2 && (vmask & 3) == 3) cnt_both_valid++;
    if (vmask == 0) cnt_zero_valid++;

    g->core_req_valid_i = d->core_req_valid_i = vmask;
    g->core_req_write_i = d->core_req_write_i = wmask;
    g->core_req_op_i    = d->core_req_op_i    = 0;
    g->core_req_byte_en_i = d->core_req_byte_en_i = be;
    set_pa_vec(g->core_req_paddr_w_i, pa);
    set_pa_vec(d->core_req_paddr_w_i, pa);
    set_wdata_vec(g->core_req_wdata_i, wd);
    set_wdata_vec(d->core_req_wdata_i, wd);
    g->mmio_req_ready_i = d->mmio_req_ready_i = (r1 >> 24) & 1;
    g->mmio_resp_valid_i = d->mmio_resp_valid_i = ((r1 >> 25) & 3) == 0;
    g->mmio_resp_rdata_i = d->mmio_resp_rdata_i = xrand();
    g->ext_req_ready_i  = d->ext_req_ready_i  = (r1 >> 28) & 1;
    g->ext_resp_valid_i = d->ext_resp_valid_i = ((r1 >> 29) & 3) == 0;
    g->ext_resp_rdata_i = d->ext_resp_rdata_i = xrand();
    g->ext_resp_err_i   = d->ext_resp_err_i   = (r1 >> 31) & 1;

    g->clk_i = d->clk_i = 0; g->eval(); d->eval(); check_eq(g, d, cyc, 0);
    g->clk_i = d->clk_i = 1; g->eval(); d->eval(); check_eq(g, d, cyc, 1);
  }
  g->final(); d->final(); delete g; delete d;
  printf("LOCKSTEP UNC(NH=%d) PASS: cycles=%lu both_valid=%lu over4g=%lu zero_valid=%lu\n",
         NH, (unsigned long)cycles, (unsigned long)cnt_both_valid,
         (unsigned long)cnt_over4g, (unsigned long)cnt_zero_valid);
  return 0;
}
