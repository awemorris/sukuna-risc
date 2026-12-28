/*
 * Consolidated Sukuna RISC Regression Harness
 * AXI4 slave matching mp_soc_xbar.v memory map:
 *   0x8000_0000 .. 0x80EF_FFFF : 15 MiB DDR4 RAM (OKAY)
 *   0x80F0_0000 .. 0x80FF_FFFF : 1 MiB DDR4 Fault Window (answers DECERR on cache-line refill)
 *   0x1000_0000 W byte         : console char
 *   0x1000_0100 W 64-bit       : report value ("R <hex>")
 *   0x1000_0108 W 64-bit       : exit test with status
 *   0x1000_0110 W 32-bit       : drive ext_irq_i
 *   0x1000_0200 .. 0x1000_02FF : answers SLVERR (uncached access fault test)
 *   0x0_C000_0000 .. 0x0_C000_0FFF : unmapped (answers DECERR on both uncached & burst)
 *   0x4_0000_0000 .. 0x7_FFFF_FFFF : PCIe 64-bit MMIO window (flags error on cache-line burst)
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "Vsukuna_top.h"
#include "verilated.h"

static const uint64_t RAM_BASE   = 0x80000000ull;
static const uint64_t RAM_SIZE   = 15ull << 20;
static const uint64_t FAULT_BASE = 0x80F00000ull;
static const uint64_t FAULT_END  = 0x81000000ull;

static std::vector<uint8_t> ram(RAM_SIZE);
static uint64_t lfsr = 0x1234567887654321ull;
static uint64_t noise() { lfsr ^= lfsr << 13; lfsr ^= lfsr >> 7; lfsr ^= lfsr << 17; return lfsr; }

static uint8_t rd8(uint64_t a) {
  if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE) return ram[a - RAM_BASE];
  return 0;
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  std::string bin;
  uint64_t maxc = 4000000;
  int rdelay = 3;
  int scramble = 0;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+bin=", 5)) bin = argv[i] + 5;
    else if (!strncmp(argv[i], "+max=", 5)) maxc = strtoull(argv[i] + 5, 0, 0);
    else if (!strncmp(argv[i], "+rdelay=", 8)) rdelay = atoi(argv[i] + 8);
    else if (!strcmp(argv[i], "+scramble")) scramble = 1;
  }
  FILE *f = fopen(bin.c_str(), "rb");
  if (!f) { fprintf(stderr, "ERROR: cannot open %s\n", bin.c_str()); return 2; }
  size_t n = fread(ram.data(), 1, RAM_SIZE, f);
  fclose(f);
  (void)n;

  Vsukuna_top *u = new Vsukuna_top;
  bool arready = true, rvalid = false, rlast = false, awready = true, wready = false, bvalid = false;
  int rresp = 0, bresp = 0;
  uint64_t rbeat[2] = {0, 0};
  int rstate = 0, rcnt = 0, rlen = 0, rsize = 0, rbeatno = 0;
  uint64_t raddr = 0;
  int wstate = 0, wsize = 0, wbeatno = 0, wwait = 0;
  uint64_t waddr = 0;
  bool done = false;
  uint64_t exit_code = 0;
  uint32_t ext_irq = 0;
  int bad_bursts = 0;
  uint32_t ext_ar_cnt = 0, ext_aw_cnt = 0;
  uint64_t cycles = 0;

  u->clk_i = 0; u->rst_ni = 1; u->enable_i = 1; u->ext_irq_i = 0;
  u->m_axi_arready = 0; u->m_axi_rvalid = 0; u->m_axi_awready = 0; u->m_axi_wready = 0; u->m_axi_bvalid = 0;
  u->eval();
  u->rst_ni = 0; u->eval();
  for (int i = 0; i < 8; i++) { u->clk_i = 1; u->eval(); u->clk_i = 0; u->eval(); }
  u->rst_ni = 1;

  while (!done && cycles < maxc) {
    bool ar_hs = u->m_axi_arvalid && arready;
    bool r_hs  = rvalid && u->m_axi_rready;
    bool aw_hs = u->m_axi_awvalid && awready;
    bool w_hs  = u->m_axi_wvalid && wready;
    bool b_hs  = bvalid && u->m_axi_bready;

    bool n_arready = arready, n_rvalid = rvalid, n_rlast = rlast;
    int n_rresp = rresp;
    uint64_t n_rbeat[2] = {rbeat[0], rbeat[1]};

    if (ar_hs && u->m_axi_arlen != 0 && !(u->m_axi_araddr >= RAM_BASE && u->m_axi_araddr < FAULT_END)) {
      fprintf(stderr, "TB ERROR: cache-line read burst outside DDR at 0x%lx\n", (unsigned long)u->m_axi_araddr);
      bad_bursts++;
    }
    if (aw_hs && u->m_axi_awlen != 0 && !(u->m_axi_awaddr >= RAM_BASE && u->m_axi_awaddr < FAULT_END)) {
      fprintf(stderr, "TB ERROR: cache-line write burst outside DDR at 0x%lx\n", (unsigned long)u->m_axi_awaddr);
      bad_bursts++;
    }

    if (ar_hs) {
      if (!(u->m_axi_araddr >= RAM_BASE && u->m_axi_araddr < FAULT_END) &&
          !(u->m_axi_araddr >= 0x10000100ull && u->m_axi_araddr < 0x10000120ull)) {
        ext_ar_cnt++;
      }
      raddr = u->m_axi_araddr; rlen = u->m_axi_arlen; rsize = u->m_axi_arsize; rcnt = rdelay; rbeatno = 0; rstate = 1; n_arready = false;
    }
    if (r_hs) { n_rvalid = false; n_rlast = false; if (rbeatno > rlen) { rstate = 0; n_arready = true; } }
    if (rstate == 1 && !ar_hs && (!rvalid || r_hs) && rbeatno <= rlen) {
      if (rcnt > 0) rcnt--;
      else {
        uint64_t base = (rsize == 4 ? (raddr & ~15ull) + 16ull * rbeatno : (raddr & ~15ull));
        for (int k = 0; k < 2; k++) {
          uint64_t v = 0;
          for (int b = 0; b < 8; b++) v |= (uint64_t)rd8(base + 8 * k + b) << (8 * b);
          n_rbeat[k] = v;
        }
        if ((raddr & ~7ull) == 0x10000118ull) {
          n_rbeat[1] = ((uint64_t)ext_aw_cnt << 32) | (uint64_t)ext_ar_cnt;
        }
        bool is_slverr = ((raddr & ~0xffull) == 0x10000200ull);
        bool is_decerr = ((raddr >= FAULT_BASE && raddr < FAULT_END) ||
                          (raddr >= 0xC0000000ull && raddr < 0xC0001000ull));
        n_rresp = is_slverr ? 2 : (is_decerr ? 3 : 0);
        n_rvalid = true;
        n_rlast = (rbeatno == rlen);
        rbeatno++;
      }
    }

    bool n_awready = awready, n_wready = wready, n_bvalid = bvalid;
    int n_bresp = bresp;
    if (aw_hs) {
      if (!(u->m_axi_awaddr >= RAM_BASE && u->m_axi_awaddr < FAULT_END) &&
          !(u->m_axi_awaddr >= 0x10000100ull && u->m_axi_awaddr < 0x10000120ull)) {
        ext_aw_cnt++;
      }
      waddr = u->m_axi_awaddr; wsize = u->m_axi_awsize; wbeatno = 0; n_awready = false; n_wready = true; wstate = 1;
    }
    if (w_hs) {
      uint64_t base = (wsize == 4 ? (waddr & ~15ull) + 16ull * wbeatno : (waddr & ~15ull));
      uint64_t d[2] = { (uint64_t)u->m_axi_wdata[0] | ((uint64_t)u->m_axi_wdata[1] << 32),
                        (uint64_t)u->m_axi_wdata[2] | ((uint64_t)u->m_axi_wdata[3] << 32) };
      uint32_t strb = u->m_axi_wstrb;
      if (base >= RAM_BASE && base < RAM_BASE + RAM_SIZE) {
        for (int b = 0; b < 16; b++) if ((strb >> b) & 1) ram[base + b - RAM_BASE] = (uint8_t)(d[b / 8] >> (8 * (b % 8)));
      } else {
        int first = -1, cnt = 0; uint64_t v = 0;
        for (int b = 0; b < 16; b++) if ((strb >> b) & 1) { if (first < 0) first = b; v |= (uint64_t)((d[b / 8] >> (8 * (b % 8))) & 0xff) << (8 * cnt); cnt++; }
        if (first >= 0) {
          uint64_t a = base + first;
          if (a == 0x10000000ull) putchar((int)(v & 0xff));
          else if (a == 0x10000100ull) printf("R %016lx\n", (unsigned long)v);
          else if (a == 0x10000108ull) { done = true; exit_code = v; }
          else if (a == 0x10000110ull) ext_irq = (uint32_t)v;
        }
      }
      wbeatno++;
      if (u->m_axi_wlast) { n_wready = false; wwait = 1; wstate = 2; n_bresp = ((waddr & ~0xffull) == 0x10000200ull) ? 2 : 0; }
    } else if (wstate == 2) {
      if (wwait > 0) wwait--; else { n_bvalid = true; wstate = 3; }
    }
    if (b_hs) { n_bvalid = false; n_awready = true; wstate = 0; }

    u->clk_i = 1; u->eval();
    arready = n_arready; rvalid = n_rvalid; rlast = n_rlast; rresp = n_rresp; rbeat[0] = n_rbeat[0]; rbeat[1] = n_rbeat[1];
    awready = n_awready; wready = n_wready; bvalid = n_bvalid; bresp = n_bresp;
    u->m_axi_arready = arready; u->m_axi_rvalid = rvalid; u->m_axi_rlast = rlast; u->m_axi_rresp = rvalid ? rresp : 0;
    uint64_t o0 = rbeat[0], o1 = rbeat[1];
    if (scramble && !rvalid) { o0 = noise(); o1 = noise(); }
    u->m_axi_rdata[0] = (uint32_t)o0; u->m_axi_rdata[1] = (uint32_t)(o0 >> 32);
    u->m_axi_rdata[2] = (uint32_t)o1; u->m_axi_rdata[3] = (uint32_t)(o1 >> 32);
    u->m_axi_rid = 0; u->m_axi_bid = 0;
    u->m_axi_awready = awready; u->m_axi_wready = wready; u->m_axi_bvalid = bvalid; u->m_axi_bresp = bresp;
    u->ext_irq_i = ext_irq;
    u->clk_i = 0; u->eval();
    cycles++;
  }

  u->final();
  delete u;
  if (!done) { printf("TIMEOUT after %lu cycles\n", (unsigned long)cycles); return 3; }
  if (bad_bursts > 0) { printf("FAIL: %d bad cache-line bursts\n", bad_bursts); return 1; }
  printf("EXIT %lu (cycles %lu)\n", (unsigned long)exit_code, (unsigned long)cycles);
  return (int)exit_code;
}
