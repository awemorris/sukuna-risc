/*
 * Parallel before/after lockstep verification for sukuna_top.
 * Drives identical inputs into Vtop_gold (baseline) and Vtop_dut (current) from
 * a single AXI4 memory model controlled by Vtop_gold, and compares ALL 26
 * sukuna_top outputs on BOTH clock phases (even when valid == 0).
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "Vtop_gold.h"
#include "Vtop_dut.h"
#include "verilated.h"

static const uint64_t RAM_BASE = 0x80000000ull;
static const uint64_t RAM_SIZE = 16ull << 20; // 16 MiB
static const uint64_t FAULT_BASE = 0x80F00000ull;
static const uint64_t FAULT_END  = 0x81000000ull;

static uint64_t rng_state = 1;
static uint64_t xrand() {
  uint64_t x = rng_state;
  x ^= x << 13;
  x ^= x >> 7;
  x ^= x << 17;
  rng_state = x;
  return x;
}

static void check_26_ports(Vtop_gold *g, Vtop_dut *d, uint64_t seed, uint64_t cyc, int phase) {
  auto fail = [&](const char *sig, uint64_t gv, uint64_t dv) {
    fprintf(stderr,
            "LOCKSTEP TOP MISMATCH seed=%lu cyc=%lu phase=%d sig=%s gold=0x%lx dut=0x%lx\n",
            (unsigned long)seed, (unsigned long)cyc, phase, sig,
            (unsigned long)gv, (unsigned long)dv);
    std::exit(1);
  };
  // AW (10)
  if (g->m_axi_awvalid != d->m_axi_awvalid) fail("m_axi_awvalid", g->m_axi_awvalid, d->m_axi_awvalid);
  if (g->m_axi_awaddr  != d->m_axi_awaddr)  fail("m_axi_awaddr",  g->m_axi_awaddr,  d->m_axi_awaddr);
  if (g->m_axi_awid    != d->m_axi_awid)    fail("m_axi_awid",    g->m_axi_awid,    d->m_axi_awid);
  if (g->m_axi_awlen   != d->m_axi_awlen)   fail("m_axi_awlen",   g->m_axi_awlen,   d->m_axi_awlen);
  if (g->m_axi_awsize  != d->m_axi_awsize)  fail("m_axi_awsize",  g->m_axi_awsize,  d->m_axi_awsize);
  if (g->m_axi_awburst != d->m_axi_awburst) fail("m_axi_awburst", g->m_axi_awburst, d->m_axi_awburst);
  if (g->m_axi_awlock  != d->m_axi_awlock)  fail("m_axi_awlock",  g->m_axi_awlock,  d->m_axi_awlock);
  if (g->m_axi_awcache != d->m_axi_awcache) fail("m_axi_awcache", g->m_axi_awcache, d->m_axi_awcache);
  if (g->m_axi_awprot  != d->m_axi_awprot)  fail("m_axi_awprot",  g->m_axi_awprot,  d->m_axi_awprot);
  if (g->m_axi_awqos   != d->m_axi_awqos)   fail("m_axi_awqos",   g->m_axi_awqos,   d->m_axi_awqos);
  // W (4)
  if (g->m_axi_wvalid  != d->m_axi_wvalid)  fail("m_axi_wvalid",  g->m_axi_wvalid,  d->m_axi_wvalid);
  for (int i = 0; i < 4; i++) {
    if (g->m_axi_wdata[i] != d->m_axi_wdata[i]) fail("m_axi_wdata", g->m_axi_wdata[i], d->m_axi_wdata[i]);
  }
  if (g->m_axi_wstrb   != d->m_axi_wstrb)   fail("m_axi_wstrb",   g->m_axi_wstrb,   d->m_axi_wstrb);
  if (g->m_axi_wlast   != d->m_axi_wlast)   fail("m_axi_wlast",   g->m_axi_wlast,   d->m_axi_wlast);
  // B (1)
  if (g->m_axi_bready  != d->m_axi_bready)  fail("m_axi_bready",  g->m_axi_bready,  d->m_axi_bready);
  // AR (10)
  if (g->m_axi_arvalid != d->m_axi_arvalid) fail("m_axi_arvalid", g->m_axi_arvalid, d->m_axi_arvalid);
  if (g->m_axi_araddr  != d->m_axi_araddr)  fail("m_axi_araddr",  g->m_axi_araddr,  d->m_axi_araddr);
  if (g->m_axi_arid    != d->m_axi_arid)    fail("m_axi_arid",    g->m_axi_arid,    d->m_axi_arid);
  if (g->m_axi_arlen   != d->m_axi_arlen)   fail("m_axi_arlen",   g->m_axi_arlen,   d->m_axi_arlen);
  if (g->m_axi_arsize  != d->m_axi_arsize)  fail("m_axi_arsize",  g->m_axi_arsize,  d->m_axi_arsize);
  if (g->m_axi_arburst != d->m_axi_arburst) fail("m_axi_arburst", g->m_axi_arburst, d->m_axi_arburst);
  if (g->m_axi_arlock  != d->m_axi_arlock)  fail("m_axi_arlock",  g->m_axi_arlock,  d->m_axi_arlock);
  if (g->m_axi_arcache != d->m_axi_arcache) fail("m_axi_arcache", g->m_axi_arcache, d->m_axi_arcache);
  if (g->m_axi_arprot  != d->m_axi_arprot)  fail("m_axi_arprot",  g->m_axi_arprot,  d->m_axi_arprot);
  if (g->m_axi_arqos   != d->m_axi_arqos)   fail("m_axi_arqos",   g->m_axi_arqos,   d->m_axi_arqos);
  // R (1)
  if (g->m_axi_rready  != d->m_axi_rready)  fail("m_axi_rready",  g->m_axi_rready,  d->m_axi_rready);
}

// RV64 instruction encoders for rich random + directed workloads
static uint32_t enc_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
  return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t enc_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, int32_t imm) {
  return (((uint32_t)imm & 0xfffu) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t enc_s(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, int32_t imm) {
  uint32_t u = (uint32_t)imm;
  return (((u >> 5) & 0x7fu) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((u & 0x1fu) << 7) | op;
}
static uint32_t enc_u(uint32_t op, uint32_t rd, uint32_t imm20) {
  return (imm20 << 12) | (rd << 7) | op;
}
static uint32_t enc_b(uint32_t f3, uint32_t rs1, uint32_t rs2, int32_t imm) {
  uint32_t u = (uint32_t)imm;
  return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3fu) << 25) | (rs2 << 20) |
         (rs1 << 15) | (f3 << 12) | (((u >> 1) & 0xfu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}
static uint32_t enc_csr(uint32_t f3, uint32_t rd, uint32_t rs1, uint32_t csr) {
  return (csr << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | 0x73u;
}

static void wr32(std::vector<uint8_t> &ram, uint64_t off, uint32_t v) {
  if (off + 4 <= ram.size()) memcpy(&ram[off], &v, 4);
}
static void wr64(std::vector<uint8_t> &ram, uint64_t off, uint64_t v) {
  if (off + 8 <= ram.size()) memcpy(&ram[off], &v, 8);
}

static uint64_t g_gen_fence = 0;
static uint64_t g_gen_fence_i = 0;
static uint64_t g_gen_sfence = 0;
static uint64_t g_gen_cbo = 0;
static uint64_t g_gen_csr = 0;
static uint64_t g_gen_ill_opcode = 0;

// Build a randomized RV64G + Sv39 + AMO/LR/SC + MMIO + CBO + IRQ program in RAM
static void build_random_prog(std::vector<uint8_t> &ram, uint64_t seed, int mode) {
  std::fill(ram.begin(), ram.end(), 0);
  if (mode == 2) {
    // Pure random instruction stream (illegal/arbitrary encodings included)
    for (uint64_t off = 0; off < 0x10000; off += 4) {
      wr32(ram, off, (uint32_t)xrand());
    }
    return;
  }

  // Setup Sv39 1GB gigapage root table at 0x8001_0000 (U=1 with mstatus.SUM=1 so both S-mode and U-mode MPRV succeed):
  //   VPN[2]=0 (0x0000_0000..0x3fff_ffff): PA=0x0000_0000 (CLINT/PLIC/MMIO uncached), D|A|U|W|R|V (0xd7)
  //   VPN[2]=1 (0x4000_0000..0x7fff_ffff): PA=0x0000_0000 (Sv39-only alias: VA 0x5000_0400 -> PA 0x1000_0400)
  //   VPN[2]=2 (0x8000_0000..0xbfff_ffff): PA=0x8000_0000 (DDR cached), D|A|U|X|W|R|V (0xdf)
  //   VPN[2]=16 (0x4_0000_0000..): PA=0x4_0000_0000 (>4GiB uncached), D|A|U|W|R|V (0xd7)
  //   VPN[2]=3 (0xc000_0000..): invalid (causes page fault)
  uint64_t pt_off = 0x10000;
  wr64(ram, pt_off + 0 * 8,  (0x00000ull << 10) | 0xd7ull);
  wr64(ram, pt_off + 1 * 8,  (0x00000ull << 10) | 0xd7ull);
  wr64(ram, pt_off + 2 * 8,  (0x80000ull << 10) | 0xdfull);
  wr64(ram, pt_off + 16 * 8, (0x400000ull << 10) | 0xd7ull);
  wr64(ram, pt_off + 3 * 8,  0x0ull);

  // Trap handler at 0x8000_0200:
  // Record every trap via uncached store to 0x1000_0408 (0x108(x3)).
  // If mcause[63]==1 (interrupt), bump mtimecmp by +400; otherwise advance mepc by 4, then mret.
  uint64_t th = 0x200;
  wr32(ram, th + 0,  enc_csr(2, 31, 0, 0x342));        // csrr x31, mcause
  wr32(ram, th + 4,  enc_s(0x23, 2, 3, 31, 0x108));    // sw x31, 0x108(x3) -> PA 0x1000_0408
  wr32(ram, th + 8,  enc_b(5, 31, 0, 24));             // bge x31, x0, +24 (exception -> th+32)
  // Interrupt path: bump mtimecmp0 & mtimecmp1 by +400 using x30/x31
  wr32(ram, th + 12, enc_i(0x03, 30, 3, 4, 0));        // ld x30, 0(x4) (mtime)
  wr32(ram, th + 16, enc_i(0x13, 30, 0, 30, 400));     // addi x30, x30, 400
  wr32(ram, th + 20, enc_s(0x23, 3, 12, 30, 0));       // sd x30, 0(x12) (mtimecmp0)
  wr32(ram, th + 24, enc_s(0x23, 3, 12, 30, 8));       // sd x30, 8(x12) (mtimecmp1)
  wr32(ram, th + 28, 0x30200073u);                     // mret
  // Exception path at th+32
  wr32(ram, th + 32, enc_csr(2, 31, 0, 0x341));        // csrr x31, mepc
  wr32(ram, th + 36, enc_i(0x13, 31, 0, 31, 4));       // addi x31, x31, 4
  wr32(ram, th + 40, enc_csr(1, 0, 31, 0x341));        // csrw mepc, x31
  wr32(ram, th + 44, 0x30200073u);                     // mret

  // Boot code at 0x8000_0000:
  // Set mtvec = 0x8000_0200, enable MIE/MEIE/MTIE, initialize base regs:
  //   x1 = 0x8002_0000 (DDR scratch)
  //   x2 = 0x8002_0ffc (DDR page boundary)
  //   x3 = 0x1000_0300 (uncached MMIO)
  //   x4 = 0x0200_bff8 (CLINT mtime)
  //   x5 = 0x4_0200_0000 (>4GiB uncached with low32=0x02000000)
  //   x6 = 0x0000_0040_0000_0000 (non-canonical)
  //   x7 = 0x8002_0040 (shared DDR line for snoop/LR/SC/CBO)
  //   x8 = satp Sv39 ASID=1
  //   x9 = satp Sv39 ASID=2
  uint64_t pc = 0;
  auto emit = [&](uint32_t insn) { wr32(ram, pc, insn); pc += 4; };
  // Helper: load positive 0x8000_0000 + offset into reg rd (avoids RV64 lui sign-extension!)
  auto emit_ddr_base = [&](uint32_t rd, uint32_t hi_off_20, int32_t lo_off_12) {
    emit(enc_i(0x13, rd, 0, 0, 1));                // addi rd, x0, 1
    emit(enc_i(0x13, rd, 1, rd, 31));              // slli rd, rd, 31 -> 0x8000_0000
    if (hi_off_20 != 0) {
      emit(enc_u(0x37, 11, hi_off_20));            // lui x11, hi_off_20 (positive < 0x80000)
      emit(enc_r(0x33, rd, 0, rd, 11, 0));         // add rd, rd, x11
    }
    if (lo_off_12 != 0) {
      emit(enc_i(0x13, rd, 0, rd, lo_off_12));     // addi rd, rd, lo_off_12
    }
  };
  emit_ddr_base(10, 0, 0x200);                     // x10 = 0x8000_0200 (mtvec)
  emit(enc_csr(1, 0, 10, 0x305));                  // csrw mtvec, x10
  emit_ddr_base(1, 0x00020, 0);                    // x1 = 0x8002_0000
  emit(enc_i(0x13, 2, 0, 1, 0x7fc));               // x2 = 0x8002_07fc
  emit(enc_i(0x13, 2, 0, 2, 0x7fc));               // x2 = 0x8002_0ff8
  emit(enc_i(0x13, 2, 0, 2, 4));                   // x2 = 0x8002_0ffc
  emit(enc_u(0x37, 3, 0x10000));                   // x3 = 0x1000_0000
  emit(enc_i(0x13, 3, 0, 3, 0x300));               // x3 = 0x1000_0300
  emit(enc_u(0x37, 4, 0x0200c));                   // x4 = 0x0200_c000
  emit(enc_i(0x13, 4, 0, 4, -8));                  // x4 = 0x0200_bff8 (CLINT mtime)
  emit(enc_i(0x13, 5, 0, 0, 4));                   // x5 = 4
  emit(enc_i(0x13, 5, 1, 5, 32));                  // slli x5, x5, 32 -> 0x4_0000_0000
  emit(enc_u(0x37, 11, 0x02000));                  // x11 = 0x0200_0000
  emit(enc_r(0x33, 5, 6, 5, 11, 0));               // or x5, x5, x11 -> 0x4_0200_0000
  emit(enc_i(0x13, 6, 0, 0, 1));                   // x6 = 1
  emit(enc_i(0x13, 6, 1, 6, 38));                  // slli x6, x6, 38 (non-canonical)
  emit(enc_i(0x13, 7, 0, 1, 0x40));                // x7 = 0x8002_0040
  // satp Sv39: (8<<60) | (asid<<44) | 0x80010 (root PT at 0x8001_0000)
  emit(enc_i(0x13, 8, 0, 0, 8));
  emit(enc_i(0x13, 8, 1, 8, 60));
  emit(enc_i(0x13, 11, 0, 0, 1));
  emit(enc_i(0x13, 11, 1, 11, 44));
  emit(enc_r(0x33, 8, 6, 8, 11, 0));
  emit(enc_i(0x13, 11, 0, 0, 1));
  emit(enc_i(0x13, 11, 1, 11, 19));                // 0x80000
  emit(enc_i(0x13, 11, 0, 11, 0x010));             // 0x80010
  emit(enc_r(0x33, 8, 6, 8, 11, 0));               // x8 = satp ASID=1
  emit(enc_i(0x13, 9, 0, 0, 1));
  emit(enc_i(0x13, 9, 1, 9, 44));
  emit(enc_r(0x33, 9, 0, 8, 9, 0));                // x9 = satp ASID=2
  // Program CLINT mtimecmp to fire timer interrupts soon, THEN enable MIE
  emit(enc_u(0x37, 12, 0x02004));                  // x12 = 0x0200_4000 (mtimecmp0)
  emit(enc_i(0x03, 13, 3, 4, 0));                  // ld x13, 0(x4) (current mtime)
  emit(enc_i(0x13, 13, 0, 13, 400));               // addi x13, x13, 400
  emit(enc_s(0x23, 3, 12, 13, 0));                 // sd x13, 0(x12)
  emit(enc_s(0x23, 3, 12, 13, 8));                 // sd x13, 8(x12) (hart 1)
  emit(enc_u(0x37, 10, 0x00001));                  // lui x10, 1 (0x1000)
  emit(enc_i(0x13, 10, 0, 10, -0x778));            // addi x10, x10, -0x778 -> 0x888 (MEIE|MTIE|MSIE)
  emit(enc_csr(2, 0, 10, 0x304));                  // csrs mie, x10
  emit(enc_i(0x13, 10, 0, 0, 0x8));                // addi x10, x0, 8 (MIE)
  emit(enc_csr(2, 0, 10, 0x300));                  // csrs mstatus, x10
  // Enable MPRV=1, MPP=01 (S-mode data translation) on all structured seeds:
  // mstatus resets with MPP=11 (0x1800), so clear bit 12 (0x1000) then set MPRV (bit 17 = 0x20000)!
  if (seed & 1) {
    emit(enc_csr(1, 0, 8, 0x180));                 // csrw satp, x8
  }
  emit(enc_u(0x37, 14, 0x00001));                  // x14 = 0x1000 (MPP[1])
  emit(enc_csr(3, 0, 14, 0x300));                  // csrc mstatus, x14 -> MPP=01 (S-mode)
  emit(enc_u(0x37, 14, 0x00060));                  // x14 = 0x60000 (MPRV=1 | SUM=1)
  emit(enc_csr(2, 0, 14, 0x300));                  // csrs mstatus, x14 -> MPRV=1, SUM=1, MPP=01
  // x14 = unsupported satp MODE=9 (WARL test: must be ignored on csrw satp, x14)
  emit(enc_i(0x13, 14, 0, 0, 9));
  emit(enc_i(0x13, 14, 1, 14, 60));
  if (!(seed & 1)) {
    emit(enc_csr(1, 0, 14, 0x180));                // csrw satp, x14 (illegal MODE=9 from Bare)
    emit(enc_i(0x03, 15, 3, 1, 0));                // ld x15, 0(x1) (must stay Bare!)
  }
  // x29 = 0x5000_0400 (translates to PA 0x1000_0400 only on Sv39 data translation hit)
  emit(enc_u(0x37, 29, 0x50000));
  emit(enc_i(0x13, 29, 0, 29, 0x400));
  // x13 = MPP[0], used by the body to return to S-mode data accesses after a trap
  emit(enc_i(0x13, 13, 0, 0, 1));
  emit(enc_i(0x13, 13, 1, 13, 11));
  // Jump to the random body at 0x400; the trap handler lies between
  uint32_t jd = 0x400u - (uint32_t)pc;
  emit((((jd >> 1) & 0x3ffu) << 21) | 0x6fu);      // jal x0, 0x400

  // Main random body at 0x400..0x2000 (loops back at end)
  for (uint64_t off = 0x400; off < 0x1fc0; off += 4) {
    uint64_t r = xrand();
    uint32_t kind = r % 26;
    uint32_t rd  = 15 + ((r >> 5) % 14); // x15..x28 (preserve x29)
    uint32_t rs1 = 1 + ((r >> 10) % 7);  // base regs x1..x7
    uint32_t rs2 = 15 + ((r >> 14) % 14);
    uint32_t insn = 0x00000013u;
    switch (kind) {
      case 0: case 1: // Load from x1..x7 (DDR, page-boundary, MMIO, CLINT, >4GiB, non-canon, shared)
        insn = enc_i(0x03, rd, (r >> 19) & 3, rs1, (int32_t)(((r >> 22) & 0x7) * 4));
        break;
      case 2: case 3: // Store to x1..x7
        insn = enc_s(0x23, (r >> 19) & 3, rs1, rs2, (int32_t)(((r >> 22) & 0x7) * 4));
        break;
      case 4: // LR.W / LR.D (to DDR or uncached!)
        insn = enc_r(0x2f, rd, ((r >> 19) & 1) ? 3 : 2, rs1, 0, 0x08);
        break;
      case 5: // SC.W / SC.D (to DDR or uncached!)
        insn = enc_r(0x2f, rd, ((r >> 19) & 1) ? 3 : 2, rs1, rs2, 0x0c);
        break;
      case 6: // AMOADD / AMOSWAP (to DDR or uncached!)
        insn = enc_r(0x2f, rd, ((r >> 19) & 1) ? 3 : 2, rs1, rs2, ((r >> 20) & 1) ? 0x00 : 0x04);
        break;
      case 7: // Zicbom/Zicboz cbo.inval (0), cbo.clean (1), cbo.flush (2), cbo.zero (4)
        {
          static const int32_t cbo_imms[4] = {0, 1, 2, 4};
          int32_t cbo_imm = cbo_imms[(r >> 19) & 3];
          uint32_t base = ((r >> 21) & 1) ? 7 : 1;
          insn = enc_i(0x0f, 0, 2, base, cbo_imm);
          g_gen_cbo++;
        }
        break;
      case 8: // satp write (toggle ASID 1/2, Bare=0, or unsupported MODE=9 for WARL test)
        {
          uint32_t m = (r >> 19) & 3;
          uint32_t sreg = (m == 0) ? 0 : (m == 1) ? 8 : (m == 2) ? 9 : 14;
          insn = enc_csr(1, 0, sreg, 0x180);
          g_gen_csr++;
        }
        break;
      case 9: // sfence.vma (all 4 rs1/rs2 forms) or MPP=S restore (mret leaves MPP=U)
        {
          uint32_t sub = (r >> 19) % 5;
          if (sub == 4) {
            insn = enc_csr(2, 0, 13, 0x300);
            g_gen_csr++;
          } else {
            uint32_t sf_rs1 = (sub & 1) ? rs1 : 0;
            uint32_t sf_rs2 = (sub & 2) ? rs2 : 0;
            insn = enc_r(0x73, 0, 0, sf_rs1, sf_rs2, 0x09); // sfence.vma
            g_gen_sfence++;
          }
        }
        break;
      case 10: case 11: // Conditional branch (short forward/backward)
        {
          int32_t disp = ((r >> 19) & 1) ? 8 : 12;
          insn = enc_b((r >> 20) & 1, rd, rs2, disp);
        }
        break;
      case 12: // Uncached >4GiB load/store explicitly via x5
        insn = ((r >> 19) & 1) ? enc_i(0x03, rd, 2, 5, 0) : enc_s(0x23, 2, 5, rs2, 0);
        break;
      case 13: // Uncached MMIO write via x3, CLINT read via x4, or Sv39-alias access via x29
        insn = ((r >> 19) & 3) == 0 ? enc_i(0x03, rd, 3, 4, 0) :
               ((r >> 19) & 3) == 1 ? enc_i(0x03, rd, 2, 29, 0) :
                                      enc_s(0x23, 2, 3, rs2, 0);
        break;
      case 14: case 15: // CSR ops: csrrw/rs/rc + imm variants across writable, RO, and illegal CSRs
        {
          static const uint32_t csr_f3[6] = {1, 2, 3, 5, 6, 7};
          static const uint32_t csr_list[10] = {
            0x340, // mscratch (RW)
            0x140, // sscratch (RW)
            0x003, // fcsr (RW)
            0x306, // mcounteren (RW)
            0xF11, // mvendorid (RO -> write illegal)
            0xF14, // mhartid (RO -> write illegal)
            0xC00, // cycle (RO -> write illegal)
            0x3A0, // pmpcfg0 (unimplemented -> illegal)
            0x3FF, // unimplemented M-CSR -> illegal
            0x7FF  // unimplemented -> illegal
          };
          uint32_t f3 = csr_f3[(r >> 19) % 6];
          uint32_t addr = csr_list[(r >> 22) % 10];
          uint32_t src = (f3 >= 5) ? ((r >> 26) & 0x1f) : (((r >> 26) & 1) ? rs2 : 0);
          insn = enc_csr(f3, rd, src, addr);
          g_gen_csr++;
        }
        break;
      case 16: case 17: // fence (varied pred/succ/tso) & fence.i
        {
          static const int32_t fence_imms[5] = {0x033, 0x0ff, 0x021, 0x012, 0x833}; // rw,rw / iorw,iorw / r,w / w,r / tso
          if ((r >> 19) & 1) {
            insn = enc_i(0x0f, 0, 1, 0, 0); // fence.i
            g_gen_fence_i++;
          } else {
            insn = enc_i(0x0f, 0, 0, 0, fence_imms[(r >> 20) % 5]); // fence
            g_gen_fence++;
          }
        }
        break;
      case 18: case 19: // Illegal funct3/funct7 sweep across every RV64G + Zicbom opcode
        {
          uint32_t sub = (r >> 19) & 15;
          switch (sub) {
            case 0:  insn = enc_i(0x03, rd, 7, rs1, 0); break;                    // LOAD illegal funct3=7
            case 1:  insn = enc_s(0x23, 4 + ((r >> 23) & 3), rs1, rs2, 0); break; // STORE illegal funct3=4..7
            case 2:  insn = enc_b(2 + ((r >> 23) & 1), rd, rs2, 8); break;        // BRANCH illegal funct3=2,3
            case 3:  insn = enc_i(0x67, rd, 1 + ((r >> 23) % 7), rs1, 0); break;  // JALR illegal funct3=1..7
            case 4:  insn = enc_i(0x13, rd, 1, rs1, 0x400); break;                // OP-IMM illegal slli upper bits
            case 5:  insn = enc_i(0x1b, rd, 2, rs1, 0); break;                    // OP-IMM-32 illegal funct3=2
            case 6:  insn = enc_r(0x33, rd, 1, rd, rs2, 0x20); break;             // OP illegal funct7=0x20 on sll
            case 7:  insn = enc_r(0x3b, rd, 2, rd, rs2, 0x00); break;             // OP-32 illegal funct3=2
            case 8:  insn = ((r >> 23) & 1) ? enc_i(0x0f, 0, 3 + ((r >> 24) % 5), rs1, 0)
                                            : enc_i(0x0f, 0, 2, rs1, 3); break;   // MISC-MEM illegal funct3=3..7 or CBO imm=3
            case 9:  insn = ((r >> 23) & 1) ? enc_r(0x2f, rd, 1, rs1, rs2, 0x00)
                                            : enc_r(0x2f, rd, 3, rs1, rs2, 0x7c); break; // AMO illegal funct3=1 or funct5=0x1f
            case 10: insn = ((r >> 23) & 1) ? enc_csr(4, rd, rs2, 0x340)
                                            : enc_i(0x73, 0, 0, 0, 0x123); break; // SYSTEM illegal funct3=4 or priv funct12
            case 11: insn = enc_i(0x07, rd, 4, rs1, 0); break;                    // LOAD-FP illegal funct3=4
            case 12: insn = enc_s(0x27, 4, rs1, rs2, 0); break;                   // STORE-FP illegal funct3=4
            case 13: insn = enc_r(0x53, rd, 5, rd, rs2, 0x00); break;             // OP-FP illegal rm=5
            case 14: insn = enc_r(0x43, rd, 6, rd, rs2, 0x02); break;             // FMA illegal fmt=2/rm=6
            default: insn = ((r >> 23) & 1) ? 0x00000000u : 0x0000007fu; break;   // Unknown opcodes 0x00 / 0x7f
          }
          g_gen_ill_opcode++;
        }
        break;
      default: // ALU op
        insn = enc_r(0x33, rd, (r >> 19) & 7, rd, rs2, ((r >> 22) & 1) ? 0x20 : 0x00);
        break;
    }
    wr32(ram, off, insn);
  }
  // Loop back to 0x400 via jal x0, -0x1bc0
  int32_t joff = -0x1bc0;
  uint32_t uj = (uint32_t)joff;
  uint32_t jal = (((uj >> 20) & 1u) << 31) | (((uj >> 1) & 0x3ffu) << 21) |
                 (((uj >> 11) & 1u) << 20) | (((uj >> 12) & 0xffu) << 12) | 0x6fu;
  wr32(ram, 0x1fc0, jal);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  uint64_t start_seed = 1;
  uint64_t num_seeds = 200;
  uint64_t cycles_per_seed = 6000;
  std::vector<std::string> progs;
  for (int i = 1; i < argc; i++) {
    if (!strncmp(argv[i], "+start_seed=", 12)) start_seed = strtoull(argv[i] + 12, 0, 0);
    else if (!strncmp(argv[i], "+seeds=", 7))  num_seeds = strtoull(argv[i] + 7, 0, 0);
    else if (!strncmp(argv[i], "+cycles=", 8)) cycles_per_seed = strtoull(argv[i] + 8, 0, 0);
    else if (!strncmp(argv[i], "+prog=", 6))   progs.push_back(argv[i] + 6);
  }

  std::vector<uint8_t> ram(RAM_SIZE);
  Vtop_gold *g = new Vtop_gold;
  Vtop_dut  *d = new Vtop_dut;

  uint64_t total_cycles = 0;
  uint64_t cnt_over4g_unc = 0;
  uint64_t cnt_rerr_beat[4] = {0, 0, 0, 0};
  uint64_t cnt_berr = 0;
  uint64_t cnt_mid_rst_ni = 0;
  uint64_t cnt_mid_enable_i = 0;
  uint64_t cnt_mid_scrub_rst = 0;
  uint64_t cnt_ext_irq = 0;
  uint64_t cnt_unc_req = 0;
  uint64_t cnt_burst_req = 0;
  uint64_t cnt_sv39_hit = 0;
  uint64_t cnt_traps = 0;

  for (uint64_t si = 0; si < num_seeds; si++) {
    uint64_t seed = start_seed + si;
    rng_state = seed * 0x9e3779b97f4a7c15ull + 0x123456789abcdef0ull;

    bool is_prog = (si < progs.size());
    if (is_prog) {
      std::fill(ram.begin(), ram.end(), 0);
      FILE *f = fopen(progs[si].c_str(), "rb");
      if (!f) { fprintf(stderr, "ERROR: cannot open %s\n", progs[si].c_str()); return 2; }
      size_t n = fread(ram.data(), 1, RAM_SIZE, f);
      fclose(f);
      (void)n;
    } else {
      int mode = (si % 10 == 9) ? 2 : 1; // 10% raw random instructions, 90% structured RV64G/Sv39/AMO/CBO/MMIO
      build_random_prog(ram, seed, mode);
    }

    auto rd8 = [&](uint64_t a) -> uint8_t {
      if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE) return ram[a - RAM_BASE];
      return 0;
    };

    bool arready = true, rvalid = false, rlast = false;
    bool awready = true, wready = false, bvalid = false;
    int rresp = 0, bresp = 0;
    uint64_t rbeat[2] = {0, 0};
    int rstate = 0, rcnt = 0, rlen = 0, rsize = 0, rbeatno = 0;
    int rerr_target_beat = -1;
    uint64_t raddr = 0;
    int wstate = 0, wsize = 0, wbeatno = 0, wwait = 0;
    uint64_t waddr = 0;
    uint32_t ext_irq = 0;

    // Reset both models cleanly (drive a 1->0 async reset edge before first clk)
    g->clk_i = d->clk_i = 0;
    g->rst_ni = d->rst_ni = 1;
    g->enable_i = d->enable_i = 1;
    g->ext_irq_i = d->ext_irq_i = 0;
    g->m_axi_arready = d->m_axi_arready = 0;
    g->m_axi_rvalid  = d->m_axi_rvalid  = 0;
    g->m_axi_rlast   = d->m_axi_rlast   = 0;
    g->m_axi_rresp   = d->m_axi_rresp   = 0;
    g->m_axi_rid     = d->m_axi_rid     = 0;
    g->m_axi_awready = d->m_axi_awready = 0;
    g->m_axi_wready  = d->m_axi_wready  = 0;
    g->m_axi_bvalid  = d->m_axi_bvalid  = 0;
    g->m_axi_bresp   = d->m_axi_bresp   = 0;
    g->m_axi_bid     = d->m_axi_bid     = 0;
    for (int i = 0; i < 4; i++) { g->m_axi_rdata[i] = d->m_axi_rdata[i] = 0; }
    g->eval(); d->eval();
    g->rst_ni = d->rst_ni = 0;
    g->eval(); d->eval();
    for (int i = 0; i < 8; i++) {
      g->clk_i = d->clk_i = 1; g->eval(); d->eval();
      g->clk_i = d->clk_i = 0; g->eval(); d->eval();
    }
    g->rst_ni = d->rst_ni = 1;

    uint64_t seed_cyc = is_prog ? (cycles_per_seed * 4) : cycles_per_seed;
    // Pick a mid-run reset/enable cycle on non-program seeds:
    // alternate between L2 S_INIT scrub (< 1024) and normal execution (>= 1200),
    // and alternate between rst_ni=0 and enable_i=0 via ((si / 4) & 1).
    uint64_t mid_rst_cyc = ~0ull;
    if (!is_prog && (si % 4 == 0)) {
      if ((si / 4) % 2 == 0) {
        mid_rst_cyc = 100 + (xrand() % 800); // mid L2 S_INIT scrub (< 1024)
      } else {
        mid_rst_cyc = 1200 + (xrand() % (seed_cyc - 1400)); // mid execution
      }
    }
    int mid_rst_len = 0;
    bool mid_is_rst_ni = (((si / 4) & 1) != 0);

    for (uint64_t cyc = 0; cyc < seed_cyc; cyc++) {
      uint64_t rv = xrand();

      // Mid-run rst_ni / enable_i pulse
      uint8_t cur_rst = 1, cur_en = 1;
      if (cyc == mid_rst_cyc) {
        mid_rst_len = 3 + (rv & 3);
        if (mid_is_rst_ni) cnt_mid_rst_ni++; else cnt_mid_enable_i++;
        if (cyc < 1024) cnt_mid_scrub_rst++;
      }
      if (mid_rst_len > 0) {
        if (mid_is_rst_ni) cur_rst = 0; else cur_en = 0;
        mid_rst_len--;
        // Reset AXI slave state on core reset
        rstate = 0; rvalid = false; rlast = false; arready = true;
        wstate = 0; wready = false; bvalid = false; awready = true;
      }

      // Randomize external IRQ on non-program seeds
      if (!is_prog && ((rv & 0xffu) == 0)) {
        ext_irq = (uint32_t)((rv >> 8) & 0x1fu);
        if (ext_irq) cnt_ext_irq++;
      }

      // Drive AXI memory model from GOLD outputs
      bool ar_hs = g->m_axi_arvalid && arready;
      bool r_hs  = rvalid && g->m_axi_rready;
      bool aw_hs = g->m_axi_awvalid && awready;
      bool w_hs  = g->m_axi_wvalid && wready;
      bool b_hs  = bvalid && g->m_axi_bready;

      bool n_arready = arready, n_rvalid = rvalid, n_rlast = rlast;
      int n_rresp = rresp;
      uint64_t n_rbeat[2] = {rbeat[0], rbeat[1]};

      if (ar_hs) {
        raddr = g->m_axi_araddr;
        rlen  = g->m_axi_arlen;
        rsize = g->m_axi_arsize;
        rcnt  = (int)((rv >> 16) % 4);
        rbeatno = 0;
        rstate = 1;
        n_arready = false;
        if (raddr >= 0x100000000ull) cnt_over4g_unc++;
        if (raddr == 0x10000400ull) cnt_sv39_hit++;
        if (rlen == 0) cnt_unc_req++; else cnt_burst_req++;
        // On non-program seeds, randomly inject single-beat SLVERR/DECERR on beat 0..3
        if (!is_prog && rlen == 3 && ((rv >> 20) % 16) == 0) {
          rerr_target_beat = (int)((rv >> 24) & 3);
        } else {
          rerr_target_beat = -1;
        }
      }
      if (r_hs) {
        n_rvalid = false; n_rlast = false;
        if (rbeatno > rlen) { rstate = 0; n_arready = (((rv >> 26) & 3) != 0); }
      }
      if (rstate == 0 && !ar_hs) {
        n_arready = (((rv >> 26) & 3) != 0);
      }
      if (rstate == 1 && !ar_hs && (!rvalid || r_hs) && rbeatno <= rlen) {
        if (rcnt > 0) rcnt--;
        else {
          uint64_t base = (rsize == 4 ? (raddr & ~15ull) + 16ull * rbeatno : (raddr & ~15ull));
          for (int k = 0; k < 2; k++) {
            uint64_t v = 0;
            for (int b = 0; b < 8; b++) v |= (uint64_t)rd8(base + 8 * k + b) << (8 * b);
            n_rbeat[k] = v;
          }
          bool is_slverr = ((raddr & ~0xffull) == 0x10000200ull);
          bool is_decerr = ((raddr >= FAULT_BASE && raddr < FAULT_END) ||
                            (raddr >= 0xC0000000ull && raddr < 0xC0001000ull));
          if (rbeatno == rerr_target_beat) {
            n_rresp = ((rv >> 28) & 1) ? 2 : 3;
            cnt_rerr_beat[rbeatno]++;
          } else {
            n_rresp = is_slverr ? 2 : (is_decerr ? 3 : 0);
          }
          n_rvalid = true;
          n_rlast = (rbeatno == rlen);
          rbeatno++;
        }
      }

      bool n_awready = awready, n_wready = wready, n_bvalid = bvalid;
      int n_bresp = bresp;
      if (aw_hs) {
        waddr = g->m_axi_awaddr;
        wsize = g->m_axi_awsize;
        wbeatno = 0;
        n_awready = false;
        n_wready = true;
        wstate = 1;
        if (waddr >= 0x100000000ull) cnt_over4g_unc++;
        if (waddr == 0x10000408ull) cnt_traps++;
        if (g->m_axi_awlen == 0) cnt_unc_req++; else cnt_burst_req++;
      }
      if (w_hs) {
        uint64_t base = (wsize == 4 ? (waddr & ~15ull) + 16ull * wbeatno : (waddr & ~15ull));
        uint64_t dw[2] = { (uint64_t)g->m_axi_wdata[0] | ((uint64_t)g->m_axi_wdata[1] << 32),
                           (uint64_t)g->m_axi_wdata[2] | ((uint64_t)g->m_axi_wdata[3] << 32) };
        uint32_t strb = g->m_axi_wstrb;
        if (base >= RAM_BASE && base < RAM_BASE + RAM_SIZE) {
          for (int b = 0; b < 16; b++)
            if ((strb >> b) & 1) ram[base + b - RAM_BASE] = (uint8_t)(dw[b / 8] >> (8 * (b % 8)));
        }
        wbeatno++;
        if (g->m_axi_wlast) {
          n_wready = false;
          wwait = (int)((rv >> 30) % 3);
          wstate = 2;
          if (!is_prog && waddr != 0x10000408ull && ((rv >> 32) & 3) == 0) {
            n_bresp = ((rv >> 36) & 1) ? 2 : 3;
            cnt_berr++;
          } else {
            n_bresp = ((waddr & ~0xffull) == 0x10000200ull) ? 2 : 0;
          }
        }
      } else if (wstate == 1) {
        n_wready = (((rv >> 38) & 3) != 0);
      } else if (wstate == 2) {
        if (wwait > 0) wwait--;
        else { n_bvalid = true; wstate = 3; }
      }
      if (b_hs) {
        n_bvalid = false;
        n_awready = (((rv >> 40) & 3) != 0);
        wstate = 0;
      }
      if (wstate == 0 && !aw_hs) {
        n_awready = (((rv >> 40) & 3) != 0);
      }

      // Rising edge -> check all 26 ports
      g->clk_i = d->clk_i = 1;
      g->eval(); d->eval();
      check_26_ports(g, d, seed, cyc, 1);

      // Update inputs for next cycle
      arready = n_arready; rvalid = n_rvalid; rlast = n_rlast; rresp = n_rresp;
      rbeat[0] = n_rbeat[0]; rbeat[1] = n_rbeat[1];
      awready = n_awready; wready = n_wready; bvalid = n_bvalid; bresp = n_bresp;

      uint64_t o0 = rvalid ? rbeat[0] : xrand();
      uint64_t o1 = rvalid ? rbeat[1] : xrand();
      g->rst_ni = d->rst_ni = cur_rst;
      g->enable_i = d->enable_i = cur_en;
      g->ext_irq_i = d->ext_irq_i = ext_irq;
      g->m_axi_arready = d->m_axi_arready = arready;
      g->m_axi_rvalid  = d->m_axi_rvalid  = rvalid;
      g->m_axi_rlast   = d->m_axi_rlast   = rlast;
      g->m_axi_rresp   = d->m_axi_rresp   = rvalid ? rresp : 0;
      g->m_axi_rdata[0] = d->m_axi_rdata[0] = (uint32_t)o0;
      g->m_axi_rdata[1] = d->m_axi_rdata[1] = (uint32_t)(o0 >> 32);
      g->m_axi_rdata[2] = d->m_axi_rdata[2] = (uint32_t)o1;
      g->m_axi_rdata[3] = d->m_axi_rdata[3] = (uint32_t)(o1 >> 32);
      g->m_axi_rid = d->m_axi_rid = 0;
      g->m_axi_bid = d->m_axi_bid = 0;
      g->m_axi_awready = d->m_axi_awready = awready;
      g->m_axi_wready  = d->m_axi_wready  = wready;
      g->m_axi_bvalid  = d->m_axi_bvalid  = bvalid;
      g->m_axi_bresp   = d->m_axi_bresp   = bresp;

      // Falling edge -> check all 26 ports
      g->clk_i = d->clk_i = 0;
      g->eval(); d->eval();
      check_26_ports(g, d, seed, cyc, 0);

      total_cycles++;
    }
  }

  g->final(); d->final();
  delete g; delete d;

  printf("LOCKSTEP TOP PASS: seeds=%lu total_cycles=%lu (all 26 ports, both phases)\n",
         (unsigned long)num_seeds, (unsigned long)total_cycles);
  printf("  SCEN over4g_unc   = %lu\n", (unsigned long)cnt_over4g_unc);
  printf("  SCEN rerr_beat0..3= %lu %lu %lu %lu\n",
         (unsigned long)cnt_rerr_beat[0], (unsigned long)cnt_rerr_beat[1],
         (unsigned long)cnt_rerr_beat[2], (unsigned long)cnt_rerr_beat[3]);
  printf("  SCEN berr         = %lu\n", (unsigned long)cnt_berr);
  printf("  SCEN mid_rst_ni   = %lu\n", (unsigned long)cnt_mid_rst_ni);
  printf("  SCEN mid_enable_i = %lu\n", (unsigned long)cnt_mid_enable_i);
  printf("  SCEN mid_scrub_rst= %lu\n", (unsigned long)cnt_mid_scrub_rst);
  printf("  SCEN ext_irq      = %lu\n", (unsigned long)cnt_ext_irq);
  printf("  SCEN unc_req      = %lu\n", (unsigned long)cnt_unc_req);
  printf("  SCEN burst_req    = %lu\n", (unsigned long)cnt_burst_req);
  printf("  SCEN sv39_hit     = %lu\n", (unsigned long)cnt_sv39_hit);
  printf("  SCEN traps        = %lu\n", (unsigned long)cnt_traps);
  printf("  GEN  fence=%lu fence.i=%lu sfence=%lu cbo=%lu csr=%lu ill_op=%lu\n",
         (unsigned long)g_gen_fence, (unsigned long)g_gen_fence_i,
         (unsigned long)g_gen_sfence, (unsigned long)g_gen_cbo,
         (unsigned long)g_gen_csr, (unsigned long)g_gen_ill_opcode);

  // Enforce minimum Sv39 hit & trap activity floors when structured random seeds ran
  if (num_seeds > progs.size() && (num_seeds - progs.size()) >= 4) {
    uint64_t min_sv39  = 10;
    uint64_t min_traps = 50;
    if (cnt_sv39_hit < min_sv39 || cnt_traps < min_traps) {
      fprintf(stderr, "LOCKSTEP TOP ACTIVITY FAIL: sv39_hit=%lu (min %lu) traps=%lu (min %lu)\n",
              (unsigned long)cnt_sv39_hit, (unsigned long)min_sv39,
              (unsigned long)cnt_traps, (unsigned long)min_traps);
      return 1;
    }
  }
  return 0;
}
