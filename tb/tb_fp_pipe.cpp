// SPDX-License-Identifier: Zlib
// Copyright (C) 2026 Awe Morris
//
// Unit comparison of the floating-point unit, instruction by instruction.
//
// The reference is sukuna_fp_unit, which takes one instruction at a time: every
// instruction is run on it alone, and its result, flags and destination kind
// are kept until the device under test returns the instruction with the same
// tag.  Two harts offer instructions with random gaps.
//
//   +dut=pipe|ref   device under test (ref: the reference unit against itself)
//   +mode=dir|rand  every instruction in every rounding mode, or a random mix
//   +per=N          directed: cases of each instruction and rounding mode
//   +count=N        random: instructions
//   +seed=N
//   +classes=MASK   instruction classes (bit = class below) to issue
//   +nodata         do not compare results and flags
//   +block=N        refuse the request of each hart in N percent of the cycles
//                   (req_block_i); a refused request must not be taken
//   +break=N        flip one bit of the N-th result of the device under test
//   +breakin=N      give the device under test one flipped operand bit, in the
//                   first instruction from the N-th where the bit changes the
//                   result

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "verilated.h"
#include "Vfp_ref.h"
#ifdef FP_PIPE_DUT
#include "Vfp_pipe_top.h"
#endif

double sc_time_stamp() { return 0; }

namespace {

constexpr int NH = 2;

// Instruction classes, in the order of the length bits of the unit.
enum Cls { C_1C, C_CMP, C_2C, C_SD, C_F2I, C_I2F, C_FMA, C_DIV, NCLS };
const char *const CLS_NAME[NCLS] = {"1c", "cmp", "2c", "fcvt.s.d", "f2i", "i2f", "fma", "div/sqrt"};

enum Fmt { FS = 0, FD = 1 };
enum Src { SRC_FP, SRC_INT };

struct Op {
  const char *name;
  unsigned op5;
  int f3;        // funct3, or -1: the rounding mode
  int rs2;       // rs2 field, or -1: an unused register number
  Cls cls;
  unsigned fmts; // bit 0: .S, bit 1: .D
  Src src;
};

const Op OPS[] = {
  {"fadd", 0x00, -1, -1, C_FMA, 3, SRC_FP},
  {"fsub", 0x01, -1, -1, C_FMA, 3, SRC_FP},
  {"fmul", 0x02, -1, -1, C_FMA, 3, SRC_FP},
  {"fmadd", 0x10, -1, 0, C_FMA, 3, SRC_FP},
  {"fmsub", 0x11, -1, 0, C_FMA, 3, SRC_FP},
  {"fnmsub", 0x12, -1, 0, C_FMA, 3, SRC_FP},
  {"fnmadd", 0x13, -1, 0, C_FMA, 3, SRC_FP},
  {"fdiv", 0x03, -1, -1, C_DIV, 3, SRC_FP},
  {"fsqrt", 0x0b, -1, 0, C_DIV, 3, SRC_FP},
  {"fsgnj", 0x04, 0, -1, C_1C, 3, SRC_FP},
  {"fsgnjn", 0x04, 1, -1, C_1C, 3, SRC_FP},
  {"fsgnjx", 0x04, 2, -1, C_1C, 3, SRC_FP},
  {"fmin", 0x05, 0, -1, C_2C, 3, SRC_FP},
  {"fmax", 0x05, 1, -1, C_2C, 3, SRC_FP},
  {"fcvt.s.d", 0x08, -1, 1, C_SD, 1, SRC_FP},
  {"fcvt.d.s", 0x08, -1, 0, C_2C, 2, SRC_FP},
  {"fle", 0x14, 0, -1, C_CMP, 3, SRC_FP},
  {"flt", 0x14, 1, -1, C_CMP, 3, SRC_FP},
  {"feq", 0x14, 2, -1, C_CMP, 3, SRC_FP},
  {"fcvt.w.f", 0x18, -1, 0, C_F2I, 3, SRC_FP},
  {"fcvt.wu.f", 0x18, -1, 1, C_F2I, 3, SRC_FP},
  {"fcvt.l.f", 0x18, -1, 2, C_F2I, 3, SRC_FP},
  {"fcvt.lu.f", 0x18, -1, 3, C_F2I, 3, SRC_FP},
  {"fcvt.f.w", 0x1a, -1, 0, C_I2F, 3, SRC_INT},
  {"fcvt.f.wu", 0x1a, -1, 1, C_I2F, 3, SRC_INT},
  {"fcvt.f.l", 0x1a, -1, 2, C_I2F, 3, SRC_INT},
  {"fcvt.f.lu", 0x1a, -1, 3, C_I2F, 3, SRC_INT},
  {"fmv.x", 0x1c, 0, 0, C_1C, 3, SRC_FP},
  {"fclass", 0x1c, 1, 0, C_1C, 3, SRC_FP},
  {"fmv.f.x", 0x1e, 0, 0, C_1C, 3, SRC_INT},
};
constexpr int NOPS = int(sizeof(OPS) / sizeof(OPS[0]));

// Latency of the pipelined unit: cycles from the accepting cycle to the
// response.
int latency(Cls c, unsigned op5, int fmt) {
  switch (c) {
    case C_1C: return 2;
    case C_CMP: return 3;
    case C_2C: return 5;
    case C_SD: return 6;
    case C_F2I: return 6;
    case C_I2F: return 7;
    case C_FMA: return 17;
    default:
      if (op5 == 0x03) return fmt == FS ? 34 : 63;
      return fmt == FS ? 33 : 62;
  }
}

struct Rng {
  uint64_t s;
  uint64_t next() {
    s += 0x9e3779b97f4a7c15ull;
    uint64_t z = s;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
  }
  unsigned u(unsigned n) { return unsigned((uint64_t(uint32_t(next())) * n) >> 32); }
  bool pct(unsigned p) { return u(100) < p; }
};

// ---------------------------------------------------------------------------
// Operand generation
// ---------------------------------------------------------------------------
struct FpShape { int ebits, fbits; };
const FpShape SHAPE[2] = {{8, 23}, {11, 52}};

int pick_exp(Rng &r, int fmt, int ref) {
  const int emax = (1 << SHAPE[fmt].ebits) - 1;
  const int bias = emax >> 1;
  unsigned q = r.u(100);
  if (ref >= 0 && q < 40) {
    static const int DIFF_D[] = {0, 1, 2, 3, 52, 53, 54, 55, 56, 57, 105, 106, 107, 108, 109, 110};
    static const int DIFF_S[] = {0, 1, 2, 3, 23, 24, 25, 26, 27, 28, 47, 48, 49, 50, 51, 52, 53, 57, 105, 110};
    int d = fmt == FD ? DIFF_D[r.u(16)] : DIFF_S[r.u(20)];
    int e = r.pct(50) ? ref + d : ref - d;
    return e < 0 ? 0 : (e > emax ? emax : e);
  }
  q = r.u(100);
  if (q < 8) return 0;
  if (q < 12) return 1;
  if (q < 17) return 2 + int(r.u(4));
  if (q < 24) return emax - 1 - int(r.u(4));
  if (q < 31) return emax;
  if (q < 75) return bias - 65 + int(r.u(130));
  if (q < 80) return bias / 2 + int(r.u(16)) - 8;
  return int(r.u(emax + 1));
}

uint64_t pick_frac(Rng &r, int fmt) {
  const int fb = SHAPE[fmt].fbits;
  const uint64_t mask = (1ull << fb) - 1;
  unsigned q = r.u(100);
  if (q < 12) return 0;
  if (q < 22) return mask;
  if (q < 37) return 1ull << r.u(fb);
  if (q < 45) return mask ^ (1ull << r.u(fb));
  if (q < 53) return r.u(16);
  if (q < 60) return mask - r.u(16);
  if (q < 70) return r.next() & ((1ull << r.u(fb)) - 1);
  return r.next() & mask;
}

uint64_t pack(int fmt, unsigned sign, int exp, uint64_t frac) {
  if (fmt == FD) return (uint64_t(sign) << 63) | (uint64_t(exp) << 52) | frac;
  return (uint64_t(sign) << 31) | (uint64_t(exp) << 23) | frac;
}

// Put a single-precision value in a register; one in ten is not NaN-boxed.
uint64_t box(Rng &r, int fmt, uint64_t v) {
  if (fmt == FD) return v;
  uint32_t hi = 0xffffffffu;
  if (r.pct(10)) {
    unsigned q = r.u(3);
    hi = q == 0 ? uint32_t(r.next()) : (q == 1 ? ~(1u << r.u(32)) : 0u);
  }
  return (uint64_t(hi) << 32) | (v & 0xffffffffu);
}

uint64_t raw_fp(Rng &r, int fmt, int ref_exp) {
  return pack(fmt, r.u(2), pick_exp(r, fmt, ref_exp), pick_frac(r, fmt));
}

int exp_of(int fmt, uint64_t v) {
  return int((v >> SHAPE[fmt].fbits) & ((1u << SHAPE[fmt].ebits) - 1));
}

// The host arithmetic is used only to make operands with much cancellation.
uint64_t host_mul(int fmt, uint64_t a, uint64_t b) {
  if (fmt == FD) {
    double x, y, z; uint64_t o;
    memcpy(&x, &a, 8); memcpy(&y, &b, 8); z = x * y; memcpy(&o, &z, 8);
    return o;
  }
  float x, y, z; uint32_t a32 = uint32_t(a), b32 = uint32_t(b), o;
  memcpy(&x, &a32, 4); memcpy(&y, &b32, 4); z = x * y; memcpy(&o, &z, 4);
  return o;
}

uint64_t near_value(Rng &r, int fmt, uint64_t v) {
  uint64_t o = v + r.u(7) - 3;
  if (r.pct(50)) o ^= fmt == FD ? (1ull << 63) : (1ull << 31);
  return fmt == FD ? o : (o & 0xffffffffu);
}

uint64_t gen_int(Rng &r) {
  unsigned q = r.u(100);
  uint64_t v;
  if (q < 8) {
    static const uint64_t SPECIAL[] = {0, 1, ~0ull, 0x7fffffffull, 0x80000000ull, 0xffffffffull,
                                       0x100000000ull, 0x7fffffffffffffffull, 0x8000000000000000ull,
                                       0xffffffff80000000ull, 0xffffffff00000000ull, 2};
    return SPECIAL[r.u(12)];
  }
  if (q < 30) {
    v = (1ull << r.u(64)) + r.u(7) - 3;
  } else if (q < 55) {
    int k = 24 + int(r.u(40));
    int d = r.pct(50) ? 24 : 53;
    v = 1ull << k;
    if (k >= d) v |= 1ull << (k - d);
    if (r.pct(50)) v |= 1ull << r.u(k);
    if (r.pct(30) && k >= d) v |= 1ull << (k - d + 1);
  } else if (q < 70) {
    v = r.next();
  } else {
    v = r.next() >> r.u(64);
  }
  if (r.pct(40)) v = ~v + (r.pct(70) ? 1 : 0);
  if (r.pct(10)) v = uint64_t(int64_t(int32_t(uint32_t(v))));
  return v;
}

struct Insn {
  int op, fmt, rm;
  uint32_t funct7, funct3, rs2, rd;
  uint64_t a, b, c, g;
  uint32_t tag;
  // expected
  uint64_t data;
  unsigned flags;
  bool wfpr;
};

void gen_operands(Rng &r, Insn &in) {
  const Op &op = OPS[in.op];
  int sfmt = in.fmt;
  if (op.op5 == 0x08) sfmt = in.fmt == FS ? FD : FS;  // FCVT.S.D / FCVT.D.S
  const int bias = (1 << (SHAPE[sfmt].ebits - 1)) - 1;

  uint64_t va = raw_fp(r, sfmt, -1);
  uint64_t vb = raw_fp(r, sfmt, exp_of(sfmt, va));
  uint64_t vc = raw_fp(r, sfmt, exp_of(sfmt, va));

  if (op.cls == C_FMA && op.op5 >= 0x10) {
    uint64_t p = host_mul(sfmt, va, vb);
    if (r.pct(30)) vc = near_value(r, sfmt, p);
    else if (r.pct(40)) vc = raw_fp(r, sfmt, exp_of(sfmt, p));
  } else if (op.cls == C_FMA || op.cls == C_CMP || op.cls == C_2C) {
    if (r.pct(30)) vb = near_value(r, sfmt, va);
    if (r.pct(10)) vb = va;
  } else if (op.op5 == 0x03) {
    if (r.pct(10)) vb = near_value(r, sfmt, va);
  } else if (op.op5 == 0x0b) {
    if (r.pct(20)) {
      uint64_t x = pack(sfmt, 0, bias - 20 + int(r.u(40)),
                        pick_frac(r, sfmt) & ~((1ull << (SHAPE[sfmt].fbits / 2 + 1)) - 1));
      va = host_mul(sfmt, x, x);
      if (r.pct(30)) va = va + r.u(5) - 2;
    } else if (r.pct(70)) {
      va &= ~(1ull << (sfmt == FD ? 63 : 31));
    }
  } else if (op.cls == C_F2I) {
    if (r.pct(65)) {
      static const int EDGE[] = {-3, -2, -1, 0, 1, 2, 29, 30, 31, 32, 33, 51, 52, 53, 61, 62, 63, 64, 65};
      int e = bias + (r.pct(70) ? EDGE[r.u(19)] : int(r.u(66)) - 2);
      uint64_t f = pick_frac(r, sfmt);
      if (r.pct(40)) f &= ~((1ull << r.u(SHAPE[sfmt].fbits)) - 1);
      va = pack(sfmt, r.u(2), e, f);
    }
  } else if (op.cls == C_SD) {
    if (r.pct(65)) {
      static const int EDGE[] = {-152, -151, -150, -149, -148, -128, -127, -126, -125, 126, 127, 128, 129};
      int e = 1023 + (r.pct(70) ? EDGE[r.u(13)] : int(r.u(290)) - 160);
      uint64_t f = pick_frac(r, FD);
      if (r.pct(50)) {
        f &= ~((1ull << 29) - 1);
        if (r.pct(70)) f |= 1ull << 28;
        if (r.pct(40)) f |= 1ull << r.u(28);
        if (r.pct(30)) f |= 0xffffffull << 29;
      }
      va = pack(FD, r.u(2), e, f);
    }
  }

  in.a = box(r, sfmt, va);
  in.b = box(r, sfmt, vb);
  in.c = box(r, sfmt, vc);
  in.g = gen_int(r);
  if (op.src == SRC_INT && op.op5 == 0x1e && r.pct(50)) in.g = r.next();
}

Insn make_insn(Rng &r, int op, int fmt, int rm) {
  Insn in{};
  in.op = op;
  in.fmt = fmt;
  in.rm = OPS[op].f3 < 0 ? rm : 0;
  in.funct7 = (OPS[op].op5 << 2) | unsigned(fmt);
  in.funct3 = OPS[op].f3 < 0 ? unsigned(rm) : unsigned(OPS[op].f3);
  in.rs2 = OPS[op].rs2 < 0 ? r.u(32) : unsigned(OPS[op].rs2);
  in.rd = r.u(32);
  gen_operands(r, in);
  return in;
}

// ---------------------------------------------------------------------------
// Reference: one instruction at a time
// ---------------------------------------------------------------------------
void unit_inputs(Vfp_ref *u, const Insn &in) {
  u->funct7_i = in.funct7;
  u->funct3_i = in.funct3;
  u->rs2_field_i = in.rs2;
  u->rd_i = in.rd;
  u->fpr_src1_i = in.a;
  u->fpr_src2_i = in.b;
  u->fpr_src3_i = in.c;
  u->gpr_src1_i = in.g;
  u->a_sp_boxed_i = (in.a >> 32) == 0xffffffffu;
  u->b_sp_boxed_i = (in.b >> 32) == 0xffffffffu;
}

void unit_reset(Vfp_ref *u) {
  u->rst_ni = 0;
  u->flush_i = 0;
  u->stall_i = 0;
  u->valid_i = 0;
  for (int i = 0; i < 4; ++i) {
    u->clk_i = 0; u->eval();
    u->clk_i = 1; u->eval();
  }
  u->rst_ni = 1;
  u->clk_i = 0; u->eval();
}

void unit_clock(Vfp_ref *u) {
  u->clk_i = 1; u->eval();
  u->clk_i = 0; u->eval();
}

struct Golden {
  Vfp_ref *u;
  uint64_t cycles = 0;
  Golden() : u(new Vfp_ref) { unit_reset(u); }
  void run(Insn &in) {
    unit_inputs(u, in);
    u->valid_i = 1;
    u->eval();
    unit_clock(u);
    u->valid_i = 0;
    u->eval();
    int n = 1;
    while (!u->valid_o) {
      unit_clock(u);
      if (++n > 100) { printf("FAIL: the reference gave no result\n"); exit(1); }
    }
    cycles += unsigned(n) + 1;
    if (u->rd_o != in.rd) { printf("FAIL: the reference returned another rd\n"); exit(1); }
    in.data = u->fp_result_o;
    in.flags = u->fp_fflags_o;
    in.wfpr = u->writes_fpr_o;
    unit_clock(u);
  }
};

// ---------------------------------------------------------------------------
// Devices under test
// ---------------------------------------------------------------------------
struct Resp {
  unsigned valid = 0;       // one bit per hart
  uint64_t data = 0;
  unsigned flags = 0, rd = 0;
  uint32_t tag = 0;
  bool wfpr = false, wgpr = false;
  unsigned next_valid = 0, next_rd = 0;
  bool next_wfpr = false;
  unsigned fpr_slot = 0;    // NH * 6 bits
  bool div_busy = false;
};

struct Dut {
  virtual ~Dut() {}
  unsigned block = 0;       // req_block_i of this cycle, one bit per hart
  // Set the requests of one cycle and evaluate the combinational outputs.
  virtual void drive(const bool *valid, const Insn *req) = 0;
  virtual unsigned ready() = 0;
  virtual Resp resp() = 0;
  virtual void tick() = 0;
  virtual bool is_pipe() const = 0;
  // The length class the device decodes for the request of a hart.
  virtual unsigned len(int) { return 0; }
};

// The reference unit behind the handshake of the pipelined unit.
struct RefDut : Dut {
  Vfp_ref *u;
  bool busy = false;
  int rr = 0, win = -1, owner = 0;
  uint32_t tag = 0, rd = 0;
  uint32_t win_tag = 0, win_rd = 0;
  RefDut() : u(new Vfp_ref) { unit_reset(u); }
  void drive(const bool *valid, const Insn *req) override {
    win = -1;
    if (!busy) {
      for (int i = 0; i < NH && win < 0; ++i) {
        int h = (rr + i) % NH;
        if (valid[h]) win = h;
      }
      if (win >= 0 && (block & (1u << win))) win = -1;
    }
    u->valid_i = win >= 0;
    if (win >= 0) {
      unit_inputs(u, req[win]);
      win_tag = req[win].tag;
      win_rd = req[win].rd;
    }
    u->eval();
  }
  unsigned ready() override { return win >= 0 ? 1u << win : 0u; }
  Resp resp() override {
    Resp r;
    if (busy && u->valid_o) {
      r.valid = 1u << owner;
      r.data = u->fp_result_o;
      r.flags = u->fp_fflags_o;
      r.rd = u->rd_o;
      r.tag = tag;
      r.wfpr = u->writes_fpr_o;
      r.wgpr = u->writes_gpr_o;
    }
    return r;
  }
  void tick() override {
    bool done = busy && u->valid_o;
    unit_clock(u);
    if (done) busy = false;
    if (win >= 0) {
      busy = true;
      owner = win;
      tag = win_tag;
      rd = win_rd;
      rr = (win + 1) % NH;
    }
  }
  bool is_pipe() const override { return false; }
};

#ifdef FP_PIPE_DUT
struct PipeDut : Dut {
  Vfp_pipe_top *u;
  PipeDut() : u(new Vfp_pipe_top) {
    u->rst_ni = 0;
    u->req_valid_i = 0;
    u->req_block_i = 0;
    for (int i = 0; i < 4; ++i) { u->clk_i = 0; u->eval(); u->clk_i = 1; u->eval(); }
    u->rst_ni = 1;
    u->clk_i = 0; u->eval();
  }
  static void set64(VlWide<4> &w, int h, uint64_t v) {
    w[2 * h] = uint32_t(v);
    w[2 * h + 1] = uint32_t(v >> 32);
  }
  void drive(const bool *valid, const Insn *req) override {
    unsigned v = 0, rd = 0, f7 = 0, f3 = 0, rs2 = 0;
    uint64_t tag = 0;
    for (int h = 0; h < NH; ++h) {
      v |= unsigned(valid[h]) << h;
      rd |= req[h].rd << (5 * h);
      f7 |= req[h].funct7 << (7 * h);
      f3 |= req[h].funct3 << (3 * h);
      rs2 |= req[h].rs2 << (5 * h);
      tag |= uint64_t(req[h].tag) << (32 * h);
      set64(u->req_fpr1_i, h, req[h].a);
      set64(u->req_fpr2_i, h, req[h].b);
      set64(u->req_fpr3_i, h, req[h].c);
      set64(u->req_gpr1_i, h, req[h].g);
    }
    u->req_valid_i = v;
    u->req_block_i = block;
    u->req_rd_i = rd;
    u->req_funct7_i = f7;
    u->req_funct3_i = f3;
    u->req_rs2_i = rs2;
    u->req_tag_i = tag;
    u->eval();
  }
  unsigned ready() override { return u->req_ready_o; }
  unsigned len(int h) override { return (u->len_o >> (8 * h)) & 0xffu; }
  Resp resp() override {
    Resp r;
    r.valid = u->resp_valid_o;
    r.data = u->resp_data_o;
    r.flags = u->resp_fflags_o;
    r.rd = u->resp_rd_o;
    r.tag = u->resp_tag_o;
    r.wfpr = u->resp_wfpr_o;
    r.wgpr = u->resp_wgpr_o;
    r.next_valid = u->next_valid_o;
    r.next_rd = u->next_rd_o;
    r.next_wfpr = u->next_wfpr_o;
    r.fpr_slot = u->fpr_slot_o;
    r.div_busy = u->div_busy_o;
    return r;
  }
  void tick() override {
    u->clk_i = 1; u->eval();
    u->clk_i = 0; u->eval();
  }
  bool is_pipe() const override { return true; }
};
#endif

// ---------------------------------------------------------------------------
// Harness
// ---------------------------------------------------------------------------
struct Opts {
  std::string dut = "pipe", mode = "rand";
  uint64_t count = 100000, per = 200, seed = 1, brk = 0, brkin = 0;
  unsigned classes = 0xff;
  unsigned block = 0;
  bool nodata = false;
};

struct Flight {
  bool live = false;
  Insn in;
  int hart = 0;
  uint64_t accepted = 0;
};

constexpr int NFLIGHT = 256;
constexpr int NHIST = 128;

struct Bench {
  Opts o;
  Rng rng, gap, blk;
  uint64_t blocked = 0;    // requests refused by req_block_i
  int turn = 0;            // the hart first in turn order
  Golden gold;
  Dut *dut = nullptr;
  uint64_t cycle = 0, issued = 0, accepted = 0, retired = 0, errors = 0, last_progress = 0;
  uint64_t total = 0;
  uint64_t count[NOPS][2][5] = {};
  uint64_t diff[NOPS][2][5] = {};
  uint64_t refused[NCLS] = {};
  uint64_t fma_refused_div = 0, div_fma_window = 0;
  Flight fl[NFLIGHT];
  unsigned fpr_due[NHIST] = {};
  bool have_next = false;
  Resp prev;
  uint64_t div_exit = 0;   // response cycle of the division in flight
  std::vector<int> combos;

  [[noreturn]] void die(const char *msg) {
    printf("FAIL: %s (cycle %llu)\n", msg, (unsigned long long)cycle);
    exit(1);
  }

  void build_combos() {
    for (int op = 0; op < NOPS; ++op) {
      if (!(o.classes & (1u << OPS[op].cls))) continue;
      for (int fmt = 0; fmt < 2; ++fmt) {
        if (!(OPS[op].fmts & (1u << fmt))) continue;
        int nrm = OPS[op].f3 < 0 ? 5 : 1;
        for (int rm = 0; rm < nrm; ++rm) combos.push_back(op * 16 + fmt * 8 + rm);
      }
    }
    if (combos.empty()) die("no instruction class selected");
  }

  bool allowed(Cls c) const { return o.classes & (1u << c); }

  // A random instruction of one class.
  Insn random_of(Cls c) {
    for (;;) {
      int k = combos[rng.u(unsigned(combos.size()))];
      if (OPS[k / 16].cls == c) return make_insn(rng, k / 16, (k / 8) & 1, k & 7);
    }
  }

  Insn next_insn() {
    if (o.mode == "dir") {
      int k = combos[issued % combos.size()];
      return make_insn(rng, k / 16, (k / 8) & 1, k & 7);
    }
    static const unsigned WEIGHT[NCLS] = {10, 7, 7, 6, 10, 10, 45, 5};
    unsigned sum = 0;
    for (int c = 0; c < NCLS; ++c) if (allowed(Cls(c))) sum += WEIGHT[c];
    unsigned q = rng.u(sum);
    for (int c = 0; c < NCLS; ++c) {
      if (!allowed(Cls(c))) continue;
      if (q < WEIGHT[c]) return random_of(Cls(c));
      q -= WEIGHT[c];
    }
    die("class weights");
  }

  // Cycles without a new request of one hart, 0 to 20.
  unsigned next_gap() {
    bool sparse = ((cycle >> 9) * 0x9e3779b97f4a7c15ull) >> 63;
    if (sparse) return gap.u(21);
    unsigned q = gap.u(100);
    if (q < 75) return 0;
    if (q < 92) return 1 + gap.u(3);
    return gap.u(21);
  }

  // The cycles in which the division in flight reaches the exit of an
  // instruction of length 17: offer fused operations thickly there.
  bool near_div_exit() const {
    return div_exit > cycle && div_exit - cycle >= 15 && div_exit - cycle <= 21;
  }

  void check_resp(const Resp &r) {
    if (r.valid & (r.valid - 1)) die("two responses in one cycle");
    if (r.valid) {
      int h = r.valid == 1 ? 0 : 1;
      Flight &f = fl[r.tag % NFLIGHT];
      if (!f.live || f.in.tag != r.tag) die("response with an unknown tag");
      if (f.hart != h) die("response to the wrong hart");
      if (r.rd != f.in.rd) die("response with the wrong rd");
      if (r.wfpr != f.in.wfpr || r.wgpr != !f.in.wfpr) die("response with the wrong register file");
      const Op &op = OPS[f.in.op];
      if (dut->is_pipe() && cycle - f.accepted != uint64_t(latency(op.cls, op.op5, f.in.fmt))) {
        printf("%s.%c: latency %llu\n", op.name, f.in.fmt ? 'd' : 's',
               (unsigned long long)(cycle - f.accepted));
        die("response in the wrong cycle");
      }
      uint64_t data = r.data;
      if (o.brk && retired + 1 == o.brk) data ^= 1;
      count[f.in.op][f.in.fmt][f.in.rm]++;
      if (!o.nodata && (data != f.in.data || r.flags != f.in.flags)) {
        diff[f.in.op][f.in.fmt][f.in.rm]++;
        if (errors++ < 10) {
          printf("DIFF %s.%c rm=%u rs2=%u a=%016llx b=%016llx c=%016llx g=%016llx\n",
                 op.name, f.in.fmt ? 'd' : 's', f.in.funct3, f.in.rs2,
                 (unsigned long long)f.in.a, (unsigned long long)f.in.b,
                 (unsigned long long)f.in.c, (unsigned long long)f.in.g);
          printf("     want %016llx flags %02x, got %016llx flags %02x (instruction %u)\n",
                 (unsigned long long)f.in.data, f.in.flags, (unsigned long long)data, r.flags,
                 f.in.tag);
        }
      }
      f.live = false;
      ++retired;
      last_progress = cycle;
    }
    if (!dut->is_pipe()) return;

    // next_* announces the response of the following cycle.
    if (have_next) {
      if (prev.next_valid != r.valid) die("next_valid did not match the response");
      if (r.valid && (prev.next_rd != r.rd || prev.next_wfpr != r.wfpr))
        die("next_rd or next_wfpr did not match the response");
    }
    prev = r;
    have_next = true;

    // fpr_slot announces writes of the FP register file up to 5 cycles ahead.
    unsigned now_w = r.wfpr ? r.valid : 0;
    unsigned due = fpr_due[cycle % NHIST];
    fpr_due[cycle % NHIST] = 0;
    if (due & ~now_w) die("an announced FP register write did not happen");
    for (int h = 0; h < NH; ++h) {
      if (((r.fpr_slot >> (6 * h)) & 1) != ((now_w >> h) & 1)) die("fpr_slot[0] is wrong");
      for (int n = 1; n < 6; ++n)
        if ((r.fpr_slot >> (6 * h + n)) & 1) fpr_due[(cycle + n) % NHIST] |= 1u << h;
    }
  }

  int run() {
    build_combos();
    total = o.mode == "dir" ? o.per * combos.size() : o.count;
#ifdef FP_PIPE_DUT
    if (o.dut == "pipe") dut = new PipeDut;
#endif
    if (o.dut == "ref") dut = new RefDut;
    if (!dut) die("unknown +dut");
    rng.s = o.seed * 0x100000001b3ull + 17;
    gap.s = o.seed * 0x9e3779b1ull + 5;
    blk.s = o.seed * 0x2545f4914f6cdd1dull + 11;

    bool valid[NH] = {};
    Insn req[NH] = {};
    Insn given[NH] = {};
    unsigned wait[NH] = {};
    bool broken = false;

    while (retired < total) {
      for (int h = 0; h < NH; ++h) {
        bool force = o.mode == "rand" && allowed(C_FMA) && near_div_exit();
        if (valid[h] || issued >= total || (wait[h] && !force)) {
          if (wait[h]) --wait[h];
          continue;
        }
        req[h] = (force && rng.pct(85)) ? random_of(C_FMA) : next_insn();
        req[h].tag = uint32_t(issued++);
        gold.run(req[h]);
        given[h] = req[h];
        if (o.brkin && !broken && req[h].tag + 1 >= o.brkin) {
          Insn m = req[h];
          m.a ^= 1ull << 22;
          m.g ^= 1ull << 22;
          gold.run(m);
          if (m.data != req[h].data) {
            given[h] = m;
            broken = true;
            printf("flipped an operand of instruction %u\n", m.tag);
          }
        }
        valid[h] = true;
        wait[h] = 0;
      }

      dut->block = 0;
      for (int h = 0; h < NH; ++h)
        if (blk.pct(o.block)) dut->block |= 1u << h;
      dut->drive(valid, given);
      for (int h = 0; h < NH; ++h)
        if (dut->is_pipe() && valid[h] && dut->len(h) != 1u << OPS[req[h].op].cls)
          die("the length decoder gave another class");
      unsigned ready = dut->ready();
      Resp r = dut->resp();
      bool busy_want = dut->is_pipe() && div_exit > cycle;
      if (dut->is_pipe() && r.div_busy != busy_want) die("div_busy is wrong");
      check_resp(r);

      for (int h = 0; h < NH; ++h) {
        if (!valid[h] || !(dut->block & (1u << h))) continue;
        if (ready & (1u << h)) die("a refused request was taken");
        ++blocked;
      }
      // The turn order counts a refused request: the hart behind it waits.
      int second = (turn + 1) % NH;
      if (valid[turn] && valid[second] && (ready & (1u << second)))
        die("a request was taken ahead of its turn");

      unsigned fired = 0;
      for (int h = 0; h < NH; ++h) {
        if (!valid[h]) continue;
        const Op &op = OPS[req[h].op];
        if (ready & (1u << h)) {
          fired++;
          Flight &f = fl[req[h].tag % NFLIGHT];
          if (f.live) die("too many instructions in flight");
          f.live = true;
          f.in = req[h];
          f.hart = h;
          f.accepted = cycle;
          ++accepted;
          turn = (h + 1) % NH;
          valid[h] = false;
          wait[h] = next_gap();
          last_progress = cycle;
          if (op.cls == C_DIV && dut->is_pipe()) {
            if (div_exit > cycle) die("a second division was accepted");
            div_exit = cycle + uint64_t(latency(op.cls, op.op5, req[h].fmt));
          }
        } else {
          refused[op.cls]++;
          if (op.cls == C_FMA && div_exit > cycle && div_exit - cycle == 17) fma_refused_div++;
        }
      }
      if (fired > 1 && dut->is_pipe()) die("two instructions accepted in one cycle");

      uint64_t inflight = 0;
      for (int i = 0; i < NFLIGHT; ++i) inflight += fl[i].live;
      if (accepted != retired + inflight) die("accepted != responded + in flight");

      dut->tick();
      ++cycle;
      if (cycle - last_progress > 2000) die("no progress");
      if (errors >= 100) break;
    }
    report();
    return errors ? 1 : 0;
  }

  void report() {
    uint64_t n = 0, d = 0;
    printf("instruction     fmt        rne        rtz        rdn        rup        rmm      diff\n");
    for (int op = 0; op < NOPS; ++op) {
      for (int fmt = 0; fmt < 2; ++fmt) {
        uint64_t sum = 0, bad = 0;
        for (int rm = 0; rm < 5; ++rm) { sum += count[op][fmt][rm]; bad += diff[op][fmt][rm]; }
        if (!sum) continue;
        n += sum;
        d += bad;
        printf("%-15s %c  ", OPS[op].name, fmt ? 'd' : 's');
        if (OPS[op].f3 < 0) {
          for (int rm = 0; rm < 5; ++rm) printf("%11llu", (unsigned long long)count[op][fmt][rm]);
        } else {
          printf("%11llu%44s", (unsigned long long)sum, "");
        }
        printf("%10llu\n", (unsigned long long)bad);
      }
    }
    printf("refused cycles:");
    for (int c = 0; c < NCLS; ++c) printf(" %s=%llu", CLS_NAME[c], (unsigned long long)refused[c]);
    printf("\nfused operations refused for the slot of a division: %llu\n",
           (unsigned long long)fma_refused_div);
    if (o.block) {
      printf("requests refused by req_block_i: %llu\n", (unsigned long long)blocked);
      if (!blocked) die("no request was refused");
    }
    printf("dut=%s mode=%s seed=%llu: %llu instructions, %llu differences, %llu cycles%s\n",
           o.dut.c_str(), o.mode.c_str(), (unsigned long long)o.seed, (unsigned long long)n,
           (unsigned long long)d, (unsigned long long)cycle,
           o.nodata ? " (results not compared)" : "");
  }
};

}  // namespace

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  Bench *b = new Bench;
  for (int i = 1; i < argc; ++i) {
    const char *a = argv[i];
    auto val = [&](const char *key) -> const char * {
      size_t n = strlen(key);
      return strncmp(a, key, n) == 0 ? a + n : nullptr;
    };
    const char *v;
    if ((v = val("+dut="))) b->o.dut = v;
    else if ((v = val("+mode="))) b->o.mode = v;
    else if ((v = val("+count="))) b->o.count = strtoull(v, nullptr, 0);
    else if ((v = val("+per="))) b->o.per = strtoull(v, nullptr, 0);
    else if ((v = val("+seed="))) b->o.seed = strtoull(v, nullptr, 0);
    else if ((v = val("+classes="))) b->o.classes = unsigned(strtoul(v, nullptr, 0));
    else if ((v = val("+block="))) b->o.block = unsigned(strtoul(v, nullptr, 0));
    else if ((v = val("+breakin="))) b->o.brkin = strtoull(v, nullptr, 0);
    else if ((v = val("+break="))) b->o.brk = strtoull(v, nullptr, 0);
    else if (strcmp(a, "+nodata") == 0) b->o.nodata = true;
    else { fprintf(stderr, "unknown option %s\n", a); return 2; }
  }
  return b->run();
}
