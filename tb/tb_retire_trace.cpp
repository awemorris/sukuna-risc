/*
 * Cycle-independent retire-stream comparator & live pipeline invariant monitor
 * for Sukuna-RISC (sukuna_top). Zero RTL edits required (uses tb_retire_trace.vlt).
 *
 * The retire stream is kept in several parts.  A write of an FP register goes to
 * the part of its hart and register: the writes of one register are in program
 * order, the writes of different registers need not be.  FP arithmetic appears
 * only there, an FP load there and in the ordered part, which holds everything
 * else.
 *
 * Modes:
 *   +bin=<file>                Binary loaded at 0x8000_0000
 *   +max=<cycles>              Cycle limit (default 4000000)
 *   +rdelay=<n>                Fixed AXI read latency (default 3)
 *   +wdelay=<n>                Fixed AXI write B latency (default 2)
 *   +rand_axi=<seed>           Randomize AXI AR/R/AW/W/B latencies (overrides fixed)
 *   +record=<path>             Write ordered retire stream (pc/rd/val/fpr/store/trap)
 *   +check=<path>              Compare ordered retire stream against golden (cycle-independent)
 *   +irqchk=1                  Check hart 0 interrupt latency and forward progress
 *   +irq_handler=<addr>        Address of the two-instruction handler (with +irqchk)
 *   +check_harts=<mask>        Bitmask of harts to record/compare (default 1 = hart 0)
 *   +irqlat=<trap>,<clear>,<n> Bounds of the interrupt latency of hart 0: cycles
 *                              from the request of the CLINT to the trap, and to
 *                              the request being removed; at least <n> requests.
 *                              Measured after the first write to 0x10000100.
 *
 * Bus counters: a read of 0x1000_0400 returns the number of reads of that
 * address so far (this one included); a read of 0x1000_0410 returns the
 * number of writes to 0x1000_0410.
 *
 * Memory check: a write of an address to 0x1000_0420 and then of a value to
 * 0x1000_0428 compares the doubleword of the memory behind the L2 with it.
 *
 * Live assertions checked every cycle for all harts:
 *   A1. No sbuf overflow: sbuf_count_q <= 4 and !(sbuf_push && sbuf_full)
 *   A3. No younger Lane-0 commit when older Lane-1 traps: !(l0_can_commit && older_is_l1 && l1_exc_i)
 *   A4. No forbidden guard MMIO store (0x1000_0300) ever reaches AXI AW
 *   A5. MA conservation at test completion: accepted_ma == resp_ma (when idle)
 *   B1. A hart is told that its stores are drained only when every write and
 *       cache-block operation of that hart that the arbiter granted has ended
 *       in the L2 (counted here, apart from the logic of the RTL)
 *   B2. Turns of the arbiter, for each L1I, L1D and CBO requester on its own,
 *       while it waits and is not hidden by the lock of another hart: it is
 *       passed over by at most turn_bound() grants to the other requesters
 *       (PTW not counted), and a CBO or L1I request is not passed over by two L1D
 *       grants without a CBO or L1I grant in between.  The most grants each
 *       requester waited for is printed at the end (TURNMAX)
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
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
constexpr uint64_t CNT_RD     = 0x10000400ULL;
constexpr uint64_t CNT_WR     = 0x10000410ULL;
constexpr uint64_t CHK_ADDR   = 0x10000420ULL;   // write +8: the value expected there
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

constexpr int NHARTS = 2;

// Events in program order, and the writes of each FP register of each hart
struct Trace {
  std::vector<RetireEvent> main;
  std::vector<RetireEvent> fpr[NHARTS][32];

  size_t fpr_count() const {
    size_t n = 0;
    for (const auto &h : fpr)
      for (const auto &v : h) n += v.size();
    return n;
  }
};

bool write_events(FILE *out, const std::vector<RetireEvent> &v) {
  uint64_t cnt = v.size();
  if (std::fwrite(&cnt, sizeof(cnt), 1, out) != 1) return false;
  return cnt == 0 || std::fwrite(v.data(), sizeof(RetireEvent), cnt, out) == cnt;
}

bool read_events(FILE *in, std::vector<RetireEvent> &v) {
  uint64_t cnt = 0;
  if (std::fread(&cnt, sizeof(cnt), 1, in) != 1) return false;
  v.resize(cnt);
  return cnt == 0 || std::fread(v.data(), sizeof(RetireEvent), cnt, in) == cnt;
}

bool write_trace(FILE *out, const Trace &t) {
  if (!write_events(out, t.main)) return false;
  for (const auto &h : t.fpr)
    for (const auto &v : h)
      if (!write_events(out, v)) return false;
  return true;
}

bool read_trace(FILE *in, Trace &t) {
  if (!read_events(in, t.main)) return false;
  for (auto &h : t.fpr)
    for (auto &v : h)
      if (!read_events(in, v)) return false;
  return true;
}

void print_event(const char *who, const RetireEvent &e) {
  std::fprintf(stderr,
    "  %s: kind=%u h=%u pc=0x%llx rd=%u fpr=%u ffl=%u strb=0x%x irq=%u sup=%u val=0x%llx addr=0x%llx\n",
    who, e.kind, e.hart, (unsigned long long)e.pc, e.rd, e.is_fpr, e.fflags, e.strb, e.is_irq, e.suppressed,
    (unsigned long long)e.val, (unsigned long long)e.addr);
}

// Compares one part.  A suppressed lane-1 write may differ from the reference
// only if the next event of the part is a younger write of the same GPR.
bool check_events(const char *part, const std::vector<RetireEvent> &gold,
                  const std::vector<RetireEvent> &dut) {
  size_t lim = std::min(gold.size(), dut.size());
  for (size_t i = 0; i < lim; i++) {
    const auto &g = gold[i];
    const auto &d = dut[i];
    bool ok = (g == d);
    if (!ok && g.same_core(d) && g.suppressed != d.suppressed) {
      if (d.kind == EV_INST && !d.is_fpr && d.rd != 0 && (i + 1) < dut.size()) {
        const auto &nxt = dut[i + 1];
        if (nxt.kind == EV_INST && nxt.hart == d.hart && !nxt.is_fpr && nxt.rd == d.rd)
          ok = true;
      }
    }
    if (!ok) {
      std::fprintf(stderr, "RETIRE TRACE MISMATCH in %s at event %zu:\n", part, i);
      print_event("GOLD", g);
      print_event("DUT ", d);
      return false;
    }
  }
  if (gold.size() != dut.size()) {
    std::fprintf(stderr, "RETIRE TRACE LENGTH MISMATCH in %s: gold=%zu dut=%zu\n",
                 part, gold.size(), dut.size());
    return false;
  }
  return true;
}

bool check_trace(const Trace &gold, const Trace &dut) {
  if (!check_events("the ordered part", gold.main, dut.main)) return false;
  for (int h = 0; h < NHARTS; h++) {
    for (int rd = 0; rd < 32; rd++) {
      char part[32];
      std::snprintf(part, sizeof(part), "f%d of hart %d", rd, h);
      if (!check_events(part, gold.fpr[h][rd], dut.fpr[h][rd])) return false;
    }
  }
  return true;
}

uint64_t g_rng = 1;
uint64_t xrand() {
  uint64_t x = g_rng;
  x ^= x << 13;
  x ^= x >> 7;
  x ^= x << 17;
  g_rng = x;
  return x;
}

// Interrupt latency and forward progress of hart 0, for a program whose
// handler is one uncached store followed by mret (at +irq_handler=).  "Commit"
// means a commit outside the handler:
//   I1  mret commit to the next commit, when no interrupt comes first: <= 7
//   I2  trap to the first commit, when no interrupt comes first: <= 19 + L,
//       L = cycles from the handler's uncached request to its response (the
//       first trap is left out: the handler is not in the instruction cache)
// The bounds are exact: each must also be reached at least once.
//   I3  two traps further apart than the I2 bound of the first have at least
//       one commit between them
// I1 and I2 fail at the cycle their bound passes with neither a commit nor a
// trap.
struct IrqChk {
  static constexpr uint64_t I1_BOUND = 7;    // mret -> next commit
  static constexpr uint64_t I2_BOUND = 19;   // trap -> next commit, without L
  uint64_t traps = 0, i1 = 0, i1_skipped = 0, i2 = 0, i2_skipped = 0, i3 = 0, within = 0, fails = 0;
  uint64_t i1_at = 0, i2_at = 0;             // cases exactly at the bound
  uint64_t i1_max = 0;
  int64_t  i2_slack_min = 1000000;
  bool mret_pend = false;
  uint64_t mret_cyc = 0;
  bool trap_pend = false, first = false, req = false, resp = false;
  uint64_t trap_cyc = 0, req_cyc = 0, lat = 0;
  bool have_prev = false, prev_bound_valid = false;
  uint64_t prev_cyc = 0, prev_bound = 0, commits = 0;
  std::map<uint64_t, uint64_t> periods;

  void fail(const char *what, uint64_t cyc, uint64_t val) {
    if (fails < 5)
      std::fprintf(stderr, "ASSERT FAIL [%s] cyc=%llu value=%llu\n", what,
                   (unsigned long long)cyc, (unsigned long long)val);
    fails++;
  }

  void cycle(uint64_t c, bool commit, bool mret, bool trap, bool unc_req, bool unc_resp) {
    if (trap_pend && !req && unc_req) { req = true; req_cyc = c; }
    else if (trap_pend && req && !resp && unc_resp) {
      resp = true; lat = c - req_cyc;
      if (!first) { prev_bound = I2_BOUND + lat; prev_bound_valid = true; }
    }
    if (commit) {
      commits++;
      if (mret_pend && c > mret_cyc) {
        i1++;
        if (c - mret_cyc > i1_max) i1_max = c - mret_cyc;
        if (c - mret_cyc == I1_BOUND) i1_at++;
        mret_pend = false;
      }
      if (trap_pend && c > trap_cyc) {
        if (!first) {
          if (!resp) {
            fail("I2 commit before the handler's response", c, c - trap_cyc);
          } else {
            int64_t slack = static_cast<int64_t>(I2_BOUND + lat) - static_cast<int64_t>(c - trap_cyc);
            i2++;
            if (slack == 0) i2_at++;
            if (slack < i2_slack_min) i2_slack_min = slack;
          }
        }
        trap_pend = false;
      }
    }
    if (mret) { mret_pend = true; mret_cyc = c; }
    if (trap) {
      traps++;
      if (mret_pend) { i1_skipped++; mret_pend = false; }
      if (trap_pend && !first) i2_skipped++;
      if (have_prev) {
        uint64_t d = c - prev_cyc;
        periods[d]++;
        if (prev_bound_valid && d > prev_bound) {
          i3++;
          if (commits == 0) fail("I3 no commit between two traps", c, d);
        } else if (prev_bound_valid) {
          within++;
        }
      }
      have_prev = true; prev_cyc = c; commits = 0; prev_bound_valid = false;
      trap_pend = true; first = (traps == 1); req = false; resp = false; trap_cyc = c;
    }
    // Fail at the cycle the bound passes, without waiting for a later event
    if (mret_pend && c - mret_cyc >= I1_BOUND) {
      fail("I1 no commit within the bound of mret", c, c - mret_cyc);
      mret_pend = false;
    }
    if (trap_pend && !first) {
      if (!req && c - trap_cyc >= I2_BOUND) { fail("I2 no uncached request", c, c - trap_cyc); trap_pend = false; }
      else if (resp && c - trap_cyc >= I2_BOUND + lat) { fail("I2 no commit within the bound", c, I2_BOUND + lat); trap_pend = false; }
      else if (req && !resp && c - req_cyc > 2000) { fail("I2 no uncached response", c, c - req_cyc); trap_pend = false; }
    }
  }

  void report() const {
    std::printf("IRQCHK traps=%llu i1=%llu i1_skipped=%llu i1_max=%llu i1_at=%llu i2=%llu i2_skipped=%llu i2_slack_min=%lld i2_at=%llu i3=%llu within=%llu fails=%llu\n",
                (unsigned long long)traps, (unsigned long long)i1, (unsigned long long)i1_skipped,
                (unsigned long long)i1_max, (unsigned long long)i1_at, (unsigned long long)i2,
                (unsigned long long)i2_skipped, (long long)(i2 ? i2_slack_min : 0),
                (unsigned long long)i2_at, (unsigned long long)i3,
                (unsigned long long)within, (unsigned long long)fails);
    for (const auto &p : periods)
      std::printf("IRQP %llu %llu\n", (unsigned long long)p.first, (unsigned long long)p.second);
  }
};

// B1: writes of each hart between the grant of the arbiter and the end in the
// L2.  A grant counts from two cycles later: before that the request is still
// in the store buffer of the hart or (for a CBO) the instruction is not done.
struct DrainMon {
  int64_t  out[NHARTS] = {0, 0};
  uint32_t grant_d1[NHARTS] = {0, 0}, grant_d2[NHARTS] = {0, 0};
  bool     busy_q = false;
  uint32_t src_q = 0;
  uint64_t fails = 0;

  // grant_w: bit h = a write or CBO of hart h is granted in this cycle
  void cycle(uint64_t c, uint32_t grant_w, uint32_t l2_state, bool l2_write,
             uint32_t l2_src, uint32_t drained) {
    bool busy = l2_state != 0 && l2_state != 10 && l2_write;   // not S_IDLE, not S_INIT
    for (int h = 0; h < NHARTS; h++) {
      out[h] += grant_d2[h];
      grant_d2[h] = grant_d1[h];
      grant_d1[h] = (grant_w >> h) & 1U;
      if (busy_q && !busy && (src_q == static_cast<uint32_t>(NHARTS + h) ||
                              src_q == static_cast<uint32_t>(2 * NHARTS + 1 + h)))
        out[h]--;
      if ((drained >> h) & 1U) {
        if (out[h] != 0) {
          if (fails < 5)
            std::fprintf(stderr, "ASSERT FAIL [B1 drained with writes outside] h=%d cyc=%llu writes=%lld\n",
                         h, (unsigned long long)c, (long long)out[h]);
          fails++;
        }
      }
    }
    busy_q = busy;
    src_q = l2_src;
  }
};

// B2: the turns of the arbiter.  Requester r: L1I of hart r, L1D of hart
// r - NHARTS or CBO of hart r - 2 * NHARTS.  Bit r of pend: it waits and is not
// hidden by the lock.  Bit r of grant: it is granted.  A grant is seen one
// cycle after it was decided, so it is compared with pend of the cycle before.
constexpr int NREQ = 3 * NHARTS;

// Most grants to others that a waiting requester may see, with two harts.  Each
// is the largest count seen in the retire tests plus a small margin:
//   L1D  3 seen: the other L1D once, and a turn of the pair below L1D on each
//        side of it.  Bound 4.
//   L1I  7 seen: the pair gets every other turn, and a CBO of either hart and
//        the other L1I can take those turns first.  Bound 8.
//   CBO  1 seen: at worst the other CBO once with an L1D turn on each side.
//        Bound 3.
constexpr unsigned turn_bound(int r) { return r < NHARTS ? 8 : r < 2 * NHARTS ? 4 : 3; }

struct TurnMon {
  unsigned passed[NREQ] = {0}, passed_max[NREQ] = {0}, l1d_twice[NREQ] = {0};
  uint32_t pend_q = 0;
  uint64_t fails = 0;

  static const char *kind(int r) { return r < NHARTS ? "L1I" : r < 2 * NHARTS ? "L1D" : "CBO"; }

  void cycle(uint64_t c, uint32_t pend, uint32_t grant) {
    const uint32_t l1d_mask = ((1U << NHARTS) - 1U) << NHARTS;
    const bool l1d_grant = (grant & l1d_mask) != 0;
    const bool low_grant = (grant & ~l1d_mask) != 0;
    for (int r = 0; r < NREQ; r++) {
      const bool low = r < NHARTS || r >= 2 * NHARTS;
      if ((grant >> r) & 1U) {
        passed[r] = 0;
      } else if (grant != 0 && ((pend_q >> r) & 1U)) {
        if (++passed[r] > passed_max[r]) passed_max[r] = passed[r];
        if (passed[r] == turn_bound(r) + 1) {
          if (fails < 5)
            std::fprintf(stderr, "ASSERT FAIL [B2 %s of hart %d passed over %u times] cyc=%llu\n",
                         kind(r), r % NHARTS, passed[r], (unsigned long long)c);
          fails++;
        }
      }
      if (low_grant) {
        l1d_twice[r] = 0;
      } else if (low && l1d_grant && ((pend_q >> r) & 1U)) {
        if (++l1d_twice[r] == 2) {
          if (fails < 5)
            std::fprintf(stderr, "ASSERT FAIL [B2 L1D twice before a waiting %s of hart %d] cyc=%llu\n",
                         kind(r), r % NHARTS, (unsigned long long)c);
          fails++;
        }
      }
      if (!((pend >> r) & 1U)) {
        passed[r] = 0;
        l1d_twice[r] = 0;
      }
    }
    pend_q = pend;
  }

  void report() {
    std::printf("TURNMAX");
    for (int r = 0; r < NREQ; r++)
      std::printf(" %s%d=%u", kind(r), r % NHARTS, passed_max[r]);
    std::printf("\n");
  }
};

// Interrupt latency of hart 0 against +irqlat
struct IrqLat {
  uint64_t trap_bound = 0, clear_bound = 0, need = 0;
  uint64_t reqs = 0, traps = 0, trap_max = 0, clear_max = 0, req_cyc = 0, fails = 0;
  bool enabled = false, armed = false, req_q = false, wait_trap = false, wait_clear = false;

  bool cycle(uint64_t c, bool req, bool trap) {
    if (armed && req && !req_q && !wait_trap && !wait_clear) {
      reqs++; req_cyc = c; wait_trap = true; wait_clear = true;
    }
    if (wait_trap && trap) {
      traps++; wait_trap = false;
      if (c - req_cyc > trap_max) trap_max = c - req_cyc;
    }
    if (wait_clear && !req) {
      wait_clear = false;
      if (c - req_cyc > clear_max) clear_max = c - req_cyc;
    }
    req_q = req;
    bool late = (wait_trap && c - req_cyc > trap_bound) || (wait_clear && c - req_cyc > clear_bound);
    if (late) {
      std::fprintf(stderr, "ASSERT FAIL [interrupt late] cyc=%llu request=%llu waited=%llu %s\n",
                   (unsigned long long)c, (unsigned long long)reqs,
                   (unsigned long long)(c - req_cyc), wait_trap ? "for the trap" : "for the handler");
      fails++;
    }
    return late;
  }

  void report() {
    std::printf("IRQLAT requests=%llu traps=%llu trap_max=%llu clear_max=%llu\n",
                (unsigned long long)reqs, (unsigned long long)traps,
                (unsigned long long)trap_max, (unsigned long long)clear_max);
    if (traps < need) {
      std::fprintf(stderr, "ASSERT FAIL [interrupts measured] %llu of %llu\n",
                   (unsigned long long)traps, (unsigned long long)need);
      fails++;
    }
  }
};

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
  bool irqchk = false;
  bool need_port_block = false;
  uint64_t irq_handler = 0;
  IrqLat irqlat;
  uint64_t mid_reset = 0;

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
    else if (!std::strcmp(argv[i], "+need_port_block")) need_port_block = true;
    else if (!std::strncmp(argv[i], "+check=", 7)) check_path = argv[i] + 7;
    else if (!std::strncmp(argv[i], "+irqchk=", 8)) irqchk = std::atoi(argv[i] + 8) != 0;
    else if (!std::strncmp(argv[i], "+irq_handler=", 13)) irq_handler = std::strtoull(argv[i] + 13, nullptr, 0);
    else if (!std::strncmp(argv[i], "+check_harts=", 13)) check_harts = static_cast<uint32_t>(std::strtoul(argv[i] + 13, nullptr, 0));
    else if (!std::strncmp(argv[i], "+irqlat=", 8)) {
      unsigned long long t = 0, cl = 0, n = 0;
      if (std::sscanf(argv[i] + 8, "%llu,%llu,%llu", &t, &cl, &n) != 3) {
        std::fprintf(stderr, "ERROR: %s\n", argv[i]);
        return 2;
      }
      irqlat.enabled = true; irqlat.trap_bound = t; irqlat.clear_bound = cl; irqlat.need = n;
    }
    else if (!std::strncmp(argv[i], "+mid_reset=", 11)) mid_reset = std::strtoull(argv[i] + 11, nullptr, 0);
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
  const std::vector<uint8_t> ram_init = ram;

  uint64_t cnt_reads = 0, cnt_writes = 0;

  auto rd8 = [&](uint64_t a) -> uint8_t {
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE) return ram[a - RAM_BASE];
    if (a - CNT_RD < 8) return static_cast<uint8_t>(cnt_reads >> (8 * (a - CNT_RD)));
    if (a - CNT_WR < 8) return static_cast<uint8_t>(cnt_writes >> (8 * (a - CNT_WR)));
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

  HartObs obs[NHARTS];
  IrqChk irq;
  DrainMon drain;
  TurnMon turn;
  uint64_t chk_addr = 0;
  Trace trace;
  trace.main.reserve(65536);

  u->clk_i = 0; u->rst_ni = 1; u->enable_i = 1; u->ext_irq_i = 0;
  u->m_axi_arready = 0; u->m_axi_rvalid = 0; u->m_axi_awready = 0; u->m_axi_wready = 0; u->m_axi_bvalid = 0;
  u->eval();
  u->rst_ni = 0; u->eval();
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

    /* FP result register: an FP operation leaves EX before it writes */
    bool r_we;
    uint8_t r_rd, r_ffl, fp_ret;
    uint64_t r_val, r_pc;

    /* Extract AGU & L1D signals */
    bool agu_accept;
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
      r_we      = ex->r_we_q;
      r_rd      = ex->r_rd_q;
      r_val     = ex->fp_unit_res_q;
      r_ffl     = ex->r_fflags_wen_q ? ex->r_fflags_q : 0;
      r_pc      = ex->fp_pc_q[r_rd & 31];
      fp_ret    = ex->fp_retire_o;
      agu_accept = ex->u_agu_eu__DOT__ex_accept_now;
      killed_cnt = ex->u_agu_eu__DOT__killed_younger_cnt;
      agu_resp  = ex->u_agu_eu__DOT__resp_valid_o;
      if (ex->u_agu_eu__DOT__l1d_err_next_i) {
        l1d_err_kill_cnt[h]++;
        if (ex->u_agu_eu__DOT__s1_valid_q || ex->u_agu_eu__DOT__s2_valid_q || ex->u_agu_eu__DOT__wq_valid_q)
          l1d_err_kill_younger_cnt[h]++;
        if (ex->u_agu_eu__DOT__l1d_req_valid_o)
          l1d_err_kill_req_cnt[h]++;
      }
      {
        uint8_t wq = ex->u_agu_eu__DOT__wq_valid_q;
        agu_inflight = (ex->u_agu_eu__DOT__s1_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__al_valid_q ? 1 : 0) +
                       (wq & 1) + ((wq >> 1) & 1) +
                       (agu_resp ? 1 : 0);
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
      r_we      = ex->r_we_q;
      r_rd      = ex->r_rd_q;
      r_val     = ex->fp_unit_res_q;
      r_ffl     = ex->r_fflags_wen_q ? ex->r_fflags_q : 0;
      r_pc      = ex->fp_pc_q[r_rd & 31];
      fp_ret    = ex->fp_retire_o;
      agu_accept = ex->u_agu_eu__DOT__ex_accept_now;
      killed_cnt = ex->u_agu_eu__DOT__killed_younger_cnt;
      agu_resp  = ex->u_agu_eu__DOT__resp_valid_o;
      if (ex->u_agu_eu__DOT__l1d_err_next_i) {
        l1d_err_kill_cnt[h]++;
        if (ex->u_agu_eu__DOT__s1_valid_q || ex->u_agu_eu__DOT__s2_valid_q || ex->u_agu_eu__DOT__wq_valid_q)
          l1d_err_kill_younger_cnt[h]++;
        if (ex->u_agu_eu__DOT__l1d_req_valid_o)
          l1d_err_kill_req_cnt[h]++;
      }
      {
        uint8_t wq = ex->u_agu_eu__DOT__wq_valid_q;
        agu_inflight = (ex->u_agu_eu__DOT__s1_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__al_valid_q ? 1 : 0) +
                       (wq & 1) + ((wq >> 1) & 1) +
                       (agu_resp ? 1 : 0);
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

    if (r_we && l1_c && l1_wfpr) {
      std::fprintf(stderr, "ASSERT FAIL [A8 two FP register writes] h=%d cyc=%llu r_pc=0x%llx pc1=0x%llx\n",
                   h, (unsigned long long)cycles, (unsigned long long)r_pc, (unsigned long long)pc1);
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
    obs[h].retired += ret_cnt + fp_ret;
    if (irqlat.enabled && h == 0) {
      bool req = ((r->sukuna_top__DOT__mtip | r->sukuna_top__DOT__msip) & 1U) != 0;
      if (irqlat.cycle(cycles, req, tr_v && tr_irq)) done = true;
    }
    if (irqchk && h == 0) {
      auto *ex0 = r->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_stage_ex;
      auto in_handler = [&](uint64_t pc) { return pc >= irq_handler && pc < irq_handler + 8; };
      irq.cycle(cycles, (l0_c && !in_handler(pc0)) || (l1_c && !in_handler(pc1)),
                r->sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_wb__DOT__mret_valid_o,
                tr_v && tr_irq, unc_v, ex0->u_agu_eu__DOT__uncached_resp_valid_i);
    }

    if (((check_harts >> h) & 1U) == 0U)
      return;

    /* A write of an FP register */
    auto emit_fpr = [&](uint64_t pc, uint8_t reg, uint64_t val, uint8_t flags) {
      RetireEvent ev{};
      ev.kind   = EV_INST;
      ev.hart   = static_cast<uint8_t>(h);
      ev.pc     = pc;
      ev.rd     = reg;
      ev.is_fpr = 1;
      ev.val    = val;
      ev.fflags = flags;
      trace.fpr[h][reg & 31].push_back(ev);
    };

    /* An FP operation is recorded when its result is written */
    if (r_we) emit_fpr(r_pc, r_rd, r_val, r_ffl);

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
      }
      trace.main.push_back(ev);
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
      } else if (l1_wfpr && fpr_w) {
        ev.rd     = frd;
        ev.is_fpr = 1;
        ev.val    = fwd;
        emit_fpr(pc1, frd, fwd, 0);
      }
      trace.main.push_back(ev);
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
      trace.main.push_back(ev);
      obs[h].stores++;
    }
    if (unc_v && unc_rdy && unc_wr) {
      RetireEvent ev{};
      ev.kind = EV_STORE;
      ev.hart = static_cast<uint8_t>(h);
      ev.addr = unc_addr;
      ev.val  = unc_wdata;
      ev.strb = unc_wstrb;
      trace.main.push_back(ev);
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
      trace.main.push_back(ev);
      obs[h].traps++;
    }
  };

  auto run_until = [&](uint64_t limit) {
    while (!done && cycles < limit) {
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
      if ((u->m_axi_araddr & ~7ULL) == CNT_RD) cnt_reads++;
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
      if ((u->m_axi_awaddr & ~7ULL) == CNT_WR) cnt_writes++;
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
        irqlat.armed = irqlat.enabled;
      }
      if ((waddr & ~15ULL) == CHK_ADDR && (strb & 0x00ffU)) chk_addr = lo;
      if ((waddr & ~15ULL) == CHK_ADDR && (strb & 0xff00U)) {
        uint64_t got = 0;
        for (int b = 0; b < 8; b++) got |= static_cast<uint64_t>(rd8(chk_addr + b)) << (8 * b);
        if (got != hi) {
          std::fprintf(stderr, "ASSERT FAIL [memory check] cyc=%llu addr=0x%llx got=0x%llx want=0x%llx\n",
                       (unsigned long long)cycles, (unsigned long long)chk_addr,
                       (unsigned long long)got, (unsigned long long)hi);
          assert_fails++;
        }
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

    {
      uint32_t l1d_g  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__l1d_grant_q;
      uint32_t cbo_g  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__cbo_grant_q;
      uint32_t l1i_g  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__l1i_grant_q;
      uint32_t is_wr  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__l2_req_write_q;
      uint32_t mask   = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__lock_mask_q;
      uint32_t cbo_v  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__cbo_req_valid_i;
      uint32_t l1i_v  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__l1i_req_valid_i;
      uint32_t l1d_v  = r->sukuna_top__DOT__u_core__DOT__u_l1_subsys__DOT__u_l2_arb__DOT__l1d_req_valid_i;
      drain.cycle(cycles, (is_wr ? l1d_g : 0U) | cbo_g,
                  r->sukuna_top__DOT__u_l2_cache__DOT__state_q,
                  r->sukuna_top__DOT__u_l2_cache__DOT__req_write_q ||
                    r->sukuna_top__DOT__u_l2_cache__DOT__req_cbo_op_q != 0,
                  r->sukuna_top__DOT__u_l2_cache__DOT__req_src_q,
                  r->sukuna_top__DOT__u_core__DOT__l1d_sbuf_all_empty_q);
      turn.cycle(cycles, l1i_v | ((l1d_v & mask) << NHARTS) | ((cbo_v & mask) << (2 * NHARTS)),
                 l1i_g | (l1d_g << NHARTS) | (cbo_g << (2 * NHARTS)));
    }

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
  };

  if (mid_reset > 0) {
    run_until(mid_reset);
    if (done) {
      std::fprintf(stderr, "FAIL: program exited at cyc=%llu before +mid_reset=%llu\n",
                   (unsigned long long)cycles, (unsigned long long)mid_reset);
      u->final();
      delete u;
      return 8;
    }
    if (obs[0].retired == 0) {
      std::fprintf(stderr, "FAIL: 0 instructions retired before +mid_reset=%llu\n",
                   (unsigned long long)mid_reset);
      u->final();
      delete u;
      return 8;
    }
    if (assert_fails + drain.fails + turn.fails != 0) {
      std::fprintf(stderr, "FAIL: %llu pipeline assertion failures before +mid_reset=%llu\n",
                   (unsigned long long)(assert_fails + drain.fails + turn.fails), (unsigned long long)mid_reset);
      u->final();
      delete u;
      return 4;
    }
    std::printf("MID_RESET at cyc=%llu (warmup h0_ret=%llu h1_ret=%llu)\n",
                (unsigned long long)cycles,
                (unsigned long long)obs[0].retired,
                (unsigned long long)obs[1].retired);

    u->rst_ni = 0;
    u->m_axi_arready = 0; u->m_axi_rvalid = 0; u->m_axi_rlast = 0;
    u->m_axi_awready = 0; u->m_axi_wready = 0; u->m_axi_bvalid = 0;
    u->m_axi_rdata[0] = 0xA5A55A5Au; u->m_axi_rdata[1] = 0x5A5AA5A5u;
    u->m_axi_rdata[2] = 0xDEADBEEFu; u->m_axi_rdata[3] = 0xCAFEBABEu;
    for (int i = 0; i < 10; i++) {
      u->clk_i = 1; u->eval();
      u->clk_i = 0; u->eval();
    }
    u->rst_ni = 1;

    ram = ram_init;
    cnt_reads = 0; cnt_writes = 0;
    g_rng = rand_seed;
    arready = true; rvalid = false; rlast = false;
    awready = true; wready = false; bvalid = false;
    rresp = 0; bresp = 0; rbeat[0] = 0; rbeat[1] = 0;
    rstate = 0; rcnt = 0; rlen = 0; rsize = 0; rbeatno = 0; raddr = 0;
    wstate = 0; wsize = 0; wbeatno = 0; wwait = 0; waddr = 0;
    done = false; exit_code = 0; cycles = 0; assert_fails = 0;
    obs[0] = HartObs{}; obs[1] = HartObs{};
    irq = IrqChk{};
    drain = DrainMon{};
    turn = TurnMon{};
    chk_addr = 0;
    trace = Trace{};
    trace.main.reserve(65536);
    l1d_err_kill_cnt[0] = l1d_err_kill_cnt[1] = 0;
    l1d_err_kill_younger_cnt[0] = l1d_err_kill_younger_cnt[1] = 0;
    l1d_err_kill_req_cnt[0] = l1d_err_kill_req_cnt[1] = 0;
  }

  run_until(maxc);

  uint8_t exit_inflight[2];
  for (int h = 0; h < 2; h++) {
    auto *ex = (h == 0)
      ? u->rootp->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_stage_ex
      : u->rootp->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__1__KET____DOT__u_thread__DOT__u_stage_ex;
    uint8_t wq = ex->u_agu_eu__DOT__wq_valid_q;
    exit_inflight[h] = (ex->u_agu_eu__DOT__s1_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__s2_valid_q ? 1 : 0) +
                       (ex->u_agu_eu__DOT__al_valid_q ? 1 : 0) +
                       (wq & 1) + ((wq >> 1) & 1) +
                       (ex->u_agu_eu__DOT__resp_valid_o ? 1 : 0);
  }

  uint64_t l1d_err_tot = l1d_err_kill_cnt[0] + l1d_err_kill_cnt[1];
  uint64_t l1d_err_yng = l1d_err_kill_younger_cnt[0] + l1d_err_kill_younger_cnt[1];
  uint64_t l1d_err_req = l1d_err_kill_req_cnt[0] + l1d_err_kill_req_cnt[1];
  if (l1d_err_tot > 0) {
    std::printf("L1D_ERR_KILL_MON: total=%llu with_younger=%llu with_l1d_req=%llu\n",
                (unsigned long long)l1d_err_tot, (unsigned long long)l1d_err_yng,
                (unsigned long long)l1d_err_req);
  }

  auto *ex_end = r->__PVT__sukuna_top__DOT__u_core__DOT__gen_threads__BRA__0__KET____DOT__u_thread__DOT__u_stage_ex;
  uint32_t port_blocked = ex_end->u_agu_eu__DOT__mon_port_cnt_q;
  uint32_t unc_held = ex_end->u_agu_eu__DOT__mon_unc_cnt_q;
  u->final();
  delete u;

  if (!done) {
    std::fprintf(stderr, "TIMEOUT after %llu cycles (events=%zu); last inst PCs:",
                 (unsigned long long)cycles, trace.main.size());
    int shown = 0;
    for (size_t i = trace.main.size(); i > 0 && shown < 10; i--) {
      if (trace.main[i - 1].kind == EV_INST) {
        std::fprintf(stderr, " 0x%llx", (unsigned long long)trace.main[i - 1].pc);
        shown++;
      }
    }
    std::fprintf(stderr, "\n");
    return 3;
  }
  if (exit_code != 0) {
    std::fprintf(stderr, "TEST EXIT %llu after %llu cycles (events=%zu); last 15 events:\n",
                 (unsigned long long)exit_code, (unsigned long long)cycles, trace.main.size());
    size_t start = trace.main.size() > 15 ? trace.main.size() - 15 : 0;
    for (size_t i = start; i < trace.main.size(); i++) {
      const auto &e = trace.main[i];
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
  if (irqchk) {
    irq.report();
    assert_fails += irq.fails;
  }
  if (irqlat.enabled) {
    irqlat.report();
    assert_fails += irqlat.fails;
  }
  turn.report();
  assert_fails += drain.fails + turn.fails;
  if (need_port_block) {
    /* FP loads that had to wait for the FP register write port */
    std::printf("port-blocked replays: %u, uncached responses held: %u\n", port_blocked, unc_held);
    if (port_blocked == 0 || unc_held == 0) {
      std::fprintf(stderr, "FAIL: an FP write port conflict of a load was not reached\n");
      return 7;
    }
  }
  if (assert_fails != 0) {
    std::fprintf(stderr, "FAIL: %llu pipeline assertion failures\n", (unsigned long long)assert_fails);
    return 4;
  }

  if (!record_path.empty()) {
    FILE *out = std::fopen(record_path.c_str(), "wb");
    if (!out) { std::fprintf(stderr, "ERROR: cannot write %s\n", record_path.c_str()); return 5; }
    bool written = write_trace(out, trace);
    if (std::fclose(out) != 0 || !written) {
      std::fprintf(stderr, "ERROR: cannot write %s\n", record_path.c_str());
      return 5;
    }
    std::printf("RECORDED %zu retire events and %zu FP register writes (cycles=%llu, h0_ret=%llu h0_st=%llu h0_tr=%llu)\n",
                trace.main.size(), trace.fpr_count(), (unsigned long long)cycles,
                (unsigned long long)obs[0].retired, (unsigned long long)obs[0].stores,
                (unsigned long long)obs[0].traps);
  }

  if (!check_path.empty()) {
    FILE *in = std::fopen(check_path.c_str(), "rb");
    if (!in) { std::fprintf(stderr, "ERROR: cannot read %s\n", check_path.c_str()); return 5; }
    Trace gold;
    bool loaded = read_trace(in, gold);
    std::fclose(in);
    if (!loaded) { std::fprintf(stderr, "ERROR: short file %s\n", check_path.c_str()); return 5; }
    if (!check_trace(gold, trace)) return 6;
    std::printf("PASS retire-trace MATCH: %zu events and %zu FP register writes identical (cycles=%llu, asserts=0)\n",
                trace.main.size(), trace.fpr_count(), (unsigned long long)cycles);
  } else if (record_path.empty()) {
    std::printf("PASS self-check (cycles=%llu, h0_ret=%llu h1_ret=%llu, asserts=0)\n",
                (unsigned long long)cycles,
                (unsigned long long)obs[0].retired, (unsigned long long)obs[1].retired);
  }

  return 0;
}
