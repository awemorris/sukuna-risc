/*
 * Standalone PLIC Atomic Claim & Complete Enable Check Testbench
 */
#include <cstdint>
#include <cstdio>
#include "Vsukuna_plic.h"
#include "verilated.h"

static Vsukuna_plic *u;

static void tick() {
  u->clk_i = 1; u->eval();
  u->clk_i = 0; u->eval();
}

static void wr(uint64_t off, uint64_t val) {
  u->req_valid_i = 1; u->req_write_i = 1; u->req_addr_i = 0x0C000000ull + off;
  u->req_wdata_i = val; u->req_wstrb_i = 0x0F;
  tick();
  u->req_valid_i = 0; u->req_write_i = 0;
}

static uint32_t rd(uint64_t off) {
  u->req_valid_i = 1; u->req_write_i = 0; u->req_addr_i = 0x0C000000ull + off;
  u->req_wdata_i = 0; u->req_wstrb_i = 0x0F;
  tick();
  u->req_valid_i = 0;
  return (uint32_t)(u->resp_rdata_o & 0xFFFFFFFFu);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  u = new Vsukuna_plic;
  int fails = 0;

  // Test 1: 2 contexts claiming the same enabled source with gap 1..8 cycles, phase 0..5
  for (int phase = 0; phase < 6; phase++) {
    for (int gap = 1; gap <= 8; gap++) {
      u->rst_ni = 0; u->req_valid_i = 0; u->ext_irq_i = 0;
      for (int i = 0; i < 4; i++) tick();
      u->rst_ni = 1;
      wr(0x000004, 1);        // Source 1 priority = 1
      wr(0x002000, 1u << 1);  // Context 0 enable src 1
      wr(0x002080, 1u << 1);  // Context 1 enable src 1
      wr(0x200000, 0);        // Context 0 threshold = 0
      wr(0x201000, 0);        // Context 1 threshold = 0
      u->ext_irq_i = (1u << 1);
      for (int i = 0; i < 12 + phase; i++) tick();
      uint32_t c0 = rd(0x200004);
      for (int i = 1; i < gap; i++) tick();
      uint32_t c1 = rd(0x201004);
      if (c0 != 1 || c1 != 0) {
        fprintf(stderr, "FAIL atomic-claim phase=%d gap=%d: c0=%u c1=%u (want 1, 0)\n", phase, gap, c0, c1);
        fails++;
      }
    }
  }

  // Test 2: Complete from context where source is disabled must NOT release claimed gateway
  u->rst_ni = 0; u->req_valid_i = 0; u->ext_irq_i = 0;
  for (int i = 0; i < 4; i++) tick();
  u->rst_ni = 1;
  wr(0x000008, 1);        // Source 2 priority = 1
  wr(0x002000, 1u << 2);  // Context 0 enable src 2
  wr(0x002080, 0);        // Context 1 disable src 2
  wr(0x200000, 0);
  u->ext_irq_i = (1u << 2);
  for (int i = 0; i < 12; i++) tick();
  uint32_t c0 = rd(0x200004);
  if (c0 != 2) { fprintf(stderr, "FAIL complete-enable initial claim: got %u\n", c0); fails++; }
  wr(0x201004, 2); // Bogus complete from disabled Context 1 -> must be ignored
  for (int i = 0; i < 12; i++) tick();
  uint32_t c0_again = rd(0x200004);
  if (c0_again != 0) { fprintf(stderr, "FAIL complete-enable bogus complete re-triggered src 2: got %u\n", c0_again); fails++; }
  wr(0x200004, 2); // Valid complete from Context 0 -> level IRQ re-pends
  for (int i = 0; i < 12; i++) tick();
  uint32_t c0_valid = rd(0x200004);
  if (c0_valid != 2) { fprintf(stderr, "FAIL complete-enable valid complete did not re-pend: got %u\n", c0_valid); fails++; }

  // Test 3: Continuous empty-claim polling (2-cycle and 4-cycle cadence, all phases)
  // must NOT starve the PLIC tournament-tree scanner from delivering an asserted IRQ.
  const int cadences[2] = {2, 4};
  for (int ci = 0; ci < 2; ci++) {
    int period = cadences[ci];
    for (int phase = 0; phase < 6; phase++) {
      u->rst_ni = 0; u->req_valid_i = 0; u->ext_irq_i = 0;
      for (int i = 0; i < 4; i++) tick();
      u->rst_ni = 1;
      wr(0x00000C, 3);        // Source 3 priority = 3
      wr(0x002000, 1u << 3);  // Context 0 enable src 3
      wr(0x002080, 1u << 3);  // Context 1 enable src 3
      wr(0x200000, 0);        // Context 0 threshold = 0
      wr(0x201000, 0);        // Context 1 threshold = 0
      for (int i = 0; i < phase; i++) tick();
      // Assert IRQ while continuously polling empty CLAIM on Context 0
      u->ext_irq_i = (1u << 3);
      uint32_t got = 0;
      for (int step = 0; step < 32; step++) {
        uint32_t c = rd(0x200004);
        if (c == 3) { got = c; break; }
        for (int t = 1; t < period; t++) tick();
      }
      if (got != 3) {
        fprintf(stderr, "FAIL empty-claim-starvation period=%d phase=%d: never claimed src 3 (meip=0x%x)\n",
                period, phase, (unsigned)u->meip_o);
        fails++;
      }
    }
  }

  delete u;
  if (fails == 0) {
    printf("tb_plic_atomic: ALL PASS (48/48 atomic claim + complete enable + 12/12 empty-claim starvation)\n");
    return 0;
  }
  printf("tb_plic_atomic: %d FAILURES\n", fails);
  return 1;
}
