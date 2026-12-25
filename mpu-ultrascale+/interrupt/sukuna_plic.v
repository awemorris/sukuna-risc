// ============================================================================
// Platform-Level Interrupt Controller (PLIC) (Verilog 2005)
// Complies with design-rule.md
// Routes 32 external interrupts to 3 Harts (M-mode & S-mode contexts)
// Compatible with RISC-V Standard PLIC memory map (0x0C00_0000)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_plic #(
  parameter NUM_SOURCES = 32,
  parameter NUM_HARTS   = `NUM_HARTS,
  parameter XLEN        = `XLEN
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // External Interrupt Sources (Source 0 is reserved)
  input  wire [NUM_SOURCES-1:0] ext_irq_i,

  // MMIO Interface
  input  wire                   req_valid_i,
  input  wire                   req_write_i,
  input  wire [XLEN-1:0]        req_addr_i,
  input  wire [XLEN-1:0]        req_wdata_i,
  input  wire [(XLEN/8)-1:0]    req_wstrb_i,
  output wire                   req_ready_o,
  output reg                    resp_valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]        resp_rdata_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // External Interrupt Notifications per Hart (M-mode & S-mode)
  output wire [NUM_HARTS-1:0]   meip_o,
  output wire [NUM_HARTS-1:0]   seip_o
);

  localparam NUM_CONTEXTS = NUM_HARTS * 2; // Context 0..2 = M-mode, Context 3..5 = S-mode

  // --------------------------------------------------------------------------
  // PLIC Storage Registers (instantiated via am_reg_wide macros)
  // --------------------------------------------------------------------------
  reg [NUM_SOURCES-1:0] pending_q;                    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [NUM_SOURCES-1:0] claimed_q;                    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [NUM_CONTEXTS-1:0] context_irq_q;               /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  assign req_ready_o = 1'b1;

  wire [23:0] offset = req_addr_i[23:0];
  wire [2:0]  ctx_idx = offset[14:12];

  // Source Priority RAMs (32 sources of 3 bits)
  wire [2:0] priority_out [0:NUM_SOURCES-1];
  wire [NUM_SOURCES-1:0] priority_wen;
  genvar gpr;
  generate
    assign priority_out[0] = 3'd0;
    for (gpr = 1; gpr < NUM_SOURCES; gpr = gpr + 1) begin : gen_priority_ram
      assign priority_wen[gpr] = req_valid_i && req_write_i && (offset < 24'h001000) && (offset[6:2] == gpr[4:0]);
      am_reg_wide #(
        .W       (3),
        .RST_DATA(1)
      ) u_prio_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (priority_wen[gpr]),
        .d    (req_wdata_i[2:0]),
        .q    (priority_out[gpr])
      );
    end
  endgenerate

  // Context Enable RAMs (NUM_CONTEXTS contexts of 32 bits, stride 0x80 bytes)
  localparam [23:0] ENABLE_END = 24'h002000 + (NUM_CONTEXTS[23:0] << 7);
  wire [NUM_SOURCES-1:0] enable_out [0:NUM_CONTEXTS-1];
  wire [NUM_CONTEXTS-1:0] enable_wen;
  genvar gen_en;
  generate
    for (gen_en = 0; gen_en < NUM_CONTEXTS; gen_en = gen_en + 1) begin : gen_enable_ram
      assign enable_wen[gen_en] = req_valid_i && req_write_i &&
                                  (offset >= 24'h002000 && offset < ENABLE_END) &&
                                  (offset[9:7] == gen_en[2:0]);
      am_reg_wide #(
        .W       (NUM_SOURCES),
        .RST_DATA(1)
      ) u_enable_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (enable_wen[gen_en]),
        .d    ({req_wdata_i[NUM_SOURCES-1:1], 1'b0}),
        .q    (enable_out[gen_en])
      );
    end
  endgenerate

  // Context Threshold RAMs (6 contexts of 3 bits)
  wire [2:0] threshold_out [0:NUM_CONTEXTS-1];
  wire [NUM_CONTEXTS-1:0] threshold_wen;
  genvar gth;
  generate
    for (gth = 0; gth < NUM_CONTEXTS; gth = gth + 1) begin : gen_threshold_ram
      assign threshold_wen[gth] = req_valid_i && req_write_i && (offset >= 24'h200000) && !offset[2] && (ctx_idx == gth[2:0]);
      am_reg_wide #(
        .W       (3),
        .RST_DATA(1)
      ) u_thresh_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (threshold_wen[gth]),
        .d    (req_wdata_i[2:0]),
        .q    (threshold_out[gth])
      );
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Interrupt Arbitration: 1 Shared Time-Multiplexed 2-Stage Tournament Tree
  // Cycles across NUM_CONTEXTS (1 cycle/context -> 4 cycles = 10ns @ 400 MHz).
  // Since sources 0..31 are ordered left-to-right, left always has lower ID
  // so equal-priority tie-break reduces cleanly to (a[7:5] >= b[7:5]) ? a : b!
  // --------------------------------------------------------------------------
  reg [4:0] context_max_id   [0:NUM_CONTEXTS-1];
  reg [2:0] scan_ctx_q;
  reg [2:0] s1_ctx_q;
  reg       s1_skip_q;
  reg [63:0] s1_cand_q;

  function [7:0] plic_cand_max;
    input [7:0] a; // [7:5] = prio, [4:0] = id (strictly smaller ID than b)
    input [7:0] b;
    begin
      plic_cand_max = (a[7:5] >= b[7:5]) ? a : b;
    end
  endfunction

  // Select current context's enable mask and threshold
  reg [NUM_SOURCES-1:0] scan_enable;
  reg [2:0]             scan_thresh;
  integer sc;
  always @(*) begin
    scan_enable = {NUM_SOURCES{1'b0}};
    scan_thresh = 3'd0;
    for (sc = 0; sc < NUM_CONTEXTS; sc = sc + 1) begin
      if (scan_ctx_q == sc[2:0]) begin
        scan_enable = enable_out[sc];
        scan_thresh = threshold_out[sc];
      end
    end
  end

  wire [7:0] l0_cand [0:31];
  wire [7:0] l1_cand [0:15];
  wire [7:0] l2_cand [0:7];
  wire [7:0] l3_cand [0:3];
  wire [7:0] l4_cand [0:1];
  wire [7:0] l5_winner;

  genvar gs;
  generate
    assign l0_cand[0] = 8'd0;
    for (gs = 1; gs < 32; gs = gs + 1) begin : gen_l0
      wire act = pending_q[gs] && scan_enable[gs] && (priority_out[gs] > scan_thresh);
      assign l0_cand[gs] = act ? {priority_out[gs], gs[4:0]} : 8'd0;
    end
    for (gs = 0; gs < 16; gs = gs + 1) begin : gen_l1
      assign l1_cand[gs] = plic_cand_max(l0_cand[2*gs], l0_cand[2*gs+1]);
    end
    for (gs = 0; gs < 8; gs = gs + 1) begin : gen_l2
      assign l2_cand[gs] = plic_cand_max(l1_cand[2*gs], l1_cand[2*gs+1]);
    end
    for (gs = 0; gs < 4; gs = gs + 1) begin : gen_l3
      assign l3_cand[gs] = plic_cand_max(s1_cand_q[(2*gs)*8 +: 8], s1_cand_q[(2*gs+1)*8 +: 8]);
    end
    for (gs = 0; gs < 2; gs = gs + 1) begin : gen_l4
      assign l4_cand[gs] = plic_cand_max(l3_cand[2*gs], l3_cand[2*gs+1]);
    end
    assign l5_winner = plic_cand_max(l4_cand[0], l4_cand[1]);
  endgenerate

  // Assign M-mode and S-mode external interrupts
  genvar h;
  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_ext_irqs
      assign meip_o[h] = context_irq_q[h];
      assign seip_o[h] = context_irq_q[NUM_HARTS + h];
    end
  endgenerate

  // --------------------------------------------------------------------------
  // MMIO Address Decoding (Offset from 0x0C00_0000)
  // --------------------------------------------------------------------------
  reg [63:0] rdata_comb;
  reg [4:0]  claim_id_raw;
  wire [4:0] claim_id_comb = (claim_id_raw != 5'd0 && pending_q[claim_id_raw] && !claimed_q[claim_id_raw]) ?
                             claim_id_raw : 5'd0;
  integer k;
  always @(*) begin
    rdata_comb   = 64'd0;
    claim_id_raw = 5'd0;
    for (k = 0; k < NUM_CONTEXTS; k = k + 1) begin
      if (ctx_idx == k[2:0]) claim_id_raw = context_max_id[k];
    end
    if (offset < 24'h001000) begin
      // Source Priorities: 0x000000 - 0x00007C
      for (k = 1; k < NUM_SOURCES; k = k + 1) begin
        if (offset[6:2] == k[4:0]) rdata_comb = {61'd0, priority_out[k]};
      end
    end else if (offset == 24'h001000) begin
      // Pending Bits
      rdata_comb = {32'd0, pending_q};
    end else if (offset >= 24'h002000 && offset < ENABLE_END) begin
      // Context Enables: 0x002000 + 0x80 * context
      for (k = 0; k < NUM_CONTEXTS; k = k + 1) begin
        if (offset[9:7] == k[2:0]) rdata_comb = {32'd0, enable_out[k]};
      end
    end else if (offset >= 24'h200000) begin
      // Threshold and Claim: 0x200000 + 0x1000 * context
      for (k = 0; k < NUM_CONTEXTS; k = k + 1) begin
        if (ctx_idx == k[2:0]) begin
          if (offset[2]) begin
            // Claim Read (offset + 4): verify source is still pending & unclaimed atomically
            rdata_comb = {59'd0, claim_id_comb};
          end else begin
            // Threshold (offset + 0)
            rdata_comb = {61'd0, threshold_out[k]};
          end
        end
      end
    end
  end

  reg complete_ctx_en;
  integer ce;
  always @(*) begin
    complete_ctx_en = 1'b0;
    for (ce = 0; ce < NUM_CONTEXTS; ce = ce + 1) begin
      if (ctx_idx == ce[2:0]) complete_ctx_en = enable_out[ce][req_wdata_i[4:0]];
    end
  end

  // Decouple context_max_id clear/skip from 32:1 pending_q/claimed_q lookup (cuts 4 LUT levels @ 400 MHz):
  // Gate with (claim_id_raw != 5'd0) so continuous empty-claim polling cannot starve the scanner;
  // when claim_id_raw is non-zero (valid or stale), clearing matching context_max_id is a safe cleanup.
  wire claim_read_req = req_valid_i && !req_write_i && (offset >= 24'h200000) && offset[2] && (claim_id_raw != 5'd0);
  wire claim_fire     = claim_read_req && (claim_id_comb != 5'd0);
  wire complete_fire  = req_valid_i &&  req_write_i && (offset >= 24'h200000) && offset[2] && (req_wdata_i[4:0] != 5'd0) && complete_ctx_en;

  // --------------------------------------------------------------------------
  // Register Updates & External Interrupt Latching (Gateway Claim/Complete)
  // --------------------------------------------------------------------------
  integer ci;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pending_q     <= {NUM_SOURCES{1'b0}};
      claimed_q     <= {NUM_SOURCES{1'b0}};
      context_irq_q <= {NUM_CONTEXTS{1'b0}};
      scan_ctx_q    <= 3'd0;
      s1_ctx_q      <= 3'd0;
      s1_skip_q     <= 1'b0;
      s1_cand_q     <= 64'd0;
      for (ci = 0; ci < NUM_CONTEXTS; ci = ci + 1) begin
        context_max_id[ci] <= 5'd0;
      end
      resp_valid_o <= 1'b0;
      resp_rdata_o <= {XLEN{1'b0}};
    end else begin
      // Gateway: latch external level IRQs only for non-claimed sources (prevents level re-trigger before Complete!)
      pending_q    <= pending_q | (ext_irq_i & ~claimed_q);
      pending_q[0] <= 1'b0; // Source 0 is hardwired to 0

      // Advance shared tournament tree scanner across contexts
      scan_ctx_q <= (scan_ctx_q + 3'd1 >= NUM_CONTEXTS[2:0]) ? 3'd0 : (scan_ctx_q + 3'd1);
      s1_ctx_q   <= scan_ctx_q;
      s1_skip_q  <= claim_read_req;
      s1_cand_q  <= {l2_cand[7], l2_cand[6], l2_cand[5], l2_cand[4],
                     l2_cand[3], l2_cand[2], l2_cand[1], l2_cand[0]};

      // Commit stage-2 winner for s1_ctx_q (unless invalidated by Claim read)
      if (!s1_skip_q && !claim_read_req) begin
        for (ci = 0; ci < NUM_CONTEXTS; ci = ci + 1) begin
          if (s1_ctx_q == ci[2:0]) begin
            context_max_id[ci] <= l5_winner[4:0];
            context_irq_q[ci]  <= (l5_winner[7:5] > 3'd0);
          end
        end
      end

      // Response to MMIO (replicate 32-bit word into upper lane when offset[2]==1 for 64-bit bus lw alignment)
      resp_valid_o <= req_valid_i;
      resp_rdata_o <= offset[2] ? {rdata_comb[31:0], rdata_comb[31:0]} : rdata_comb;

      // Handle Claim (clears pending, marks gateway claimed, drops claiming & any stale context holding same ID)
      if (claim_fire) begin
        pending_q[claim_id_comb] <= 1'b0;
        claimed_q[claim_id_comb] <= 1'b1;
      end
      if (claim_read_req) begin
        for (ci = 0; ci < NUM_CONTEXTS; ci = ci + 1) begin
          if ((ctx_idx == ci[2:0]) || (context_max_id[ci] == claim_id_raw)) begin
            context_max_id[ci] <= 5'd0;
            context_irq_q[ci]  <= 1'b0;
          end
        end
      end

      // Handle Complete (re-opens gateway so level IRQ can re-pend if still asserted)
      if (complete_fire) begin
        claimed_q[req_wdata_i[4:0]] <= 1'b0;
      end
    end
  end

endmodule
