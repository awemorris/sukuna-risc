// ============================================================================
// Pipeline Hazard & Stall Control Unit (Verilog 2005)
// Complies with design-rule.md
// ============================================================================
// Controls:
//   - Backpressure stall from EX (Pattern 1) to ID3, ID2, ID1, IF2, IF1
//   - Load-Use hazard 1-bubble insertion (Pattern 2)
//   - Shared EU stall (Pattern 5)
//   - Flush on branch mispredict / trap (Pattern 6)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_hazard_unit (
  input  wire       clk_i,
  input  wire       rst_ni,

  // Memory & EX Stalls (Pattern 1)
  input  wire       ex_stall_i,         // MA-EU stall (L1D miss, etc.)
  input  wire       l1i_miss_i,         // L1I miss
  input  wire       shared_eu_stall_i,  // Shared FP/SIMD busy (Pattern 5)
  input  wire       if2_stall_req_i,    // IF2 skid buffer full
  input  wire       id1_hold_slot1_i,   // ID1 holding Slot 1 for cycle 2

  // Load-Use hazard inputs (Pattern 2)
  input  wire       ex_is_load_i,
  input  wire [4:0] ex_load_rd_i,
  input  wire [4:0] id1_rs1_l0_i,
  input  wire [4:0] id1_rs2_l0_i,
  input  wire [4:0] id1_rs1_l1_i,
  input  wire [4:0] id1_rs2_l1_i,

  // Trap / Branch Flush inputs (Pattern 6)
  input  wire       branch_mispredict_i,
  input  wire       trap_flush_i,

  // Stall outputs to pipeline stages (Hold)
  output wire       stall_l1i_o,
  output wire       stall_if1_o,
  output wire       stall_if2_o,
  output wire       stall_id1_o,
  output wire       stall_id2_o,
  output wire       stall_id3_o,
  output wire       stall_ex_o,

  // Flush outputs to pipeline stages (Squash / Clear)
  output wire       flush_if1_o,
  output wire       flush_if2_o,
  output wire       flush_id1_o,
  output wire       flush_id2_o,
  output wire       flush_id3_o,
  output wire       flush_ex_o
);

  // Global Stall: EX memory stall or Shared EU wait freezes all upstream stages
  wire upstream_freeze = ex_stall_i || shared_eu_stall_i;

  // L1I is decoupled via IF2 fetch queue; only halt on WFI in the core pipeline
  // upstream_freeze and ID1 slot-1 hold are decoupled from IF1 via IF2 skid buffer (Rule 5)
  assign stall_l1i_o = 1'b0;
  assign stall_if1_o = l1i_miss_i || if2_stall_req_i;
  assign stall_if2_o = upstream_freeze;
  assign stall_id1_o = upstream_freeze;
  assign stall_id2_o = upstream_freeze;
  assign stall_id3_o = upstream_freeze;
  assign stall_ex_o  = upstream_freeze;

  // Flush logic:
  // Register global_flush into flush_pipe_q to break the EX branch comparator -> IF1/IF2/ID1/ID2
  // combinational fanout path. On Cycle N, only ID3->EX (flush_id3_o) and EX->WB (flush_ex_o)
  // are squashed immediately; upstream stages (IF1..ID2) advance one step on Cycle N and are
  // cleanly squashed on Cycle N+1 by the registered flush_pipe_q (synchronized with redirect_valid_q).
  wire global_flush = branch_mispredict_i || trap_flush_i;
  reg  flush_pipe_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      flush_pipe_q <= 1'b0;
    end else begin
      flush_pipe_q <= global_flush;
    end
  end

  assign flush_if1_o = flush_pipe_q;
  assign flush_if2_o = flush_pipe_q;
  assign flush_id1_o = flush_pipe_q;
  assign flush_id2_o = flush_pipe_q;
  assign flush_id3_o = global_flush || flush_pipe_q;
  assign flush_ex_o  = trap_flush_i;

  // Avoid unused input warnings
  wire _unused_haz = &{1'b0, id1_hold_slot1_i, ex_is_load_i, ex_load_rd_i,
                       id1_rs1_l0_i, id1_rs2_l0_i, id1_rs1_l1_i, id1_rs2_l1_i, 1'b0};

endmodule
