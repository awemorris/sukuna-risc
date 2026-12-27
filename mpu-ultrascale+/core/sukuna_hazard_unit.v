// ============================================================================
// Pipeline Hazard & Stall Control Unit (5-Stage: IF1 -> IF2 -> ID -> EX -> WB)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_hazard_unit (
  input  wire clk_i,
  input  wire rst_ni,

  // Memory & EX Stalls
  input  wire ex_stall_i,
  input  wire ex_stall_n_i,
  input  wire id_load_use_stall_i,
  input  wire l1i_miss_i,
  input  wire if2_stall_req_i,

  // Trap / Branch Flush inputs
  input  wire branch_mispredict_i,
  input  wire trap_flush_i,

  // Active-HIGH L1I advance enable and Stall outputs to pipeline stages
  output wire l1i_adv_en_o,
  output wire stall_if1_o,
  output wire stall_if2_o,
  output wire stall_id_o,
  output wire stall_ex_o,

  // Flush outputs to pipeline stages (Squash / Clear)
  output wire flush_if1_o,
  output wire flush_if2_o,
  output wire flush_id_o,
  output wire flush_ex_o
);

  assign l1i_adv_en_o = ex_stall_n_i && !id_load_use_stall_i && !if2_stall_req_i;
  assign stall_if1_o  = ex_stall_i || id_load_use_stall_i || if2_stall_req_i || l1i_miss_i;
  assign stall_if2_o  = ex_stall_i || id_load_use_stall_i;
  assign stall_id_o  = ex_stall_i;
  assign stall_ex_o  = ex_stall_i;

  // Register global_flush into flush_pipe_q to break EX branch -> ID/IF2/IF1 path!
  // On Cycle T+1, flush_pipe_q flushes IF1/IF2/ID and squashes the wrong-path
  // instruction that entered EX on T+1 via flush_ex_o (0 extra branch penalty cycles).
  wire global_flush = branch_mispredict_i || trap_flush_i;
  reg  flush_pipe_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      flush_pipe_q <= 1'b0;
    end else begin
      flush_pipe_q <= global_flush;
    end
  end

  assign flush_if1_o = flush_pipe_q;
  assign flush_if2_o = flush_pipe_q;
  assign flush_id_o  = flush_pipe_q;
  assign flush_ex_o  = trap_flush_i || flush_pipe_q;

endmodule
