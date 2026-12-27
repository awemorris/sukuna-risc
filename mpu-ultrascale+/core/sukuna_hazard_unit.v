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
  input  wire id_lu_nos2b_i,
  input  wire id_lu_s2b_i,
  input  wire ma_s2b_resp_ok_i,
  input  wire l1i_miss_i,
  input  wire if2_stall_req_i,

  // Trap / Branch Flush inputs
  input  wire branch_mispredict_i,
  input  wire trap_flush_i,

  // Active-HIGH advance enables and Stall outputs to pipeline stages
  output wire l1i_adv_en_o,
  output wire stall_if1_n_o,
  output wire stall_if2_n_o,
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

  wire l1i_adv_en_int  = ex_stall_n_i && !id_lu_nos2b_i && (!id_lu_s2b_i || ma_s2b_resp_ok_i) && !if2_stall_req_i;
  wire stall_if1_n_int = ex_stall_n_i && !id_lu_nos2b_i && (!id_lu_s2b_i || ma_s2b_resp_ok_i) && !if2_stall_req_i && !l1i_miss_i;
  wire stall_if2_n_int = ex_stall_n_i && !id_lu_nos2b_i && (!id_lu_s2b_i || ma_s2b_resp_ok_i);

  assign l1i_adv_en_o  = l1i_adv_en_int;
  assign stall_if1_n_o = stall_if1_n_int;
  assign stall_if2_n_o = stall_if2_n_int;
  assign stall_if1_o   = ex_stall_i || id_load_use_stall_i || if2_stall_req_i || l1i_miss_i;
  assign stall_if2_o   = ex_stall_i || id_load_use_stall_i;
  assign stall_id_o    = ex_stall_i;
  assign stall_ex_o    = ex_stall_i;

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

`ifndef SYNTHESIS
  wire orig_l1i_adv_en = !(ex_stall_i || id_load_use_stall_i || if2_stall_req_i);
  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (l1i_adv_en_o !== orig_l1i_adv_en) begin
        $fatal(1, "hazard_unit: l1i_adv_en_o mismatch");
      end
      if (stall_if1_n_o !== !stall_if1_o) begin
        $fatal(1, "hazard_unit: stall_if1_n_o mismatch");
      end
      if (stall_if2_n_o !== !stall_if2_o) begin
        $fatal(1, "hazard_unit: stall_if2_n_o mismatch");
      end
    end
  end
`endif

endmodule
