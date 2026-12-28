// ============================================================================
// Pipeline Hazard & Stall Control Unit (5-Stage: IF1 -> IF2 -> ID -> EX -> WB)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_hazard_unit #(
  parameter L1I_WAYS = `L1I_WAYS
)(
  input  wire                clk_i,
  input  wire                rst_ni,

  // Memory & EX Stalls
  input  wire                ex_stall_i,
  input  wire                ex_stall_n_i,
  input  wire                l1i_stall_early_i,
  input  wire                l1i_stall_ma_pipe_i,
  input  wire                l1i_ma_busy_i,
  input  wire                l1i_stall_on_busy_i,
  input  wire                l1i_stall_dyn_i,
  input  wire                l1i_miss_i,
  input  wire                if2_stall_req_i,

  // Trap / Branch Flush inputs
  input  wire                branch_mispredict_i,
  input  wire                br_flush_pipe_i,
  input  wire                trap_flush_i,

  // Active-HIGH advance enables and Stall outputs to pipeline stages
  output wire                l1i_adv_en_o,
  output wire [L1I_WAYS-1:0] l1i_ram_en_o,
  output wire [L1I_WAYS-1:0] l1i_tag_en_o,
  output wire                stall_if1_n_o,
  output wire                stall_if2_n_o,
  output wire                stall_if1_o,
  output wire                stall_if2_o,
  output wire                stall_id_o,
  output wire                stall_ex_o,

  // Flush outputs to pipeline stages (Squash / Clear)
  output wire                flush_if1_o,
  output wire                flush_if2_o,
  output wire                flush_id_o,
  output wire                flush_ex_o
);

  wire                l1i_adv_en_int;
  wire [L1I_WAYS-1:0] l1i_ram_en_int;
  wire [L1I_WAYS-1:0] l1i_tag_en_int;
  wire                stall_if1_n_int;
  wire                stall_if2_n_int = ex_stall_n_i;

  // Dedicated single-LUT6 leaf cells for L1I/IF1 enables, per-way data RAM EN, and per-way tag CE
  sukuna_hazard_l1i_en_lut u_l1i_adv_en (
    .if2_stall_ni(if2_stall_req_i),
    .early_eu_i  (l1i_stall_early_i),
    .ma_pipe_i   (l1i_stall_ma_pipe_i),
    .ma_busy_i   (l1i_ma_busy_i),
    .on_busy_i   (l1i_stall_on_busy_i),
    .dyn_i       (l1i_stall_dyn_i),
    .y_o         (l1i_adv_en_int)
  );

  genvar lw;
  generate
    for (lw = 0; lw < L1I_WAYS; lw = lw + 1) begin : gen_l1i_way_en
      sukuna_hazard_l1i_en_lut u_l1i_ram_en (
        .if2_stall_ni(if2_stall_req_i),
        .early_eu_i  (l1i_stall_early_i),
        .ma_pipe_i   (l1i_stall_ma_pipe_i),
        .ma_busy_i   (l1i_ma_busy_i),
        .on_busy_i   (l1i_stall_on_busy_i),
        .dyn_i       (l1i_stall_dyn_i),
        .y_o         (l1i_ram_en_int[lw])
      );

      sukuna_hazard_l1i_en_lut u_l1i_tag_en (
        .if2_stall_ni(if2_stall_req_i),
        .early_eu_i  (l1i_stall_early_i),
        .ma_pipe_i   (l1i_stall_ma_pipe_i),
        .ma_busy_i   (l1i_ma_busy_i),
        .on_busy_i   (l1i_stall_on_busy_i),
        .dyn_i       (l1i_stall_dyn_i),
        .y_o         (l1i_tag_en_int[lw])
      );
    end
  endgenerate

  wire if1_local_stall = if2_stall_req_i || l1i_miss_i;

  sukuna_hazard_l1i_en_lut u_stall_if1_n (
    .if2_stall_ni(if1_local_stall),
    .early_eu_i  (l1i_stall_early_i),
    .ma_pipe_i   (l1i_stall_ma_pipe_i),
    .ma_busy_i   (l1i_ma_busy_i),
    .on_busy_i   (l1i_stall_on_busy_i),
    .dyn_i       (l1i_stall_dyn_i),
    .y_o         (stall_if1_n_int)
  );

  assign l1i_adv_en_o  = l1i_adv_en_int;
  assign l1i_ram_en_o  = l1i_ram_en_int;
  assign l1i_tag_en_o  = l1i_tag_en_int;
  assign stall_if1_n_o = stall_if1_n_int;
  assign stall_if2_n_o = stall_if2_n_int;
  assign stall_if1_o   = ex_stall_i || if2_stall_req_i || l1i_miss_i;
  assign stall_if2_o   = ex_stall_i;
  assign stall_id_o    = ex_stall_i;
  assign stall_ex_o    = ex_stall_i;

  // Register pipeline flush into flush_pipe_q from the dedicated EX flush LUT
  reg  flush_pipe_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      flush_pipe_q <= 1'b0;
    end else begin
      flush_pipe_q <= br_flush_pipe_i;
    end
  end

  assign flush_if1_o = flush_pipe_q;
  assign flush_if2_o = flush_pipe_q;
  assign flush_id_o  = flush_pipe_q;
  assign flush_ex_o  = trap_flush_i || flush_pipe_q;

`ifndef SYNTHESIS
  wire orig_l1i_adv_en   = !(ex_stall_i || if2_stall_req_i);
  wire orig_global_flush = branch_mispredict_i || trap_flush_i;
  reg [31:0] cov_if2_ex_q, cov_miss_ex_q, cov_miss_if2_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cov_if2_ex_q   <= 32'd0;
      cov_miss_ex_q  <= 32'd0;
      cov_miss_if2_q <= 32'd0;
    end else begin
      if (if2_stall_req_i && ex_stall_i)     cov_if2_ex_q   <= cov_if2_ex_q   + 32'd1;
      if (l1i_miss_i && ex_stall_i)          cov_miss_ex_q  <= cov_miss_ex_q  + 32'd1;
      if (l1i_miss_i && if2_stall_req_i)     cov_miss_if2_q <= cov_miss_if2_q + 32'd1;
    end
  end
  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (l1i_adv_en_o !== orig_l1i_adv_en) begin
        $fatal(1, "hazard_unit: l1i_adv_en_o mismatch");
      end
      if (l1i_ram_en_o !== {L1I_WAYS{orig_l1i_adv_en}}) begin
        $fatal(1, "hazard_unit: l1i_ram_en_o mismatch");
      end
      if (l1i_tag_en_o !== {L1I_WAYS{orig_l1i_adv_en}}) begin
        $fatal(1, "hazard_unit: l1i_tag_en_o mismatch");
      end
      if (br_flush_pipe_i !== orig_global_flush) begin
        $fatal(1, "hazard_unit: br_flush_pipe_i mismatch");
      end
      if (stall_if1_n_o !== !stall_if1_o) begin
        $fatal(1, "hazard_unit: stall_if1_n_o mismatch");
      end
      if (stall_if2_n_o !== !stall_if2_o) begin
        $fatal(1, "hazard_unit: stall_if2_n_o mismatch");
      end
    end
  end
  final begin
    if ((cov_if2_ex_q != 32'd0) || (cov_miss_ex_q != 32'd0) || (cov_miss_if2_q != 32'd0)) begin
      $display("EQ_MON [l1i_stall_cov]: if2_and_ex=%0d miss_and_ex=%0d miss_and_if2=%0d",
               cov_if2_ex_q, cov_miss_ex_q, cov_miss_if2_q);
    end
  end
`endif

  wire _unused_haz = &{1'b0, branch_mispredict_i, 1'b0};

endmodule

(* dont_touch = "true" *)
module sukuna_hazard_l1i_en_lut (
  input  wire if2_stall_ni,
  input  wire early_eu_i,
  input  wire ma_pipe_i,
  input  wire ma_busy_i,
  input  wire on_busy_i,
  input  wire dyn_i,
  output wire y_o
);
  assign y_o = !if2_stall_ni && !(early_eu_i || ma_pipe_i || (ma_busy_i && (on_busy_i || dyn_i)));
endmodule
