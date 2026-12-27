// ============================================================================
// Pipeline Stage: IF2 (Instruction Fetch 2) (Verilog 2005)
// Complies with design-rule.md & style.md
// ============================================================================
// Responsibilities:
//   - Receives 64-bit instruction blocks from L1I cache (strictly 8-byte aligned)
//   - Connects L1I response directly to ID1 pipeline registers (no multi-entry queue)
//   - 1-line holding skid buffer to absorb L1I 1-cycle latency when ID1 holds Slot 1
//   - Dispatches Slot 0 (even address 8N) and Slot 1 (odd address 8N+4) to ID1
//   - When target is odd (if1_odd_i), Slot 0 is NOPed, Slot 1 is dispatched
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_if2 #(
  parameter HART_ID  = 0,
  parameter XLEN     = `XLEN,
  parameter RESET_PC = 64'h0000_0000_8000_0000
)(
  input  wire             clk_i,
  input  wire             rst_ni,

  // Pipeline flow controls
  input  wire             stall_i,
  input  wire             flush_i,
  input  wire [1:0]       consume_step_i,

  // Inputs from IF1 stage
  input  wire             if1_valid_i,
  input  wire [XLEN-1:0]  if1_pc_i,
  input  wire             if1_odd_i,
  input  wire             if1_fault_i,
  input  wire             if1_acc_fault_i,

  // L1I Response Interface (64-bit instruction pair)
  input  wire             l1i_resp_valid_i,
  input  wire [63:0]      l1i_inst_i,
  input  wire             l1i_err_i,
  input  wire             l1i_miss_i,
  input  wire             l1i_is_miss_i,

  // Stall request to IF1 (when skid buffer is holding a line or ID is holding Slot 1)
  output wire             if2_stall_req_o,

  // Pipeline outputs to ID1 stage
  output wire             if2_valid0_o,
  output wire [XLEN-1:0]  if2_pc0_o,
  output wire [31:0]      if2_inst0_o,
  output wire             if2_fault0_o,
  output wire             if2_acc_fault0_o,
  output wire             if2_miss_o,

  output wire             if2_valid1_o,
  output wire [XLEN-1:0]  if2_pc1_o,
  output wire [31:0]      if2_inst1_o
);

  // Main stage registers (registered L1I response)
  reg              reg_valid0_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   reg_pc0_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 16 *) reg [31:0] reg_inst0_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              reg_fault0_q;
  reg              reg_acc_fault0_q;
  reg              reg_miss_q;
  reg              reg_valid1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   reg_pc1_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 16 *) reg [31:0] reg_inst1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // 3-entry holding skid buffer to absorb L1I latency and downstream stalls
  reg [63:0]       skid0_data_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   skid0_pc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              skid0_odd_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              skid0_fault_q;
  reg              skid0_acc_fault_q;
  reg              skid0_miss_q;

  reg [63:0]       skid1_data_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   skid1_pc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              skid1_odd_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              skid1_fault_q;
  reg              skid1_acc_fault_q;
  reg              skid1_miss_q;

  reg [63:0]       skid2_data_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   skid2_pc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              skid2_odd_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              skid2_fault_q;
  reg              skid2_acc_fault_q;
  reg              skid2_miss_q;

  reg [2:0]        skid_valid_q;
  reg              skid_any_valid_q;
  reg [1:0]        skid_rd_q;
  reg [1:0]        skid_wr_q;

  assign if2_stall_req_o = skid_any_valid_q;

  wire in_acc_fault   = if1_acc_fault_i || (l1i_resp_valid_i && l1i_err_i);
  wire resp_available = if1_valid_i && !l1i_miss_i && (l1i_resp_valid_i || if1_fault_i);

  // Ring-buffer head read mux (driven only by 2-bit local skid_rd_q)
  wire [63:0]     head_data      = (skid_rd_q == 2'd0) ? skid0_data_q      :
                                   (skid_rd_q == 2'd1) ? skid1_data_q      : skid2_data_q;
  wire [XLEN-1:0] head_pc        = (skid_rd_q == 2'd0) ? skid0_pc_q        :
                                   (skid_rd_q == 2'd1) ? skid1_pc_q        : skid2_pc_q;
  wire            head_odd       = (skid_rd_q == 2'd0) ? skid0_odd_q       :
                                   (skid_rd_q == 2'd1) ? skid1_odd_q       : skid2_odd_q;
  wire            head_fault     = (skid_rd_q == 2'd0) ? skid0_fault_q     :
                                   (skid_rd_q == 2'd1) ? skid1_fault_q     : skid2_fault_q;
  wire            head_acc_fault = (skid_rd_q == 2'd0) ? skid0_acc_fault_q :
                                   (skid_rd_q == 2'd1) ? skid1_acc_fault_q : skid2_acc_fault_q;
  wire            head_miss      = (skid_rd_q == 2'd0) ? skid0_miss_q      :
                                   (skid_rd_q == 2'd1) ? skid1_miss_q      : skid2_miss_q;

  // Fanout-capped slot-1 hold predicate
  (* max_fanout = 16 *) wire hold_slot1 = (consume_step_i == 2'd1);

  // Pre-compute local instruction 0 source so l1i_inst_i goes through 1 LUT to reg_inst0_q/D
  wire        use_local_inst0 = hold_slot1 || skid_any_valid_q;
  wire [31:0] local_inst0     =
    hold_slot1 ? reg_inst1_q :
    (head_odd  ? head_data[63:32] : head_data[31:0]);
  wire [31:0] next_inst0 =
    use_local_inst0 ? local_inst0 : (if1_odd_i ? l1i_inst_i[63:32] : l1i_inst_i[31:0]);

  // Registered outputs to ID1 stage (0-MUX, flop-to-flop inter-module boundary)
  assign if2_valid0_o = reg_valid0_q;
  assign if2_pc0_o    = reg_pc0_q;
  assign if2_inst0_o      = reg_inst0_q;
  assign if2_fault0_o     = reg_fault0_q;
  assign if2_acc_fault0_o = reg_acc_fault0_q;
  assign if2_miss_o       = reg_miss_q;

  assign if2_valid1_o = reg_valid1_q;
  assign if2_pc1_o    = reg_pc1_q;
  assign if2_inst1_o  = reg_inst1_q;

  // Pure local ring-buffer write enables: ZERO dependency on stall_i / consume_step_i / resp_available!
  (* max_fanout = 16 *) wire skid0_wr_en = !skid_valid_q[0] && (skid_wr_q == 2'd0);
  (* max_fanout = 16 *) wire skid1_wr_en = !skid_valid_q[1] && (skid_wr_q == 2'd1);
  (* max_fanout = 16 *) wire skid2_wr_en = !skid_valid_q[2] && (skid_wr_q == 2'd2);
  (* max_fanout = 16 *) wire if2_main_en = !stall_i;
  (* max_fanout = 16 *) wire if2_pair_en = !stall_i && !hold_slot1;

  wire skid_pop  = !stall_i && !hold_slot1 && skid_any_valid_q;
  wire skid_push = resp_available && (stall_i || hold_slot1 || skid_any_valid_q);
  wire [1:0] skid_rd_next = (skid_rd_q == 2'd2) ? 2'd0 : (skid_rd_q + 2'd1);
  wire [1:0] skid_wr_next = (skid_wr_q == 2'd2) ? 2'd0 : (skid_wr_q + 2'd1);
  wire [2:0] skid_rd_oh   = (skid_rd_q == 2'd0) ? 3'b001 : (skid_rd_q == 2'd1) ? 3'b010 : 3'b100;
  wire [2:0] skid_wr_oh   = (skid_wr_q == 2'd0) ? 3'b001 : (skid_wr_q == 2'd1) ? 3'b010 : 3'b100;
  wire [2:0] skid_valid_next = (skid_valid_q & ~(skid_pop ? skid_rd_oh : 3'b000)) |
                               (skid_push ? skid_wr_oh : 3'b000);

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      reg_valid0_q  <= 1'b0;
      reg_pc0_q     <= {XLEN{1'b0}};
      reg_inst0_q       <= 32'h00000013;
      reg_fault0_q      <= 1'b0;
      reg_acc_fault0_q  <= 1'b0;
      reg_miss_q        <= 1'b0;
      reg_valid1_q      <= 1'b0;
      reg_pc1_q         <= {XLEN{1'b0}};
      reg_inst1_q       <= 32'h00000013;

      skid0_data_q      <= 64'd0;
      skid0_pc_q        <= {XLEN{1'b0}};
      skid0_odd_q       <= 1'b0;
      skid0_fault_q     <= 1'b0;
      skid0_acc_fault_q <= 1'b0;
      skid0_miss_q      <= 1'b0;

      skid1_data_q      <= 64'd0;
      skid1_pc_q        <= {XLEN{1'b0}};
      skid1_odd_q       <= 1'b0;
      skid1_fault_q     <= 1'b0;
      skid1_acc_fault_q <= 1'b0;
      skid1_miss_q      <= 1'b0;

      skid2_data_q      <= 64'd0;
      skid2_pc_q        <= {XLEN{1'b0}};
      skid2_odd_q       <= 1'b0;
      skid2_fault_q     <= 1'b0;
      skid2_acc_fault_q <= 1'b0;
      skid2_miss_q      <= 1'b0;

      skid_valid_q      <= 3'b000;
      skid_any_valid_q  <= 1'b0;
      skid_rd_q         <= 2'd0;
      skid_wr_q         <= 2'd0;
    end else begin
      // Ring-buffer skid datapath updates: never shift on pop, zero stall_i on CE
      if (skid0_wr_en) begin
        skid0_data_q      <= l1i_inst_i;
        skid0_pc_q        <= if1_pc_i;
        skid0_odd_q       <= if1_odd_i;
        skid0_fault_q     <= if1_fault_i;
        skid0_acc_fault_q <= in_acc_fault;
        skid0_miss_q      <= l1i_is_miss_i;
      end

      if (skid1_wr_en) begin
        skid1_data_q      <= l1i_inst_i;
        skid1_pc_q        <= if1_pc_i;
        skid1_odd_q       <= if1_odd_i;
        skid1_fault_q     <= if1_fault_i;
        skid1_acc_fault_q <= in_acc_fault;
        skid1_miss_q      <= l1i_is_miss_i;
      end

      if (skid2_wr_en) begin
        skid2_data_q      <= l1i_inst_i;
        skid2_pc_q        <= if1_pc_i;
        skid2_odd_q       <= if1_odd_i;
        skid2_fault_q     <= if1_fault_i;
        skid2_acc_fault_q <= in_acc_fault;
        skid2_miss_q      <= l1i_is_miss_i;
      end

      // Main stage datapath updates: decoupled from l1i_resp_valid_i
      if (if2_main_en) begin
        reg_inst0_q <= next_inst0;
        if (hold_slot1) begin
          reg_pc0_q        <= reg_pc1_q;
          reg_fault0_q     <= 1'b0;
          reg_acc_fault0_q <= 1'b0;
        end else if (skid_any_valid_q) begin
          reg_pc0_q        <= head_odd ? {head_pc[XLEN-1:3], 3'b100} : head_pc;
          reg_fault0_q     <= head_fault;
          reg_acc_fault0_q <= head_acc_fault;
        end else begin
          reg_pc0_q        <= if1_odd_i ? {if1_pc_i[XLEN-1:3], 3'b100} : if1_pc_i;
          reg_fault0_q     <= if1_fault_i;
          reg_acc_fault0_q <= in_acc_fault;
        end
      end
      if (if2_pair_en) begin
        if (skid_any_valid_q) begin
          reg_pc1_q   <= {head_pc[XLEN-1:3], 3'b100};
          reg_inst1_q <= head_data[63:32];
        end else begin
          reg_pc1_q   <= {if1_pc_i[XLEN-1:3], 3'b100};
          reg_inst1_q <= l1i_inst_i[63:32];
        end
      end

      // Valid & ring-buffer pointer control bits
      if (flush_i) begin
        reg_valid0_q     <= 1'b0;
        reg_fault0_q     <= 1'b0;
        reg_acc_fault0_q <= 1'b0;
        reg_miss_q       <= 1'b0;
        reg_valid1_q     <= 1'b0;
        skid_valid_q     <= 3'b000;
        skid_any_valid_q <= 1'b0;
        skid_rd_q        <= 2'd0;
        skid_wr_q        <= 2'd0;
      end else begin
        skid_valid_q     <= skid_valid_next;
        skid_any_valid_q <= |skid_valid_next;
        if (skid_pop)  skid_rd_q <= skid_rd_next;
        if (skid_push) skid_wr_q <= skid_wr_next;

        if (!stall_i) begin
          if (hold_slot1) begin
            reg_valid0_q <= reg_valid1_q;
            reg_valid1_q <= 1'b0;
            reg_miss_q   <= 1'b0;
          end else if (skid_any_valid_q) begin
            reg_valid0_q <= 1'b1;
            reg_valid1_q <= !head_odd && !head_fault && !head_acc_fault;
            reg_miss_q   <= head_miss;
          end else begin
            reg_valid0_q <= resp_available;
            reg_valid1_q <= resp_available && !if1_odd_i && !if1_fault_i && !in_acc_fault;
            reg_miss_q   <= resp_available && l1i_is_miss_i;
          end
        end
      end
    end
  end

  wire [31:0] _unused_hart = HART_ID;
  wire _unused = &{1'b0, _unused_hart, l1i_miss_i, 1'b0};

`ifndef SYNTHESIS
  always @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      if (skid_push && !skid_pop && (&skid_valid_q)) begin
        $display("ERROR [sukuna_stage_if2 hart %0d]: push when skid ring buffer is full (valid=%b rd=%0d wr=%0d)",
                 HART_ID, skid_valid_q, skid_rd_q, skid_wr_q);
        $fatal(1, "sukuna_stage_if2: skid push-when-full");
      end
      if (skid_pop && !skid_any_valid_q) begin
        $display("ERROR [sukuna_stage_if2 hart %0d]: pop when skid ring buffer is empty (valid=%b rd=%0d wr=%0d)",
                 HART_ID, skid_valid_q, skid_rd_q, skid_wr_q);
        $fatal(1, "sukuna_stage_if2: skid pop-when-empty");
      end
    end
  end
`endif

endmodule
