// ============================================================================
// Pipeline Stage: WB (Writeback / Commit Stage) (Verilog 2005)
// UltraScale+ Optimized:
//   - Removed dead Port 2 (shared_ex stub)
//   - Fixed non-exception Lane 0 flush PC (fence.i / sfence.vma / satp)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_wb #(
  parameter XLEN = `XLEN
)(
  input  wire             clk_i,
  input  wire             rst_ni,

  // Lane 0 Result from EX (older)
  input  wire             l0_valid_i,
  input  wire             l0_hold_i,
  input  wire [XLEN-1:0]  l0_pc_i,
  input  wire [4:0]       l0_rd_i,
  input  wire             l0_hold_cap_i,
  input  wire [4:0]       l0_rd_hold_i,
  input  wire [4:0]       l0_rd_nonhold_i,
  input  wire [XLEN-1:0]  l0_data_i,
  input  wire             l0_exc_i,
  input  wire [5:0]       l0_cause_i,
  input  wire [XLEN-1:0]  l0_tval_i,

  // Lane 0 Privileged & CSR commit from EX
  input  wire             l0_csr_wen_i,
  input  wire             l0_csr_flushes_i,
  input  wire [11:0]      l0_csr_addr_i,
  input  wire [XLEN-1:0]  l0_csr_wdata_i,
  input  wire             l0_mret_i,
  input  wire             l0_sret_i,
  input  wire             l0_wfi_i,
  input  wire             l0_sfence_i,
  input  wire             l0_fence_i_i,
  input  wire             l0_fp_fflags_wen_i,
  input  wire [4:0]       l0_fp_fflags_i,
  input  wire             l0_force_irq_i,
  input  wire [5:0]       l0_force_irq_cause_i,
  input  wire             l0_force_irq_deleg_i,

  // Lane 1 Result from EX (younger)
  input  wire             l1_valid_i,
  input  wire [XLEN-1:0]  l1_pc_i,
  input  wire [4:0]       l1_rd_i,
  input  wire [XLEN-1:0]  l1_data_i,
  input  wire             l1_exc_i,
  input  wire [5:0]       l1_cause_i,
  input  wire [XLEN-1:0]  l1_tval_i,
  input  wire             l1_writes_fpr_i,

  // FPU result register: writes the FP registers on its own
  input  wire             fp_r_we_i,
  input  wire [4:0]       fp_r_rd_i,
  input  wire [XLEN-1:0]  fp_r_data_i,

  // Slot Age, MA-EU Busy, and Asynchronous Interrupt Inputs
  input  wire             slot1_older_i,
  input  wire             ma_busy_i,
  input  wire             interrupt_pending_i,
  input  wire [5:0]       interrupt_cause_i,
  input  wire             interrupt_deleg_i,

  // RegFile Write Ports (2W)
  output wire             rf_wen_p0_o,
  output wire [4:0]       rf_waddr_p0_o,
  output wire [XLEN-1:0]  rf_wdata_p0_o,

  output wire             rf_wen_p1_o,
  output wire [4:0]       rf_waddr_p1_o,
  output wire [XLEN-1:0]  rf_wdata_p1_o,

  // CSR Unit Commit Interface
  output wire             csr_commit_wen_o,
  output wire             csr_commit_flushes_o,
  output wire [11:0]      csr_commit_addr_o,
  output wire [XLEN-1:0]  csr_commit_wdata_o,
  output wire [1:0]       retired_cnt_o,

  // Precise Exception Trap output to CSR Unit
  output wire             trap_valid_o,
  output wire             trap_is_irq_o,
  output wire             trap_irq_deleg_o,
  output wire [3:0]       trap_irq_cause_o,
  output wire [3:0]       trap_exc_code_o,
  output wire [5:0]       trap_cause_o,
  output wire [XLEN-1:0]  trap_pc_o,
  output wire [XLEN-1:0]  trap_tval_o,

  // Privileged return / execution commands to CSR Unit
  output wire             mret_valid_o,
  output wire             sret_valid_o,
  output wire             wfi_valid_o,
  output wire             sfence_valid_o,
  output wire             fence_i_valid_o,

  // FPR writes (FP loads and FPU results) and the flags of a committing
  // GPR-writing FP instruction
  output wire             fpr_load_wen_o,
  output wire             fpr_wen_o,
  output wire [4:0]       fpr_waddr_o,
  output wire [XLEN-1:0]  fpr_wdata_o,
  output wire             fp_fflags_wen_o,
  output wire [4:0]       fp_fflags_o
);

  wire _unused = &{1'b0, clk_i, rst_ni, 1'b0};

  wire older_is_l1    = slot1_older_i;
  wire lane0_has_trap = l0_exc_i;
  wire lane1_has_trap = l1_exc_i;

  // Async IRQ acceptance is registered in EX (l0_force_irq_i) after draining MA & WB CSR writes.
  // Eliminates ma_busy_i -> irq_ready -> irq_taken -> trap_flush -> flush_ex critical path.
  wire irq_taken = l0_force_irq_i;
  wire [XLEN-1:0] inst_pc = l0_pc_i;

  wire l0_can_commit = l0_valid_i && !l0_hold_i && !l0_exc_i && !l0_force_irq_i && (!older_is_l1 || !lane1_has_trap);
  wire l1_can_commit = l1_valid_i && !l1_exc_i && !l0_force_irq_i && (older_is_l1 || !lane0_has_trap);

  wire eq_l0_commit_ref = l0_valid_i && !l0_hold_i && !l0_exc_i && !irq_taken && (!older_is_l1 || !lane1_has_trap);
  wire eq_l1_commit_ref = l1_valid_i && !l1_exc_i && !irq_taken && (older_is_l1  || !lane0_has_trap);
  wire eq_wb_commit_ok  = (l0_can_commit == eq_l0_commit_ref) && (l1_can_commit == eq_l1_commit_ref) && !(l0_hold_i && !ma_busy_i);
  wire _unused_wb_irq   = &{1'b0, interrupt_pending_i, ma_busy_i, 1'b0};

  assign retired_cnt_o = {1'b0, l0_can_commit} + {1'b0, l1_can_commit};

  // Port 0: Lane 0 Commit
  assign rf_wen_p0_o   = l0_can_commit && (l0_rd_i != 5'd0);
  assign rf_waddr_p0_o = l0_rd_i;
  assign rf_wdata_p0_o = l0_data_i;

  // FPR write port: an FPU result or an FP load.  An FP load gives way to the
  // FPU before it gets here, so they never meet
  wire l1_fpr_we = l1_can_commit && l1_writes_fpr_i;
  assign fpr_load_wen_o  = l1_fpr_we;
  assign fpr_wen_o       = fp_r_we_i || l1_fpr_we;
  assign fpr_waddr_o     = fp_r_we_i ? fp_r_rd_i   : l1_rd_i;
  assign fpr_wdata_o     = fp_r_we_i ? fp_r_data_i : l1_data_i;
  assign fp_fflags_wen_o = l0_can_commit && l0_fp_fflags_wen_i;
  assign fp_fflags_o     = l0_fp_fflags_i;

  // Port 1: Lane 1 Commit (parallel same-rd compare for hold and non-hold rd)
  wire same_rd_hold     = (l0_rd_hold_i == l1_rd_i);
  wire same_rd_nonhold  = (l0_rd_nonhold_i == l1_rd_i);
  wire same_rd_match    = l0_hold_cap_i ? same_rd_hold : same_rd_nonhold;
  wire same_rd_l1_older = l0_can_commit && l1_can_commit && older_is_l1 &&
                          !l1_writes_fpr_i && same_rd_match;
  assign rf_wen_p1_o   = l1_can_commit && !l1_writes_fpr_i && (l1_rd_i != 5'd0) && !same_rd_l1_older;
  assign rf_waddr_p1_o = l1_rd_i;
  assign rf_wdata_p1_o = l1_data_i;

  // CSR Write & Privileged Commands (suppressed when preempted by interrupt!)
  assign csr_commit_wen_o     = !l0_exc_i && !irq_taken && l0_csr_wen_i;
  assign csr_commit_flushes_o = l0_csr_flushes_i;
  assign csr_commit_addr_o    = l0_csr_addr_i;
  assign csr_commit_wdata_o   = l0_csr_wdata_i;

  assign mret_valid_o    = !l0_exc_i && !irq_taken && l0_mret_i;
  assign sret_valid_o    = !l0_exc_i && !irq_taken && l0_sret_i;
  assign wfi_valid_o     = !l0_exc_i && !irq_taken && l0_wfi_i;
  assign sfence_valid_o  = !l0_exc_i && !irq_taken && l0_sfence_i;
  assign fence_i_valid_o = !l0_exc_i && !irq_taken && l0_fence_i_i;

  // Trap / Flush PC generation (l0_exc_i and l1_exc_i are mutually exclusive)
  wire [5:0] exc_cause_only = lane1_has_trap ? l1_cause_i : l0_cause_i;
  assign trap_valid_o     = lane0_has_trap || lane1_has_trap || irq_taken;
  assign trap_is_irq_o    = irq_taken;
  assign trap_irq_deleg_o = l0_force_irq_i ? l0_force_irq_deleg_i : interrupt_deleg_i;
  assign trap_irq_cause_o = l0_force_irq_i ? l0_force_irq_cause_i[3:0] : interrupt_cause_i[3:0];
  assign trap_exc_code_o  = exc_cause_only[3:0];
  assign trap_cause_o    = l0_force_irq_i ? l0_force_irq_cause_i :
                           irq_taken      ? interrupt_cause_i :
                                            exc_cause_only;
  wire trap_pc_sel_l1 = !irq_taken && lane1_has_trap;
  assign trap_pc_o    = trap_pc_sel_l1 ? l1_pc_i : inst_pc;
  assign trap_tval_o  = irq_taken ? {XLEN{1'b0}} :
                        (lane1_has_trap ? l1_tval_i : l0_tval_i);

  wire _unused_wb_eq = &{1'b0, eq_wb_commit_ok, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  reg [63:0] eq_wb_checks_q;
  reg [63:0] eq_wb_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_wb_checks_q     <= 64'd0;
      eq_wb_mismatches_q <= 64'd0;
    end else begin
      eq_wb_checks_q <= eq_wb_checks_q + 64'd1;
      if (fp_r_we_i && l1_valid_i && l1_writes_fpr_i) begin
        $display("ERROR [stage_wb] FPU result and FP load in the same cycle");
        $fatal(1, "stage_wb FPR write port conflict");
      end
      if (l0_can_commit !== eq_l0_commit_ref || l1_can_commit !== eq_l1_commit_ref) begin
        eq_wb_mismatches_q <= eq_wb_mismatches_q + 64'd1;
        $display("ERROR [stage_wb] commit mismatch: l0=%b/%b l1=%b/%b",
                 l0_can_commit, eq_l0_commit_ref, l1_can_commit, eq_l1_commit_ref);
        $fatal(1, "stage_wb commit equivalence monitor failed");
      end
      if (l0_hold_i && !ma_busy_i) begin
        eq_wb_mismatches_q <= eq_wb_mismatches_q + 64'd1;
        $display("ERROR [stage_wb] invariant violated: l0_hold_i=1 with ma_busy_i=0");
        $fatal(1, "stage_wb l0_hold_i without ma_busy_i failed");
      end
      if (l0_exc_i && l1_exc_i) begin
        eq_wb_mismatches_q <= eq_wb_mismatches_q + 64'd1;
        $display("ERROR [stage_wb] simultaneous l0_exc_i and l1_exc_i");
        $fatal(1, "stage_wb simultaneous lane exceptions");
      end
      if (l0_force_irq_i && (l0_exc_i || l1_exc_i)) begin
        eq_wb_mismatches_q <= eq_wb_mismatches_q + 64'd1;
        $display("ERROR [stage_wb] simultaneous l0_force_irq_i and lane exception");
        $fatal(1, "stage_wb simultaneous irq and exception");
      end
      if (lane0_has_trap || lane1_has_trap || irq_taken) begin : chk_trap_eq
        reg       ref_older_has_trap;
        reg [5:0] ref_exc_cause;
        reg [XLEN-1:0] ref_trap_pc;
        reg [XLEN-1:0] ref_trap_tval;
        ref_older_has_trap = older_is_l1 ? lane1_has_trap : lane0_has_trap;
        ref_exc_cause      = (lane1_has_trap && (!lane0_has_trap || older_is_l1)) ? l1_cause_i : l0_cause_i;
        ref_trap_pc        = (!irq_taken && lane1_has_trap && (!lane0_has_trap || older_is_l1)) ? l1_pc_i : inst_pc;
        ref_trap_tval      = irq_taken ? {XLEN{1'b0}} :
                             (ref_older_has_trap ? (older_is_l1 ? l1_tval_i : l0_tval_i) :
                                                   (older_is_l1 ? l0_tval_i : l1_tval_i));
        if (exc_cause_only !== ref_exc_cause || trap_pc_o !== ref_trap_pc || trap_tval_o !== ref_trap_tval) begin
          eq_wb_mismatches_q <= eq_wb_mismatches_q + 64'd1;
          $display("ERROR [stage_wb] trap mux mismatch: cause=%h/%h pc=%h/%h tval=%h/%h",
                   exc_cause_only, ref_exc_cause, trap_pc_o, ref_trap_pc, trap_tval_o, ref_trap_tval);
          $fatal(1, "stage_wb trap mux equivalence failed");
        end
      end
    end
  end
  final begin
    if (eq_wb_checks_q != 64'd0 || eq_wb_mismatches_q != 64'd0) begin
      $display("EQ_MON [stage_wb]: checks=%0d mismatches=%0d", eq_wb_checks_q, eq_wb_mismatches_q);
    end
  end
`endif
`endif

endmodule
