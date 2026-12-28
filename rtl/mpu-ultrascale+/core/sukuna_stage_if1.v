// ============================================================================
// Pipeline Stage: IF1 (Instruction Fetch 1) (Verilog 2005)
// Complies with design-rule.md & style.md
// ============================================================================
// Responsibilities:
//   - Generates strictly 8-byte aligned fetch addresses (PC[2:0] == 3'b000)
//   - Zero-MUX fetch address selection: sequential (+8) vs redirect (branch/trap)
//   - ITLB virtual address translation request
//   - L1I instruction cache read request
//   - 1-cycle pipeline register to IF2: if1_valid_o, if1_pc_o, if1_odd_o
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_if1 #(
  parameter HART_ID     = 0,
  parameter XLEN        = `XLEN,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter RESET_PC    = 64'h0000_0000_8000_0000
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // Pipeline flow controls
  input  wire                   stall_i,
  input  wire                   stall_n_i,
  input  wire                   l1i_miss_i,
  input  wire                   if2_stall_req_i,
  input  wire                   flush_i,
  input  wire [XLEN-1:0]        redirect_pc_i,
  input  wire                   wfi_sleep_i,

  // L1-ITLB Translation Interface (Word-aligned: bits [1:0] omitted)
  output wire                   itlb_req_valid_o,
  output wire                   itlb_req_valid_nostall_o,
  output wire [VADDR_WIDTH-1:2] itlb_vaddr_w_o,
  input  wire                   itlb_hit_i,
  input  wire                   itlb_fetch_ok_i,
  input  wire [PADDR_WIDTH-1:2] itlb_paddr_w_i,
  input  wire                   itlb_fault_i,
  input  wire                   itlb_acc_fault_i,

  // L1I Cache Request Interface (Word-aligned: lower 2 bits omitted)
  output wire                   l1i_req_valid_o,
  output wire [PADDR_WIDTH-1:2] l1i_paddr_w_o,

  // Pipeline registers to IF2
  output reg                    if1_valid_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]        if1_pc_o,    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                    if1_odd_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                    if1_fault_o,
  output reg                    if1_acc_fault_o
);

  reg [XLEN-1:0] pc_q;
  reg            pend_odd_q;
  reg            itlb_miss_q;
  reg [XLEN-1:0] miss_pc_q;
  reg            miss_odd_q;
  reg [XLEN-1:0] prev_if1_pc_q;
  reg            prev_if1_odd_q;
  reg            prev_frozen_q;
  reg            miss_saved_q;

  // VIPT Zero-MUX fetch address: ITLB & L1I always read directly from pc_q FF.
  // Single IF1->IF2 register stage (if1_*_o) aligns PC with L1I Stage-2 lookup.
  // L1I miss is deferred to FF (l1i_miss_i = miss_busy_q); BRAM-Hold freezes via stall_i.
  wire [XLEN-1:0] pc_plus8           = pc_q + 64'd8;
  wire            req_active_nostall = rst_ni && !flush_i && !l1i_miss_i && !wfi_sleep_i && !itlb_miss_q;
  wire            req_active         = req_active_nostall && stall_n_i;
  wire [XLEN-1:0] miss_target_pc  = prev_frozen_q ? if1_pc_o  : prev_if1_pc_q;
  wire            miss_target_odd = prev_frozen_q ? if1_odd_o : prev_if1_odd_q;

  // ITLB translation request (direct from pc_q FF, 0 mux)
  assign itlb_req_valid_o         = req_active;
  assign itlb_req_valid_nostall_o = req_active_nostall;
  assign itlb_vaddr_w_o           = pc_q[VADDR_WIDTH-1:2];

  // L1I cache read request (suppressed on ITLB page fault)
  assign l1i_req_valid_o  = itlb_fetch_ok_i;
  assign l1i_paddr_w_o    = itlb_paddr_w_i;

  wire if1_flt_ce = flush_i || (l1i_miss_i ? !miss_saved_q : stall_n_i);

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pc_q            <= {RESET_PC[XLEN-1:3], 3'b000};
      pend_odd_q      <= RESET_PC[2];
      itlb_miss_q     <= 1'b0;
      miss_pc_q       <= {RESET_PC[XLEN-1:3], 3'b000};
      miss_odd_q      <= RESET_PC[2];
      prev_if1_pc_q   <= {RESET_PC[XLEN-1:3], 3'b000};
      prev_if1_odd_q  <= RESET_PC[2];
      prev_frozen_q   <= 1'b0;
      miss_saved_q    <= 1'b0;
      if1_valid_o     <= 1'b0;
      if1_pc_o        <= {RESET_PC[XLEN-1:3], 3'b000};
      if1_odd_o       <= RESET_PC[2];
      if1_fault_o     <= 1'b0;
      if1_acc_fault_o <= 1'b0;
    end else begin
      if (!l1i_miss_i) begin
        prev_frozen_q <= !stall_n_i;
        if (stall_n_i) begin
          prev_if1_pc_q  <= if1_pc_o;
          prev_if1_odd_q <= if1_odd_o;
        end
        miss_saved_q <= 1'b0;
      end

      // IF1 output registers (lockstep with L1I Stage-2 req_valid_q / BRAM-Hold)
      if (if1_flt_ce) begin
        if1_fault_o     <= itlb_fault_i;
        if1_acc_fault_o <= itlb_acc_fault_i;
      end

      if (flush_i) begin
        if1_valid_o     <= 1'b0;
        miss_saved_q    <= l1i_miss_i;
      end else if (l1i_miss_i) begin
        if (!miss_saved_q) begin
          miss_saved_q    <= 1'b1;
          if1_valid_o     <= 1'b1;
          if1_pc_o        <= miss_target_pc;
          if1_odd_o       <= miss_target_odd;
        end
      end else if (stall_n_i) begin
        if1_valid_o     <= itlb_hit_i;
        if1_pc_o        <= pc_q;
        if1_odd_o       <= pend_odd_q;
      end

      if (!itlb_miss_q && stall_n_i) begin
        miss_pc_q  <= pc_q;
        miss_odd_q <= pend_odd_q;
      end

      // Fetch PC generation
      if (flush_i) begin
        pc_q        <= {redirect_pc_i[XLEN-1:3], 3'b000};
        pend_odd_q  <= redirect_pc_i[2];
        itlb_miss_q <= 1'b0;
      end else if (l1i_miss_i) begin
        if (!miss_saved_q) begin
          pc_q        <= miss_target_pc + 64'd8;
          pend_odd_q  <= 1'b0;
          itlb_miss_q <= 1'b0;
        end
      end else if (stall_n_i) begin
        if (itlb_miss_q) begin
          pc_q        <= miss_pc_q;
          pend_odd_q  <= miss_odd_q;
          itlb_miss_q <= 1'b0;
        end else if (!wfi_sleep_i) begin
          pc_q        <= pc_plus8;
          pend_odd_q  <= 1'b0;
          itlb_miss_q <= !itlb_hit_i;
        end
      end
    end
  end

  wire [31:0] _unused_hart = HART_ID;
  wire _unused = &{1'b0, _unused_hart, stall_i, if2_stall_req_i, 1'b0};

`ifndef SYNTHESIS
  wire orig_req_active       = rst_ni && !flush_i && !stall_i && !l1i_miss_i && !wfi_sleep_i && !itlb_miss_q;
  wire orig_l1i_req_valid    = itlb_hit_i && !itlb_fault_i && orig_req_active;
  wire orig_l1i_req_nostall  = itlb_hit_i && !itlb_fault_i && req_active_nostall;
  wire orig_if1_valid_d      = flush_i ? 1'b0 :
                               l1i_miss_i ? (!miss_saved_q ? 1'b1 : if1_valid_o) :
                               stall_n_i ? (itlb_hit_i && req_active_nostall) : if1_valid_o;
  wire new_if1_valid_d       = flush_i ? 1'b0 :
                               l1i_miss_i ? (!miss_saved_q ? 1'b1 : if1_valid_o) :
                               stall_n_i ? itlb_hit_i : if1_valid_o;
  wire orig_if1_fault_d      = flush_i ? 1'b0 :
                               l1i_miss_i ? (!miss_saved_q ? 1'b0 : if1_fault_o) :
                               stall_n_i ? (itlb_hit_i && itlb_fault_i && req_active_nostall) : if1_fault_o;
  wire new_if1_fault_d       = if1_flt_ce ? itlb_fault_i : if1_fault_o;
  wire orig_if1_acc_fault_d  = flush_i ? 1'b0 :
                               l1i_miss_i ? (!miss_saved_q ? 1'b0 : if1_acc_fault_o) :
                               stall_n_i ? (itlb_hit_i && itlb_acc_fault_i && req_active_nostall) : if1_acc_fault_o;
  wire new_if1_acc_fault_d   = if1_flt_ce ? itlb_acc_fault_i : if1_acc_fault_o;
  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (stall_n_i !== !stall_i) begin
        $fatal(1, "stage_if1: stall_n_i mismatch");
      end
      if (req_active !== orig_req_active) begin
        $fatal(1, "stage_if1: req_active mismatch");
      end
      if (l1i_req_valid_o !== orig_l1i_req_nostall) begin
        $fatal(1, "stage_if1: l1i_req_valid_o mismatch");
      end
      if (new_if1_valid_d !== orig_if1_valid_d) begin
        $fatal(1, "stage_if1: if1_valid_o next-state mismatch");
      end
      if (new_if1_fault_d !== orig_if1_fault_d) begin
        $fatal(1, "stage_if1: if1_fault_o next-state mismatch");
      end
      if (new_if1_acc_fault_d !== orig_if1_acc_fault_d) begin
        $fatal(1, "stage_if1: if1_acc_fault_o next-state mismatch");
      end
      if (!stall_i && !l1i_miss_i && (l1i_req_valid_o !== orig_l1i_req_valid)) begin
        $fatal(1, "stage_if1: l1i_req_valid_o mismatch when advancing");
      end
      if (!stall_i && (req_active_nostall !== orig_req_active)) begin
        $fatal(1, "stage_if1: req_active_nostall mismatch when not stalled");
      end
    end
  end
`endif

endmodule
