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
  input  wire                   l1i_miss_i,
  input  wire                   if2_stall_req_i,
  input  wire                   flush_i,
  input  wire [XLEN-1:0]        redirect_pc_i,
  input  wire                   wfi_sleep_i,

  // L1-ITLB Translation Interface (Word-aligned: bits [1:0] omitted)
  output wire                   itlb_req_valid_o,
  output wire [VADDR_WIDTH-1:2] itlb_vaddr_w_o,
  input  wire                   itlb_hit_i,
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

  // Stage-A PC tracking (lockstep mirror of L1I Stage-2 tag/BRAM lookup)
  reg            s1_valid_q;
  reg [XLEN-1:0] s1_pc_q;
  reg            s1_odd_q;
  reg            s1_fault_q;
  reg            s1_acc_fault_q;

  // 400 MHz VIPT Zero-MUX fetch address: ITLB & L1I always read directly from pc_q FF!
  // On ITLB miss, decouple itlb_hit_i from pc_q CE (fo=64) via 1-cycle rollback from miss_pc_q.
  // Stage-A (s1_*) -> Stage-B (if1_*_o) aligns PC with L1I's 2-cycle registered hit output.
  wire [XLEN-1:0] pc_plus8   = pc_q + 64'd8;
  wire            req_active = rst_ni && !flush_i && !if2_stall_req_i && !wfi_sleep_i && !itlb_miss_q;

  // ITLB translation request (direct from pc_q FF, 0 mux)
  assign itlb_req_valid_o = req_active;
  assign itlb_vaddr_w_o   = pc_q[VADDR_WIDTH-1:2];

  // L1I cache read request (suppressed on ITLB page fault!)
  assign l1i_req_valid_o  = itlb_hit_i && !itlb_fault_i && req_active;
  assign l1i_paddr_w_o    = itlb_paddr_w_i;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pc_q        <= {RESET_PC[XLEN-1:3], 3'b000};
      pend_odd_q  <= RESET_PC[2];
      itlb_miss_q <= 1'b0;
      miss_pc_q   <= {RESET_PC[XLEN-1:3], 3'b000};
      miss_odd_q  <= RESET_PC[2];
      s1_valid_q  <= 1'b0;
      s1_pc_q     <= {RESET_PC[XLEN-1:3], 3'b000};
      s1_odd_q        <= RESET_PC[2];
      s1_fault_q      <= 1'b0;
      s1_acc_fault_q  <= 1'b0;
      if1_valid_o     <= 1'b0;
      if1_pc_o        <= {RESET_PC[XLEN-1:3], 3'b000};
      if1_odd_o       <= RESET_PC[2];
      if1_fault_o     <= 1'b0;
      if1_acc_fault_o <= 1'b0;
    end else begin
      // Stage-B output registers (lockstep with L1I Stage-3 resp_valid_q / resp_inst_q)
      if1_valid_o     <= !flush_i && s1_valid_q;
      if1_pc_o        <= s1_pc_q;
      if1_odd_o       <= s1_odd_q;
      if1_fault_o     <= !flush_i && s1_fault_q;
      if1_acc_fault_o <= !flush_i && s1_acc_fault_q;

      // Stage-A request tracking (lockstep with L1I Stage-2 req_valid_q / miss_busy_q)
      if (flush_i) begin
        s1_valid_q     <= 1'b0;
        s1_fault_q     <= 1'b0;
        s1_acc_fault_q <= 1'b0;
      end else if (!l1i_miss_i) begin
        s1_valid_q     <= itlb_hit_i && req_active;
        s1_pc_q        <= pc_q;
        s1_odd_q       <= pend_odd_q;
        s1_fault_q     <= itlb_hit_i && itlb_fault_i && req_active;
        s1_acc_fault_q <= itlb_hit_i && itlb_acc_fault_i && req_active;
      end

      // Decouple 65-bit miss_pc_q CE from stall_i (removes L1I->miss_pc_q/CE critical path!)
      if (!itlb_miss_q) begin
        miss_pc_q  <= pc_q;
        miss_odd_q <= pend_odd_q;
      end

      // Fetch PC generation
      if (flush_i) begin
        pc_q        <= {redirect_pc_i[XLEN-1:3], 3'b000};
        pend_odd_q  <= redirect_pc_i[2];
        itlb_miss_q <= 1'b0;
      end else if (itlb_miss_q) begin
        pc_q        <= miss_pc_q;
        pend_odd_q  <= miss_odd_q;
        itlb_miss_q <= 1'b0;
      end else if (!stall_i && !wfi_sleep_i) begin
        pc_q        <= pc_plus8;
        pend_odd_q  <= 1'b0;
        itlb_miss_q <= !itlb_hit_i;
      end
    end
  end

  wire [31:0] _unused_hart = HART_ID;
  wire _unused = &{1'b0, _unused_hart, 1'b0};

endmodule
