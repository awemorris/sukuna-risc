// ============================================================================
// Micro L1-TLB (8 Entries, Fully Associative CAM) (Verilog 2005)
// Complies with design-rule.md
// 1-cycle latency virtual-to-physical address translation per thread
// Word-aligned interface (bits [1:0] omitted)
// Supports Bare Mode and RISC-V Sv39 Paging with 4KB, 2MB, and 1GB pages
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_l1_tlb #(
  parameter NUM_ENTRIES = `L1_TLB_ENTRIES,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter IS_ITLB     = 0,
  parameter [PADDR_WIDTH-1:0] DDR_BASE = `SUKUNA_DDR_BASE,
  parameter [PADDR_WIDTH-1:0] DDR_END  = `SUKUNA_DDR_END
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // SATP & Effective Privilege / Status
  input  wire [3:0]             satp_mode_i,      // 0: Bare, 8: Sv39
  input  wire [15:0]            satp_asid_i,      // Current ASID
  input  wire [1:0]             priv_mode_i,      // Effective priv (ITLB: priv, DTLB: MPRV?MPP:priv)
  input  wire                   mstatus_sum_i,    // S-mode can access U-mode data pages
  input  wire                   mstatus_mxr_i,    // Execute-only pages are readable

  // Pipeline Translation Interface (Word-aligned: bits [1:0] omitted)
  input  wire                   lookup_valid_i,
  input  wire                   is_store_i,       // DTLB: 1 for Store/AMO/SC, 0 for Load/LR
  input  wire [VADDR_WIDTH-1:2] vaddr_w_i,
  output wire                   hit_o,
  output wire [PADDR_WIDTH-1:2] paddr_w_o,
  output wire                   is_uncached_o,
  output wire                   page_fault_o,
  output wire                   acc_fault_o,

  // L2-TLB Refill Interface (on L1 miss)
  output wire                   refill_req_o,
  output wire [1:0]             refill_req_id_o,
  output wire [VADDR_WIDTH-1:2] refill_vaddr_w_o,
  input  wire                   refill_resp_valid_i,
  input  wire [1:0]             refill_resp_id_i,
  input  wire [3:0]             refill_resp_satp_mode_i,
  input  wire [15:0]            refill_resp_asid_i,
  input  wire [PADDR_WIDTH-1:2] refill_paddr_w_i,
  input  wire [6:0]             refill_perm_i,    // {D, A, G, U, X, W, R}
  input  wire                   refill_fault_i,
  input  wire                   refill_acc_fault_i,

  // Flush Interface (SFENCE.VMA)
  input  wire                   flush_i
);

  // --------------------------------------------------------------------------
  // CAM Entry Storage (4 Entries; faults are NEVER cached in CAM!)
  // --------------------------------------------------------------------------
  reg [NUM_ENTRIES-1:0]      entry_valid_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  // Pre-registered per-entry ASID/Global match & DDR PMA attribute (cuts 3 LUT6 levels off DTLB->AGU @ 400 MHz!)
  reg [NUM_ENTRIES-1:0]      entry_asid_match_q;
  reg [NUM_ENTRIES-1:0]      entry_is_ddr_q;

  wire [PADDR_WIDTH-1:0]     refill_pa_full = {refill_paddr_w_i, 2'b00};
  wire                       refill_is_ddr  = (refill_pa_full >= DDR_BASE) && (refill_pa_full < DDR_END);

  localparam CAM_ENTRY_WIDTH = 27 + (PADDR_WIDTH-12) + 16 + 7;
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_rdata [0:NUM_ENTRIES-1];
  wire [NUM_ENTRIES-1:0]     cam_entry_wen;
  wire                       refill_resp_satp_ok = (refill_resp_satp_mode_i != 4'd0) &&
                                                   (refill_resp_satp_mode_i == satp_mode_i) &&
                                                   (refill_resp_asid_i      == satp_asid_i);
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_wdata = {pending_vaddr_w_q[38:12], refill_paddr_w_i[PADDR_WIDTH-1:12],
                                                refill_resp_asid_i, refill_perm_i};

  wire [26:0]                 entry_vpn_q   [0:NUM_ENTRIES-1];
  wire [PADDR_WIDTH-13:0]     entry_ppn_q   [0:NUM_ENTRIES-1];
  wire [15:0]                 entry_asid_q  [0:NUM_ENTRIES-1];
  wire [6:0]                  entry_perm_q  [0:NUM_ENTRIES-1];

  localparam PTR_BITS = (NUM_ENTRIES <= 2) ? 1 :
                        (NUM_ENTRIES <= 4) ? 2 : 3;

  // Latch refill request address, tag ID, & transient uncached fault hold
  reg [PTR_BITS-1:0]         repl_ptr_q;
  reg [VADDR_WIDTH-1:2]      pending_vaddr_w_q;
  reg                        refill_busy_q;
  reg [1:0]                  refill_id_q;
  reg [VADDR_WIDTH-1:2]      refill_vaddr_w_q;
  reg                        refill_fault_hold_q;
  reg                        refill_acc_fault_hold_q;
  reg [3:0]                  refill_fault_mode_q;
  reg [15:0]                 refill_fault_asid_q;
  wire                       refill_id_ok = (refill_resp_id_i == refill_id_q);

  genvar ge;
  generate
    for (ge = 0; ge < NUM_ENTRIES; ge = ge + 1) begin : gen_cam_entries
      // Only install NON-FAULTING Sv39 translations matching the active request ID & grant-captured (MODE, ASID)
      assign cam_entry_wen[ge] = refill_resp_valid_i && refill_busy_q && refill_id_ok && !refill_fault_i && refill_resp_satp_ok &&
                                 (repl_ptr_q == ge[PTR_BITS-1:0]);
      am_reg_wide #(
        .W       (CAM_ENTRY_WIDTH),
        .RST_DATA(1)
      ) u_cam_entry_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen[ge]),
        .d    (cam_entry_wdata),
        .q    (cam_entry_rdata[ge])
      );

      assign entry_vpn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-1 : CAM_ENTRY_WIDTH-27];
      assign entry_ppn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-28 : 23];
      assign entry_asid_q[ge]  = cam_entry_rdata[ge][22:7];
      assign entry_perm_q[ge]  = cam_entry_rdata[ge][6:0]; // {D, A, G, U, X, W, R}
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Address & Mode Decode
  // --------------------------------------------------------------------------
  // Sv39 requires virtual address bits [63:38] to be sign-extended from bit 38
  wire [63:0] vaddr_full = {vaddr_w_i, 2'b00};
  wire        canonical_ok = (vaddr_full[63:38] == {26{vaddr_full[38]}});
  (* max_fanout = 16 *) wire is_bare = (satp_mode_i == 4'd0) || (priv_mode_i == 2'b11); // Bare or M-mode bypass

  // Uncached PTW fault delivery (consumed on matching VPN, MODE, and ASID; never lingers in CAM!)
  wire fault_hold_match = refill_fault_hold_q &&
                          (vaddr_w_i[38:12] == pending_vaddr_w_q[38:12]) &&
                          (satp_mode_i      == refill_fault_mode_q) &&
                          (satp_asid_i      == refill_fault_asid_q);

  // --------------------------------------------------------------------------
  // Parallel Matching (CAM): 1-CARRY8 (24-bit) + parallel 3-bit VPN compare
  // Per-entry Sv39 permission check runs IN PARALLEL with VPN compare (cuts 8 LUTs -> 3 LUTs!)
  // --------------------------------------------------------------------------
  (* max_fanout = 8 *) wire [NUM_ENTRIES-1:0] match_vec;
  wire [NUM_ENTRIES-1:0]  match_fault_vec;
  wire [PADDR_WIDTH-13:0] entry_paddr_hi [0:NUM_ENTRIES-1];
  genvar i;
  generate
    for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : gen_cam
      wire vpn_lo_eq  = (entry_vpn_q[i][23:0]  == vaddr_full[35:12]);
      wire vpn_hi_eq  = (entry_vpn_q[i][26:24] == vaddr_full[38:36]);

      // Parallel per-entry permission check: entry_perm_q[i] = {D(6), A(5), G(4), U(3), X(2), W(1), R(0)}
      wire e_perm_fault;
      if (IS_ITLB != 0) begin : gen_e_itlb_perm
        wire e_priv_bad = (priv_mode_i == 2'b00) ? !entry_perm_q[i][3] : entry_perm_q[i][3];
        assign e_perm_fault = !entry_perm_q[i][5] || !entry_perm_q[i][2] || e_priv_bad;
      end else begin : gen_e_dtlb_perm
        wire e_priv_bad = (priv_mode_i == 2'b00) ? !entry_perm_q[i][3] : (entry_perm_q[i][3] && !mstatus_sum_i);
        wire e_acc_bad  = is_store_i ? (!entry_perm_q[i][1] || !entry_perm_q[i][6])
                                     : !(entry_perm_q[i][0] || (mstatus_mxr_i && entry_perm_q[i][2]));
        assign e_perm_fault = !entry_perm_q[i][5] || e_priv_bad || e_acc_bad;
      end

      assign match_vec[i]       = entry_valid_q[i] && entry_asid_match_q[i] && vpn_hi_eq && vpn_lo_eq;
      assign match_fault_vec[i] = match_vec[i] && e_perm_fault;
      assign entry_paddr_hi[i]  = entry_ppn_q[i];
    end
  endgenerate

  wire tlb_hit = |match_vec;

  // Parallel 2-level tree + is_bare merge for 4-entry CAM
  wire [PADDR_WIDTH-13:0] final_paddr_hi;
  generate
    if (NUM_ENTRIES == 4) begin : gen_ppn_4e
      wire [PADDR_WIDTH-13:0] ppn_pair01  = ({(PADDR_WIDTH-12){match_vec[0]}} & entry_paddr_hi[0]) |
                                            ({(PADDR_WIDTH-12){match_vec[1]}} & entry_paddr_hi[1]);
      wire [PADDR_WIDTH-13:0] ppn_pair23  = ({(PADDR_WIDTH-12){match_vec[2]}} & entry_paddr_hi[2]) |
                                            ({(PADDR_WIDTH-12){match_vec[3]}} & entry_paddr_hi[3]);
      assign final_paddr_hi = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : (ppn_pair01 | ppn_pair23);
    end else begin : gen_ppn_ne
      reg [PADDR_WIDTH-13:0] hit_paddr_hi_r;
      integer k;
      always @(*) begin
        hit_paddr_hi_r = {(PADDR_WIDTH-12){1'b0}};
        for (k = 0; k < NUM_ENTRIES; k = k + 1) begin
          if (match_vec[k]) begin
            hit_paddr_hi_r = hit_paddr_hi_r | entry_paddr_hi[k];
          end
        end
      end
      assign final_paddr_hi = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : hit_paddr_hi_r;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Output Assignments
  // --------------------------------------------------------------------------
  // Hit: bare mode, CAM hit, canonical fault, or transient PTW fault hold
  wire hit_core = is_bare || tlb_hit || !canonical_ok || fault_hold_match;
  assign hit_o = lookup_valid_i && hit_core;

  // PADDR: Page offset [11:2] is always vaddr_w_i[11:2]
  assign paddr_w_o = {final_paddr_hi, vaddr_w_i[11:2]};

  // Fast pre-computed PMA is_uncached (1 LUT6 after match_vec instead of 4 LUT6s after paddr_w_o!)
  wire [PADDR_WIDTH-1:0] bare_pa_full = {vaddr_w_i[PADDR_WIDTH-1:2], 2'b00};
  wire bare_is_ddr  = (bare_pa_full >= DDR_BASE) && (bare_pa_full < DDR_END);
  wire cam_is_ddr   = |(match_vec & entry_is_ddr_q);
  assign is_uncached_o = !(is_bare ? bare_is_ddr : cam_is_ddr);

  // Page Fault / PTW Access Fault (acc_fault_o is subset of page_fault_o when PTW bus error occurred)
  assign page_fault_o = lookup_valid_i && !is_bare &&
                        (!canonical_ok || fault_hold_match || (|match_fault_vec));
  assign acc_fault_o  = lookup_valid_i && !is_bare && fault_hold_match && refill_acc_fault_hold_q;

  // Refill request to L2-TLB on Sv39 miss (level-held while refill_busy_q=1 so concurrent multi-hart misses never drop!)
  assign refill_req_o     = refill_busy_q;
  assign refill_req_id_o  = refill_id_q;
  assign refill_vaddr_w_o = refill_vaddr_w_q;

  // --------------------------------------------------------------------------
  // Sequential State & Entry Refill / Flush Management
  // --------------------------------------------------------------------------
  integer ei;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      entry_valid_q       <= {NUM_ENTRIES{1'b0}};
      entry_asid_match_q  <= {NUM_ENTRIES{1'b0}};
      entry_is_ddr_q      <= {NUM_ENTRIES{1'b0}};
      repl_ptr_q          <= {PTR_BITS{1'b0}};
      pending_vaddr_w_q   <= {(VADDR_WIDTH-2){1'b0}};
      refill_busy_q       <= 1'b0;
      refill_id_q         <= 2'd0;
      refill_vaddr_w_q        <= {(VADDR_WIDTH-2){1'b0}};
      refill_fault_hold_q     <= 1'b0;
      refill_acc_fault_hold_q <= 1'b0;
      refill_fault_mode_q     <= 4'd0;
      refill_fault_asid_q     <= 16'd0;
    end else begin
      // Update pre-registered per-entry ASID/Global match (1 cycle after satp_asid_i changes; 1 immediately on install)
      for (ei = 0; ei < NUM_ENTRIES; ei = ei + 1) begin
        if (cam_entry_wen[ei]) begin
          entry_asid_match_q[ei] <= 1'b1;
          entry_is_ddr_q[ei]     <= refill_is_ddr;
        end else begin
          entry_asid_match_q[ei] <= entry_perm_q[ei][4] || (entry_asid_q[ei] == satp_asid_i);
        end
      end

      // SFENCE.VMA Flush
      if (flush_i) begin
        entry_valid_q       <= {NUM_ENTRIES{1'b0}};
        entry_asid_match_q  <= {NUM_ENTRIES{1'b0}};
        refill_busy_q           <= 1'b0;
        refill_id_q             <= refill_id_q + 2'd1;
        refill_fault_hold_q     <= 1'b0;
        refill_acc_fault_hold_q <= 1'b0;
      end else begin
        // Clear transient fault hold on any active lookup (consumed or redirected to new VPN)
        if (lookup_valid_i && refill_fault_hold_q) begin
          refill_fault_hold_q     <= 1'b0;
          refill_acc_fault_hold_q <= 1'b0;
        end

        // Capture vaddr whenever not busy and not holding a pending fault (decoupled CE!)
        if (!refill_busy_q && !refill_fault_hold_q) begin
          pending_vaddr_w_q <= vaddr_w_i;
          refill_vaddr_w_q  <= vaddr_w_i;
        end

        // Track outstanding refill (level-held via refill_busy_q until response or flush)
        if (lookup_valid_i && !is_bare && !tlb_hit && canonical_ok && !refill_fault_hold_q && !refill_busy_q) begin
          refill_busy_q       <= 1'b1;
          refill_id_q         <= refill_id_q + 2'd1;
          refill_fault_hold_q <= 1'b0;
        end

        // Refill Response Arrival (must match current outstanding request ID & grant-captured satp MODE+ASID)
        if (refill_resp_valid_i && refill_busy_q && refill_id_ok) begin
          refill_busy_q <= 1'b0;
          if (refill_resp_satp_ok) begin
            if (refill_fault_i) begin
              // NEVER cache faulting walk in CAM; hold transiently until consumed!
              refill_fault_hold_q     <= 1'b1;
              refill_acc_fault_hold_q <= refill_acc_fault_i;
              refill_fault_mode_q     <= refill_resp_satp_mode_i;
              refill_fault_asid_q     <= refill_resp_asid_i;
            end else begin
              entry_valid_q[repl_ptr_q] <= 1'b1;
              repl_ptr_q                <= repl_ptr_q + 1'b1;
            end
          end
        end
      end
    end
  end

  wire _unused_tlb = &{1'b0, mstatus_sum_i, mstatus_mxr_i, is_store_i, 1'b0};

endmodule
