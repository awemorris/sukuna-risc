// ============================================================================
// Hardware Page Table Walker (PTW) (Verilog 2005)
// Complies with design-rule.md
// Traverses RISC-V Sv39 3-level page tables in memory on L2-TLB misses
// Supports 4KB standard pages, 2MB megapages, and 1GB gigapages
// Word-aligned memory interface (bits [1:0] omitted)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_ptw #(
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter XLEN        = `XLEN
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // Interface from L2-TLB
  input  wire                   req_valid_i,
  input  wire [1:0]             req_hart_id_i,
  input  wire [XLEN-1:0]        req_satp_i,
  input  wire [VADDR_WIDTH-1:0] req_vaddr_i,
  input  wire                   req_canonical_ok_i,
  input  wire                   req_satp_oob_i,
  output wire                   req_ready_o,

  output reg                    resp_valid_o,
  output reg  [1:0]             resp_hart_id_o,
  output reg  [PADDR_WIDTH-1:0] resp_paddr_o,
  output reg  [6:0]             resp_perm_o,       // {D, A, G, U, X, W, R} = pte[7:1]
  output reg                    resp_fault_o,
  output reg                    resp_acc_fault_o,

  // Memory interface to L2 cache / Interconnect for PTE reads (word-aligned)
  output reg                    mem_req_valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [PADDR_WIDTH-1:2] mem_req_paddr_w_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  input  wire                   mem_req_ready_i,
  input  wire                   mem_resp_valid_i,
  input  wire [XLEN-1:0]        mem_resp_data_i,
  input  wire                   mem_resp_err_i
);

  // --------------------------------------------------------------------------
  // State Machine Definition
  // --------------------------------------------------------------------------
  localparam S_IDLE    = 3'd0;
  localparam S_L2_REQ  = 3'd1;
  localparam S_L2_WAIT = 3'd2;
  localparam S_L1_REQ  = 3'd3;
  localparam S_L1_WAIT = 3'd4;
  localparam S_L0_REQ  = 3'd5;
  localparam S_L0_WAIT = 3'd6;
  localparam S_RESP    = 3'd7;

  reg [2:0] state_q;            /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Latched Request Registers
  reg [1:0]             hart_id_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [VADDR_WIDTH-1:0] vaddr_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [PADDR_WIDTH-1:0] pte_paddr_q;/* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Latched satp captured at MMU arbitration grant
  wire [3:0]  satp_mode = req_satp_i[63:60];
  wire [43:0] satp_ppn  = req_satp_i[43:0];

  // Pre-registered Sv39 canonical address and satp.PPN range flags from L2-TLB
  wire canonical_ok = req_canonical_ok_i;
  wire satp_ppn_oob = req_satp_oob_i;

  assign req_ready_o = (state_q == S_IDLE);

  // --------------------------------------------------------------------------
  // Page Table Walker FSM (Strict Sv39 structural + reserved-bit checks)
  // --------------------------------------------------------------------------
  wire [63:0] pte = mem_resp_data_i;
  wire        pte_v = pte[0];
  wire        pte_r = pte[1];
  wire        pte_w = pte[2];
  wire        pte_x = pte[3];
  wire        is_leaf = (pte_r | pte_x); // In RISC-V, Leaf PTE has R=1 or X=1
  wire        is_invalid_perm   = (pte_w && !pte_r); // Reserved combination (W=1, R=0)
  wire        pte_resv_nz       = (pte[63:54] != 10'd0) || (pte[53:PADDR_WIDTH-2] != {(56-PADDR_WIDTH){1'b0}});
  wire        nonleaf_bad_flags = pte[7] || pte[6] || pte[4]; // Non-leaf PTE must have D=A=U=0
  wire        l2_leaf_ok        = !mem_resp_err_i && pte_v && !is_invalid_perm && !pte_resv_nz &&
                                  is_leaf && (pte[27:10] == 18'd0);
  wire        l1_leaf_ok        = !mem_resp_err_i && pte_v && !is_invalid_perm && !pte_resv_nz &&
                                  is_leaf && (pte[18:10] == 9'd0);
  wire        l0_leaf_ok        = !mem_resp_err_i && pte_v && !is_invalid_perm && !pte_resv_nz &&
                                  is_leaf;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q            <= S_IDLE;
      hart_id_q          <= 2'd0;
      vaddr_q            <= {VADDR_WIDTH{1'b0}};
      pte_paddr_q        <= {PADDR_WIDTH{1'b0}};
      resp_valid_o       <= 1'b0;
      resp_hart_id_o     <= 2'd0;
      resp_paddr_o       <= {PADDR_WIDTH{1'b0}};
      resp_perm_o        <= 7'd0;
      resp_fault_o       <= 1'b0;
      resp_acc_fault_o   <= 1'b0;
      mem_req_valid_o    <= 1'b0;
      mem_req_paddr_w_o  <= {(PADDR_WIDTH-2){1'b0}};
    end else begin
      // Default transient outputs
      resp_valid_o     <= 1'b0;
      resp_acc_fault_o <= 1'b0;

      case (state_q)
        S_IDLE: begin
          mem_req_valid_o <= 1'b0;
          // Value registers capture unconditionally in S_IDLE; valid/state qualify use
          hart_id_q       <= req_hart_id_i;
          vaddr_q         <= req_vaddr_i;
          pte_paddr_q     <= {satp_ppn[PADDR_WIDTH-13:0], req_vaddr_i[38:30], 3'b000};
          resp_hart_id_o  <= req_hart_id_i;
          resp_paddr_o    <= (satp_mode == 4'd0) ? req_vaddr_i[PADDR_WIDTH-1:0] : {PADDR_WIDTH{1'b0}};
          resp_perm_o     <= (satp_mode == 4'd0) ? 7'b1101111 : 7'd0;

          if (req_valid_i) begin
            if (satp_mode == 4'd0) begin
              // Bare Mode: passthrough without translation
              resp_valid_o <= 1'b1;
              resp_fault_o <= 1'b0;
              state_q      <= S_IDLE;
            end else if (!canonical_ok || satp_ppn_oob) begin
              // Canonical address or out-of-range satp.PPN fault
              resp_valid_o <= 1'b1;
              resp_fault_o <= 1'b1;
              state_q      <= S_IDLE;
            end else begin
              // Start Sv39 Walk at Level 2 (Root)
              state_q      <= S_L2_REQ;
            end
          end
        end

        // --------------------------------------------------------------------
        // Level 2 (Root)
        // --------------------------------------------------------------------
        S_L2_REQ: begin
          mem_req_valid_o   <= 1'b1;
          mem_req_paddr_w_o <= pte_paddr_q[PADDR_WIDTH-1:2];
          if (mem_req_ready_i) begin
            state_q <= S_L2_WAIT;
          end
        end

        S_L2_WAIT: begin
          mem_req_valid_o <= 1'b0;
          pte_paddr_q     <= {pte[PADDR_WIDTH-13+10:10], vaddr_q[29:21], 3'b000};
          resp_hart_id_o  <= hart_id_q;
          resp_paddr_o    <= {pte[PADDR_WIDTH-13+10:28], vaddr_q[29:0]};
          resp_perm_o     <= l2_leaf_ok ? pte[7:1] : 7'd0;
          if (mem_resp_valid_i) begin
            if (mem_resp_err_i || !pte_v || is_invalid_perm || pte_resv_nz) begin
              resp_valid_o     <= 1'b1;
              resp_fault_o     <= 1'b1;
              resp_acc_fault_o <= mem_resp_err_i;
              state_q          <= S_IDLE;
            end else if (is_leaf) begin
              // 1GB Gigapage: PPN[1:0] must be zero (pte[27:10] == 0)
              resp_valid_o <= 1'b1;
              resp_fault_o <= (pte[27:10] != 18'd0);
              state_q      <= S_IDLE;
            end else if (nonleaf_bad_flags) begin
              resp_valid_o <= 1'b1;
              resp_fault_o <= 1'b1;
              state_q      <= S_IDLE;
            end else begin
              // Non-leaf: Next level is Level 1
              state_q      <= S_L1_REQ;
            end
          end
        end

        // --------------------------------------------------------------------
        // Level 1
        // --------------------------------------------------------------------
        S_L1_REQ: begin
          mem_req_valid_o   <= 1'b1;
          mem_req_paddr_w_o <= pte_paddr_q[PADDR_WIDTH-1:2];
          if (mem_req_ready_i) begin
            state_q <= S_L1_WAIT;
          end
        end

        S_L1_WAIT: begin
          mem_req_valid_o <= 1'b0;
          pte_paddr_q     <= {pte[PADDR_WIDTH-13+10:10], vaddr_q[20:12], 3'b000};
          resp_hart_id_o  <= hart_id_q;
          resp_paddr_o    <= {pte[PADDR_WIDTH-13+10:19], vaddr_q[20:0]};
          resp_perm_o     <= l1_leaf_ok ? pte[7:1] : 7'd0;
          if (mem_resp_valid_i) begin
            if (mem_resp_err_i || !pte_v || is_invalid_perm || pte_resv_nz) begin
              resp_valid_o     <= 1'b1;
              resp_fault_o     <= 1'b1;
              resp_acc_fault_o <= mem_resp_err_i;
              state_q          <= S_IDLE;
            end else if (is_leaf) begin
              // 2MB Megapage: PPN[0] must be zero (pte[18:10] == 0)
              resp_valid_o <= 1'b1;
              resp_fault_o <= (pte[18:10] != 9'd0);
              state_q      <= S_IDLE;
            end else if (nonleaf_bad_flags) begin
              resp_valid_o <= 1'b1;
              resp_fault_o <= 1'b1;
              state_q      <= S_IDLE;
            end else begin
              // Non-leaf: Next level is Level 0
              state_q      <= S_L0_REQ;
            end
          end
        end

        // --------------------------------------------------------------------
        // Level 0 (Leaf 4KB Page)
        // --------------------------------------------------------------------
        S_L0_REQ: begin
          mem_req_valid_o   <= 1'b1;
          mem_req_paddr_w_o <= pte_paddr_q[PADDR_WIDTH-1:2];
          if (mem_req_ready_i) begin
            state_q <= S_L0_WAIT;
          end
        end

        S_L0_WAIT: begin
          mem_req_valid_o <= 1'b0;
          resp_hart_id_o  <= hart_id_q;
          resp_paddr_o    <= {pte[PADDR_WIDTH-13+10:10], vaddr_q[11:0]};
          resp_perm_o     <= l0_leaf_ok ? pte[7:1] : 7'd0;
          if (mem_resp_valid_i) begin
            if (mem_resp_err_i || !pte_v || is_invalid_perm || !is_leaf || pte_resv_nz) begin
              resp_valid_o     <= 1'b1;
              resp_fault_o     <= 1'b1;
              resp_acc_fault_o <= mem_resp_err_i;
              state_q          <= S_IDLE;
            end else begin
              // Valid 4KB leaf page
              resp_valid_o <= 1'b1;
              resp_fault_o <= 1'b0;
              state_q      <= S_IDLE;
            end
          end
        end

        default: state_q <= S_IDLE;
      endcase
    end
  end

  wire _unused_ptw = &{1'b0, req_satp_i[59:PADDR_WIDTH-12], req_vaddr_i[VADDR_WIDTH-1:PADDR_WIDTH],
                       vaddr_q[VADDR_WIDTH-1:30], 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  wire orig_canonical_ok = (req_vaddr_i[63:38] == {26{req_vaddr_i[38]}});
  wire orig_satp_ppn_oob = (satp_ppn[43:PADDR_WIDTH-12] != {(56-PADDR_WIDTH){1'b0}});

  reg [2:0]             orig_state_q;
  reg [1:0]             orig_hart_id_q;
  reg [VADDR_WIDTH-1:0] orig_vaddr_q;
  reg [PADDR_WIDTH-1:0] orig_pte_paddr_q;
  reg                   orig_resp_valid_q;
  reg [1:0]             orig_resp_hart_id_q;
  reg [PADDR_WIDTH-1:0] orig_resp_paddr_q;
  reg [6:0]             orig_resp_perm_q;
  reg                   orig_resp_fault_q;
  reg                   orig_resp_acc_fault_q;
  reg                   orig_mem_req_valid_q;
  reg [PADDR_WIDTH-1:2] orig_mem_req_paddr_w_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      orig_state_q           <= S_IDLE;
      orig_hart_id_q         <= 2'd0;
      orig_vaddr_q           <= {VADDR_WIDTH{1'b0}};
      orig_pte_paddr_q       <= {PADDR_WIDTH{1'b0}};
      orig_resp_valid_q      <= 1'b0;
      orig_resp_hart_id_q    <= 2'd0;
      orig_resp_paddr_q      <= {PADDR_WIDTH{1'b0}};
      orig_resp_perm_q       <= 7'd0;
      orig_resp_fault_q      <= 1'b0;
      orig_resp_acc_fault_q  <= 1'b0;
      orig_mem_req_valid_q   <= 1'b0;
      orig_mem_req_paddr_w_q <= {(PADDR_WIDTH-2){1'b0}};
    end else begin
      if ((state_q === S_IDLE) && req_valid_i) begin
        if ((req_canonical_ok_i !== orig_canonical_ok) || (req_satp_oob_i !== orig_satp_ppn_oob)) begin
          $fatal(1, "ptw: pre-registered canonical_ok or satp_oob mismatch");
        end
      end
      if ((state_q !== orig_state_q) || (resp_valid_o !== orig_resp_valid_q) ||
          (mem_req_valid_o !== orig_mem_req_valid_q)) begin
        $fatal(1, "ptw: state or valid output mismatch");
      end
      if (resp_valid_o) begin
        if ((resp_hart_id_o   !== orig_resp_hart_id_q) ||
            (resp_paddr_o     !== orig_resp_paddr_q)   ||
            (resp_perm_o      !== orig_resp_perm_q)    ||
            (resp_fault_o     !== orig_resp_fault_q)   ||
            (resp_acc_fault_o !== orig_resp_acc_fault_q)) begin
          $fatal(1, "ptw: response payload mismatch");
        end
      end
      if (mem_req_valid_o && (mem_req_paddr_w_o !== orig_mem_req_paddr_w_q)) begin
        $fatal(1, "ptw: mem_req_paddr_w_o mismatch");
      end
      if (((state_q == S_L2_REQ) || (state_q == S_L1_REQ) || (state_q == S_L0_REQ)) &&
          (pte_paddr_q !== orig_pte_paddr_q)) begin
        $fatal(1, "ptw: pte_paddr_q mismatch on request state");
      end

      orig_resp_valid_q     <= 1'b0;
      orig_resp_acc_fault_q <= 1'b0;
      case (orig_state_q)
        S_IDLE: begin
          orig_mem_req_valid_q <= 1'b0;
          if (req_valid_i) begin
            orig_hart_id_q <= req_hart_id_i;
            orig_vaddr_q   <= req_vaddr_i;
            if (satp_mode == 4'd0) begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= req_hart_id_i;
              orig_resp_paddr_q   <= req_vaddr_i[PADDR_WIDTH-1:0];
              orig_resp_perm_q    <= 7'b1101111;
              orig_resp_fault_q   <= 1'b0;
              orig_state_q        <= S_IDLE;
            end else if (!orig_canonical_ok || orig_satp_ppn_oob) begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= req_hart_id_i;
              orig_resp_paddr_q   <= {PADDR_WIDTH{1'b0}};
              orig_resp_perm_q    <= 7'd0;
              orig_resp_fault_q   <= 1'b1;
              orig_state_q        <= S_IDLE;
            end else begin
              orig_pte_paddr_q <= {satp_ppn[PADDR_WIDTH-13:0], req_vaddr_i[38:30], 3'b000};
              orig_state_q     <= S_L2_REQ;
            end
          end
        end
        S_L2_REQ: begin
          orig_mem_req_valid_q   <= 1'b1;
          orig_mem_req_paddr_w_q <= orig_pte_paddr_q[PADDR_WIDTH-1:2];
          if (mem_req_ready_i) orig_state_q <= S_L2_WAIT;
        end
        S_L2_WAIT: begin
          orig_mem_req_valid_q <= 1'b0;
          if (mem_resp_valid_i) begin
            orig_resp_paddr_q <= {pte[PADDR_WIDTH-13+10:28], orig_vaddr_q[29:0]};
            if (mem_resp_err_i || !pte_v || is_invalid_perm || pte_resv_nz) begin
              orig_resp_valid_q     <= 1'b1;
              orig_resp_hart_id_q   <= orig_hart_id_q;
              orig_resp_perm_q      <= 7'd0;
              orig_resp_fault_q     <= 1'b1;
              orig_resp_acc_fault_q <= mem_resp_err_i;
              orig_state_q          <= S_IDLE;
            end else if (is_leaf) begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= orig_hart_id_q;
              orig_resp_perm_q    <= (pte[27:10] != 18'd0) ? 7'd0 : pte[7:1];
              orig_resp_fault_q   <= (pte[27:10] != 18'd0);
              orig_state_q        <= S_IDLE;
            end else if (nonleaf_bad_flags) begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= orig_hart_id_q;
              orig_resp_perm_q    <= 7'd0;
              orig_resp_fault_q   <= 1'b1;
              orig_state_q        <= S_IDLE;
            end else begin
              orig_pte_paddr_q <= {pte[PADDR_WIDTH-13+10:10], orig_vaddr_q[29:21], 3'b000};
              orig_state_q     <= S_L1_REQ;
            end
          end
        end
        S_L1_REQ: begin
          orig_mem_req_valid_q   <= 1'b1;
          orig_mem_req_paddr_w_q <= orig_pte_paddr_q[PADDR_WIDTH-1:2];
          if (mem_req_ready_i) orig_state_q <= S_L1_WAIT;
        end
        S_L1_WAIT: begin
          orig_mem_req_valid_q <= 1'b0;
          if (mem_resp_valid_i) begin
            orig_resp_paddr_q <= {pte[PADDR_WIDTH-13+10:19], orig_vaddr_q[20:0]};
            if (mem_resp_err_i || !pte_v || is_invalid_perm || pte_resv_nz) begin
              orig_resp_valid_q     <= 1'b1;
              orig_resp_hart_id_q   <= orig_hart_id_q;
              orig_resp_perm_q      <= 7'd0;
              orig_resp_fault_q     <= 1'b1;
              orig_resp_acc_fault_q <= mem_resp_err_i;
              orig_state_q          <= S_IDLE;
            end else if (is_leaf) begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= orig_hart_id_q;
              orig_resp_perm_q    <= (pte[18:10] != 9'd0) ? 7'd0 : pte[7:1];
              orig_resp_fault_q   <= (pte[18:10] != 9'd0);
              orig_state_q        <= S_IDLE;
            end else if (nonleaf_bad_flags) begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= orig_hart_id_q;
              orig_resp_perm_q    <= 7'd0;
              orig_resp_fault_q   <= 1'b1;
              orig_state_q        <= S_IDLE;
            end else begin
              orig_pte_paddr_q <= {pte[PADDR_WIDTH-13+10:10], orig_vaddr_q[20:12], 3'b000};
              orig_state_q     <= S_L0_REQ;
            end
          end
        end
        S_L0_REQ: begin
          orig_mem_req_valid_q   <= 1'b1;
          orig_mem_req_paddr_w_q <= orig_pte_paddr_q[PADDR_WIDTH-1:2];
          if (mem_req_ready_i) orig_state_q <= S_L0_WAIT;
        end
        S_L0_WAIT: begin
          orig_mem_req_valid_q <= 1'b0;
          if (mem_resp_valid_i) begin
            orig_resp_paddr_q <= {pte[PADDR_WIDTH-13+10:10], orig_vaddr_q[11:0]};
            if (mem_resp_err_i || !pte_v || is_invalid_perm || !is_leaf || pte_resv_nz) begin
              orig_resp_valid_q     <= 1'b1;
              orig_resp_hart_id_q   <= orig_hart_id_q;
              orig_resp_perm_q      <= 7'd0;
              orig_resp_fault_q     <= 1'b1;
              orig_resp_acc_fault_q <= mem_resp_err_i;
              orig_state_q          <= S_IDLE;
            end else begin
              orig_resp_valid_q   <= 1'b1;
              orig_resp_hart_id_q <= orig_hart_id_q;
              orig_resp_perm_q    <= pte[7:1];
              orig_resp_fault_q   <= 1'b0;
              orig_state_q        <= S_IDLE;
            end
          end
        end
        default: orig_state_q <= S_IDLE;
      endcase
    end
  end
`endif
`endif

endmodule
