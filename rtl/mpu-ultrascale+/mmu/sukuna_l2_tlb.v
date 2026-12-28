// ============================================================================
// Shared L2-TLB (256 Entries, 4-Way Set Associative) (Verilog 2005)
// Complies with design-rule.md
// Multi-cycle shared TLB servicing misses from all harts' L1-TLBs
// Target: Distributed RAM (am_ram_dist) for 4 ways x 64 sets
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_l2_tlb #(
  parameter NUM_ENTRIES = `L2_TLB_ENTRIES, // 256 entries
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter XLEN        = `XLEN
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // Request Interface from L1-TLB Arbiter
  input  wire                   req_valid_i,
  input  wire [1:0]             req_hart_id_i,
  input  wire [XLEN-1:0]        req_satp_i,
  input  wire [VADDR_WIDTH-1:0] req_vaddr_i,
  output wire                   req_ready_o,

  // Response Interface to L1-TLBs
  output reg                    resp_valid_o,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [1:0]             resp_hart_id_o,    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [3:0]             resp_satp_mode_o,
  output reg  [15:0]            resp_asid_o,
  output reg  [PADDR_WIDTH-1:0] resp_paddr_o,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [6:0]             resp_perm_o,       // {D, A, G, U, X, W, R}
  output reg                    resp_fault_o,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                    resp_acc_fault_o,

  // Interface to Hardware Page Table Walker (on L2-TLB miss)
  output reg                    ptw_req_valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [1:0]             ptw_req_hart_id_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]        ptw_req_satp_o,    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [VADDR_WIDTH-1:0] ptw_req_vaddr_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                    ptw_req_canonical_ok_o,
  output reg                    ptw_req_satp_oob_o,
  input  wire                   ptw_req_ready_i,
  input  wire                   ptw_resp_valid_i,
  input  wire [1:0]             ptw_resp_hart_id_i,
  input  wire [PADDR_WIDTH-1:0] ptw_resp_paddr_i,
  input  wire [6:0]             ptw_resp_perm_i,
  input  wire                   ptw_resp_fault_i,
  input  wire                   ptw_resp_acc_fault_i,

  // Flush Interface (SFENCE.VMA)
  input  wire                   flush_i
);

  localparam NUM_WAYS = 4;
  localparam NUM_SETS = 64; // 64 sets x 4 ways = 256 entries
  localparam TAG_WIDTH = 21; // vaddr[38:18]
  localparam PPN_WIDTH = PADDR_WIDTH - 12; // 28 bits for 40-bit PADDR
  // Entry word: {valid(1), hart(2), asid(16), tag(21), perm(7), ppn(28)} = 75 bits (faults NEVER cached!)
  localparam ENTRY_WIDTH = 1 + 2 + 16 + TAG_WIDTH + 7 + PPN_WIDTH;

  // --------------------------------------------------------------------------
  // State Machine
  // --------------------------------------------------------------------------
  localparam S_IDLE       = 3'd0;
  localparam S_TAG_READ   = 3'd1;
  localparam S_TAG_EVAL   = 3'd2;
  localparam S_PTW_WAIT   = 3'd3;

  reg [2:0] state_q;            /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       flush_suppress_q;   // Suppress installing an in-flight PTW result across an intervening SFENCE.VMA

  // Latched request info
  reg [1:0]             hart_id_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]        satp_q;
  wire [3:0]            satp_mode_q = satp_q[63:60];
  wire [15:0]           asid_q      = satp_q[59:44];
  reg [VADDR_WIDTH-1:0] vaddr_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0]             set_idx_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [TAG_WIDTH-1:0]   vaddr_tag_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [NUM_WAYS-1:0]    way_valid_s_q;

  // Flush tracking & replacement policy via library macros (am_reg_wide & am_ram_dist)
  wire [NUM_SETS-1:0] way_valid_out [0:NUM_WAYS-1];
  wire [NUM_WAYS-1:0] way_valid_wen;
  wire [NUM_SETS-1:0] way_valid_wdata [0:NUM_WAYS-1];
  wire [1:0]          repl_way_rdata;

  wire ptw_install = (state_q == S_PTW_WAIT) && ptw_resp_valid_i && !ptw_resp_fault_i &&
                     (satp_mode_q != 4'd0) && !flush_suppress_q && !flush_i;

  genvar gw;
  generate
    for (gw = 0; gw < NUM_WAYS; gw = gw + 1) begin : gen_l2_way_valid
      assign way_valid_wen[gw] = flush_i || (ptw_install && (repl_way_rdata == gw[1:0]));
      assign way_valid_wdata[gw] = flush_i ? {NUM_SETS{1'b0}} : (way_valid_out[gw] | (64'd1 << set_idx_q));
      am_reg_wide #(
        .W       (NUM_SETS),
        .RST_DATA(1)
      ) u_way_valid_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (way_valid_wen[gw]),
        .d    (way_valid_wdata[gw]),
        .q    (way_valid_out[gw])
      );
    end
  endgenerate

  am_ram_dist #(
    .W        (2),
    .ADDR_W   (6),
    .DEPTH    (NUM_SETS),
    .PIPE     (1),
    .FWD_WRITE(1),
    .INIT_ZERO(1)
  ) u_repl_way_ram (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (ptw_install),
    .waddr(set_idx_q),
    .wdata(repl_way_rdata + 2'd1),
    .re   (1'b1),
    .raddr(set_idx_q),
    .rdata(repl_way_rdata)
  );

  assign req_ready_o = (state_q == S_IDLE);

  // --------------------------------------------------------------------------
  // 4 Ways of am_ram_dist
  // --------------------------------------------------------------------------
  reg  [NUM_WAYS-1:0]       ram_wen;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg  [5:0]                ram_waddr; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg  [ENTRY_WIDTH-1:0]    ram_wdata; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  wire [5:0]                ram_raddr = req_vaddr_i[17:12];
  wire                      ram_ren   = (state_q == S_IDLE && req_valid_i);
  wire [ENTRY_WIDTH-1:0]    ram_rdata [0:NUM_WAYS-1];

  genvar w;
  generate
    for (w = 0; w < NUM_WAYS; w = w + 1) begin : gen_way_ram
      am_ram_dist #(
        .W        (ENTRY_WIDTH),
        .ADDR_W   (6),
        .DEPTH    (NUM_SETS),
        .PIPE     (1),
        .FWD_WRITE(1),
        .INIT_ZERO(1)
      ) u_way_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .we   (ram_wen[w]),
        .waddr(ram_waddr),
        .wdata(ram_wdata),
        .re   (ram_ren),
        .raddr(ram_raddr),
        .rdata(ram_rdata[w])
      );
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Tag Matching & Hit Logic (Per-Hart + ASID / Global G-bit!)
  // --------------------------------------------------------------------------
  wire [NUM_WAYS-1:0]  way_hit;
  wire [PPN_WIDTH-1:0] hit_ppn  [0:NUM_WAYS-1];
  wire [6:0]           hit_perm [0:NUM_WAYS-1];

  generate
    for (w = 0; w < NUM_WAYS; w = w + 1) begin : gen_hit_check
      wire                 entry_valid = ram_rdata[w][ENTRY_WIDTH-1] && way_valid_s_q[w];
      wire [1:0]           entry_hart  = ram_rdata[w][ENTRY_WIDTH-2 -: 2];
      wire [15:0]          entry_asid  = ram_rdata[w][ENTRY_WIDTH-4 -: 16];
      wire [TAG_WIDTH-1:0] entry_tag   = ram_rdata[w][PPN_WIDTH+7 +: TAG_WIDTH];
      wire [6:0]           entry_perm  = ram_rdata[w][PPN_WIDTH +: 7];
      wire [PPN_WIDTH-1:0] entry_ppn   = ram_rdata[w][PPN_WIDTH-1:0];
      wire                 entry_g     = entry_perm[4]; // pte[5] = G (Global)

      assign way_hit[w]  = entry_valid && (entry_hart == hart_id_q) &&
                           (entry_g || (entry_asid == asid_q)) &&
                           (entry_tag == vaddr_tag_q);
      assign hit_ppn[w]  = entry_ppn;
      assign hit_perm[w] = entry_perm;
    end
  endgenerate

  wire l2_hit = |way_hit;

  reg [PPN_WIDTH-1:0] selected_hit_ppn;
  reg [6:0]           selected_hit_perm;
  integer k;
  always @(*) begin
    selected_hit_ppn  = hit_ppn[0];
    selected_hit_perm = hit_perm[0];
    for (k = 0; k < NUM_WAYS; k = k + 1) begin
      if (way_hit[k]) begin
        selected_hit_ppn  = hit_ppn[k];
        selected_hit_perm = hit_perm[k];
      end
    end
  end

  // --------------------------------------------------------------------------
  // Sequential Control
  // --------------------------------------------------------------------------
  integer wy;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q           <= S_IDLE;
      flush_suppress_q  <= 1'b0;
      hart_id_q         <= 2'd0;
      satp_q            <= {XLEN{1'b0}};
      vaddr_q           <= {VADDR_WIDTH{1'b0}};
      set_idx_q         <= 6'd0;
      vaddr_tag_q       <= {TAG_WIDTH{1'b0}};
      way_valid_s_q     <= {NUM_WAYS{1'b0}};
      resp_valid_o      <= 1'b0;
      resp_hart_id_o    <= 2'd0;
      resp_satp_mode_o  <= 4'd0;
      resp_asid_o       <= 16'd0;
      resp_paddr_o      <= {PADDR_WIDTH{1'b0}};
      resp_perm_o       <= 7'd0;
      resp_fault_o      <= 1'b0;
      resp_acc_fault_o  <= 1'b0;
      ptw_req_valid_o        <= 1'b0;
      ptw_req_hart_id_o      <= 2'd0;
      ptw_req_satp_o         <= {XLEN{1'b0}};
      ptw_req_vaddr_o        <= {VADDR_WIDTH{1'b0}};
      ptw_req_canonical_ok_o <= 1'b0;
      ptw_req_satp_oob_o     <= 1'b0;
      ram_wen                <= {NUM_WAYS{1'b0}};
      ram_waddr              <= 6'd0;
      ram_wdata              <= {ENTRY_WIDTH{1'b0}};
    end else begin
      resp_valid_o    <= 1'b0;
      ram_wen         <= {NUM_WAYS{1'b0}};
      ptw_req_valid_o <= 1'b0;

      // Capture output payloads unconditionally; valid flags qualify delivery
      ptw_req_hart_id_o      <= hart_id_q;
      ptw_req_satp_o         <= satp_q;
      ptw_req_vaddr_o        <= vaddr_q;
      ptw_req_canonical_ok_o <= (vaddr_q[63:38] == {26{vaddr_q[38]}});
      ptw_req_satp_oob_o     <= (satp_q[43:PADDR_WIDTH-12] != {(56-PADDR_WIDTH){1'b0}});
      resp_satp_mode_o  <= satp_mode_q;
      resp_asid_o       <= asid_q;
      resp_hart_id_o    <= (state_q == S_PTW_WAIT) ? ptw_resp_hart_id_i   : hart_id_q;
      resp_paddr_o      <= (state_q == S_PTW_WAIT) ? ptw_resp_paddr_i     : {selected_hit_ppn, vaddr_q[11:0]};
      resp_perm_o       <= (state_q == S_PTW_WAIT) ? ptw_resp_perm_i      : selected_hit_perm;
      resp_fault_o      <= (state_q == S_PTW_WAIT) ? ptw_resp_fault_i     : 1'b0;
      resp_acc_fault_o  <= (state_q == S_PTW_WAIT) ? ptw_resp_acc_fault_i : 1'b0;

      if (flush_i) begin
        way_valid_s_q <= {NUM_WAYS{1'b0}};
      end else if ((state_q == S_IDLE) && req_valid_i) begin
        for (wy = 0; wy < NUM_WAYS; wy = wy + 1) begin
          way_valid_s_q[wy] <= way_valid_out[wy][req_vaddr_i[17:12]];
        end
      end

      // On SFENCE.VMA: way_valid_out clears immediately, and any in-flight walk completes
      // cleanly (without deadlocking the other hart!) while suppressing stale L2-TLB install.
      if (flush_i && (state_q != S_IDLE)) begin
        flush_suppress_q <= 1'b1;
      end

      case (state_q)
        S_IDLE: begin
          flush_suppress_q <= 1'b0;
          if (req_valid_i) begin
            hart_id_q   <= req_hart_id_i;
            satp_q      <= req_satp_i;
            vaddr_q     <= req_vaddr_i;
            set_idx_q   <= req_vaddr_i[17:12];
            vaddr_tag_q <= req_vaddr_i[38:18];
            state_q     <= S_TAG_EVAL;
          end
        end

        S_TAG_EVAL: begin
          if (l2_hit && (satp_mode_q != 4'd0) && !flush_i && !flush_suppress_q) begin
            resp_valid_o <= 1'b1;
            state_q      <= S_IDLE;
          end else if (ptw_req_ready_i) begin
            ptw_req_valid_o <= 1'b1;
            state_q         <= S_PTW_WAIT;
          end
        end

        S_PTW_WAIT: begin
          if (ptw_resp_valid_i) begin
            // Only cache NON-FAULTING Sv39 translations when not invalidated mid-walk
            if (!ptw_resp_fault_i && (satp_mode_q != 4'd0) && !flush_suppress_q && !flush_i) begin
              ram_wen[repl_way_rdata] <= 1'b1;
              ram_waddr               <= set_idx_q;
              ram_wdata               <= {1'b1, hart_id_q, asid_q, vaddr_tag_q,
                                          ptw_resp_perm_i, ptw_resp_paddr_i[PADDR_WIDTH-1:12]};
            end

            resp_valid_o     <= 1'b1;
            flush_suppress_q <= 1'b0;
            state_q          <= S_IDLE;
          end
        end

        default: state_q <= S_IDLE;
      endcase
    end
  end

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  wire [NUM_WAYS-1:0] eq_way_hit_ref;
  genvar eq_w;
  generate
    for (eq_w = 0; eq_w < NUM_WAYS; eq_w = eq_w + 1) begin : gen_eq_l2_hit
      wire                 eq_ev   = ram_rdata[eq_w][ENTRY_WIDTH-1] && way_valid_out[eq_w][set_idx_q];
      wire [1:0]           eq_hart = ram_rdata[eq_w][ENTRY_WIDTH-2 -: 2];
      wire [15:0]          eq_asid = ram_rdata[eq_w][ENTRY_WIDTH-4 -: 16];
      wire [TAG_WIDTH-1:0] eq_tag  = ram_rdata[eq_w][PPN_WIDTH+7 +: TAG_WIDTH];
      wire [6:0]           eq_perm = ram_rdata[eq_w][PPN_WIDTH +: 7];
      assign eq_way_hit_ref[eq_w] = eq_ev && (eq_hart == hart_id_q) &&
                                    (eq_perm[4] || (eq_asid == asid_q)) &&
                                    (eq_tag == vaddr_tag_q);
    end
  endgenerate
  wire eq_l2_hit_ref = |eq_way_hit_ref;
  reg [PPN_WIDTH-1:0] eq_sel_ppn;
  reg [6:0]           eq_sel_perm;
  integer eq_k;
  always @(*) begin
    eq_sel_ppn  = hit_ppn[0];
    eq_sel_perm = hit_perm[0];
    for (eq_k = 0; eq_k < NUM_WAYS; eq_k = eq_k + 1) begin
      if (eq_way_hit_ref[eq_k]) begin
        eq_sel_ppn  = hit_ppn[eq_k];
        eq_sel_perm = hit_perm[eq_k];
      end
    end
  end

  reg                   eq_resp_valid_q;
  reg [1:0]             eq_resp_hart_id_q;
  reg [3:0]             eq_resp_satp_mode_q;
  reg [15:0]            eq_resp_asid_q;
  reg [PADDR_WIDTH-1:0] eq_resp_paddr_q;
  reg [6:0]             eq_resp_perm_q;
  reg                   eq_resp_fault_q;
  reg                   eq_resp_acc_fault_q;
  reg                   eq_ptw_valid_q;
  reg [1:0]             eq_ptw_hart_id_q;
  reg [XLEN-1:0]        eq_ptw_satp_q;
  reg [VADDR_WIDTH-1:0] eq_ptw_vaddr_q;
  reg [63:0]            eq_l2_checks_q;
  reg [63:0]            eq_l2_resp_checks_q;
  reg [63:0]            eq_l2_ptw_checks_q;
  reg [63:0]            eq_l2_mismatches_q;
  integer eq_wi;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_resp_valid_q     <= 1'b0;
      eq_resp_hart_id_q   <= 2'd0;
      eq_resp_satp_mode_q <= 4'd0;
      eq_resp_asid_q      <= 16'd0;
      eq_resp_paddr_q     <= {PADDR_WIDTH{1'b0}};
      eq_resp_perm_q      <= 7'd0;
      eq_resp_fault_q     <= 1'b0;
      eq_resp_acc_fault_q <= 1'b0;
      eq_ptw_valid_q      <= 1'b0;
      eq_ptw_hart_id_q    <= 2'd0;
      eq_ptw_satp_q       <= {XLEN{1'b0}};
      eq_ptw_vaddr_q      <= {VADDR_WIDTH{1'b0}};
      eq_l2_checks_q      <= 64'd0;
      eq_l2_resp_checks_q <= 64'd0;
      eq_l2_ptw_checks_q  <= 64'd0;
      eq_l2_mismatches_q  <= 64'd0;
    end else begin
      eq_l2_checks_q <= eq_l2_checks_q + 64'd1;

      if (state_q == S_TAG_EVAL) begin
        for (eq_wi = 0; eq_wi < NUM_WAYS; eq_wi = eq_wi + 1) begin
          if (way_valid_s_q[eq_wi] !== way_valid_out[eq_wi][set_idx_q]) begin
            eq_l2_mismatches_q <= eq_l2_mismatches_q + 64'd1;
            $fatal(1, "l2_tlb way_valid_s_q mismatch");
          end
        end
        if (way_hit !== eq_way_hit_ref) begin
          eq_l2_mismatches_q <= eq_l2_mismatches_q + 64'd1;
          $fatal(1, "l2_tlb way_hit mismatch");
        end
      end

      if (resp_valid_o !== eq_resp_valid_q || ptw_req_valid_o !== eq_ptw_valid_q) begin
        eq_l2_mismatches_q <= eq_l2_mismatches_q + 64'd1;
        $fatal(1, "l2_tlb valid output mismatch");
      end
      if (resp_valid_o) begin
        eq_l2_resp_checks_q <= eq_l2_resp_checks_q + 64'd1;
        if (resp_hart_id_o   !== eq_resp_hart_id_q   ||
            resp_satp_mode_o !== eq_resp_satp_mode_q ||
            resp_asid_o      !== eq_resp_asid_q      ||
            resp_paddr_o     !== eq_resp_paddr_q     ||
            resp_perm_o      !== eq_resp_perm_q      ||
            resp_fault_o     !== eq_resp_fault_q     ||
            resp_acc_fault_o !== eq_resp_acc_fault_q) begin
          eq_l2_mismatches_q <= eq_l2_mismatches_q + 64'd1;
          $fatal(1, "l2_tlb resp payload mismatch");
        end
      end
      if (ptw_req_valid_o) begin
        eq_l2_ptw_checks_q <= eq_l2_ptw_checks_q + 64'd1;
        if (ptw_req_hart_id_o      !== eq_ptw_hart_id_q ||
            ptw_req_satp_o         !== eq_ptw_satp_q    ||
            ptw_req_vaddr_o        !== eq_ptw_vaddr_q   ||
            ptw_req_canonical_ok_o !== (eq_ptw_vaddr_q[63:38] == {26{eq_ptw_vaddr_q[38]}}) ||
            ptw_req_satp_oob_o     !== (eq_ptw_satp_q[43:PADDR_WIDTH-12] != {(56-PADDR_WIDTH){1'b0}})) begin
          eq_l2_mismatches_q <= eq_l2_mismatches_q + 64'd1;
          $fatal(1, "l2_tlb ptw_req payload mismatch");
        end
      end

      eq_resp_valid_q <= 1'b0;
      eq_ptw_valid_q  <= 1'b0;
      if (state_q == S_TAG_EVAL) begin
        if (eq_l2_hit_ref && (satp_mode_q != 4'd0) && !flush_i && !flush_suppress_q) begin
          eq_resp_valid_q     <= 1'b1;
          eq_resp_hart_id_q   <= hart_id_q;
          eq_resp_satp_mode_q <= satp_mode_q;
          eq_resp_asid_q      <= asid_q;
          eq_resp_paddr_q     <= {eq_sel_ppn, vaddr_q[11:0]};
          eq_resp_perm_q      <= eq_sel_perm;
          eq_resp_fault_q     <= 1'b0;
          eq_resp_acc_fault_q <= 1'b0;
        end else if (ptw_req_ready_i) begin
          eq_ptw_valid_q   <= 1'b1;
          eq_ptw_hart_id_q <= hart_id_q;
          eq_ptw_satp_q    <= satp_q;
          eq_ptw_vaddr_q   <= vaddr_q;
        end
      end else if (state_q == S_PTW_WAIT && ptw_resp_valid_i) begin
        eq_resp_valid_q     <= 1'b1;
        eq_resp_hart_id_q   <= ptw_resp_hart_id_i;
        eq_resp_satp_mode_q <= satp_mode_q;
        eq_resp_asid_q      <= asid_q;
        eq_resp_paddr_q     <= ptw_resp_paddr_i;
        eq_resp_perm_q      <= ptw_resp_perm_i;
        eq_resp_fault_q     <= ptw_resp_fault_i;
        eq_resp_acc_fault_q <= ptw_resp_acc_fault_i;
      end
    end
  end
  final begin
    if (eq_l2_checks_q != 64'd0 || eq_l2_mismatches_q != 64'd0) begin
      $display("EQ_MON [l2_tlb]: checks=%0d resp_checks=%0d ptw_checks=%0d mismatches=%0d",
               eq_l2_checks_q, eq_l2_resp_checks_q, eq_l2_ptw_checks_q, eq_l2_mismatches_q);
    end
  end
`endif
`endif

endmodule
