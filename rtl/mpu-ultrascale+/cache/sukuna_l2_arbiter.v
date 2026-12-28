// ============================================================================
// L2 Cache Arbiter / Crossbar (Verilog 2005)
// Parameterized for NUM_HARTS >= 1 (1, 2, 3, ...)
// Source ID encoding:
//   0 .. NUM_HARTS-1             : L1I[0 .. NUM_HARTS-1]
//   NUM_HARTS .. 2*NUM_HARTS-1   : L1D[0 .. NUM_HARTS-1]
//   2*NUM_HARTS                  : PTW
//   2*NUM_HARTS+1 .. 3*NUM_HARTS : CBO[0 .. NUM_HARTS-1]
// Priority: PTW first.  L1D goes before CBO, and CBO before L1I, but L1D and
// the pair below it take turns when both wait.  CBO may go before L1I each
// time because a hart has at most one CBO outstanding
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_l2_arbiter #(
  parameter NUM_HARTS       = `NUM_HARTS,
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS
)(
  input  wire                                 clk_i,
  input  wire                                 rst_ni,

  // NUM_HARTS x L1I Refill Requests
  input  wire [NUM_HARTS-1:0]                 l1i_req_valid_i,
  input  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] l1i_line_paddr_w_i,
  output wire [NUM_HARTS-1:0]                 l1i_req_ready_o,
  output wire [NUM_HARTS-1:0]                 l1i_resp_valid_o,
  output wire [NUM_HARTS*CACHE_LINE_BITS-1:0] l1i_line_data_o,
  output wire [NUM_HARTS-1:0]                 l1i_resp_err_o,

  // NUM_HARTS x L1D Miss/Store-Buffer Requests
  input  wire [NUM_HARTS-1:0]                 l1d_req_valid_i,
  input  wire [NUM_HARTS-1:0]                 l1d_req_write_i,
  input  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] l1d_line_paddr_w_i,
  input  wire [NUM_HARTS*CACHE_LINE_BITS-1:0] l1d_wline_data_i,
  output wire [NUM_HARTS-1:0]                 l1d_req_ready_o,
  output wire [NUM_HARTS-1:0]                 l1d_resp_valid_o,
  output wire [NUM_HARTS*CACHE_LINE_BITS-1:0] l1d_rline_data_o,
  output wire [NUM_HARTS-1:0]                 l1d_resp_err_o,

  // Multi-Hart Atomic (AMO / SC) Serialization Lock
  input  wire [NUM_HARTS-1:0]                 amo_lock_req_i,
  output wire [NUM_HARTS-1:0]                 amo_lock_grant_o,
  input  wire                                 snoop_busy_i,

  // 1x PTW Request
  input  wire                                 ptw_req_valid_i,
  input  wire [PADDR_WIDTH-1:2]               ptw_paddr_w_i,
  output wire                                 ptw_req_ready_o,
  output wire                                 ptw_resp_valid_o,
  output wire [`XLEN-1:0]                     ptw_data_o,
  output wire                                 ptw_resp_err_o,

  // NUM_HARTS x Zicbom Cache-Block Management Requests
  input  wire [NUM_HARTS-1:0]                 cbo_req_valid_i,
  input  wire [NUM_HARTS*2-1:0]               cbo_req_op_i,
  input  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] cbo_paddr_w_i,
  output wire [NUM_HARTS-1:0]                 cbo_req_ready_o,
  output wire [NUM_HARTS-1:0]                 cbo_resp_valid_o,

  // Unified Request to Shared L2 Cache
  output wire                                 l2_req_valid_o,
  output wire                                 l2_req_write_o,
  output wire [1:0]                           l2_req_cbo_op_o,
  output wire [3:0]                           l2_req_source_o,
  output wire [PADDR_WIDTH-1:2]               l2_req_paddr_w_o,
  output wire [CACHE_LINE_BITS-1:0]           l2_req_wdata_o,
  input  wire                                 l2_req_ready_i,

  input  wire                                 l2_resp_valid_i,
  input  wire [3:0]                           l2_resp_source_i,
  input  wire [CACHE_LINE_BITS-1:0]           l2_resp_rdata_i,
  input  wire                                 l2_resp_err_i
);

  localparam [3:0] SRC_L1D_BASE = NUM_HARTS[3:0];
  localparam [3:0] SRC_PTW      = {NUM_HARTS[2:0], 1'b0};
  localparam [3:0] SRC_CBO_BASE = SRC_PTW + 4'd1;

  // --------------------------------------------------------------------------
  // 1. Registered Response Distribution
  // --------------------------------------------------------------------------
  reg [NUM_HARTS-1:0]       l1i_resp_valid_q;
  reg [NUM_HARTS-1:0]       l1i_resp_err_q;
  reg [NUM_HARTS-1:0]       l1d_resp_valid_q;
  reg [NUM_HARTS-1:0]       l1d_resp_err_q;
  reg                       ptw_resp_valid_q;
  reg                       ptw_resp_err_q;
  reg [NUM_HARTS-1:0]       cbo_resp_valid_q;
  reg [2:0]                 ptw_dw_q;
  reg [CACHE_LINE_BITS-1:0] resp_rdata_q;

  integer rh;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      l1i_resp_valid_q <= {NUM_HARTS{1'b0}};
      l1i_resp_err_q   <= {NUM_HARTS{1'b0}};
      l1d_resp_valid_q <= {NUM_HARTS{1'b0}};
      l1d_resp_err_q   <= {NUM_HARTS{1'b0}};
      ptw_resp_valid_q <= 1'b0;
      ptw_resp_err_q   <= 1'b0;
      cbo_resp_valid_q <= {NUM_HARTS{1'b0}};
      resp_rdata_q     <= {CACHE_LINE_BITS{1'b0}};
    end else begin
      for (rh = 0; rh < NUM_HARTS; rh = rh + 1) begin
        l1i_resp_valid_q[rh] <= l2_resp_valid_i && (l2_resp_source_i == rh[3:0]);
        l1i_resp_err_q[rh]   <= l2_resp_valid_i && (l2_resp_source_i == rh[3:0]) && l2_resp_err_i;
        l1d_resp_valid_q[rh] <= l2_resp_valid_i && (l2_resp_source_i == (SRC_L1D_BASE + rh[3:0]));
        l1d_resp_err_q[rh]   <= l2_resp_valid_i && (l2_resp_source_i == (SRC_L1D_BASE + rh[3:0])) && l2_resp_err_i;
        cbo_resp_valid_q[rh] <= l2_resp_valid_i && (l2_resp_source_i == (SRC_CBO_BASE + rh[3:0]));
      end
      ptw_resp_valid_q <= l2_resp_valid_i && (l2_resp_source_i == SRC_PTW);
      ptw_resp_err_q   <= l2_resp_valid_i && (l2_resp_source_i == SRC_PTW) && l2_resp_err_i;
      if (l2_resp_valid_i) begin
        resp_rdata_q <= l2_resp_rdata_i;
      end
    end
  end

  assign l1i_resp_valid_o = l1i_resp_valid_q;
  assign l1i_resp_err_o   = l1i_resp_err_q;
  assign l1d_resp_valid_o = l1d_resp_valid_q;
  assign l1d_resp_err_o   = l1d_resp_err_q;
  assign ptw_resp_valid_o = ptw_resp_valid_q;
  assign ptw_resp_err_o   = ptw_resp_err_q;
  assign cbo_resp_valid_o = cbo_resp_valid_q;
  assign l1i_line_data_o  = {NUM_HARTS{resp_rdata_q}};
  assign l1d_rline_data_o = {NUM_HARTS{resp_rdata_q}};
  assign ptw_data_o       = resp_rdata_q[ptw_dw_q*64 +: `XLEN];

  // --------------------------------------------------------------------------
  // 2. Two-Stage Arbitration & Atomic Lock Serialization
  // --------------------------------------------------------------------------
  reg [1:0]           rr_hart_q;
  reg                 lock_valid_q;
  reg [1:0]           lock_hart_q;
  reg [NUM_HARTS-1:0] lock_mask_q;
  reg                 lock_snoop_wait_q;
  reg [NUM_HARTS-1:0] amo_lock_grant_q;

  reg [NUM_HARTS-1:0] l1i_grant_q;
  reg [NUM_HARTS-1:0] l1d_grant_q;
  reg [NUM_HARTS-1:0] cbo_grant_q;
  reg                 ptw_grant_q;
  reg                 grant_active_q;
  reg [1:0]           grant_l1d_hart_q;

  reg                       l2_req_valid_q;
  reg                       l2_req_write_q;
  reg [1:0]                 l2_req_cbo_op_q;
  reg [3:0]                 l2_req_source_q;
  reg [PADDR_WIDTH-1:2]     l2_req_paddr_w_q;
  reg [71:0]                l2_req_wdata72_q;

  wire [NUM_HARTS-1:0] l1d_req_masked = l1d_req_valid_i & lock_mask_q;
  wire [NUM_HARTS-1:0] cbo_req_masked = cbo_req_valid_i & lock_mask_q;
  wire any_l1d_req = |l1d_req_masked;
  wire any_cbo_req = |cbo_req_masked;
  wire any_l1i_req = |l1i_req_valid_i;

  // Turns between L1D and the requesters below it (CBO, L1I).  An L1D request
  // that went before a waiting CBO or L1I request gives the next turn to it, so
  // that a hart storing without a pause cannot keep instruction refills and
  // cache-block operations out.  L1D keeps its turn when no other request can
  // go (a CBO hidden by the lock of another hart does not count)
  reg  low_turn_q;
  wire l1d_turn    = any_l1d_req && !(low_turn_q && (any_cbo_req || any_l1i_req));

  // Parameterized round-robin selection for Lock, L1D, CBO, and L1I
  reg [1:0] sel_lock_hart, sel_l1d_hart, sel_cbo_hart, sel_l1i_hart;
  reg       found_lock, found_l1d, found_cbo, found_l1i;
  reg       sel_l1d_write;
  reg [1:0] sel_cbo_op;
  reg       lock_owner_req;
  integer ai, idx;
  always @(*) begin
    sel_lock_hart  = 2'd0;
    sel_l1d_hart   = 2'd0;
    sel_cbo_hart   = 2'd0;
    sel_l1i_hart   = 2'd0;
    found_lock     = 1'b0;
    found_l1d      = 1'b0;
    found_cbo      = 1'b0;
    found_l1i      = 1'b0;
    sel_l1d_write  = 1'b0;
    sel_cbo_op     = `CBO_NONE;
    lock_owner_req = 1'b0;
    for (ai = 0; ai < NUM_HARTS; ai = ai + 1) begin
      if (lock_hart_q == ai[1:0]) lock_owner_req = amo_lock_req_i[ai];
      idx = {30'd0, rr_hart_q} + ai;
      if (idx >= NUM_HARTS) idx = idx - NUM_HARTS;
      if (!found_lock && amo_lock_req_i[idx]) begin
        found_lock    = 1'b1;
        sel_lock_hart = idx[1:0];
      end
      if (!found_l1d && l1d_req_masked[idx]) begin
        found_l1d     = 1'b1;
        sel_l1d_hart  = idx[1:0];
        sel_l1d_write = l1d_req_write_i[idx];
      end
      if (!found_cbo && cbo_req_masked[idx]) begin
        found_cbo    = 1'b1;
        sel_cbo_hart = idx[1:0];
        sel_cbo_op   = cbo_req_op_i[idx*2 +: 2];
      end
      if (!found_l1i && l1i_req_valid_i[idx]) begin
        found_l1i    = 1'b1;
        sel_l1i_hart = idx[1:0];
      end
    end
  end

  wire can_grant = !l2_req_valid_q && !grant_active_q;
  wire any_req   = ptw_req_valid_i || any_l1d_req || any_cbo_req || any_l1i_req;
  wire issue_req = can_grant && any_req;

  wire [3:0] next_win_src = ptw_req_valid_i ? SRC_PTW :
                            l1d_turn        ? (SRC_L1D_BASE + {2'b00, sel_l1d_hart}) :
                            any_cbo_req     ? (SRC_CBO_BASE + {2'b00, sel_cbo_hart}) :
                                              {2'b00, sel_l1i_hart};

  wire       next_req_write = !ptw_req_valid_i && l1d_turn && sel_l1d_write;
  wire [1:0] next_cbo_op    = (!ptw_req_valid_i && !l1d_turn && any_cbo_req) ? sel_cbo_op : `CBO_NONE;

  wire [1:0] rr_inc       = (rr_hart_q + 2'd1 >= NUM_HARTS[1:0]) ? 2'd0 : (rr_hart_q + 2'd1);
  wire [1:0] lock_rr_next = (lock_hart_q + 2'd1 >= NUM_HARTS[1:0]) ? 2'd0 : (lock_hart_q + 2'd1);

  // Stage B payload mux driven by registered l2_req_source_q / grant_l1d_hart_q
  reg [PADDR_WIDTH-1:2] mux_paddr_w;
  reg [71:0]            mux_wdata72;
  integer mi;
  always @(*) begin
    mux_paddr_w = ptw_paddr_w_i;
    if (l2_req_source_q == SRC_PTW) begin
      mux_paddr_w = ptw_paddr_w_i;
    end else begin
      for (mi = 0; mi < NUM_HARTS; mi = mi + 1) begin
        if (l2_req_source_q == mi[3:0])
          mux_paddr_w = l1i_line_paddr_w_i[mi*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)];
        if (l2_req_source_q == (SRC_L1D_BASE + mi[3:0]))
          mux_paddr_w = l1d_line_paddr_w_i[mi*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)];
        if (l2_req_source_q == (SRC_CBO_BASE + mi[3:0]))
          mux_paddr_w = cbo_paddr_w_i[mi*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)];
      end
    end

    mux_wdata72 = l1d_wline_data_i[0 +: 72];
    for (mi = 0; mi < NUM_HARTS; mi = mi + 1) begin
      if (grant_l1d_hart_q == mi[1:0])
        mux_wdata72 = l1d_wline_data_i[mi*CACHE_LINE_BITS +: 72];
    end
  end

  integer gh;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rr_hart_q         <= 2'd0;
      lock_valid_q      <= 1'b0;
      lock_hart_q       <= 2'd0;
      lock_mask_q       <= {NUM_HARTS{1'b1}};
      lock_snoop_wait_q <= 1'b0;
      amo_lock_grant_q  <= {NUM_HARTS{1'b0}};
      l1i_grant_q       <= {NUM_HARTS{1'b0}};
      l1d_grant_q       <= {NUM_HARTS{1'b0}};
      cbo_grant_q       <= {NUM_HARTS{1'b0}};
      ptw_grant_q       <= 1'b0;
      low_turn_q        <= 1'b0;
      ptw_dw_q          <= 3'd0;
      grant_active_q    <= 1'b0;
      grant_l1d_hart_q  <= 2'd0;
      l2_req_valid_q    <= 1'b0;
      l2_req_write_q    <= 1'b0;
      l2_req_cbo_op_q   <= `CBO_NONE;
      l2_req_source_q   <= 4'd0;
      l2_req_paddr_w_q  <= {(PADDR_WIDTH-2){1'b0}};
      l2_req_wdata72_q  <= 72'd0;
    end else begin
      l1i_grant_q    <= {NUM_HARTS{1'b0}};
      l1d_grant_q    <= {NUM_HARTS{1'b0}};
      cbo_grant_q    <= {NUM_HARTS{1'b0}};
      ptw_grant_q    <= 1'b0;
      grant_active_q <= issue_req;

      if (issue_req) begin
        if (!ptw_req_valid_i) low_turn_q <= l1d_turn && (any_cbo_req || any_l1i_req);
        l2_req_write_q   <= next_req_write;
        l2_req_cbo_op_q  <= next_cbo_op;
        l2_req_source_q  <= next_win_src;
        grant_l1d_hart_q <= sel_l1d_hart;
        if (ptw_req_valid_i) begin
          ptw_grant_q <= 1'b1;
          ptw_dw_q    <= ptw_paddr_w_i[5:3];
        end else if (l1d_turn) begin
          for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin
            if (sel_l1d_hart == gh[1:0]) l1d_grant_q[gh] <= 1'b1;
          end
        end else if (any_cbo_req) begin
          for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin
            if (sel_cbo_hart == gh[1:0]) cbo_grant_q[gh] <= 1'b1;
          end
        end else begin
          for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin
            if (sel_l1i_hart == gh[1:0]) l1i_grant_q[gh] <= 1'b1;
          end
        end
      end

      if (grant_active_q) begin
        l2_req_valid_q   <= 1'b1;
        l2_req_paddr_w_q <= mux_paddr_w;
        l2_req_wdata72_q <= mux_wdata72;
      end else if (l2_req_valid_q && l2_req_ready_i) begin
        l2_req_valid_q   <= 1'b0;
      end

      if (!lock_valid_q) begin
        amo_lock_grant_q <= {NUM_HARTS{1'b0}};
        if (|amo_lock_req_i) begin
          lock_valid_q      <= 1'b1;
          lock_hart_q       <= sel_lock_hart;
          for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin
            lock_mask_q[gh] <= (sel_lock_hart == gh[1:0]);
          end
          lock_snoop_wait_q <= 1'b1;
        end else if (issue_req && !ptw_req_valid_i && (l1d_turn || !any_l1d_req)) begin
          // A turn that L1D gives away does not step the hart: with two harts it
          // would tie each kind of request to the same hart
          rr_hart_q <= rr_inc;
        end
      end else begin
        lock_snoop_wait_q <= grant_active_q && l2_req_write_q;
        for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin
          amo_lock_grant_q[gh] <= (lock_hart_q == gh[1:0]) &&
                                  !lock_snoop_wait_q && !snoop_busy_i && !grant_active_q;
        end
        if (!lock_owner_req && !lock_snoop_wait_q && !snoop_busy_i && !grant_active_q) begin
          lock_valid_q     <= 1'b0;
          lock_mask_q      <= {NUM_HARTS{1'b1}};
          amo_lock_grant_q <= {NUM_HARTS{1'b0}};
          rr_hart_q        <= lock_rr_next;
        end
      end
    end
  end

  assign l1i_req_ready_o  = l1i_grant_q;
  assign l1d_req_ready_o  = l1d_grant_q;
  assign cbo_req_ready_o  = cbo_grant_q;
  assign ptw_req_ready_o  = ptw_grant_q;
  assign amo_lock_grant_o = amo_lock_grant_q;

  assign l2_req_valid_o   = l2_req_valid_q;
  assign l2_req_write_o   = (grant_active_q || l2_req_valid_q) && l2_req_write_q;
  assign l2_req_cbo_op_o  = l2_req_cbo_op_q;
  assign l2_req_source_o  = l2_req_source_q;
  assign l2_req_paddr_w_o = l2_req_paddr_w_q;
  assign l2_req_wdata_o   = {{(CACHE_LINE_BITS-72){1'b0}}, l2_req_wdata72_q};

  wire _unused_arb = &{1'b0, l1d_wline_data_i, 1'b0};

endmodule

`default_nettype wire
