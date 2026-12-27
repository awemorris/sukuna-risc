// ============================================================================
// MMU Subsystem Top-Level (Verilog 2005)
// Parameterized for NUM_HARTS >= 1 (1, 2, 3, ...)
// Contains per-thread micro L1-ITLBs, L1-DTLBs, Shared L2-TLB, and Hardware PTW
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_mmu #(
  parameter NUM_HARTS   = `NUM_HARTS,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter XLEN        = `XLEN
)(
  input  wire                                 clk_i,
  input  wire                                 rst_ni,

  // L1-ITLB Lookup interfaces (word-aligned: bits [1:0] omitted)
  input  wire [NUM_HARTS-1:0]                 itlb_lookup_valid_i,
  input  wire [NUM_HARTS-1:0]                 itlb_lookup_valid_nostall_i,
  input  wire [NUM_HARTS*(VADDR_WIDTH-2)-1:0] itlb_vaddr_w_i,
  output wire [NUM_HARTS-1:0]                 itlb_hit_o,
  output wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] itlb_paddr_w_o,
  output wire [NUM_HARTS-1:0]                 itlb_page_fault_o,
  output wire [NUM_HARTS-1:0]                 itlb_acc_fault_o,

  // L1-DTLB Lookup interfaces (word-aligned: bits [1:0] omitted)
  input  wire [NUM_HARTS-1:0]                 dtlb_lookup_valid_i,
  input  wire [NUM_HARTS-1:0]                 dtlb_is_store_i,
  input  wire [NUM_HARTS*(VADDR_WIDTH-2)-1:0] dtlb_vaddr_w_i,
  output wire [NUM_HARTS-1:0]                 dtlb_hit_o,
  output wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] dtlb_paddr_w_o,
  output wire [NUM_HARTS-1:0]                 dtlb_is_uncached_o,
  output wire [NUM_HARTS-1:0]                 dtlb_cached_ok_o,
  output wire [NUM_HARTS-1:0]                 dtlb_page_fault_o,
  output wire [NUM_HARTS-1:0]                 dtlb_acc_fault_o,

  // Flattened CSR satp & privilege/status registers for all Harts
  input  wire [NUM_HARTS*XLEN-1:0]            satp_i,
  input  wire [NUM_HARTS*20-1:0]              satp_itlb_ma_i,
  input  wire [NUM_HARTS*20-1:0]              satp_dtlb_ma_i,
  input  wire [NUM_HARTS*2-1:0]               itlb_priv_i,
  input  wire [NUM_HARTS*2-1:0]               dtlb_priv_i,
  input  wire [NUM_HARTS-1:0]                 mstatus_sum_i,
  input  wire [NUM_HARTS-1:0]                 mstatus_mxr_i,

  // SFENCE.VMA flush per Hart
  input  wire [NUM_HARTS-1:0]                 sfence_flush_i,

  // Memory interface to L2 Arbiter for Page Table Walker PTE reads (word-aligned)
  output wire                                 ptw_mem_req_valid_o,
  output wire [PADDR_WIDTH-1:2]               ptw_mem_req_paddr_w_o,
  input  wire                                 ptw_mem_req_ready_i,
  input  wire                                 ptw_mem_resp_valid_i,
  input  wire [XLEN-1:0]                      ptw_mem_resp_data_i,
  input  wire                                 ptw_mem_resp_err_i
);

  localparam integer NUM_CLIENTS = NUM_HARTS * 2; // 0..NUM_HARTS-1: ITLB, NUM_HARTS..2*NUM_HARTS-1: DTLB

  wire [3:0]  itlb_satp_mode [0:NUM_HARTS-1];
  wire [15:0] itlb_satp_asid [0:NUM_HARTS-1];
  wire [3:0]  dtlb_satp_mode [0:NUM_HARTS-1];
  wire [15:0] dtlb_satp_asid [0:NUM_HARTS-1];

  genvar h;
  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_satp_unpack
      assign itlb_satp_mode[h] = satp_itlb_ma_i[h*20 + 16 +: 4];
      assign itlb_satp_asid[h] = satp_itlb_ma_i[h*20 +: 16];
      assign dtlb_satp_mode[h] = satp_dtlb_ma_i[h*20 + 16 +: 4];
      assign dtlb_satp_asid[h] = satp_dtlb_ma_i[h*20 +: 16];
    end
  endgenerate

  wire [NUM_CLIENTS-1:0]                    refill_req;
  wire [NUM_CLIENTS*2-1:0]                  refill_req_id_flat;
  wire [NUM_CLIENTS*(VADDR_WIDTH-2)-1:0]    refill_vaddr_flat;
  reg  [NUM_CLIENTS-1:0]                    refill_resp_valid;
  reg  [NUM_CLIENTS*2-1:0]                  refill_resp_id_flat;
  reg  [NUM_CLIENTS*4-1:0]                  refill_resp_satp_mode_flat;
  reg  [NUM_CLIENTS*16-1:0]                 refill_resp_asid_flat;
  reg  [NUM_CLIENTS*(PADDR_WIDTH-2)-1:0]    refill_paddr_flat;
  reg  [NUM_CLIENTS*7-1:0]                  refill_perm_flat;
  reg  [NUM_CLIENTS-1:0]                    refill_fault;
  reg  [NUM_CLIENTS-1:0]                    refill_acc_fault;

  // Register sfence_flush_i (SFENCE.VMA flushes IF1 on T+1; TLB clears on T+1 before refetch on T+2!)
  reg  [NUM_HARTS-1:0]                      sfence_flush_q;
  (* max_fanout = 32 *) reg                 l2_sfence_flush_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sfence_flush_q    <= {NUM_HARTS{1'b0}};
      l2_sfence_flush_q <= 1'b0;
    end else begin
      sfence_flush_q    <= sfence_flush_i;
      l2_sfence_flush_q <= |sfence_flush_i;
    end
  end

  wire [NUM_HARTS-1:0]                      itlb_cached_ok_unused;

  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_tlb_instances
      sukuna_l1_tlb #(
        .NUM_ENTRIES(`L1_TLB_ENTRIES),
        .VADDR_WIDTH(VADDR_WIDTH),
        .PADDR_WIDTH(PADDR_WIDTH),
        .IS_ITLB    (1)
      ) u_itlb (
        .clk_i              (clk_i),
        .rst_ni             (rst_ni),
        .satp_mode_i        (itlb_satp_mode[h]),
        .satp_asid_i        (itlb_satp_asid[h]),
        .priv_mode_i        (itlb_priv_i[h*2 +: 2]),
        .mstatus_sum_i      (1'b0),
        .mstatus_mxr_i      (1'b0),
        .lookup_valid_i     (itlb_lookup_valid_i[h]),
        .lookup_valid_nostall_i(itlb_lookup_valid_nostall_i[h]),
        .is_store_i         (1'b0),
        .vaddr_w_i          (itlb_vaddr_w_i[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .hit_o              (itlb_hit_o[h]),
        .paddr_w_o          (itlb_paddr_w_o[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .is_uncached_o      (),
        .cached_ok_o        (itlb_cached_ok_unused[h]),
        .page_fault_o       (itlb_page_fault_o[h]),
        .acc_fault_o        (itlb_acc_fault_o[h]),
        .refill_req_o       (refill_req[h]),
        .refill_req_id_o    (refill_req_id_flat[h*2 +: 2]),
        .refill_vaddr_w_o   (refill_vaddr_flat[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .refill_resp_valid_i(refill_resp_valid[h]),
        .refill_resp_id_i   (refill_resp_id_flat[h*2 +: 2]),
        .refill_resp_satp_mode_i(refill_resp_satp_mode_flat[h*4 +: 4]),
        .refill_resp_asid_i (refill_resp_asid_flat[h*16 +: 16]),
        .refill_paddr_w_i   (refill_paddr_flat[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .refill_perm_i      (refill_perm_flat[h*7 +: 7]),
        .refill_fault_i     (refill_fault[h]),
        .refill_acc_fault_i (refill_acc_fault[h]),
        .flush_i            (sfence_flush_q[h])
      );

      sukuna_l1_tlb #(
        .NUM_ENTRIES(`L1_TLB_ENTRIES),
        .VADDR_WIDTH(VADDR_WIDTH),
        .PADDR_WIDTH(PADDR_WIDTH),
        .IS_ITLB    (0)
      ) u_dtlb (
        .clk_i              (clk_i),
        .rst_ni             (rst_ni),
        .satp_mode_i        (dtlb_satp_mode[h]),
        .satp_asid_i        (dtlb_satp_asid[h]),
        .priv_mode_i        (dtlb_priv_i[h*2 +: 2]),
        .mstatus_sum_i      (mstatus_sum_i[h]),
        .mstatus_mxr_i      (mstatus_mxr_i[h]),
        .lookup_valid_i     (dtlb_lookup_valid_i[h]),
        .lookup_valid_nostall_i(dtlb_lookup_valid_i[h]),
        .is_store_i         (dtlb_is_store_i[h]),
        .vaddr_w_i          (dtlb_vaddr_w_i[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .hit_o              (dtlb_hit_o[h]),
        .paddr_w_o          (dtlb_paddr_w_o[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .is_uncached_o      (dtlb_is_uncached_o[h]),
        .cached_ok_o        (dtlb_cached_ok_o[h]),
        .page_fault_o       (dtlb_page_fault_o[h]),
        .acc_fault_o        (dtlb_acc_fault_o[h]),
        .refill_req_o       (refill_req[NUM_HARTS + h]),
        .refill_req_id_o    (refill_req_id_flat[(NUM_HARTS + h)*2 +: 2]),
        .refill_vaddr_w_o   (refill_vaddr_flat[(NUM_HARTS + h)*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .refill_resp_valid_i(refill_resp_valid[NUM_HARTS + h]),
        .refill_resp_id_i   (refill_resp_id_flat[(NUM_HARTS + h)*2 +: 2]),
        .refill_resp_satp_mode_i(refill_resp_satp_mode_flat[(NUM_HARTS + h)*4 +: 4]),
        .refill_resp_asid_i (refill_resp_asid_flat[(NUM_HARTS + h)*16 +: 16]),
        .refill_paddr_w_i   (refill_paddr_flat[(NUM_HARTS + h)*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .refill_perm_i      (refill_perm_flat[(NUM_HARTS + h)*7 +: 7]),
        .refill_fault_i     (refill_fault[NUM_HARTS + h]),
        .refill_acc_fault_i (refill_acc_fault[NUM_HARTS + h]),
        .flush_i            (sfence_flush_q[h])
      );
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Round-Robin Arbiter for 2*NUM_HARTS L1-TLBs requesting Shared L2-TLB
  // --------------------------------------------------------------------------
  reg [2:0]              arb_winner_q;
  reg [1:0]              arb_req_id_q;
  reg [2:0]              arb_rr_q;
  reg                    arb_busy_q;
  reg                    arb_drop_resp_q;

  wire                   l2_tlb_req_ready;
  reg                    l2_tlb_req_valid_q;
  reg [1:0]              l2_tlb_req_hart_id_q;
  reg [XLEN-1:0]         l2_tlb_req_satp_q;
  reg [VADDR_WIDTH-1:0]  l2_tlb_req_vaddr_q;

  wire [2:0] next_grant;
  wire       next_grant_found;
  generate
    if (NUM_CLIENTS == 4) begin : gen_mmu_arb4
      wire [1:0] c0 = arb_rr_q[1:0];
      wire [1:0] c1 = arb_rr_q[1:0] + 2'd1;
      wire [1:0] c2 = arb_rr_q[1:0] + 2'd2;
      wire [1:0] c3 = arb_rr_q[1:0] + 2'd3;
      assign next_grant_found = |refill_req;
      assign next_grant = refill_req[c0] ? {1'b0, c0} :
                          refill_req[c1] ? {1'b0, c1} :
                          refill_req[c2] ? {1'b0, c2} : {1'b0, c3};
    end else if (NUM_CLIENTS == 2) begin : gen_mmu_arb2
      wire p1 = arb_rr_q[0] ? refill_req[1] : (!refill_req[0] && refill_req[1]);
      assign next_grant_found = refill_req[0] || refill_req[1];
      assign next_grant       = {2'b00, p1};
    end else begin : gen_mmu_arbn
      reg [2:0] ng_r;
      reg       nf_r;
      integer c, cc;
      always @(*) begin
        ng_r = arb_winner_q;
        nf_r = 1'b0;
        for (c = 0; c < NUM_CLIENTS; c = c + 1) begin
          cc = {29'd0, arb_rr_q} + c;
          if (cc >= NUM_CLIENTS) cc = cc - NUM_CLIENTS;
          if (!nf_r && refill_req[cc]) begin
            ng_r = cc[2:0];
            nf_r = 1'b1;
          end
        end
      end
      assign next_grant       = ng_r;
      assign next_grant_found = nf_r;
    end
  endgenerate

  wire [2:0] next_rr_ptr     = (next_grant + 3'd1 >= NUM_CLIENTS[2:0]) ? 3'd0 : (next_grant + 3'd1);
  wire [1:0] next_grant_hart = (next_grant >= NUM_HARTS[2:0]) ?
                               (next_grant[1:0] - NUM_HARTS[1:0]) : next_grant[1:0];
  wire [1:0] winner_hart     = (arb_winner_q >= NUM_HARTS[2:0]) ?
                               (arb_winner_q[1:0] - NUM_HARTS[1:0]) : arb_winner_q[1:0];
  reg        winner_flushed;
  reg        next_grant_flushed;
  integer fh;
  always @(*) begin
    winner_flushed     = 1'b0;
    next_grant_flushed = 1'b0;
    for (fh = 0; fh < NUM_HARTS; fh = fh + 1) begin
      if (winner_hart == fh[1:0])     winner_flushed     = sfence_flush_q[fh];
      if (next_grant_hart == fh[1:0]) next_grant_flushed = sfence_flush_q[fh];
    end
  end

  reg [XLEN-1:0] next_grant_satp;
  integer ah;
  always @(*) begin
    next_grant_satp = satp_i[0 +: XLEN];
    for (ah = 0; ah < NUM_HARTS; ah = ah + 1) begin
      if (next_grant_hart == ah[1:0]) next_grant_satp = satp_i[ah*XLEN +: XLEN];
    end
  end

  // --------------------------------------------------------------------------
  // Shared L2-TLB
  // --------------------------------------------------------------------------
  wire                   l2_resp_valid;
  wire [1:0]             l2_resp_hart_id;
  wire [3:0]             l2_resp_satp_mode;
  wire [15:0]            l2_resp_asid;
  wire [PADDR_WIDTH-1:0] l2_resp_paddr;
  wire [6:0]             l2_resp_perm;
  wire                   l2_resp_fault;
  wire                   l2_resp_acc_fault;

  wire                   l2_ptw_req_valid;
  wire [1:0]             l2_ptw_req_hart_id;
  wire [XLEN-1:0]        l2_ptw_req_satp;
  wire [VADDR_WIDTH-1:0] l2_ptw_req_vaddr;
  wire                   ptw_req_ready;

  wire                   ptw_resp_valid;
  wire [1:0]             ptw_resp_hart_id;
  wire [PADDR_WIDTH-1:0] ptw_resp_paddr;
  wire [6:0]             ptw_resp_perm;
  wire                   ptw_resp_fault;
  wire                   ptw_resp_acc_fault;

  sukuna_l2_tlb #(
    .NUM_ENTRIES(`L2_TLB_ENTRIES),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH),
    .XLEN       (XLEN)
  ) u_l2_tlb (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .req_valid_i        (l2_tlb_req_valid_q),
    .req_hart_id_i      (l2_tlb_req_hart_id_q),
    .req_satp_i         (l2_tlb_req_satp_q),
    .req_vaddr_i        (l2_tlb_req_vaddr_q),
    .req_ready_o        (l2_tlb_req_ready),
    .resp_valid_o       (l2_resp_valid),
    .resp_hart_id_o     (l2_resp_hart_id),
    .resp_satp_mode_o   (l2_resp_satp_mode),
    .resp_asid_o        (l2_resp_asid),
    .resp_paddr_o       (l2_resp_paddr),
    .resp_perm_o        (l2_resp_perm),
    .resp_fault_o       (l2_resp_fault),
    .resp_acc_fault_o   (l2_resp_acc_fault),
    .ptw_req_valid_o    (l2_ptw_req_valid),
    .ptw_req_hart_id_o  (l2_ptw_req_hart_id),
    .ptw_req_satp_o     (l2_ptw_req_satp),
    .ptw_req_vaddr_o    (l2_ptw_req_vaddr),
    .ptw_req_ready_i    (ptw_req_ready),
    .ptw_resp_valid_i   (ptw_resp_valid),
    .ptw_resp_hart_id_i (ptw_resp_hart_id),
    .ptw_resp_paddr_i   (ptw_resp_paddr),
    .ptw_resp_perm_i    (ptw_resp_perm),
    .ptw_resp_fault_i   (ptw_resp_fault),
    .ptw_resp_acc_fault_i(ptw_resp_acc_fault),
    .flush_i            (l2_sfence_flush_q)
  );

  // --------------------------------------------------------------------------
  // Hardware Page Table Walker (PTW)
  // --------------------------------------------------------------------------
  sukuna_ptw #(
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH),
    .XLEN       (XLEN)
  ) u_ptw (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .req_valid_i      (l2_ptw_req_valid),
    .req_hart_id_i    (l2_ptw_req_hart_id),
    .req_satp_i       (l2_ptw_req_satp),
    .req_vaddr_i      (l2_ptw_req_vaddr),
    .req_ready_o      (ptw_req_ready),
    .resp_valid_o     (ptw_resp_valid),
    .resp_hart_id_o   (ptw_resp_hart_id),
    .resp_paddr_o     (ptw_resp_paddr),
    .resp_perm_o      (ptw_resp_perm),
    .resp_fault_o     (ptw_resp_fault),
    .resp_acc_fault_o (ptw_resp_acc_fault),
    .mem_req_valid_o  (ptw_mem_req_valid_o),
    .mem_req_paddr_w_o(ptw_mem_req_paddr_w_o),
    .mem_req_ready_i  (ptw_mem_req_ready_i),
    .mem_resp_valid_i (ptw_mem_resp_valid_i),
    .mem_resp_data_i  (ptw_mem_resp_data_i),
    .mem_resp_err_i   (ptw_mem_resp_err_i)
  );

  // --------------------------------------------------------------------------
  // Arbiter Tracking and Response Demultiplexing
  // --------------------------------------------------------------------------
  integer ri;
  always @(*) begin
    refill_resp_valid          = {NUM_CLIENTS{1'b0}};
    refill_resp_id_flat        = {NUM_CLIENTS*2{1'b0}};
    refill_resp_satp_mode_flat = {NUM_CLIENTS*4{1'b0}};
    refill_resp_asid_flat      = {NUM_CLIENTS*16{1'b0}};
    refill_paddr_flat          = {NUM_CLIENTS*(PADDR_WIDTH-2){1'b0}};
    refill_perm_flat           = {NUM_CLIENTS*7{1'b0}};
    refill_fault               = {NUM_CLIENTS{1'b0}};
    refill_acc_fault           = {NUM_CLIENTS{1'b0}};

    if (l2_resp_valid && !arb_drop_resp_q && !winner_flushed) begin
      for (ri = 0; ri < NUM_CLIENTS; ri = ri + 1) begin
        if (arb_winner_q == ri[2:0]) begin
          refill_resp_valid[ri]                                    = 1'b1;
          refill_resp_id_flat[ri*2 +: 2]                           = arb_req_id_q;
          refill_resp_satp_mode_flat[ri*4 +: 4]                    = l2_resp_satp_mode;
          refill_resp_asid_flat[ri*16 +: 16]                       = l2_resp_asid;
          refill_paddr_flat[ri*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)] = l2_resp_paddr[PADDR_WIDTH-1:2];
          refill_perm_flat[ri*7 +: 7]                              = l2_resp_perm;
          refill_fault[ri]                                         = l2_resp_fault;
          refill_acc_fault[ri]                                     = l2_resp_acc_fault;
        end
      end
    end
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      arb_winner_q         <= 3'd0;
      arb_req_id_q         <= 2'd0;
      arb_rr_q             <= 3'd0;
      arb_busy_q           <= 1'b0;
      arb_drop_resp_q      <= 1'b0;
      l2_tlb_req_valid_q   <= 1'b0;
      l2_tlb_req_hart_id_q <= 2'd0;
      l2_tlb_req_satp_q    <= {XLEN{1'b0}};
      l2_tlb_req_vaddr_q   <= {VADDR_WIDTH{1'b0}};
    end else begin
      if (arb_busy_q && winner_flushed && !l2_resp_valid) begin
        arb_drop_resp_q <= 1'b1;
      end

      if (!arb_busy_q && next_grant_found && !next_grant_flushed) begin
        arb_winner_q         <= next_grant;
        arb_req_id_q         <= refill_req_id_flat[next_grant*2 +: 2];
        arb_rr_q             <= next_rr_ptr;
        arb_busy_q           <= 1'b1;
        arb_drop_resp_q      <= 1'b0;
        l2_tlb_req_valid_q   <= 1'b1;
        l2_tlb_req_hart_id_q <= next_grant_hart;
        l2_tlb_req_satp_q    <= next_grant_satp;
        l2_tlb_req_vaddr_q   <= {refill_vaddr_flat[next_grant*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)], 2'b00};
      end else begin
        l2_tlb_req_valid_q   <= 1'b0;
        if (arb_busy_q && l2_resp_valid) begin
          arb_busy_q      <= 1'b0;
          arb_drop_resp_q <= 1'b0;
        end
      end
    end
  end

  wire _unused_mmu = &{1'b0, l2_tlb_req_ready, l2_resp_hart_id, itlb_cached_ok_unused, 1'b0};

endmodule
