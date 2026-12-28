// ============================================================================
// Sukuna Core Top-Level (Verilog 2005)
// UltraScale+ Optimized Multi-Core, Shared FPU (NUM_HARTS: 1, 2, 3, ...; one hart per core):
//   - NUM_HARTS x 5-Stage Core Pipelines (IF1 -> IF2 -> ID -> EX -> WB)
//   - 1x Shared pipelined IEEE-754 FP64/FP32 unit (sukuna_fp_pipe), RR arbiter inside
//   - Parameterized MMU Subsystem (ITLB, DTLB, Shared L2-TLB, Shared PTW)
//   - Parameterized L1 Cache Subsystem (L1I, L1D, Coherence, L2 Arbiter)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_core #(
  parameter NUM_HARTS       = `NUM_HARTS,
  parameter XLEN            = `XLEN,
  parameter VADDR_WIDTH     = `VADDR_WIDTH,
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS,
  parameter FP_MUL_LAT      = `FP_MUL_LAT,
  parameter RESET_PC        = 64'h0000_0000_8000_0000
)(
  input  wire                                 clk_i,
  input  wire                                 rst_ni,
  input  wire [NUM_HARTS-1:0]                 hart_rst_ni,
  input  wire [NUM_HARTS-1:0]                 l1i_rst_ni,
  input  wire [NUM_HARTS-1:0]                 l1d_rst_ni,
  input  wire                                 mmu_rst_ni,
  input  wire                                 fpu_rst_ni,

  // Interrupts & Global Timer from Interrupt Subsystem
  input  wire [NUM_HARTS-1:0]                 meip_i,
  input  wire [NUM_HARTS-1:0]                 seip_i,
  input  wire [NUM_HARTS-1:0]                 mtip_i,
  input  wire [NUM_HARTS-1:0]                 msip_i,
  input  wire [63:0]                          mtime_i,

  // Interface to Shared L2 Cache (Word-aligned: bits [1:0] omitted)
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
  input  wire                                 l2_resp_err_i,
  input  wire                                 l2_back_inv_valid_i,
  input  wire [PADDR_WIDTH-1:2]               l2_back_inv_paddr_w_i,
  input  wire [NUM_HARTS-1:0]                 l2_write_pending_i,  // writes of hart h in the L2

  // Dedicated Uncached / MMIO Port
  output wire [NUM_HARTS-1:0]                 uncached_req_valid_o,
  output wire [NUM_HARTS-1:0]                 uncached_req_write_o,
  output wire [NUM_HARTS*4-1:0]               uncached_req_op_o,
  output wire [NUM_HARTS*8-1:0]               uncached_req_byte_en_o,
  output wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] uncached_req_paddr_w_o,
  output wire [NUM_HARTS*XLEN-1:0]            uncached_req_wdata_o,
  input  wire [NUM_HARTS-1:0]                 uncached_req_ready_i,
  input  wire [NUM_HARTS-1:0]                 uncached_resp_valid_i,
  input  wire [NUM_HARTS*XLEN-1:0]            uncached_resp_rdata_i,
  input  wire [NUM_HARTS-1:0]                 uncached_resp_err_i
);

  // Satp, effective privilege/status, and flushes per Hart
  wire [NUM_HARTS*XLEN-1:0] satp_flat;
  wire [NUM_HARTS*20-1:0]   satp_itlb_ma_flat;
  wire [NUM_HARTS*20-1:0]   satp_dtlb_ma_flat;
  wire [NUM_HARTS*2-1:0]    itlb_priv_flat;
  wire [NUM_HARTS*2-1:0]    dtlb_priv_flat;
  wire [NUM_HARTS-1:0]      mstatus_sum;
  wire [NUM_HARTS-1:0]      mstatus_mxr;
  wire [NUM_HARTS-1:0]      sfence_flush;
  wire [NUM_HARTS-1:0]      fence_i_flush;

  // L1-ITLB lines (word-aligned)
  wire [NUM_HARTS-1:0]                 itlb_req_valid;
  wire [NUM_HARTS-1:0]                 itlb_req_valid_nostall;
  wire [NUM_HARTS*(VADDR_WIDTH-2)-1:0] itlb_vaddr_w;
  wire [NUM_HARTS-1:0]                 itlb_hit;
  wire [NUM_HARTS-1:0]                 itlb_fetch_ok;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] itlb_paddr_w;
  wire [NUM_HARTS-1:0]                 itlb_fault;
  wire [NUM_HARTS-1:0]                 itlb_acc_fault;

  // L1I lines (word-aligned)
  wire [NUM_HARTS-1:0]                 l1i_req_valid;
  wire [NUM_HARTS-1:0]                 l1i_adv_en;
  wire [NUM_HARTS*`L1I_WAYS-1:0]       l1i_ram_en;
  wire [NUM_HARTS*`L1I_WAYS-1:0]       l1i_tag_en;
  wire [NUM_HARTS-1:0]                 l1i_flush;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] l1i_paddr_w;
  wire [NUM_HARTS-1:0]                 l1i_resp_valid;
  wire [NUM_HARTS*64-1:0]              l1i_inst;
  wire [NUM_HARTS*7-1:0]               l1i_meta;
  wire [NUM_HARTS-1:0]                 l1i_err;
  wire [NUM_HARTS-1:0]                 l1i_miss;
  wire [NUM_HARTS-1:0]                 l1i_is_miss;

  // L1-DTLB lines (word-aligned)
  wire [NUM_HARTS-1:0]                 dtlb_lookup_valid;
  wire [NUM_HARTS-1:0]                 dtlb_is_store;
  wire [NUM_HARTS*(VADDR_WIDTH-2)-1:0] dtlb_vaddr_w;
  wire [NUM_HARTS-1:0]                 dtlb_hit;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] dtlb_paddr_w;
  wire [NUM_HARTS-1:0]                 dtlb_is_uncached;
  wire [NUM_HARTS-1:0]                 dtlb_cached_ok;
  wire [NUM_HARTS-1:0]                 dtlb_fault;
  wire [NUM_HARTS-1:0]                 dtlb_acc_fault;

  // L1D lines (word-aligned & byte-enables)
  wire [NUM_HARTS-1:0]                 l1d_req_valid;
  wire [NUM_HARTS-1:0]                 l1d_req_write;
  wire [NUM_HARTS*4-1:0]               l1d_req_op;
  wire [NUM_HARTS*8-1:0]               l1d_req_byte_en;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] l1d_paddr_w;
  wire [NUM_HARTS*XLEN-1:0]            l1d_wdata;
  wire [NUM_HARTS-1:0]                 l1d_cancel_req;
  wire [NUM_HARTS-1:0]                 l1d_req_ready;
  wire [NUM_HARTS-1:0]                 l1d_resp_valid;
  wire [NUM_HARTS*XLEN-1:0]            l1d_rdata;
  wire [NUM_HARTS-1:0]                 l1d_resp_err;
  wire [NUM_HARTS-1:0]                 l1d_done;
  wire [NUM_HARTS-1:0]                 l1d_err_next;
  wire [NUM_HARTS-1:0]                 l1d_sbuf_empty;
  wire [NUM_HARTS-1:0]                 snoop_inv_valid;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] snoop_inv_paddr_w;

  // Shared FPU Client Interfaces (request flip-flops in the harts)
  wire [NUM_HARTS-1:0]      fp_req_valid;
  wire [NUM_HARTS-1:0]      fp_req_ready;
  wire [NUM_HARTS-1:0]      fp_req_block;
  wire [NUM_HARTS*8-1:0]    fp_req_len;
  wire [NUM_HARTS*5-1:0]    fp_req_rd;
  wire [NUM_HARTS*7-1:0]    fp_req_funct7;
  wire [NUM_HARTS*3-1:0]    fp_req_funct3;
  wire [NUM_HARTS*5-1:0]    fp_req_rs2;
  wire [NUM_HARTS*XLEN-1:0] fp_req_fpr1;
  wire [NUM_HARTS*XLEN-1:0] fp_req_fpr2;
  wire [NUM_HARTS*XLEN-1:0] fp_req_fpr3;
  wire [NUM_HARTS*XLEN-1:0] fp_req_gpr1;
  wire [NUM_HARTS-1:0]      fp_resp_valid;
  wire [XLEN-1:0]           fp_resp_data;
  wire [4:0]                fp_resp_fflags;
  wire [4:0]                fp_resp_rd;
  wire                      fp_resp_wfpr;
  wire                      fp_resp_wgpr;

  // Zicbom Cache-Block Management Wires (per-Hart AGU <-> L1 Subsys L2 Arbiter)
  wire [NUM_HARTS-1:0]                 cbo_req_valid;
  wire [NUM_HARTS*2-1:0]               cbo_req_op;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] cbo_paddr_w;
  wire [NUM_HARTS-1:0]                 cbo_req_ready;
  wire [NUM_HARTS-1:0]                 cbo_resp_valid;

  // PTW to L1 Subsys L2 Arbiter
  wire                   ptw_mem_req_valid;
  wire [PADDR_WIDTH-1:2] ptw_mem_req_paddr_w;
  wire                   ptw_mem_req_ready;
  wire                   ptw_mem_resp_valid;
  wire [XLEN-1:0]        ptw_mem_resp_data;
  wire                   ptw_mem_resp_err;

  // Registered per-Hart store-pipeline drain status
  reg [NUM_HARTS-1:0] l1d_sbuf_all_empty_q;
  integer sh;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      l1d_sbuf_all_empty_q <= {NUM_HARTS{1'b1}};
    end else begin
      for (sh = 0; sh < NUM_HARTS; sh = sh + 1) begin
        l1d_sbuf_all_empty_q[sh] <= l1d_sbuf_empty[sh] && !l2_write_pending_i[sh];
      end
    end
  end

  // --------------------------------------------------------------------------
  // Shared pipelined IEEE-754 FP64/FP32 unit
  // --------------------------------------------------------------------------
  wire [2:0]             fp_resp_tag;
  wire [NUM_HARTS-1:0]   fp_next_valid;
  wire [4:0]             fp_next_rd;
  wire                   fp_next_wfpr;
  wire [NUM_HARTS*6-1:0] fp_fpr_slot;
  wire                   fp_div_busy;

  sukuna_fp_pipe #(
    .NUM_HARTS(NUM_HARTS),
    .XLEN     (XLEN),
    .TAG_W    (3),
    .MUL_LAT  (FP_MUL_LAT)
  ) u_shared_fp_pipe (
    .clk_i        (clk_i),
    .rst_ni       (fpu_rst_ni),
    .req_valid_i  (fp_req_valid),
    .req_ready_o  (fp_req_ready),
    .req_block_i  (fp_req_block),
    .req_len_i    (fp_req_len),
    .req_rd_i     (fp_req_rd),
    .req_tag_i    ({(NUM_HARTS*3){1'b0}}),
    .req_funct7_i (fp_req_funct7),
    .req_funct3_i (fp_req_funct3),
    .req_rs2_i    (fp_req_rs2),
    .req_fpr1_i   (fp_req_fpr1),
    .req_fpr2_i   (fp_req_fpr2),
    .req_fpr3_i   (fp_req_fpr3),
    .req_gpr1_i   (fp_req_gpr1),
    .resp_valid_o (fp_resp_valid),
    .resp_data_o  (fp_resp_data),
    .resp_fflags_o(fp_resp_fflags),
    .resp_rd_o    (fp_resp_rd),
    .resp_tag_o   (fp_resp_tag),
    .resp_wfpr_o  (fp_resp_wfpr),
    .resp_wgpr_o  (fp_resp_wgpr),
    .next_valid_o (fp_next_valid),
    .next_rd_o    (fp_next_rd),
    .next_wfpr_o  (fp_next_wfpr),
    .fpr_slot_o   (fp_fpr_slot),
    .div_busy_o   (fp_div_busy)
  );

  // Not used yet: the tag, the response of the next cycle, the slot table and
  // the division state
  wire _unused_fp = &{1'b0, fp_resp_tag, fp_next_valid, fp_next_rd,
                      fp_next_wfpr, fp_div_busy, 1'b0};

  // --------------------------------------------------------------------------
  // Instantiating NUM_HARTS Core Pipelines (one hart each)
  // --------------------------------------------------------------------------
  genvar h;
  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_threads
      sukuna_thread_pipe #(
        .HART_ID    (h),
        .XLEN       (XLEN),
        .VADDR_WIDTH(VADDR_WIDTH),
        .PADDR_WIDTH(PADDR_WIDTH),
        .RESET_PC   (RESET_PC)
      ) u_thread (
        .clk_i                 (clk_i),
        .rst_ni                (hart_rst_ni[h]),
        .meip_i                (meip_i[h]),
        .seip_i                (seip_i[h]),
        .mtip_i                (mtip_i[h]),
        .msip_i                (msip_i[h]),
        .mtime_i               (mtime_i),
        .satp_o                (satp_flat[h*XLEN +: XLEN]),
        .satp_itlb_ma_o        (satp_itlb_ma_flat[h*20 +: 20]),
        .satp_dtlb_ma_o        (satp_dtlb_ma_flat[h*20 +: 20]),
        .itlb_priv_o           (itlb_priv_flat[h*2 +: 2]),
        .dtlb_priv_o           (dtlb_priv_flat[h*2 +: 2]),
        .mstatus_sum_o         (mstatus_sum[h]),
        .mstatus_mxr_o         (mstatus_mxr[h]),
        .sfence_flush_o        (sfence_flush[h]),

        .itlb_req_valid_o      (itlb_req_valid[h]),
        .itlb_req_valid_nostall_o(itlb_req_valid_nostall[h]),
        .itlb_vaddr_w_o        (itlb_vaddr_w[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .itlb_hit_i            (itlb_hit[h]),
        .itlb_fetch_ok_i       (itlb_fetch_ok[h]),
        .itlb_paddr_w_i        (itlb_paddr_w[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .itlb_fault_i          (itlb_fault[h]),
        .itlb_acc_fault_i      (itlb_acc_fault[h]),

        .l1i_req_valid_o       (l1i_req_valid[h]),
        .l1i_adv_en_o          (l1i_adv_en[h]),
        .l1i_ram_en_o          (l1i_ram_en[h*`L1I_WAYS +: `L1I_WAYS]),
        .l1i_tag_en_o          (l1i_tag_en[h*`L1I_WAYS +: `L1I_WAYS]),
        .l1i_flush_o           (l1i_flush[h]),
        .l1i_paddr_w_o         (l1i_paddr_w[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .l1i_resp_valid_i      (l1i_resp_valid[h]),
        .l1i_inst_i            (l1i_inst[h*64 +: 64]),
        .l1i_meta_i            (l1i_meta[h*7 +: 7]),
        .l1i_err_i             (l1i_err[h]),
        .l1i_miss_i            (l1i_miss[h]),
        .l1i_is_miss_i         (l1i_is_miss[h]),
        .fence_i_flush_o       (fence_i_flush[h]),

        .dtlb_lookup_valid_o   (dtlb_lookup_valid[h]),
        .dtlb_is_store_o       (dtlb_is_store[h]),
        .dtlb_vaddr_w_o        (dtlb_vaddr_w[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .dtlb_hit_i            (dtlb_hit[h]),
        .dtlb_paddr_w_i        (dtlb_paddr_w[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .dtlb_is_uncached_i    (dtlb_is_uncached[h]),
        .dtlb_cached_ok_i      (dtlb_cached_ok[h]),
        .dtlb_fault_i          (dtlb_fault[h]),
        .dtlb_acc_fault_i      (dtlb_acc_fault[h]),

        .l1d_req_valid_o       (l1d_req_valid[h]),
        .l1d_req_write_o       (l1d_req_write[h]),
        .l1d_req_op_o          (l1d_req_op[h*4 +: 4]),
        .l1d_req_byte_en_o     (l1d_req_byte_en[h*8 +: 8]),
        .l1d_paddr_w_o         (l1d_paddr_w[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .l1d_wdata_o           (l1d_wdata[h*XLEN +: XLEN]),
        .l1d_cancel_req_o      (l1d_cancel_req[h]),
        .l1d_req_ready_i       (l1d_req_ready[h]),
        .l1d_resp_valid_i      (l1d_resp_valid[h]),
        .l1d_rdata_i           (l1d_rdata[h*XLEN +: XLEN]),
        .l1d_resp_err_i        (l1d_resp_err[h]),
        .l1d_done_i            (l1d_done[h]),
        .l1d_err_next_i        (l1d_err_next[h]),
        .l1d_sbuf_empty_i      (l1d_sbuf_all_empty_q[h]),
        .snoop_inv_valid_i     (snoop_inv_valid[h]),
        .snoop_inv_paddr_w_i   (snoop_inv_paddr_w[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),

        .uncached_req_valid_o  (uncached_req_valid_o[h]),
        .uncached_req_write_o  (uncached_req_write_o[h]),
        .uncached_req_op_o     (uncached_req_op_o[h*4 +: 4]),
        .uncached_req_byte_en_o(uncached_req_byte_en_o[h*8 +: 8]),
        .uncached_req_paddr_w_o(uncached_req_paddr_w_o[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .uncached_req_wdata_o  (uncached_req_wdata_o[h*XLEN +: XLEN]),
        .uncached_req_ready_i  (uncached_req_ready_i[h]),
        .uncached_resp_valid_i (uncached_resp_valid_i[h]),
        .uncached_resp_rdata_i (uncached_resp_rdata_i[h*XLEN +: XLEN]),
        .uncached_resp_err_i   (uncached_resp_err_i[h]),

        .cbo_req_valid_o       (cbo_req_valid[h]),
        .cbo_req_op_o          (cbo_req_op[h*2 +: 2]),
        .cbo_paddr_w_o         (cbo_paddr_w[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .cbo_req_ready_i       (cbo_req_ready[h]),
        .cbo_resp_valid_i      (cbo_resp_valid[h]),

        .fp_req_valid_o        (fp_req_valid[h]),
        .fp_req_block_o        (fp_req_block[h]),
        .fp_req_len_o          (fp_req_len[h*8 +: 8]),
        .fp_req_rd_o           (fp_req_rd[h*5 +: 5]),
        .fp_req_funct7_o       (fp_req_funct7[h*7 +: 7]),
        .fp_req_funct3_o       (fp_req_funct3[h*3 +: 3]),
        .fp_req_rs2_o          (fp_req_rs2[h*5 +: 5]),
        .fp_req_fpr1_o         (fp_req_fpr1[h*XLEN +: XLEN]),
        .fp_req_fpr2_o         (fp_req_fpr2[h*XLEN +: XLEN]),
        .fp_req_fpr3_o         (fp_req_fpr3[h*XLEN +: XLEN]),
        .fp_req_gpr1_o         (fp_req_gpr1[h*XLEN +: XLEN]),
        .fp_req_ready_i        (fp_req_ready[h]),
        .fp_resp_valid_i       (fp_resp_valid[h]),
        .fp_resp_data_i        (fp_resp_data),
        .fp_resp_wfpr_i        (fp_resp_wfpr),
        .fp_resp_wgpr_i        (fp_resp_wgpr),
        .fp_resp_fflags_i      (fp_resp_fflags),
        .fp_resp_rd_i          (fp_resp_rd),
        .fp_fpr_slot_i         (fp_fpr_slot[h*6 +: 6])
      );
    end
  endgenerate

  // --------------------------------------------------------------------------
  // MMU Subsystem
  // --------------------------------------------------------------------------
  sukuna_mmu #(
    .NUM_HARTS  (NUM_HARTS),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH),
    .XLEN       (XLEN)
  ) u_mmu (
    .clk_i                (clk_i),
    .rst_ni               (mmu_rst_ni),
    .itlb_lookup_valid_i  (itlb_req_valid),
    .itlb_lookup_valid_nostall_i(itlb_req_valid_nostall),
    .itlb_vaddr_w_i       (itlb_vaddr_w),
    .itlb_hit_o           (itlb_hit),
    .itlb_fetch_ok_o      (itlb_fetch_ok),
    .itlb_paddr_w_o       (itlb_paddr_w),
    .itlb_page_fault_o    (itlb_fault),
    .itlb_acc_fault_o     (itlb_acc_fault),
    .dtlb_lookup_valid_i  (dtlb_lookup_valid),
    .dtlb_is_store_i      (dtlb_is_store),
    .dtlb_vaddr_w_i       (dtlb_vaddr_w),
    .dtlb_hit_o           (dtlb_hit),
    .dtlb_paddr_w_o       (dtlb_paddr_w),
    .dtlb_is_uncached_o   (dtlb_is_uncached),
    .dtlb_cached_ok_o     (dtlb_cached_ok),
    .dtlb_page_fault_o    (dtlb_fault),
    .dtlb_acc_fault_o     (dtlb_acc_fault),
    .satp_i               (satp_flat),
    .satp_itlb_ma_i       (satp_itlb_ma_flat),
    .satp_dtlb_ma_i       (satp_dtlb_ma_flat),
    .itlb_priv_i          (itlb_priv_flat),
    .dtlb_priv_i          (dtlb_priv_flat),
    .mstatus_sum_i        (mstatus_sum),
    .mstatus_mxr_i        (mstatus_mxr),
    .sfence_flush_i       (sfence_flush),
    .ptw_mem_req_valid_o  (ptw_mem_req_valid),
    .ptw_mem_req_paddr_w_o(ptw_mem_req_paddr_w),
    .ptw_mem_req_ready_i  (ptw_mem_req_ready),
    .ptw_mem_resp_valid_i (ptw_mem_resp_valid),
    .ptw_mem_resp_data_i  (ptw_mem_resp_data),
    .ptw_mem_resp_err_i   (ptw_mem_resp_err)
  );

  // --------------------------------------------------------------------------
  // L1 Cache Subsystem
  // --------------------------------------------------------------------------
  sukuna_l1_subsys #(
    .NUM_HARTS      (NUM_HARTS),
    .XLEN           (XLEN),
    .PADDR_WIDTH    (PADDR_WIDTH),
    .CACHE_LINE_BITS(CACHE_LINE_BITS)
  ) u_l1_subsys (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .l1i_rst_ni           (l1i_rst_ni),
    .l1d_rst_ni           (l1d_rst_ni),
    .fetch_req_valid_i    (l1i_req_valid),
    .fetch_adv_en_i       (l1i_adv_en),
    .fetch_ram_en_i       (l1i_ram_en),
    .fetch_tag_en_i       (l1i_tag_en),
    .fetch_flush_i        (l1i_flush),
    .fetch_paddr_w_i      (l1i_paddr_w),
    .fetch_resp_valid_o   (l1i_resp_valid),
    .fetch_inst_o         (l1i_inst),
    .fetch_meta_o         (l1i_meta),
    .fetch_err_o          (l1i_err),
    .fetch_miss_o         (l1i_miss),
    .fetch_is_miss_o      (l1i_is_miss),
    .mem_req_valid_i      (l1d_req_valid),
    .mem_req_write_i      (l1d_req_write),
    .mem_req_op_i         (l1d_req_op),
    .mem_byte_en_i        (l1d_req_byte_en),
    .mem_paddr_w_i        (l1d_paddr_w),
    .mem_wdata_i          (l1d_wdata),
    .l1d_cancel_req_i     (l1d_cancel_req),
    .mem_req_ready_o      (l1d_req_ready),
    .mem_resp_valid_o     (l1d_resp_valid),
    .mem_rdata_o          (l1d_rdata),
    .mem_resp_err_o       (l1d_resp_err),
    .mem_done_o           (l1d_done),
    .mem_err_next_o       (l1d_err_next),
    .l1d_sbuf_empty_o     (l1d_sbuf_empty),
    .snoop_inv_valid_o    (snoop_inv_valid),
    .snoop_inv_paddr_w_o  (snoop_inv_paddr_w),
    .ptw_req_valid_i      (ptw_mem_req_valid),
    .ptw_paddr_w_i        (ptw_mem_req_paddr_w),
    .ptw_req_ready_o      (ptw_mem_req_ready),
    .ptw_resp_valid_o     (ptw_mem_resp_valid),
    .ptw_data_o           (ptw_mem_resp_data),
    .ptw_resp_err_o       (ptw_mem_resp_err),
    .cbo_req_valid_i      (cbo_req_valid),
    .cbo_req_op_i         (cbo_req_op),
    .cbo_paddr_w_i        (cbo_paddr_w),
    .cbo_req_ready_o      (cbo_req_ready),
    .cbo_resp_valid_o     (cbo_resp_valid),
    .l2_req_valid_o       (l2_req_valid_o),
    .l2_req_write_o       (l2_req_write_o),
    .l2_req_cbo_op_o      (l2_req_cbo_op_o),
    .l2_req_source_o      (l2_req_source_o),
    .l2_req_paddr_w_o     (l2_req_paddr_w_o),
    .l2_req_wdata_o       (l2_req_wdata_o),
    .l2_req_ready_i       (l2_req_ready_i),
    .l2_resp_valid_i      (l2_resp_valid_i),
    .l2_resp_source_i     (l2_resp_source_i),
    .l2_resp_rdata_i      (l2_resp_rdata_i),
    .l2_resp_err_i        (l2_resp_err_i),
    .l2_back_inv_valid_i  (l2_back_inv_valid_i),
    .l2_back_inv_paddr_w_i(l2_back_inv_paddr_w_i),
    .fence_i_flush_i      (fence_i_flush)
  );

`ifndef SYNTHESIS
`ifdef VERILATOR
  genvar eq_h;
  generate
    for (eq_h = 0; eq_h < NUM_HARTS; eq_h = eq_h + 1) begin : gen_eq_kill
      reg eq_kill_q;
      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          eq_kill_q <= 1'b0;
        end else begin
          eq_kill_q <= gen_threads[eq_h].u_thread.u_stage_ex.u_agu_eu.kill_next;
        end
      end
      always @(posedge clk_i) begin
        if (rst_ni) begin
          if (l1d_cancel_req[eq_h] &&
              (u_l1_subsys.gen_l1_caches[eq_h].u_l1d.sbuf_push ||
               u_l1_subsys.gen_l1_caches[eq_h].u_l1d.demand_miss)) begin
            $display("ERROR [sukuna_core] hart=%0d l1d_cancel_req leaked sbuf_push=%0b demand_miss=%0b",
                     eq_h,
                     u_l1_subsys.gen_l1_caches[eq_h].u_l1d.sbuf_push,
                     u_l1_subsys.gen_l1_caches[eq_h].u_l1d.demand_miss);
            $fatal(1, "sukuna_core l1d_cancel_req leak failed");
          end
          if (l1d_cancel_req[eq_h] && !u_l1_subsys.gen_l1_caches[eq_h].u_l1d.spec_in_req_q) begin
            $fatal(1, "sukuna_core l1d_cancel_req without a request to cancel");
          end
          if (gen_threads[eq_h].u_thread.u_stage_ex.u_agu_eu.s2_act &&
              gen_threads[eq_h].u_thread.u_stage_ex.u_agu_eu.s2_acc_q &&
              !(u_l1_subsys.gen_l1_caches[eq_h].u_l1d.req_valid_q &&
                (u_l1_subsys.gen_l1_caches[eq_h].u_l1d.req_paddr_w_q ==
                 gen_threads[eq_h].u_thread.u_stage_ex.u_agu_eu.s2_paddr_w_q))) begin
            $display("ERROR [sukuna_core] hart=%0d S2 accepted access is not in the L1D: req=%0b",
                     eq_h, u_l1_subsys.gen_l1_caches[eq_h].u_l1d.req_valid_q);
            $fatal(1, "sukuna_core S2 L1D request check failed");
          end
          if (eq_kill_q && u_l1_subsys.gen_l1_caches[eq_h].u_l1d.req_valid_q) begin
            $display("ERROR [sukuna_core] hart=%0d L1D request left after a kill", eq_h);
            $fatal(1, "sukuna_core L1D not empty after kill");
          end
        end
      end
    end
  endgenerate
`endif
`endif

endmodule
