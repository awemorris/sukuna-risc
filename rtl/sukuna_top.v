// ============================================================================
// Sukuna-RISC CPU Top-Level (Verilog 2005)
// ============================================================================
// Top-level module connecting:
//   - Sukuna Multi-Core (sukuna_core, default 2 cores of one hart each, shared FPU, RV64G + Sv39)
//   - Interrupt Subsystem (sukuna_interrupt_subsys: PLIC & CLINT)
//   - Shared 256KB L2 Cache (sukuna_l2_cache)
//   - AXI4 Master Bus Interface Unit (sukuna_biu_axi4)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_top #(
  parameter NUM_SOURCES     = 32,
  parameter NUM_HARTS       = `NUM_HARTS,
  parameter XLEN            = `XLEN,
  parameter VADDR_WIDTH     = `VADDR_WIDTH,
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS,
  parameter AXI_ADDR_WIDTH  = `AXI_ADDR_WIDTH,
  parameter AXI_DATA_WIDTH  = `AXI_DATA_WIDTH,
  parameter AXI_ID_WIDTH    = `AXI_ID_WIDTH,
  parameter RESET_PC        = 64'h0000_0000_8000_0000
)(
  // Clock and Active-Low Synchronous/Asynchronous Reset
  input  wire                           clk_i,
  input  wire                           rst_ni,

  // Global CPU Enable
  input  wire                           enable_i,

  // External Interrupt Lines to PLIC
  input  wire [NUM_SOURCES-1:0]         ext_irq_i,

  // --------------------------------------------------------------------------
  // AXI4 Master Interface (to SoC Interconnect / External DDR)
  // --------------------------------------------------------------------------
  // Write Address Channel (AW)
  output wire                           m_axi_awvalid,
  input  wire                           m_axi_awready,
  output wire [AXI_ADDR_WIDTH-1:0]      m_axi_awaddr,
  output wire [AXI_ID_WIDTH-1:0]        m_axi_awid,
  output wire [7:0]                     m_axi_awlen,
  output wire [2:0]                     m_axi_awsize,
  output wire [1:0]                     m_axi_awburst,
  output wire                           m_axi_awlock,
  output wire [3:0]                     m_axi_awcache,
  output wire [2:0]                     m_axi_awprot,
  output wire [3:0]                     m_axi_awqos,

  // Write Data Channel (W)
  output wire                           m_axi_wvalid,
  input  wire                           m_axi_wready,
  output wire [AXI_DATA_WIDTH-1:0]      m_axi_wdata,
  output wire [(AXI_DATA_WIDTH/8)-1:0]  m_axi_wstrb,
  output wire                           m_axi_wlast,

  // Write Response Channel (B)
  input  wire                           m_axi_bvalid,
  output wire                           m_axi_bready,
  input  wire [AXI_ID_WIDTH-1:0]        m_axi_bid,
  input  wire [1:0]                     m_axi_bresp,

  // Read Address Channel (AR)
  output wire                           m_axi_arvalid,
  input  wire                           m_axi_arready,
  output wire [AXI_ADDR_WIDTH-1:0]      m_axi_araddr,
  output wire [AXI_ID_WIDTH-1:0]        m_axi_arid,
  output wire [7:0]                     m_axi_arlen,
  output wire [2:0]                     m_axi_arsize,
  output wire [1:0]                     m_axi_arburst,
  output wire                           m_axi_arlock,
  output wire [3:0]                     m_axi_arcache,
  output wire [2:0]                     m_axi_arprot,
  output wire [3:0]                     m_axi_arqos,

  // Read Data Channel (R)
  input  wire                           m_axi_rvalid,
  output wire                           m_axi_rready,
  input  wire [AXI_ID_WIDTH-1:0]        m_axi_rid,
  input  wire [AXI_DATA_WIDTH-1:0]      m_axi_rdata,
  input  wire [1:0]                     m_axi_rresp,
  input  wire                           m_axi_rlast
);

  // --------------------------------------------------------------------------
  // Reset Synchronizer (Asynchronous Assert, Synchronous Deassert)
  // --------------------------------------------------------------------------
  wire core_rst_raw_n = rst_ni & enable_i;
  wire sync_rst_n;
  am_sync #(
    .W          (1),
    .RESET_VALUE(1'b0)
  ) u_rst_sync (
    .clk  (clk_i),
    .rst_n(core_rst_raw_n),
    .d    (1'b1),
    .q    (sync_rst_n)
  );

  // 2-level registered reset tree: core_rst_l1_q drives one leaf FF per block.
  // All leaf FFs assert asynchronously and deassert on the same clock edge.
  (* dont_touch = "true" *) reg                 core_rst_l1_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_unc_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_int_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_l2_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_biu_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_core_q;
`ifdef SUKUNA_BLOCK_RESET_PORTS
  (* dont_touch = "true" *) reg [NUM_HARTS-1:0] core_rst_pipe_hart_q;
  (* dont_touch = "true" *) reg [NUM_HARTS-1:0] core_rst_pipe_l1i_q;
  (* dont_touch = "true" *) reg [NUM_HARTS-1:0] core_rst_pipe_l1d_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_mmu_q;
  (* dont_touch = "true" *) reg                 core_rst_pipe_fpu_q;
`endif
  always @(posedge clk_i or negedge core_rst_raw_n) begin
    if (!core_rst_raw_n) begin
      core_rst_l1_q        <= 1'b0;
      core_rst_pipe_unc_q  <= 1'b0;
      core_rst_pipe_int_q  <= 1'b0;
      core_rst_pipe_l2_q   <= 1'b0;
      core_rst_pipe_biu_q  <= 1'b0;
      core_rst_pipe_core_q <= 1'b0;
`ifdef SUKUNA_BLOCK_RESET_PORTS
      core_rst_pipe_hart_q <= {NUM_HARTS{1'b0}};
      core_rst_pipe_l1i_q  <= {NUM_HARTS{1'b0}};
      core_rst_pipe_l1d_q  <= {NUM_HARTS{1'b0}};
      core_rst_pipe_mmu_q  <= 1'b0;
      core_rst_pipe_fpu_q  <= 1'b0;
`endif
    end else begin
      core_rst_l1_q        <= sync_rst_n;
      core_rst_pipe_unc_q  <= core_rst_l1_q;
      core_rst_pipe_int_q  <= core_rst_l1_q;
      core_rst_pipe_l2_q   <= core_rst_l1_q;
      core_rst_pipe_biu_q  <= core_rst_l1_q;
      core_rst_pipe_core_q <= core_rst_l1_q;
`ifdef SUKUNA_BLOCK_RESET_PORTS
      core_rst_pipe_hart_q <= {NUM_HARTS{core_rst_l1_q}};
      core_rst_pipe_l1i_q  <= {NUM_HARTS{core_rst_l1_q}};
      core_rst_pipe_l1d_q  <= {NUM_HARTS{core_rst_l1_q}};
      core_rst_pipe_mmu_q  <= core_rst_l1_q;
      core_rst_pipe_fpu_q  <= core_rst_l1_q;
`endif
    end
  end

  // Interrupt & global timer routing wires
  wire [NUM_HARTS-1:0] meip;
  wire [NUM_HARTS-1:0] seip;
  wire [NUM_HARTS-1:0] mtip;
  wire [NUM_HARTS-1:0] msip;
  wire [63:0]          clint_mtime;

  // Core <-> Shared L2 Cache wires
  wire                       l2_req_valid;
  wire                       l2_req_write;
  wire [1:0]                 l2_req_cbo_op;
  wire [3:0]                 l2_req_source;
  wire [PADDR_WIDTH-1:2]     l2_req_paddr_w;
  wire [CACHE_LINE_BITS-1:0] l2_req_wdata;
  wire                       l2_req_ready;
  wire                       l2_resp_valid;
  wire [3:0]                 l2_resp_source;
  wire [CACHE_LINE_BITS-1:0] l2_resp_rdata;
  wire                       l2_resp_err;
  wire                       l2_back_inv_valid;
  wire [PADDR_WIDTH-1:2]     l2_back_inv_paddr_w;
  wire                       l2_cache_write_pending;

  // L2 Cache <-> BIU wires
  wire                       mem_req_valid;
  wire                       mem_req_write;
  wire [PADDR_WIDTH-1:2]     mem_req_paddr_w;
  wire [CACHE_LINE_BITS-1:0] mem_req_wdata;
  wire                       mem_req_ready;
  wire                       mem_resp_valid;
  wire                       mem_resp_good;
  wire [3:0]                 mem_resp_good_way;
  wire [CACHE_LINE_BITS-1:0] mem_resp_rdata;
  wire                       mem_resp_err;

  // Writes and cache-block operations of each hart from the arbiter to their end
  // in the L2.  A hart waits for its own only: the stores of another hart are
  // never waited for.  Source IDs of the arbiter: L1D[h] = NUM_HARTS + h,
  // CBO[h] = 2 * NUM_HARTS + 1 + h
  // A CBO does not pass the store buffer, so its bit rises one cycle after the
  // grant; until the response the AGU holds the hart by itself
  wire [3:0]           l2_cache_write_source;
  wire                 l2_req_is_write = l2_req_valid && (l2_req_write || (l2_req_cbo_op != `CBO_NONE));
  wire [NUM_HARTS-1:0] l2_write_pending;
  genvar pw;
  generate
    for (pw = 0; pw < NUM_HARTS; pw = pw + 1) begin : gen_write_pending
      localparam [3:0] SRC_L1D = NUM_HARTS + pw;
      localparam [3:0] SRC_CBO = 2 * NUM_HARTS + 1 + pw;
      assign l2_write_pending[pw] =
          (l2_req_is_write && ((l2_req_source == SRC_L1D) || (l2_req_source == SRC_CBO))) ||
          (l2_cache_write_pending &&
           ((l2_cache_write_source == SRC_L1D) || (l2_cache_write_source == SRC_CBO)));
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Dedicated Uncached & MMIO Controller
  // --------------------------------------------------------------------------
  wire [NUM_HARTS-1:0]                 uncached_core_req_valid;
  wire [NUM_HARTS-1:0]                 uncached_core_req_write;
  wire [NUM_HARTS*4-1:0]               uncached_core_req_op;
  wire [NUM_HARTS*8-1:0]               uncached_core_req_byte_en;
  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] uncached_core_req_paddr_w;
  wire [NUM_HARTS*XLEN-1:0]            uncached_core_req_wdata;
  wire [NUM_HARTS-1:0]                 uncached_core_req_ready;
  wire [NUM_HARTS-1:0]                 uncached_core_resp_valid;
  wire [NUM_HARTS*XLEN-1:0]            uncached_core_resp_rdata;
  wire [NUM_HARTS-1:0]                 uncached_core_resp_err;

  wire                                 mmio_req_valid;
  wire                                 mmio_req_write;
  wire [XLEN-1:0]                      mmio_req_addr;
  wire [XLEN-1:0]                      mmio_req_wdata;
  wire [(XLEN/8)-1:0]                  mmio_req_wstrb;
  wire                                 mmio_req_ready;
  wire                                 mmio_resp_valid;
  wire [XLEN-1:0]                      mmio_resp_rdata;

  // External Uncached / MMIO Bus (u_uncached_ctrl <-> u_biu_axi4)
  wire                                 ext_mmio_req_valid;
  wire                                 ext_mmio_req_write;
  wire [XLEN-1:0]                      ext_mmio_req_addr;
  wire [XLEN-1:0]                      ext_mmio_req_wdata;
  wire [(XLEN/8)-1:0]                  ext_mmio_req_wstrb;
  wire                                 ext_mmio_req_ready;
  wire                                 ext_mmio_resp_valid;
  wire [XLEN-1:0]                      ext_mmio_resp_rdata;
  wire                                 ext_mmio_resp_err;

  sukuna_uncached_ctrl #(
    .NUM_HARTS  (NUM_HARTS),
    .XLEN       (XLEN),
    .PADDR_WIDTH(PADDR_WIDTH)
  ) u_uncached_ctrl (
    .clk_i            (clk_i),
    .rst_ni           (core_rst_pipe_unc_q),
    .core_req_valid_i (uncached_core_req_valid),
    .core_req_write_i (uncached_core_req_write),
    .core_req_op_i    (uncached_core_req_op),
    .core_req_byte_en_i(uncached_core_req_byte_en),
    .core_req_paddr_w_i(uncached_core_req_paddr_w),
    .core_req_wdata_i (uncached_core_req_wdata),
    .core_req_ready_o (uncached_core_req_ready),
    .core_resp_valid_o(uncached_core_resp_valid),
    .core_resp_rdata_o(uncached_core_resp_rdata),
    .core_resp_err_o  (uncached_core_resp_err),

    // On-chip MMIO (to sukuna_interrupt_subsys)
    .mmio_req_valid_o (mmio_req_valid),
    .mmio_req_write_o (mmio_req_write),
    .mmio_req_addr_o  (mmio_req_addr),
    .mmio_req_wdata_o (mmio_req_wdata),
    .mmio_req_wstrb_o (mmio_req_wstrb),
    .mmio_req_ready_i (mmio_req_ready),
    .mmio_resp_valid_i(mmio_resp_valid),
    .mmio_resp_rdata_i(mmio_resp_rdata),

    // External Uncached Device (Single-beat AXI4 via BIU)
    .ext_req_valid_o  (ext_mmio_req_valid),
    .ext_req_write_o  (ext_mmio_req_write),
    .ext_req_addr_o   (ext_mmio_req_addr),
    .ext_req_wdata_o  (ext_mmio_req_wdata),
    .ext_req_wstrb_o  (ext_mmio_req_wstrb),
    .ext_req_ready_i  (ext_mmio_req_ready),
    .ext_resp_valid_i (ext_mmio_resp_valid),
    .ext_resp_rdata_i (ext_mmio_resp_rdata),
    .ext_resp_err_i   (ext_mmio_resp_err)
  );

  // --------------------------------------------------------------------------
  // Interrupt Subsystem (PLIC & CLINT)
  // --------------------------------------------------------------------------
  sukuna_interrupt_subsys #(
    .NUM_SOURCES(NUM_SOURCES),
    .NUM_HARTS  (NUM_HARTS),
    .XLEN       (XLEN)
  ) u_interrupt_subsys (
    .clk_i            (clk_i),
    .rst_ni           (core_rst_pipe_int_q),
    .ext_irq_i        (ext_irq_i),
    .mmio_req_valid_i (mmio_req_valid),
    .mmio_req_write_i (mmio_req_write),
    .mmio_req_addr_i  (mmio_req_addr),
    .mmio_req_wdata_i (mmio_req_wdata),
    .mmio_req_wstrb_i (mmio_req_wstrb),
    .mmio_req_ready_o (mmio_req_ready),
    .mmio_resp_valid_o(mmio_resp_valid),
    .mmio_resp_rdata_o(mmio_resp_rdata),
    .meip_o           (meip),
    .seip_o           (seip),
    .mtip_o           (mtip),
    .msip_o           (msip),
    .mtime_o          (clint_mtime)
  );

  // --------------------------------------------------------------------------
  // Sukuna Multi-Core (one hart per core, shared FPU)
  // --------------------------------------------------------------------------
  sukuna_core #(
    .NUM_HARTS      (NUM_HARTS),
    .XLEN           (XLEN),
    .VADDR_WIDTH    (VADDR_WIDTH),
    .PADDR_WIDTH    (PADDR_WIDTH),
    .CACHE_LINE_BITS(CACHE_LINE_BITS),
    .RESET_PC       (RESET_PC)
  ) u_core (
    .clk_i           (clk_i),
    .rst_ni          (core_rst_pipe_core_q),
`ifdef SUKUNA_BLOCK_RESET_PORTS
    .hart_rst_ni     (core_rst_pipe_hart_q),
    .l1i_rst_ni      (core_rst_pipe_l1i_q),
    .l1d_rst_ni      (core_rst_pipe_l1d_q),
    .mmu_rst_ni      (core_rst_pipe_mmu_q),
    .fpu_rst_ni      (core_rst_pipe_fpu_q),
`endif
    .meip_i          (meip),
    .seip_i          (seip),
    .mtip_i          (mtip),
    .msip_i          (msip),
    .mtime_i         (clint_mtime),
    .l2_req_valid_o  (l2_req_valid),
    .l2_req_write_o  (l2_req_write),
    .l2_req_cbo_op_o (l2_req_cbo_op),
    .l2_req_source_o (l2_req_source),
    .l2_req_paddr_w_o(l2_req_paddr_w),
    .l2_req_wdata_o  (l2_req_wdata),
    .l2_req_ready_i  (l2_req_ready),
    .l2_resp_valid_i (l2_resp_valid),
    .l2_resp_source_i(l2_resp_source),
    .l2_resp_rdata_i (l2_resp_rdata),
    .l2_resp_err_i   (l2_resp_err),
    .l2_back_inv_valid_i  (l2_back_inv_valid),
    .l2_back_inv_paddr_w_i(l2_back_inv_paddr_w),
    .l2_write_pending_i   (l2_write_pending),

    .uncached_req_valid_o  (uncached_core_req_valid),
    .uncached_req_write_o  (uncached_core_req_write),
    .uncached_req_op_o     (uncached_core_req_op),
    .uncached_req_byte_en_o(uncached_core_req_byte_en),
    .uncached_req_paddr_w_o(uncached_core_req_paddr_w),
    .uncached_req_wdata_o  (uncached_core_req_wdata),
    .uncached_req_ready_i  (uncached_core_req_ready),
    .uncached_resp_valid_i (uncached_core_resp_valid),
    .uncached_resp_rdata_i (uncached_core_resp_rdata),
    .uncached_resp_err_i   (uncached_core_resp_err)
  );

  // --------------------------------------------------------------------------
  // Shared 256KB L2 Cache
  // --------------------------------------------------------------------------
  sukuna_l2_cache #(
    .PADDR_WIDTH    (PADDR_WIDTH),
    .CACHE_LINE_BITS(CACHE_LINE_BITS)
  ) u_l2_cache (
    .clk_i           (clk_i),
    .rst_ni          (core_rst_pipe_l2_q),
    .req_valid_i     (l2_req_valid),
    .req_write_i     (l2_req_write),
    .req_cbo_op_i    (l2_req_cbo_op),
    .req_source_i    (l2_req_source),
    .req_paddr_w_i   (l2_req_paddr_w),
    .req_wdata_i     (l2_req_wdata),
    .req_ready_o     (l2_req_ready),
    .resp_valid_o    (l2_resp_valid),
    .resp_source_o   (l2_resp_source),
    .resp_rdata_o    (l2_resp_rdata),
    .resp_err_o      (l2_resp_err),
    .back_inv_valid_o  (l2_back_inv_valid),
    .back_inv_paddr_w_o(l2_back_inv_paddr_w),
    .write_pending_o   (l2_cache_write_pending),
    .write_source_o    (l2_cache_write_source),
    .mem_req_valid_o (mem_req_valid),
    .mem_req_write_o (mem_req_write),
    .mem_req_paddr_w_o(mem_req_paddr_w),
    .mem_req_wdata_o (mem_req_wdata),
    .mem_req_ready_i (mem_req_ready),
    .mem_resp_valid_i(mem_resp_valid),
    .mem_resp_good_i (mem_resp_good),
    .mem_resp_good_way_i(mem_resp_good_way),
    .mem_resp_rdata_i(mem_resp_rdata),
    .mem_resp_err_i  (mem_resp_err)
  );

  // --------------------------------------------------------------------------
  // Bus Interface Unit (BIU) - AXI4 Master
  // --------------------------------------------------------------------------
  sukuna_biu_axi4 #(
    .AXI_ADDR_WIDTH (AXI_ADDR_WIDTH),
    .AXI_DATA_WIDTH (AXI_DATA_WIDTH),
    .AXI_ID_WIDTH   (AXI_ID_WIDTH),
    .PADDR_WIDTH    (PADDR_WIDTH),
    .CACHE_LINE_BITS(CACHE_LINE_BITS)
  ) u_biu_axi4 (
    .clk_i           (clk_i),
    .rst_ni          (core_rst_pipe_biu_q),
    .mem_req_valid_i (mem_req_valid),
    .mem_req_write_i (mem_req_write),
    .mem_req_paddr_w_i(mem_req_paddr_w),
    .mem_req_wdata_i (mem_req_wdata),
    .mem_req_ready_o (mem_req_ready),
    .mem_resp_valid_o(mem_resp_valid),
    .mem_resp_good_o (mem_resp_good),
    .mem_resp_good_way_o(mem_resp_good_way),
    .mem_resp_rdata_o(mem_resp_rdata),
    .mem_resp_err_o  (mem_resp_err),
    .mmio_req_valid_i(ext_mmio_req_valid),
    .mmio_req_write_i(ext_mmio_req_write),
    .mmio_req_addr_i (ext_mmio_req_addr[AXI_ADDR_WIDTH-1:0]),
    .mmio_req_wdata_i(ext_mmio_req_wdata),
    .mmio_req_wstrb_i(ext_mmio_req_wstrb),
    .mmio_req_ready_o(ext_mmio_req_ready),
    .mmio_resp_valid_o(ext_mmio_resp_valid),
    .mmio_resp_rdata_o(ext_mmio_resp_rdata),
    .mmio_resp_err_o (ext_mmio_resp_err),
    .m_axi_awvalid   (m_axi_awvalid),
    .m_axi_awready   (m_axi_awready),
    .m_axi_awaddr    (m_axi_awaddr),
    .m_axi_awid      (m_axi_awid),
    .m_axi_awlen     (m_axi_awlen),
    .m_axi_awsize    (m_axi_awsize),
    .m_axi_awburst   (m_axi_awburst),
    .m_axi_awlock    (m_axi_awlock),
    .m_axi_awcache   (m_axi_awcache),
    .m_axi_awprot    (m_axi_awprot),
    .m_axi_awqos     (m_axi_awqos),
    .m_axi_wvalid    (m_axi_wvalid),
    .m_axi_wready    (m_axi_wready),
    .m_axi_wdata     (m_axi_wdata),
    .m_axi_wstrb     (m_axi_wstrb),
    .m_axi_wlast     (m_axi_wlast),
    .m_axi_bvalid    (m_axi_bvalid),
    .m_axi_bready    (m_axi_bready),
    .m_axi_bid       (m_axi_bid),
    .m_axi_bresp     (m_axi_bresp),
    .m_axi_arvalid   (m_axi_arvalid),
    .m_axi_arready   (m_axi_arready),
    .m_axi_araddr    (m_axi_araddr),
    .m_axi_arid      (m_axi_arid),
    .m_axi_arlen     (m_axi_arlen),
    .m_axi_arsize    (m_axi_arsize),
    .m_axi_arburst   (m_axi_arburst),
    .m_axi_arlock    (m_axi_arlock),
    .m_axi_arcache   (m_axi_arcache),
    .m_axi_arprot    (m_axi_arprot),
    .m_axi_arqos     (m_axi_arqos),
    .m_axi_rvalid    (m_axi_rvalid),
    .m_axi_rready    (m_axi_rready),
    .m_axi_rid       (m_axi_rid),
    .m_axi_rdata     (m_axi_rdata),
    .m_axi_rresp     (m_axi_rresp),
    .m_axi_rlast     (m_axi_rlast)
  );

endmodule
