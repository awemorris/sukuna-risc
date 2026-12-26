// Wrapper pairing sukuna_l2_cache and sukuna_biu_axi4 for before/after lockstep.
// Define GOLD_L2_BIU when compiling baseline 5bcc0e2e (without mem_resp_good_*).
`include "sukuna_defines.vh"

module tb_l2_biu_wrap (
  input  wire                        clk_i,
  input  wire                        rst_ni,
  input  wire                        req_valid_i,
  input  wire                        req_write_i,
  input  wire [1:0]                  req_cbo_op_i,
  input  wire [3:0]                  req_source_i,
  input  wire [`PADDR_WIDTH-1:2]     req_paddr_w_i,
  input  wire [`CACHE_LINE_BITS-1:0] req_wdata_i,
  output wire                        req_ready_o,
  output wire                        resp_valid_o,
  output wire [3:0]                  resp_source_o,
  output wire [`CACHE_LINE_BITS-1:0] resp_rdata_o,
  output wire                        resp_err_o,
  output wire                        back_inv_valid_o,
  output wire [`PADDR_WIDTH-1:2]     back_inv_paddr_w_o,
  output wire                        write_pending_o,
  output wire                        m_axi_awvalid,
  input  wire                        m_axi_awready,
  output wire [`AXI_ADDR_WIDTH-1:0]  m_axi_awaddr,
  output wire                        m_axi_wvalid,
  input  wire                        m_axi_wready,
  output wire [`AXI_DATA_WIDTH-1:0]  m_axi_wdata,
  output wire                        m_axi_wlast,
  input  wire                        m_axi_bvalid,
  output wire                        m_axi_bready,
  input  wire [1:0]                  m_axi_bresp,
  output wire                        m_axi_arvalid,
  input  wire                        m_axi_arready,
  output wire [`AXI_ADDR_WIDTH-1:0]  m_axi_araddr,
  input  wire                        m_axi_rvalid,
  output wire                        m_axi_rready,
  input  wire [`AXI_DATA_WIDTH-1:0]  m_axi_rdata,
  input  wire [1:0]                  m_axi_rresp,
  input  wire                        m_axi_rlast
);
  wire                        mem_req_valid, mem_req_write, mem_req_ready;
  wire [`PADDR_WIDTH-1:2]     mem_req_paddr_w;
  wire [`CACHE_LINE_BITS-1:0] mem_req_wdata, mem_resp_rdata;
  wire                        mem_resp_valid, mem_resp_err;
`ifndef GOLD_L2_BIU
  wire                        mem_resp_good;
  wire [3:0]                  mem_resp_good_way;
`endif

  sukuna_l2_cache u_l2 (
    .clk_i             (clk_i),
    .rst_ni            (rst_ni),
    .req_valid_i       (req_valid_i),
    .req_write_i       (req_write_i),
    .req_cbo_op_i      (req_cbo_op_i),
    .req_source_i      (req_source_i),
    .req_paddr_w_i     (req_paddr_w_i),
    .req_wdata_i       (req_wdata_i),
    .req_ready_o       (req_ready_o),
    .resp_valid_o      (resp_valid_o),
    .resp_source_o     (resp_source_o),
    .resp_rdata_o      (resp_rdata_o),
    .resp_err_o        (resp_err_o),
    .back_inv_valid_o  (back_inv_valid_o),
    .back_inv_paddr_w_o(back_inv_paddr_w_o),
    .write_pending_o   (write_pending_o),
    .mem_req_valid_o   (mem_req_valid),
    .mem_req_write_o   (mem_req_write),
    .mem_req_paddr_w_o (mem_req_paddr_w),
    .mem_req_wdata_o   (mem_req_wdata),
    .mem_req_ready_i   (mem_req_ready),
    .mem_resp_valid_i  (mem_resp_valid),
`ifndef GOLD_L2_BIU
    .mem_resp_good_i    (mem_resp_good),
    .mem_resp_good_way_i(mem_resp_good_way),
`endif
    .mem_resp_rdata_i  (mem_resp_rdata),
    .mem_resp_err_i    (mem_resp_err)
  );

  sukuna_biu_axi4 u_biu (
    .clk_i             (clk_i),
    .rst_ni            (rst_ni),
    .mem_req_valid_i   (mem_req_valid),
    .mem_req_write_i   (mem_req_write),
    .mem_req_paddr_w_i (mem_req_paddr_w),
    .mem_req_wdata_i   (mem_req_wdata),
    .mem_req_ready_o   (mem_req_ready),
    .mem_resp_valid_o  (mem_resp_valid),
`ifndef GOLD_L2_BIU
    .mem_resp_good_o    (mem_resp_good),
    .mem_resp_good_way_o(mem_resp_good_way),
`endif
    .mem_resp_rdata_o  (mem_resp_rdata),
    .mem_resp_err_o    (mem_resp_err),
    .mmio_req_valid_i  (1'b0),
    .mmio_req_write_i  (1'b0),
    .mmio_req_addr_i   (`AXI_ADDR_WIDTH'd0),
    .mmio_req_wdata_i  (64'd0),
    .mmio_req_wstrb_i  (8'd0),
    .mmio_req_ready_o  (),
    .mmio_resp_valid_o (),
    .mmio_resp_rdata_o (),
    .mmio_resp_err_o   (),
    .m_axi_awvalid     (m_axi_awvalid),
    .m_axi_awready     (m_axi_awready),
    .m_axi_awaddr      (m_axi_awaddr),
    .m_axi_awid        (),
    .m_axi_awlen       (),
    .m_axi_awsize      (),
    .m_axi_awburst     (),
    .m_axi_awlock      (),
    .m_axi_awcache     (),
    .m_axi_awprot      (),
    .m_axi_awqos       (),
    .m_axi_wvalid      (m_axi_wvalid),
    .m_axi_wready      (m_axi_wready),
    .m_axi_wdata       (m_axi_wdata),
    .m_axi_wstrb       (),
    .m_axi_wlast       (m_axi_wlast),
    .m_axi_bvalid      (m_axi_bvalid),
    .m_axi_bready      (m_axi_bready),
    .m_axi_bid         (`AXI_ID_WIDTH'd0),
    .m_axi_bresp       (m_axi_bresp),
    .m_axi_arvalid     (m_axi_arvalid),
    .m_axi_arready     (m_axi_arready),
    .m_axi_araddr      (m_axi_araddr),
    .m_axi_arid        (),
    .m_axi_arlen       (),
    .m_axi_arsize      (),
    .m_axi_arburst     (),
    .m_axi_arlock      (),
    .m_axi_arcache     (),
    .m_axi_arprot      (),
    .m_axi_arqos       (),
    .m_axi_rvalid      (m_axi_rvalid),
    .m_axi_rready      (m_axi_rready),
    .m_axi_rid         (`AXI_ID_WIDTH'd0),
    .m_axi_rdata       (m_axi_rdata),
    .m_axi_rresp       (m_axi_rresp),
    .m_axi_rlast       (m_axi_rlast)
  );
endmodule
