// ============================================================================
// Bus Interface Unit (BIU) - AXI4 Master Bridge (Verilog 2005)
// Complies with design-rule.md
// Converts 512-bit cache line refill/eviction into standard 128-bit AXI4 bursts
// Burst length: 4 beats x 128 bits = 512 bits (64-byte cache line)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_biu_axi4 #(
  parameter AXI_ADDR_WIDTH  = `AXI_ADDR_WIDTH,
  parameter AXI_DATA_WIDTH  = `AXI_DATA_WIDTH,  // 128-bit
  parameter AXI_ID_WIDTH    = `AXI_ID_WIDTH,
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS  // 512-bit
)(
  input  wire                       clk_i,
  input  wire                       rst_ni,

  // L2 / Core Refill & Evict Interface (4-beat 512-bit cache-line burst)
  input  wire                       mem_req_valid_i,
  input  wire                       mem_req_write_i,
  input  wire [PADDR_WIDTH-1:2]     mem_req_paddr_w_i,
  input  wire [CACHE_LINE_BITS-1:0] mem_req_wdata_i,
  output wire                       mem_req_ready_o,
  output reg                        mem_resp_valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                        mem_resp_good_o,    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) output reg [3:0] mem_resp_good_way_o,
  output wire [CACHE_LINE_BITS-1:0] mem_resp_rdata_o,
  output reg                        mem_resp_err_o,

  // External Uncached / MMIO Interface (1-beat narrow 32/64-bit AXI4 transaction)
  input  wire                       mmio_req_valid_i,
  input  wire                       mmio_req_write_i,
  input  wire [AXI_ADDR_WIDTH-1:0]  mmio_req_addr_i,
  input  wire [63:0]                mmio_req_wdata_i,
  input  wire [7:0]                 mmio_req_wstrb_i,
  output wire                       mmio_req_ready_o,
  output reg                        mmio_resp_valid_o,
  output reg  [63:0]                mmio_resp_rdata_o,
  output reg                        mmio_resp_err_o,

  // --------------------------------------------------------------------------
  // AXI4 Master Interface
  // --------------------------------------------------------------------------
  // Write Address Channel (AW)
  output reg                        m_axi_awvalid,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  input  wire                       m_axi_awready,
  output reg  [AXI_ADDR_WIDTH-1:0]  m_axi_awaddr,       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output wire [AXI_ID_WIDTH-1:0]    m_axi_awid,
  output wire [7:0]                 m_axi_awlen,
  output wire [2:0]                 m_axi_awsize,
  output wire [1:0]                 m_axi_awburst,
  output wire                       m_axi_awlock,
  output wire [3:0]                 m_axi_awcache,
  output wire [2:0]                 m_axi_awprot,
  output wire [3:0]                 m_axi_awqos,

  // Write Data Channel (W)
  output reg                        m_axi_wvalid,       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  input  wire                       m_axi_wready,
  output reg  [AXI_DATA_WIDTH-1:0]  m_axi_wdata,        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output wire [(AXI_DATA_WIDTH/8)-1:0] m_axi_wstrb,
  output reg                        m_axi_wlast,        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Write Response Channel (B)
  input  wire                       m_axi_bvalid,
  output wire                       m_axi_bready,
  input  wire [AXI_ID_WIDTH-1:0]    m_axi_bid,
  input  wire [1:0]                 m_axi_bresp,

  // Read Address Channel (AR)
  output reg                        m_axi_arvalid,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  input  wire                       m_axi_arready,
  output reg  [AXI_ADDR_WIDTH-1:0]  m_axi_araddr,       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output wire [AXI_ID_WIDTH-1:0]    m_axi_arid,
  output wire [7:0]                 m_axi_arlen,
  output wire [2:0]                 m_axi_arsize,
  output wire [1:0]                 m_axi_arburst,
  output wire                       m_axi_arlock,
  output wire [3:0]                 m_axi_arcache,
  output wire [2:0]                 m_axi_arprot,
  output wire [3:0]                 m_axi_arqos,

  // Read Data Channel (R)
  input  wire                       m_axi_rvalid,
  output wire                       m_axi_rready,
  input  wire [AXI_ID_WIDTH-1:0]    m_axi_rid,
  input  wire [AXI_DATA_WIDTH-1:0]  m_axi_rdata,
  input  wire [1:0]                 m_axi_rresp,
  input  wire                       m_axi_rlast
);

  // --------------------------------------------------------------------------
  // AXI4 Attributes (Dynamic for Cache-Line Burst vs 1-Beat Uncached MMIO)
  // --------------------------------------------------------------------------
  reg        req_is_mmio_q;
  reg        mmio_hi_lane_q;
  reg [2:0]  mmio_size_q;
  reg [63:0] mmio_wdata_q;
  reg [15:0] mmio_axi_wstrb_q;

  assign m_axi_awid    = {AXI_ID_WIDTH{1'b0}};
  assign m_axi_awlen   = req_is_mmio_q ? 8'd0        : 8'd3;   // 1 beat (MMIO) vs 4 beats (L2)
  assign m_axi_awsize  = req_is_mmio_q ? mmio_size_q : 3'b100; // 4/8B (MMIO) vs 16B (L2)
  assign m_axi_awburst = 2'b01;  // INCR
  assign m_axi_awlock  = 1'b0;
  assign m_axi_awcache = req_is_mmio_q ? 4'b0000     : 4'b0011; // Device Non-Bufferable vs Normal
  assign m_axi_awprot  = 3'b000;
  assign m_axi_awqos   = 4'b0000;

  assign m_axi_wstrb   = req_is_mmio_q ? mmio_axi_wstrb_q : {(AXI_DATA_WIDTH/8){1'b1}};
  assign m_axi_bready  = 1'b1;

  assign m_axi_arid    = {AXI_ID_WIDTH{1'b0}};
  assign m_axi_arlen   = req_is_mmio_q ? 8'd0        : 8'd3;
  assign m_axi_arsize  = req_is_mmio_q ? mmio_size_q : 3'b100;
  assign m_axi_arburst = 2'b01;  // INCR
  assign m_axi_arlock  = 1'b0;
  assign m_axi_arcache = req_is_mmio_q ? 4'b0000     : 4'b0011;
  assign m_axi_arprot  = 3'b000;
  assign m_axi_arqos   = 4'b0000;
  assign m_axi_rready  = 1'b1;

  // --------------------------------------------------------------------------
  // State Machine
  // --------------------------------------------------------------------------
  localparam S_IDLE       = 3'd0;
  localparam S_AR_REQ     = 3'd1;
  localparam S_R_BURST    = 3'd2;
  localparam S_AW_REQ     = 3'd3;
  localparam S_W_BURST    = 3'd4;
  localparam S_B_RESP     = 3'd5;

  reg [2:0]                 state_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]                 beat_cnt_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                       mem_rerr_q;

  // Multi-beat read buffer: partitioned into 4 x 128-bit DFF registers (<= 128 bits each)
  reg [127:0]               rdata_buf0_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [127:0]               rdata_buf1_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [127:0]               rdata_buf2_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [127:0]               rdata_buf3_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // 512-bit write data buffer instantiated via am_reg_wide macro
  wire [CACHE_LINE_BITS-1:0] wdata_buf_q;
  wire accept_mmio   = (state_q == S_IDLE) && mmio_req_valid_i;
  wire accept_mem    = (state_q == S_IDLE) && !mmio_req_valid_i && mem_req_valid_i;
  wire wdata_buf_wen = accept_mem && mem_req_write_i;

  am_reg_wide #(
    .W       (CACHE_LINE_BITS),
    .RST_DATA(1)
  ) u_wdata_buf_ram (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .en   (wdata_buf_wen),
    .d    (mem_req_wdata_i),
    .q    (wdata_buf_q)
  );

  // S-5 fix: always drive from latched beat buffers (never live m_axi_rdata after RLAST!)
  assign mem_resp_rdata_o = {rdata_buf3_q, rdata_buf2_q, rdata_buf1_q, rdata_buf0_q};

  assign mmio_req_ready_o = (state_q == S_IDLE);
  assign mem_req_ready_o  = (state_q == S_IDLE) && !mmio_req_valid_i;

  wire [AXI_ADDR_WIDTH-1:0] full_req_addr  = {{(AXI_ADDR_WIDTH-PADDR_WIDTH){1'b0}}, mem_req_paddr_w_i, 2'b00};
  // Exact 1B / 2B / 4B / 8B narrow AXI4 size & byte-granular address (preserves UART 1B RX/TX!)
  wire [3:0]                mmio_strb_w    = mmio_req_addr_i[2] ? mmio_req_wstrb_i[7:4] : mmio_req_wstrb_i[3:0];
  wire                      mmio_is_64b    = (|mmio_req_wstrb_i[7:4]) && (|mmio_req_wstrb_i[3:0]);
  wire                      mmio_is_32b    = !mmio_is_64b && (mmio_strb_w == 4'b1111);
  wire                      mmio_is_16b    = !mmio_is_64b && ((mmio_strb_w == 4'b0011) || (mmio_strb_w == 4'b1100));
  wire [2:0]                mmio_req_size  = mmio_is_64b ? 3'b011 :
                                             mmio_is_32b ? 3'b010 :
                                             mmio_is_16b ? 3'b001 : 3'b000;
  wire [AXI_ADDR_WIDTH-1:0] mmio_axi_addr  = mmio_is_64b ? {mmio_req_addr_i[AXI_ADDR_WIDTH-1:3], 3'b000} :
                                             mmio_is_32b ? {mmio_req_addr_i[AXI_ADDR_WIDTH-1:2], 2'b00}  :
                                             mmio_is_16b ? {mmio_req_addr_i[AXI_ADDR_WIDTH-1:1], 1'b0}   :
                                                           mmio_req_addr_i;
  wire [15:0]               mmio_axi_wstrb = mmio_req_addr_i[3] ? {mmio_req_wstrb_i, 8'h00} : {8'h00, mmio_req_wstrb_i};

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q           <= S_IDLE;
      beat_cnt_q        <= 2'd0;
      mem_rerr_q        <= 1'b0;
      req_is_mmio_q     <= 1'b0;
      mmio_hi_lane_q    <= 1'b0;
      mmio_size_q       <= 3'b011;
      mmio_wdata_q      <= 64'd0;
      mmio_axi_wstrb_q  <= 16'h00FF;
      rdata_buf0_q      <= 128'd0;
      rdata_buf1_q      <= 128'd0;
      rdata_buf2_q      <= 128'd0;
      rdata_buf3_q        <= 128'd0;
      mem_resp_valid_o    <= 1'b0;
      mem_resp_good_o     <= 1'b0;
      mem_resp_good_way_o <= 4'b0000;
      mem_resp_err_o      <= 1'b0;
      mmio_resp_valid_o   <= 1'b0;
      mmio_resp_rdata_o <= 64'd0;
      mmio_resp_err_o   <= 1'b0;
      m_axi_awvalid     <= 1'b0;
      m_axi_awaddr      <= {AXI_ADDR_WIDTH{1'b0}};
      m_axi_wvalid      <= 1'b0;
      m_axi_wdata       <= {AXI_DATA_WIDTH{1'b0}};
      m_axi_wlast       <= 1'b0;
      m_axi_arvalid     <= 1'b0;
      m_axi_araddr      <= {AXI_ADDR_WIDTH{1'b0}};
    end else begin
      mem_resp_valid_o    <= 1'b0;
      mem_resp_good_o     <= 1'b0;
      mem_resp_good_way_o <= 4'b0000;
      mem_resp_err_o      <= 1'b0;
      mmio_resp_valid_o   <= 1'b0;

      case (state_q)
        S_IDLE: begin
          beat_cnt_q <= 2'd0;
          mem_rerr_q <= 1'b0;
          if (accept_mmio) begin
            req_is_mmio_q    <= 1'b1;
            mmio_hi_lane_q   <= mmio_req_addr_i[3];
            mmio_size_q      <= mmio_req_size;
            mmio_wdata_q     <= mmio_req_wdata_i;
            mmio_axi_wstrb_q <= mmio_axi_wstrb;
            if (mmio_req_write_i) begin
              m_axi_awvalid <= 1'b1;
              m_axi_awaddr  <= mmio_axi_addr;
              state_q       <= S_AW_REQ;
            end else begin
              m_axi_arvalid <= 1'b1;
              m_axi_araddr  <= mmio_axi_addr;
              state_q       <= S_AR_REQ;
            end
          end else if (accept_mem) begin
            req_is_mmio_q <= 1'b0;
            if (mem_req_write_i) begin
              // Write Burst: Start with AW address channel
              m_axi_awvalid <= 1'b1;
              m_axi_awaddr  <= full_req_addr;
              state_q       <= S_AW_REQ;
            end else begin
              // Read Burst: Start with AR address channel
              m_axi_arvalid <= 1'b1;
              m_axi_araddr  <= full_req_addr;
              state_q       <= S_AR_REQ;
            end
          end
        end

        // --------------------------------------------------------------------
        // Read Channel Operations
        // --------------------------------------------------------------------
        S_AR_REQ: begin
          if (m_axi_arready) begin
            m_axi_arvalid <= 1'b0;
            state_q       <= S_R_BURST;
          end
        end

        S_R_BURST: begin
          if (m_axi_rvalid) begin
            if (req_is_mmio_q) begin
              mmio_resp_valid_o <= 1'b1;
              mmio_resp_rdata_o <= mmio_hi_lane_q ? m_axi_rdata[127:64] : m_axi_rdata[63:0];
              mmio_resp_err_o   <= (m_axi_rresp != 2'b00);
              state_q           <= S_IDLE;
            end else begin
              case (beat_cnt_q)
                2'd0: rdata_buf0_q <= m_axi_rdata;
                2'd1: rdata_buf1_q <= m_axi_rdata;
                2'd2: rdata_buf2_q <= m_axi_rdata;
                2'd3: rdata_buf3_q <= m_axi_rdata;
              endcase

              if (m_axi_rlast || (beat_cnt_q == 2'd3)) begin
                mem_resp_valid_o    <= 1'b1;
                mem_resp_err_o      <= mem_rerr_q || (m_axi_rresp != 2'b00);
                mem_resp_good_o     <= !mem_rerr_q && (m_axi_rresp == 2'b00);
                mem_resp_good_way_o <= {4{!mem_rerr_q && (m_axi_rresp == 2'b00)}};
                state_q             <= S_IDLE;
              end else begin
                mem_rerr_q <= mem_rerr_q || (m_axi_rresp != 2'b00);
                beat_cnt_q <= beat_cnt_q + 1'b1;
              end
            end
          end
        end

        // --------------------------------------------------------------------
        // Write Channel Operations
        // --------------------------------------------------------------------
        S_AW_REQ: begin
          if (m_axi_awready) begin
            m_axi_awvalid <= 1'b0;
            m_axi_wvalid  <= 1'b1;
            m_axi_wdata   <= req_is_mmio_q ? {mmio_wdata_q, mmio_wdata_q} : wdata_buf_q[127:0];
            m_axi_wlast   <= req_is_mmio_q;
            beat_cnt_q    <= 2'd0;
            state_q       <= S_W_BURST;
          end
        end

        S_W_BURST: begin
          if (m_axi_wready) begin
            if (req_is_mmio_q || (beat_cnt_q == 2'd3)) begin
              m_axi_wvalid <= 1'b0;
              m_axi_wlast  <= 1'b0;
              state_q      <= S_B_RESP;
            end else begin
              beat_cnt_q   <= beat_cnt_q + 1'b1;
              m_axi_wlast  <= (beat_cnt_q == 2'd2); // Beat 3 will be last
              case (beat_cnt_q + 1'b1)
                2'd1: m_axi_wdata <= wdata_buf_q[255:128];
                2'd2: m_axi_wdata <= wdata_buf_q[383:256];
                2'd3: m_axi_wdata <= wdata_buf_q[511:384];
                default: m_axi_wdata <= wdata_buf_q[127:0];
              endcase
            end
          end
        end

        S_B_RESP: begin
          if (m_axi_bvalid) begin
            if (req_is_mmio_q) begin
              mmio_resp_valid_o <= 1'b1;
              mmio_resp_err_o   <= (m_axi_bresp != 2'b00);
            end else begin
              mem_resp_valid_o    <= 1'b1;
              mem_resp_good_o     <= 1'b1;
              mem_resp_good_way_o <= 4'b1111;
            end
            state_q <= S_IDLE;
          end
        end

        default: state_q <= S_IDLE;
      endcase
    end
  end

  wire eq_biu_good_ok = (mem_resp_good_o == (mem_resp_valid_o && !mem_resp_err_o)) &&
                        (mem_resp_good_way_o == {4{mem_resp_good_o}});
  wire _unused_biu_eq = &{1'b0, eq_biu_good_ok, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  reg [63:0] eq_biu_checks_q;
  reg [63:0] eq_biu_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_biu_checks_q     <= 64'd0;
      eq_biu_mismatches_q <= 64'd0;
    end else begin
      eq_biu_checks_q <= eq_biu_checks_q + 64'd1;
      if (mem_resp_good_o !== (mem_resp_valid_o && !mem_resp_err_o) ||
          mem_resp_good_way_o !== {4{mem_resp_good_o}}) begin
        eq_biu_mismatches_q <= eq_biu_mismatches_q + 64'd1;
        $display("ERROR [biu_axi4] mem_resp_good mismatch: good=%b way=%b valid=%b err=%b",
                 mem_resp_good_o, mem_resp_good_way_o, mem_resp_valid_o, mem_resp_err_o);
        $fatal(1, "biu_axi4 mem_resp_good equivalence monitor failed");
      end
    end
  end
  final begin
    if (eq_biu_checks_q != 64'd0 || eq_biu_mismatches_q != 64'd0) begin
      $display("EQ_MON [biu_axi4]: checks=%0d mismatches=%0d", eq_biu_checks_q, eq_biu_mismatches_q);
    end
  end
`endif
`endif

endmodule
