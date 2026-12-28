// ============================================================================
// L2 Cache Always-On Reset Tag Scrub Verification Testbench
// Tests:
//   1. 1st-cycle request right after reset release while L2 is scrubbing
//   2. Mid-scrub reset restart from index 0 with 0 DDR writebacks
//   3. Dirty L2 -> Reset (DDR-ready-first AND CPU-ready-first) on sukuna_top
//   4. Run #1 dirty -> Halt -> Overwrite same DDR addr -> Run #2 read + >256KiB eviction
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module tb_l2_reset_scrub;

  localparam PADDR_WIDTH     = `PADDR_WIDTH;
  localparam CACHE_LINE_BITS = `CACHE_LINE_BITS;
  localparam L2_SETS         = `L2_SIZE_BYTES / (`L2_WAYS * 64);

  reg clk;
  initial clk = 1'b0;
  always #5 clk = ~clk;

  integer fail_cnt;
  integer test_fail;

  // ==========================================================================
  // DUT A: Direct sukuna_l2_cache Unit Instance (Tests 1 & 2)
  // ==========================================================================
  reg                        u_rst_n;
  reg                        u_req_valid;
  reg                        u_req_write;
  reg  [1:0]                 u_req_cbo_op;
  reg  [3:0]                 u_req_source;
  reg  [PADDR_WIDTH-1:2]     u_req_paddr_w;
  reg  [CACHE_LINE_BITS-1:0] u_req_wdata;
  wire                       u_req_ready;
  wire                       u_resp_valid;
  wire [3:0]                 u_resp_source;
  wire [CACHE_LINE_BITS-1:0] u_resp_rdata;
  wire                       u_resp_err;
  wire                       u_back_inv_valid;
  wire [PADDR_WIDTH-1:2]     u_back_inv_paddr_w;
  wire                       u_write_pending;

  wire                       u_mem_req_valid;
  wire                       u_mem_req_write;
  wire [PADDR_WIDTH-1:2]     u_mem_req_paddr_w;
  wire [CACHE_LINE_BITS-1:0] u_mem_req_wdata;
  reg                        u_mem_req_ready;
  reg                        u_mem_resp_valid;
  reg  [CACHE_LINE_BITS-1:0] u_mem_resp_rdata;
  reg                        u_mem_resp_err;

  sukuna_l2_cache #(
    .PADDR_WIDTH    (PADDR_WIDTH),
    .CACHE_LINE_BITS(CACHE_LINE_BITS)
  ) u_l2_unit (
    .clk_i             (clk),
    .rst_ni            (u_rst_n),
    .req_valid_i       (u_req_valid),
    .req_write_i       (u_req_write),
    .req_cbo_op_i      (u_req_cbo_op),
    .req_source_i      (u_req_source),
    .req_paddr_w_i     (u_req_paddr_w),
    .req_wdata_i       (u_req_wdata),
    .req_ready_o       (u_req_ready),
    .resp_valid_o      (u_resp_valid),
    .resp_source_o     (u_resp_source),
    .resp_rdata_o      (u_resp_rdata),
    .resp_err_o        (u_resp_err),
    .back_inv_valid_o  (u_back_inv_valid),
    .back_inv_paddr_w_o(u_back_inv_paddr_w),
    .write_pending_o   (u_write_pending),
    .mem_req_valid_o   (u_mem_req_valid),
    .mem_req_write_o   (u_mem_req_write),
    .mem_req_paddr_w_o (u_mem_req_paddr_w),
    .mem_req_wdata_o   (u_mem_req_wdata),
    .mem_req_ready_i   (u_mem_req_ready),
    .mem_resp_valid_i  (u_mem_resp_valid),
    .mem_resp_good_i   (u_mem_resp_valid && !u_mem_resp_err),
    .mem_resp_good_way_i({4{u_mem_resp_valid && !u_mem_resp_err}}),
    .mem_resp_rdata_i  (u_mem_resp_rdata),
    .mem_resp_err_i    (u_mem_resp_err)
  );

  // Simple backing store for DUT A (4096 cache lines = 256 KiB at 0x8000_0000)
  reg [63:0] unit_mem [0:4095];
  integer    unit_wb_total;
  integer    unit_rd_total;
  reg        unit_mem_busy;
  reg        unit_mem_is_wr;
  reg [11:0] unit_mem_line_idx;
  reg [63:0] unit_mem_wdata64;

  // Capture last DUT A response in a single-driver register
  reg        u_resp_seen;
  reg [63:0] u_resp_latched_data;
  reg        u_resp_latched_err;
  integer    u_resp_cnt;

  initial begin
    unit_wb_total = 0;
    unit_rd_total = 0;
    u_resp_cnt    = 0;
  end

  always @(posedge clk) begin
    u_mem_resp_valid <= 1'b0;
    u_mem_resp_err   <= 1'b0;
    if (!u_rst_n) begin
      u_mem_req_ready <= 1'b1;
      unit_mem_busy   <= 1'b0;
      u_resp_seen     <= 1'b0;
    end else begin
      if (u_resp_valid) begin
        u_resp_seen         <= 1'b1;
        u_resp_latched_data <= u_resp_rdata[63:0];
        u_resp_latched_err  <= u_resp_err;
        u_resp_cnt          <= u_resp_cnt + 1;
      end
      if (unit_mem_busy) begin
        if (unit_mem_is_wr) begin
          unit_mem[unit_mem_line_idx] <= unit_mem_wdata64;
        end else begin
          u_mem_resp_rdata <= {448'd0, unit_mem[unit_mem_line_idx]};
        end
        u_mem_resp_valid <= 1'b1;
        unit_mem_busy    <= 1'b0;
        u_mem_req_ready  <= 1'b1;
      end else if (u_mem_req_valid && u_mem_req_ready) begin
        unit_mem_line_idx <= u_mem_req_paddr_w[17:6];
        unit_mem_is_wr    <= u_mem_req_write;
        unit_mem_wdata64  <= u_mem_req_wdata[63:0];
        unit_mem_busy     <= 1'b1;
        u_mem_req_ready   <= 1'b0;
        if (u_mem_req_write)
          unit_wb_total <= unit_wb_total + 1;
        else
          unit_rd_total <= unit_rd_total + 1;
      end
    end
  end

  // Drive DUT A inputs on negedge clk to avoid posedge race
  task unit_write_line;
    input [39:0] paddr;
    input [63:0] data64;
    integer t;
    begin
      @(negedge clk);
      t = 0;
      while (!u_req_ready && t < 4096) begin
        @(negedge clk);
        t = t + 1;
      end
      u_req_valid   = 1'b1;
      u_req_write   = 1'b1;
      u_req_cbo_op  = `CBO_NONE;
      u_req_source  = 4'd2;
      u_req_paddr_w = paddr[39:2];
      u_req_wdata   = {440'd0, 8'hFF, data64};
      @(negedge clk);
      u_req_valid   = 1'b0;
      // Wait for L2 to finish write-allocate and return to ready
      t = 0;
      while (!u_req_ready && t < 4096) begin
        @(negedge clk);
        t = t + 1;
      end
    end
  endtask

  task unit_read_line;
    input  [39:0] paddr;
    output [63:0] rdata64;
    output        rerr;
    output integer wait_ready_cycles;
    integer start_rcnt;
    integer t;
    begin
      start_rcnt        = u_resp_cnt;
      wait_ready_cycles = 0;
      // Drive request immediately (caller positions us on negedge clk)
      u_req_valid   = 1'b1;
      u_req_write   = 1'b0;
      u_req_cbo_op  = `CBO_NONE;
      u_req_source  = 4'd0;
      u_req_paddr_w = paddr[39:2];
      u_req_wdata   = {CACHE_LINE_BITS{1'b0}};
      while (!u_req_ready && wait_ready_cycles < 4096) begin
        wait_ready_cycles = wait_ready_cycles + 1;
        @(negedge clk);
      end
      // Accepted on upcoming posedge clk; deassert on following negedge
      @(negedge clk);
      u_req_valid = 1'b0;
      t = 0;
      rdata64 = 64'hDEAD_DEAD_DEAD_DEAD;
      rerr    = 1'b1;
      while (u_resp_cnt == start_rcnt && t < 4096) begin
        @(negedge clk);
        t = t + 1;
      end
      if (u_resp_cnt != start_rcnt) begin
        rdata64 = u_resp_latched_data;
        rerr    = u_resp_latched_err;
      end
    end
  endtask

  // ==========================================================================
  // DUT B: Full sukuna_top (CPU + L1 + L2 + AXI4 BIU) (Tests 3 & 4)
  // ==========================================================================
  reg         s_rst_n;
  reg         s_enable;
  reg         s_ddr_ready;

  wire        m_axi_awvalid;
  reg         m_axi_awready;
  wire [63:0] m_axi_awaddr;
  wire [7:0]  m_axi_awid;
  wire [7:0]  m_axi_awlen;
  wire [2:0]  m_axi_awsize;
  wire [1:0]  m_axi_awburst;
  wire        m_axi_awlock;
  wire [3:0]  m_axi_awcache;
  wire [2:0]  m_axi_awprot;
  wire [3:0]  m_axi_awqos;

  wire        m_axi_wvalid;
  reg         m_axi_wready;
  wire [127:0] m_axi_wdata;
  wire [15:0]  m_axi_wstrb;
  wire        m_axi_wlast;

  reg         m_axi_bvalid;
  wire        m_axi_bready;
  reg  [7:0]  m_axi_bid;
  reg  [1:0]  m_axi_bresp;

  wire        m_axi_arvalid;
  reg         m_axi_arready;
  wire [63:0] m_axi_araddr;
  wire [7:0]  m_axi_arid;
  wire [7:0]  m_axi_arlen;
  wire [2:0]  m_axi_arsize;
  wire [1:0]  m_axi_arburst;
  wire        m_axi_arlock;
  wire [3:0]  m_axi_arcache;
  wire [2:0]  m_axi_arprot;
  wire [3:0]  m_axi_arqos;

  reg         m_axi_rvalid;
  wire        m_axi_rready;
  reg  [7:0]  m_axi_rid;
  reg  [127:0] m_axi_rdata;
  reg  [1:0]  m_axi_rresp;
  reg         m_axi_rlast;

  sukuna_top #(
    .RESET_PC(64'h0000_0000_8000_0000)
  ) u_soc_top (
    .clk_i         (clk),
    .rst_ni        (s_rst_n),
    .enable_i      (s_enable),
    .ext_irq_i     (32'd0),
    .m_axi_awvalid (m_axi_awvalid),
    .m_axi_awready (m_axi_awready),
    .m_axi_awaddr  (m_axi_awaddr),
    .m_axi_awid    (m_axi_awid),
    .m_axi_awlen   (m_axi_awlen),
    .m_axi_awsize  (m_axi_awsize),
    .m_axi_awburst (m_axi_awburst),
    .m_axi_awlock  (m_axi_awlock),
    .m_axi_awcache (m_axi_awcache),
    .m_axi_awprot  (m_axi_awprot),
    .m_axi_awqos   (m_axi_awqos),
    .m_axi_wvalid  (m_axi_wvalid),
    .m_axi_wready  (m_axi_wready),
    .m_axi_wdata   (m_axi_wdata),
    .m_axi_wstrb   (m_axi_wstrb),
    .m_axi_wlast   (m_axi_wlast),
    .m_axi_bvalid  (m_axi_bvalid),
    .m_axi_bready  (m_axi_bready),
    .m_axi_bid     (m_axi_bid),
    .m_axi_bresp   (m_axi_bresp),
    .m_axi_arvalid (m_axi_arvalid),
    .m_axi_arready (m_axi_arready),
    .m_axi_araddr  (m_axi_araddr),
    .m_axi_arid    (m_axi_arid),
    .m_axi_arlen   (m_axi_arlen),
    .m_axi_arsize  (m_axi_arsize),
    .m_axi_arburst (m_axi_arburst),
    .m_axi_arlock  (m_axi_arlock),
    .m_axi_arcache (m_axi_arcache),
    .m_axi_arprot  (m_axi_arprot),
    .m_axi_arqos   (m_axi_arqos),
    .m_axi_rvalid  (m_axi_rvalid),
    .m_axi_rready  (m_axi_rready),
    .m_axi_rid     (m_axi_rid),
    .m_axi_rdata   (m_axi_rdata),
    .m_axi_rresp   (m_axi_rresp),
    .m_axi_rlast   (m_axi_rlast)
  );

  // 2 MiB DDR4 model (262144 x 64-bit words = 0x8000_0000 .. 0x801F_FFFF)
  reg [63:0] ddr [0:262143];

  // Single-driver MMIO & AXI instrumentation (written ONLY in always @(posedge clk))
  reg [63:0] mmio_run_mode;      // written only in initial
  reg [63:0] mmio_report_val;    // written only in always
  integer    mmio_done_cnt;      // written only in always
  reg [63:0] mmio_exit_code;     // written only in always
  integer    axi_ddr_aw_total;   // written only in always
  integer    axi_ddr_ar_total;   // written only in always
  integer    soc_cyc_since_rst;  // written only in always (resets on !s_rst_n)
  integer    first_aw_cyc;       // written only in always (resets to -1 on !s_rst_n)
  integer    first_ar_cyc;       // written only in always (resets to -1 on !s_rst_n)

  // AXI4 Read & Write Slave FSM
  reg [1:0]  r_state;
  reg [63:0] r_addr;
  reg [7:0]  r_len;
  reg [2:0]  r_size;
  reg [7:0]  r_beat;
  reg [7:0]  r_id;

  reg [1:0]  w_state;
  reg [63:0] w_addr;
  reg [2:0]  w_size;
  reg [7:0]  w_beat;
  reg [7:0]  w_id;

  function [63:0] ddr_read64;
    input [63:0] addr;
    begin
      if (addr >= 64'h0000_0000_8000_0000 && addr < 64'h0000_0000_8020_0000)
        ddr_read64 = ddr[(addr - 64'h0000_0000_8000_0000) >> 3];
      else if (addr == 64'h0000_0000_1000_0120)
        ddr_read64 = mmio_run_mode;
      else
        ddr_read64 = 64'd0;
    end
  endfunction

  task ddr_write32;
    input [63:0] addr;
    input [31:0] insn;
    integer widx;
    begin
      widx = (addr - 64'h0000_0000_8000_0000) >> 3;
      if (addr[2])
        ddr[widx][63:32] = insn;
      else
        ddr[widx][31:0]  = insn;
    end
  endtask

  reg [63:0] r_base_tmp;
  reg [63:0] w_base_tmp;
  reg [17:0] w_widx0, w_widx1;
  integer    bi;

  initial begin
    mmio_done_cnt    = 0;
    axi_ddr_aw_total = 0;
    axi_ddr_ar_total = 0;
  end

  always @(posedge clk) begin
    if (!s_rst_n || !s_enable) begin
      r_state           <= 2'd0;
      w_state           <= 2'd0;
      m_axi_arready     <= 1'b0;
      m_axi_rvalid      <= 1'b0;
      m_axi_rlast       <= 1'b0;
      m_axi_rresp       <= 2'd0;
      m_axi_rid         <= 8'd0;
      m_axi_rdata       <= 128'd0;
      m_axi_awready     <= 1'b0;
      m_axi_wready      <= 1'b0;
      m_axi_bvalid      <= 1'b0;
      m_axi_bresp       <= 2'd0;
      m_axi_bid         <= 8'd0;
      soc_cyc_since_rst <= 0;
      first_aw_cyc      <= -1;
      first_ar_cyc      <= -1;
    end else begin
      soc_cyc_since_rst <= soc_cyc_since_rst + 1;

      // Track first AW/AR cycles on DDR after reset release
      if (m_axi_awvalid && m_axi_awaddr >= 64'h8000_0000 && m_axi_awaddr < 64'h8020_0000) begin
        if (first_aw_cyc < 0) first_aw_cyc <= soc_cyc_since_rst;
      end
      if (m_axi_arvalid && m_axi_araddr >= 64'h8000_0000 && m_axi_araddr < 64'h8020_0000) begin
        if (first_ar_cyc < 0) first_ar_cyc <= soc_cyc_since_rst;
      end

      // Read Channel
      case (r_state)
        2'd0: begin
          m_axi_rvalid <= 1'b0;
          m_axi_rlast  <= 1'b0;
          if (m_axi_arvalid && m_axi_arready) begin
            r_addr        <= m_axi_araddr;
            r_len         <= m_axi_arlen;
            r_size        <= m_axi_arsize;
            r_id          <= m_axi_arid;
            r_beat        <= 8'd0;
            m_axi_arready <= 1'b0;
            r_state       <= 2'd1;
            if (m_axi_araddr >= 64'h8000_0000 && m_axi_araddr < 64'h8020_0000)
              axi_ddr_ar_total <= axi_ddr_ar_total + 1;
          end else begin
            if (m_axi_arvalid && m_axi_araddr < 64'h8000_0000)
              m_axi_arready <= 1'b1;
            else
              m_axi_arready <= s_ddr_ready;
          end
        end
        2'd1: begin
          r_base_tmp = (r_size == 3'd4) ? ({r_addr[63:4], 4'b0000} + {52'd0, r_beat, 4'b0000})
                                        : {r_addr[63:4], 4'b0000};
          m_axi_rdata  <= {ddr_read64(r_base_tmp + 64'd8), ddr_read64(r_base_tmp)};
          m_axi_rresp  <= 2'd0;
          m_axi_rid    <= r_id;
          m_axi_rvalid <= 1'b1;
          m_axi_rlast  <= (r_beat == r_len);
          r_state      <= 2'd2;
        end
        2'd2: begin
          if (m_axi_rvalid && m_axi_rready) begin
            m_axi_rvalid <= 1'b0;
            m_axi_rlast  <= 1'b0;
            if (r_beat == r_len) begin
              r_state <= 2'd0;
            end else begin
              r_beat  <= r_beat + 8'd1;
              r_state <= 2'd1;
            end
          end
        end
        default: r_state <= 2'd0;
      endcase

      // Write Channel
      case (w_state)
        2'd0: begin
          m_axi_bvalid <= 1'b0;
          m_axi_wready <= 1'b0;
          if (m_axi_awvalid && m_axi_awready) begin
            w_addr        <= m_axi_awaddr;
            w_size        <= m_axi_awsize;
            w_id          <= m_axi_awid;
            w_beat        <= 8'd0;
            m_axi_awready <= 1'b0;
            m_axi_wready  <= 1'b1;
            w_state       <= 2'd1;
            if (m_axi_awaddr >= 64'h8000_0000 && m_axi_awaddr < 64'h8020_0000)
              axi_ddr_aw_total <= axi_ddr_aw_total + 1;
          end else begin
            if (m_axi_awvalid && m_axi_awaddr < 64'h8000_0000)
              m_axi_awready <= 1'b1;
            else
              m_axi_awready <= s_ddr_ready;
          end
        end
        2'd1: begin
          if (m_axi_wvalid && m_axi_wready) begin
            w_base_tmp = (w_size == 3'd4) ? ({w_addr[63:4], 4'b0000} + {52'd0, w_beat, 4'b0000})
                                          : {w_addr[63:4], 4'b0000};
            if (w_base_tmp >= 64'h8000_0000 && w_base_tmp < 64'h8020_0000) begin
              w_widx0 = (w_base_tmp - 64'h8000_0000) >> 3;
              w_widx1 = w_widx0 + 18'd1;
              for (bi = 0; bi < 8; bi = bi + 1) begin
                if (m_axi_wstrb[bi])
                  ddr[w_widx0][bi*8 +: 8] <= m_axi_wdata[bi*8 +: 8];
                if (m_axi_wstrb[bi + 8])
                  ddr[w_widx1][bi*8 +: 8] <= m_axi_wdata[(bi+8)*8 +: 8];
              end
            end else begin
              if (w_base_tmp == 64'h1000_0100) begin
                if (|m_axi_wstrb[7:0])
                  mmio_report_val <= m_axi_wdata[63:0];
                if (|m_axi_wstrb[15:8]) begin
                  mmio_exit_code <= m_axi_wdata[127:64];
                  mmio_done_cnt  <= mmio_done_cnt + 1;
                end
              end
            end
            w_beat <= w_beat + 8'd1;
            if (m_axi_wlast) begin
              m_axi_wready <= 1'b0;
              m_axi_bvalid <= 1'b1;
              m_axi_bresp  <= 2'd0;
              m_axi_bid    <= w_id;
              w_state      <= 2'd2;
            end
          end
        end
        2'd2: begin
          if (m_axi_bvalid && m_axi_bready) begin
            m_axi_bvalid <= 1'b0;
            w_state      <= 2'd0;
          end
        end
        default: w_state <= 2'd0;
      endcase
    end
  end

  // ==========================================================================
  // RV64I Instruction Encoders for Self-Contained SoC Test Program
  // ==========================================================================
  function [31:0] rv_lui;
    input [4:0]  rd;
    input [19:0] imm20;
    rv_lui = {imm20, rd, 7'b0110111};
  endfunction

  function [31:0] rv_addi;
    input [4:0]  rd, rs1;
    input [11:0] imm12;
    rv_addi = {imm12, rs1, 3'b000, rd, 7'b0010011};
  endfunction

  function [31:0] rv_slli;
    input [4:0] rd, rs1;
    input [5:0] shamt;
    rv_slli = {6'b000000, shamt, rs1, 3'b001, rd, 7'b0010011};
  endfunction

  function [31:0] rv_add;
    input [4:0] rd, rs1, rs2;
    rv_add = {7'b0000000, rs2, rs1, 3'b000, rd, 7'b0110011};
  endfunction

  function [31:0] rv_ld;
    input [4:0]  rd, rs1;
    input [11:0] imm12;
    rv_ld = {imm12, rs1, 3'b011, rd, 7'b0000011};
  endfunction

  function [31:0] rv_sd;
    input [4:0]  rs2, rs1;
    input [11:0] imm12;
    rv_sd = {imm12[11:5], rs2, rs1, 3'b011, imm12[4:0], 7'b0100011};
  endfunction

  function [31:0] rv_bne;
    input [4:0]  rs1, rs2;
    input [12:0] off;
    rv_bne = {off[12], off[10:5], rs2, rs1, 3'b001, off[4:1], off[11], 7'b1100011};
  endfunction

  function [31:0] rv_beq;
    input [4:0]  rs1, rs2;
    input [12:0] off;
    rv_beq = {off[12], off[10:5], rs2, rs1, 3'b000, off[4:1], off[11], 7'b1100011};
  endfunction

  function [31:0] rv_bltu;
    input [4:0]  rs1, rs2;
    input [12:0] off;
    rv_bltu = {off[12], off[10:5], rs2, rs1, 3'b110, off[4:1], off[11], 7'b1100011};
  endfunction

  function [31:0] rv_jal;
    input [4:0]  rd;
    input [20:0] off;
    rv_jal = {off[20], off[10:1], off[11], off[19:12], rd, 7'b1101111};
  endfunction

  function [31:0] rv_csrr_mhartid;
    input [4:0] rd;
    rv_csrr_mhartid = {12'hF14, 5'd0, 3'b010, rd, 7'b1110011};
  endfunction

  // Register aliases
  localparam [4:0] R_ZERO = 5'd0;
  localparam [4:0] R_T0   = 5'd5;
  localparam [4:0] R_T1   = 5'd6;
  localparam [4:0] R_T2   = 5'd7;
  localparam [4:0] R_S0   = 5'd8;
  localparam [4:0] R_S1   = 5'd9;
  localparam [4:0] R_S2   = 5'd18;
  localparam [4:0] R_S3   = 5'd19;
  localparam [4:0] R_S4   = 5'd20;
  localparam [4:0] R_S5   = 5'd21;
  localparam [4:0] R_T3   = 5'd28;
  localparam [4:0] R_T4   = 5'd29;

  task load_soc_program;
    reg [63:0] pc;
    integer i;
    begin
      for (i = 0; i < 256; i = i + 1)
        ddr[i] = 64'd0;

      // 0x8000_0000: Entry & park secondary harts
      pc = 64'h8000_0000;
      ddr_write32(pc, rv_csrr_mhartid(R_T0));             pc = pc + 4; // 0x000
      ddr_write32(pc, rv_bne(R_T0, R_ZERO, 13'd24));      pc = pc + 4; // 0x004 -> 0x01C
      ddr_write32(pc, rv_lui(R_S0, 20'h10000));           pc = pc + 4; // 0x008 s0 = 0x1000_0000
      ddr_write32(pc, rv_ld(R_S1, R_S0, 12'h120));        pc = pc + 4; // 0x00C s1 = run_mode
      ddr_write32(pc, rv_addi(R_T0, R_ZERO, 12'd1));      pc = pc + 4; // 0x010
      ddr_write32(pc, rv_beq(R_S1, R_T0, 13'd44));        pc = pc + 4; // 0x014 -> 0x040
      ddr_write32(pc, rv_jal(R_ZERO, 21'd8));             pc = pc + 4; // 0x018 -> 0x020
      ddr_write32(pc, rv_jal(R_ZERO, 21'd0));             pc = pc + 4; // 0x01C park
      ddr_write32(pc, rv_addi(R_T0, R_ZERO, 12'd2));      pc = pc + 4; // 0x020
      ddr_write32(pc, rv_beq(R_S1, R_T0, 13'd124));       pc = pc + 4; // 0x024 -> 0x0A0
      ddr_write32(pc, rv_addi(R_T0, R_ZERO, 12'd3));      pc = pc + 4; // 0x028
      ddr_write32(pc, rv_beq(R_S1, R_T0, 13'd180));       pc = pc + 4; // 0x02C -> 0x0E0
      ddr_write32(pc, rv_addi(R_T0, R_ZERO, 12'd4));      pc = pc + 4; // 0x030
      ddr_write32(pc, rv_beq(R_S1, R_T0, 13'd332));       pc = pc + 4; // 0x034 -> 0x180
      ddr_write32(pc, rv_jal(R_ZERO, 21'd0));             pc = pc + 4; // 0x038

      // Mode 1 (0x8000_0040): Dirty ALL 4 ways of Set 0
      pc = 64'h8000_0040;
      ddr_write32(pc, rv_addi(R_S2, R_ZERO, 12'd1));      pc = pc + 4;
      ddr_write32(pc, rv_slli(R_S2, R_S2, 6'd31));        pc = pc + 4; // 0x8000_0000
      ddr_write32(pc, rv_lui(R_T2, 20'h00010));           pc = pc + 4; // 0x0001_0000
      ddr_write32(pc, rv_lui(R_T1, 20'h11111));           pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T2));          pc = pc + 4; // 0x8001_0000
      ddr_write32(pc, rv_addi(R_T1, R_T1, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T2));          pc = pc + 4; // 0x8002_0000
      ddr_write32(pc, rv_addi(R_T1, R_T1, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T2));          pc = pc + 4; // 0x8003_0000
      ddr_write32(pc, rv_addi(R_T1, R_T1, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T2));          pc = pc + 4; // 0x8004_0000
      ddr_write32(pc, rv_addi(R_T1, R_T1, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, 32'h0FF0_000F);                     pc = pc + 4; // fence
      ddr_write32(pc, rv_sd(R_ZERO, R_S0, 12'h108));      pc = pc + 4; // exit(0)
      ddr_write32(pc, rv_jal(R_ZERO, 21'd0));             pc = pc + 4;

      // Mode 2 (0x8000_00A0): Boot verify (report 0xB007_0001 and exit)
      pc = 64'h8000_00A0;
      ddr_write32(pc, rv_lui(R_T1, 20'h0B007));           pc = pc + 4;
      ddr_write32(pc, rv_slli(R_T1, R_T1, 6'd4));         pc = pc + 4;
      ddr_write32(pc, rv_addi(R_T1, R_T1, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S0, 12'h100));        pc = pc + 4;
      ddr_write32(pc, rv_sd(R_ZERO, R_S0, 12'h108));      pc = pc + 4;
      ddr_write32(pc, rv_jal(R_ZERO, 21'd0));             pc = pc + 4;

      // Mode 3 (0x8000_00E0): Test 4 Run #1 dirty writes
      pc = 64'h8000_00E0;
      ddr_write32(pc, rv_addi(R_S2, R_ZERO, 12'd1));      pc = pc + 4;
      ddr_write32(pc, rv_slli(R_S2, R_S2, 6'd31));        pc = pc + 4;
      ddr_write32(pc, rv_lui(R_T0, 20'h00040));           pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T0));          pc = pc + 4; // 0x8004_0000
      ddr_write32(pc, rv_lui(R_S4, 20'h11110));           pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S3, R_ZERO, 12'd0));      pc = pc + 4;
      ddr_write32(pc, rv_addi(R_T3, R_ZERO, 12'd16));     pc = pc + 4;
      // loop1 (0x0FC):
      ddr_write32(pc, rv_add(R_T1, R_S4, R_S3));          pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S2, R_S2, 12'd64));       pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S3, R_S3, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_bltu(R_S3, R_T3, -13'd16));      pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S2, R_ZERO, 12'd1));      pc = pc + 4;
      ddr_write32(pc, rv_slli(R_S2, R_S2, 6'd31));        pc = pc + 4;
      ddr_write32(pc, rv_lui(R_T0, 20'h00050));           pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T0));          pc = pc + 4; // 0x8005_0000
      ddr_write32(pc, rv_lui(R_S4, 20'h33330));           pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S3, R_ZERO, 12'd0));      pc = pc + 4;
      // loop2 (0x128):
      ddr_write32(pc, rv_add(R_T1, R_S4, R_S3));          pc = pc + 4;
      ddr_write32(pc, rv_sd(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S2, R_S2, 12'd64));       pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S3, R_S3, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_bltu(R_S3, R_T3, -13'd16));      pc = pc + 4;
      ddr_write32(pc, 32'h0FF0_000F);                     pc = pc + 4; // fence
      ddr_write32(pc, rv_sd(R_ZERO, R_S0, 12'h108));      pc = pc + 4; // exit(0)
      ddr_write32(pc, rv_jal(R_ZERO, 21'd0));             pc = pc + 4;

      // Mode 4 (0x8000_0180): Test 4 Run #2 verify (a) + 320 KiB eviction (b)
      pc = 64'h8000_0180;
      ddr_write32(pc, rv_addi(R_S2, R_ZERO, 12'd1));      pc = pc + 4;
      ddr_write32(pc, rv_slli(R_S2, R_S2, 6'd31));        pc = pc + 4;
      ddr_write32(pc, rv_lui(R_T0, 20'h00040));           pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T0));          pc = pc + 4; // 0x8004_0000
      ddr_write32(pc, rv_lui(R_S4, 20'h22220));           pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S1, R_ZERO, 12'd0));      pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S3, R_ZERO, 12'd0));      pc = pc + 4;
      ddr_write32(pc, rv_addi(R_T3, R_ZERO, 12'd16));     pc = pc + 4;
      // loop_chk (0x1A0):
      ddr_write32(pc, rv_ld(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_T2, R_S4, R_S3));          pc = pc + 4;
      ddr_write32(pc, rv_beq(R_T1, R_T2, 13'd8));         pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S1, R_S1, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S2, R_S2, 12'd64));       pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S3, R_S3, 12'd1));        pc = pc + 4;
      ddr_write32(pc, rv_bltu(R_S3, R_T3, -13'd24));      pc = pc + 4;
      ddr_write32(pc, rv_sd(R_S1, R_S0, 12'h100));        pc = pc + 4; // report mismatches
      // (b) 320 KiB eviction sweep (5 tags per set across all 1024 sets)
      ddr_write32(pc, rv_addi(R_S2, R_ZERO, 12'd1));      pc = pc + 4;
      ddr_write32(pc, rv_slli(R_S2, R_S2, 6'd31));        pc = pc + 4;
      ddr_write32(pc, rv_lui(R_T0, 20'h00100));           pc = pc + 4;
      ddr_write32(pc, rv_add(R_S2, R_S2, R_T0));          pc = pc + 4; // 0x8010_0000
      ddr_write32(pc, rv_lui(R_T3, 20'h00010));           pc = pc + 4; // 64 KiB stride
      ddr_write32(pc, rv_add(R_T4, R_S2, R_T3));          pc = pc + 4; // 0x8011_0000
      ddr_write32(pc, rv_addi(R_S5, R_ZERO, 12'd0));      pc = pc + 4;
      // loop_evict (0x1DC):
      ddr_write32(pc, rv_ld(R_T1, R_S2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S5, R_S5, R_T1));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_T2, R_S2, R_T3));          pc = pc + 4;
      ddr_write32(pc, rv_ld(R_T1, R_T2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S5, R_S5, R_T1));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_T2, R_T2, R_T3));          pc = pc + 4;
      ddr_write32(pc, rv_ld(R_T1, R_T2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S5, R_S5, R_T1));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_T2, R_T2, R_T3));          pc = pc + 4;
      ddr_write32(pc, rv_ld(R_T1, R_T2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S5, R_S5, R_T1));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_T2, R_T2, R_T3));          pc = pc + 4;
      ddr_write32(pc, rv_ld(R_T1, R_T2, 12'd0));          pc = pc + 4;
      ddr_write32(pc, rv_add(R_S5, R_S5, R_T1));          pc = pc + 4;
      ddr_write32(pc, rv_addi(R_S2, R_S2, 12'd64));       pc = pc + 4;
      ddr_write32(pc, rv_bltu(R_S2, R_T4, -13'd60));      pc = pc + 4;
      ddr_write32(pc, 32'h0FF0_000F);                     pc = pc + 4; // fence
      ddr_write32(pc, rv_sd(R_ZERO, R_S0, 12'h108));      pc = pc + 4; // exit(0)
      ddr_write32(pc, rv_jal(R_ZERO, 21'd0));             pc = pc + 4;
    end
  endtask

  task run_soc_until_done;
    input  integer max_cycles;
    output integer elapsed;
    output         timed_out;
    integer start_done;
    begin
      start_done = mmio_done_cnt;
      elapsed    = 0;
      timed_out  = 1'b0;
      while (mmio_done_cnt == start_done && elapsed < max_cycles) begin
        @(posedge clk);
        elapsed = elapsed + 1;
      end
      if (mmio_done_cnt == start_done) timed_out = 1'b1;
      repeat (8) @(posedge clk);
    end
  endtask

  // ==========================================================================
  // Main Verification Sequence
  // ==========================================================================
  reg [63:0] rd_val;
  reg        rd_err;
  integer    wait_cycs;
  integer    wait_cycs2;
  integer    start_wb;
  integer    delta_wb;
  integer    start_aw;
  integer    delta_aw;
  integer    elapsed;
  reg        timed_out;
  integer    i;
  integer    ddr_corrupt_cnt;
  integer    ddr_mism_a, ddr_mism_b;

  initial begin
    fail_cnt = 0;

    // Initialize DUT A and DUT B signals with an explicit 1->0 async reset edge before first clk
    u_rst_n       = 1'b1;
    s_rst_n       = 1'b1;
    s_enable      = 1'b1;
    #1;
    u_rst_n       = 1'b0;
    u_req_valid   = 1'b0;
    u_req_write   = 1'b0;
    u_req_cbo_op  = `CBO_NONE;
    u_req_source  = 4'd0;
    u_req_paddr_w = {(PADDR_WIDTH-2){1'b0}};
    u_req_wdata   = {CACHE_LINE_BITS{1'b0}};

    // Initialize DUT B signals (held in reset during Tests 1 & 2)
    s_rst_n       = 1'b0;
    s_enable      = 1'b0;
    s_ddr_ready   = 1'b0;
    mmio_run_mode = 64'd0;

    for (i = 0; i < 4096; i = i + 1)
      unit_mem[i] = 64'h1111_1111_1111_0000 + i;

    // ------------------------------------------------------------------------
    // TEST 1: 1st-cycle request right after reset release while scrubbing
    // ------------------------------------------------------------------------
    $display("\n=== TEST 1: 1st-cycle request after reset release ===");
    test_fail = 0;
    repeat (4) @(negedge clk);
    u_rst_n = 1'b1;
    wait_cycs = 0;
    while (!u_req_ready && wait_cycs < 4096) begin
      wait_cycs = wait_cycs + 1;
      @(negedge clk);
    end
    $display("  [T1] Initial post-reset ready after %0d cycles (expected %0d)", wait_cycs, L2_SETS);

    // Dirty set 0 (0x8000_0000) and set 1023 (0x8000_FFC0)
    unit_write_line(40'h00_8000_0000, 64'hDEAD_BEEF_CAFE_0001);
    unit_write_line(40'h00_8000_FFC0, 64'hDEAD_BEEF_CAFE_1023);

    // Overwrite backing memory with fresh data while dirty lines sit in L2
    unit_mem[0]    = 64'hAAAA_BBBB_CCCC_0001;
    unit_mem[1023] = 64'hAAAA_BBBB_CCCC_1023;

    // Warm reset L2
    @(negedge clk);
    u_rst_n = 1'b0;
    repeat (4) @(negedge clk);
    start_wb = unit_wb_total;
    u_rst_n  = 1'b1;

    // Immediately issue read to set 0 on the VERY FIRST cycle after reset release!
    unit_read_line(40'h00_8000_0000, rd_val, rd_err, wait_cycs);
    delta_wb = unit_wb_total - start_wb;
    $display("  [T1] 1st-cycle req: wait_ready=%0d, wb_cnt=%0d, err=%0d, rdata=0x%016h (exp 0x%016h)",
             wait_cycs, delta_wb, rd_err, rd_val, 64'hAAAA_BBBB_CCCC_0001);

    if (wait_cycs != L2_SETS) begin
      $display("  [T1] FAIL: req_ready_o was NOT held low for full scrub (%0d != %0d)", wait_cycs, L2_SETS);
      test_fail = 1;
    end
    if (delta_wb != 0) begin
      $display("  [T1] FAIL: unexpected DDR writebacks during scrub/read (%0d)", delta_wb);
      test_fail = 1;
    end
    if (rd_err || rd_val !== 64'hAAAA_BBBB_CCCC_0001) begin
      $display("  [T1] FAIL: 1st-cycle request returned stale/wrong data!");
      test_fail = 1;
    end

    // Also verify set 1023 (last set) was scrubbed
    unit_read_line(40'h00_8000_FFC0, rd_val, rd_err, wait_cycs2);
    $display("  [T1] Last-set (1023) req: err=%0d, rdata=0x%016h (exp 0x%016h)",
             rd_err, rd_val, 64'hAAAA_BBBB_CCCC_1023);
    if (rd_err || rd_val !== 64'hAAAA_BBBB_CCCC_1023) begin
      $display("  [T1] FAIL: set 1023 returned stale/wrong data!");
      test_fail = 1;
    end
    if (test_fail) begin
      $display("RESULT TEST 1: FAIL");
      fail_cnt = fail_cnt + 1;
    end else begin
      $display("RESULT TEST 1: PASS");
    end

    // ------------------------------------------------------------------------
    // TEST 2: Mid-scrub reset restart from index 0
    // ------------------------------------------------------------------------
    $display("\n=== TEST 2: Mid-scrub reset restart ===");
    test_fail = 0;

    unit_write_line(40'h00_8000_0000, 64'hBAD0_0000_0000_0000);
    unit_write_line(40'h00_8000_8000, 64'hBAD0_0000_0000_0512);
    unit_write_line(40'h00_8000_FFC0, 64'hBAD0_0000_0000_1023);
    unit_mem[0]    = 64'h2222_0000_0000_0000;
    unit_mem[512]  = 64'h2222_0000_0000_0512;
    unit_mem[1023] = 64'h2222_0000_0000_1023;

    // Reset #1
    @(negedge clk);
    u_rst_n = 1'b0;
    repeat (4) @(negedge clk);
    start_wb = unit_wb_total;
    u_rst_n  = 1'b1;

    // Run 400 cycles partway through scrub
    repeat (400) @(negedge clk);
    delta_wb = unit_wb_total - start_wb;
    $display("  [T2] Mid-scrub at +400 cyc: req_ready=%0d, wb_cnt=%0d", u_req_ready, delta_wb);
    if (u_req_ready) begin
      $display("  [T2] FAIL: req_ready_o went high before scrub finished at cycle 400");
      test_fail = 1;
    end

    // Assert mid-scrub reset #2
    u_rst_n = 1'b0;
    repeat (4) @(negedge clk);
    u_rst_n = 1'b1;

    // Measure full scrub duration after mid-scrub reset
    wait_cycs = 0;
    while (!u_req_ready && wait_cycs < 4096) begin
      wait_cycs = wait_cycs + 1;
      @(negedge clk);
    end
    delta_wb = unit_wb_total - start_wb;
    $display("  [T2] Post-mid-reset scrub duration=%0d cycles (expected %0d), wb_cnt=%0d",
             wait_cycs, L2_SETS, delta_wb);
    if (wait_cycs != L2_SETS) begin
      $display("  [T2] FAIL: scrub did not restart cleanly from index 0 (got %0d, exp %0d)",
               wait_cycs, L2_SETS);
      test_fail = 1;
    end
    if (delta_wb != 0) begin
      $display("  [T2] FAIL: unexpected DDR writebacks during mid-scrub reset (%0d)", delta_wb);
      test_fail = 1;
    end

    // Verify sets 0, 512, 1023 all scrubbed
    unit_read_line(40'h00_8000_0000, rd_val, rd_err, wait_cycs2);
    if (rd_err || rd_val !== 64'h2222_0000_0000_0000) begin
      $display("  [T2] FAIL: set 0 stale (0x%016h)", rd_val);
      test_fail = 1;
    end
    unit_read_line(40'h00_8000_8000, rd_val, rd_err, wait_cycs2);
    if (rd_err || rd_val !== 64'h2222_0000_0000_0512) begin
      $display("  [T2] FAIL: set 512 stale (0x%016h)", rd_val);
      test_fail = 1;
    end
    unit_read_line(40'h00_8000_FFC0, rd_val, rd_err, wait_cycs2);
    if (rd_err || rd_val !== 64'h2222_0000_0000_1023) begin
      $display("  [T2] FAIL: set 1023 stale (0x%016h)", rd_val);
      test_fail = 1;
    end
    if (test_fail) begin
      $display("RESULT TEST 2: FAIL");
      fail_cnt = fail_cnt + 1;
    end else begin
      $display("RESULT TEST 2: PASS");
    end

    // ------------------------------------------------------------------------
    // TEST 3: Dirty L2 -> Reset (DDR-ready-first AND CPU-ready-first) on sukuna_top
    // ------------------------------------------------------------------------
    $display("\n=== TEST 3: Dirty L2 -> Reset (DDR-ready-first & CPU-ready-first) ===");
    load_soc_program();

    // --- 3A: DDR-ready-first ---
    $display("  --- [T3A] DDR-ready-first (DDR ready 50 cycles before CPU reset release) ---");
    test_fail = 0;
    ddr[(64'h1_0000) >> 3] = 64'h0;
    ddr[(64'h2_0000) >> 3] = 64'h0;
    ddr[(64'h3_0000) >> 3] = 64'h0;
    ddr[(64'h4_0000) >> 3] = 64'h0;

    // Prep: Run mode 1 to dirty all 4 ways of Set 0
    mmio_run_mode = 64'd1;
    s_ddr_ready   = 1'b1;
    s_rst_n       = 1'b0;
    s_enable      = 1'b0;
    repeat (8) @(negedge clk);
    s_rst_n       = 1'b1;
    s_enable      = 1'b1;
    run_soc_until_done(20000, elapsed, timed_out);
    $display("  [T3A] Prep run finished in %0d cycles (timed_out=%0d)", elapsed, timed_out);
    if (timed_out) begin
      $display("  [T3A] FAIL: prep run timed out");
      test_fail = 1;
    end

    // Assert reset, clear DDR target snapshot, then release DDR-ready FIRST (50 cycles before CPU)
    @(negedge clk);
    s_rst_n       = 1'b0;
    s_enable      = 1'b0;
    s_ddr_ready   = 1'b0;
    repeat (8) @(negedge clk);
    ddr[(64'h1_0000) >> 3] = 64'h0;
    ddr[(64'h2_0000) >> 3] = 64'h0;
    ddr[(64'h3_0000) >> 3] = 64'h0;
    ddr[(64'h4_0000) >> 3] = 64'h0;
    mmio_run_mode = 64'd2;
    start_aw      = axi_ddr_aw_total;

    s_ddr_ready = 1'b1;
    repeat (50) @(negedge clk);
    s_rst_n  = 1'b1;
    s_enable = 1'b1;
    run_soc_until_done(20000, elapsed, timed_out);
    delta_aw = axi_ddr_aw_total - start_aw;

    ddr_corrupt_cnt = (ddr[64'h1_0000 >> 3] !== 64'd0) +
                      (ddr[64'h2_0000 >> 3] !== 64'd0) +
                      (ddr[64'h3_0000 >> 3] !== 64'd0) +
                      (ddr[64'h4_0000 >> 3] !== 64'd0);
    $display("  [T3A] elapsed=%0d, timed_out=%0d, report=0x%08h, first_ar_cyc=%0d, first_aw_cyc=%0d, aw_cnt=%0d, ddr_corrupt=%0d",
             elapsed, timed_out, mmio_report_val[31:0], first_ar_cyc, first_aw_cyc, delta_aw, ddr_corrupt_cnt);
    if (timed_out || mmio_report_val !== 64'h0000_0000_B007_0001 || delta_aw != 0 || ddr_corrupt_cnt != 0) begin
      $display("  [T3A] FAIL: DDR-ready-first boot had writeback/corruption/timeout!");
      test_fail = 1;
    end
    if (test_fail) begin
      $display("RESULT TEST 3A (DDR-ready-first): FAIL");
      fail_cnt = fail_cnt + 1;
    end else begin
      $display("RESULT TEST 3A (DDR-ready-first): PASS");
    end

    // --- 3B: CPU-ready-first ---
    $display("  --- [T3B] CPU-ready-first (CPU reset released 200 cycles before DDR ready) ---");
    test_fail = 0;
    ddr[(64'h1_0000) >> 3] = 64'h0;
    ddr[(64'h2_0000) >> 3] = 64'h0;
    ddr[(64'h3_0000) >> 3] = 64'h0;
    ddr[(64'h4_0000) >> 3] = 64'h0;

    // Prep: Run mode 1 to dirty all 4 ways of Set 0
    mmio_run_mode = 64'd1;
    s_ddr_ready   = 1'b1;
    s_rst_n       = 1'b0;
    s_enable      = 1'b0;
    repeat (8) @(negedge clk);
    s_rst_n       = 1'b1;
    s_enable      = 1'b1;
    run_soc_until_done(20000, elapsed, timed_out);
    $display("  [T3B] Prep run finished in %0d cycles (timed_out=%0d)", elapsed, timed_out);
    if (timed_out) begin
      $display("  [T3B] FAIL: prep run timed out");
      test_fail = 1;
    end

    // Assert reset, clear DDR target snapshot, then release CPU FIRST while DDR is NOT ready for 200 cycles!
    @(negedge clk);
    s_rst_n       = 1'b0;
    s_enable      = 1'b0;
    s_ddr_ready   = 1'b0;
    repeat (8) @(negedge clk);
    ddr[(64'h1_0000) >> 3] = 64'h0;
    ddr[(64'h2_0000) >> 3] = 64'h0;
    ddr[(64'h3_0000) >> 3] = 64'h0;
    ddr[(64'h4_0000) >> 3] = 64'h0;
    mmio_run_mode = 64'd2;
    start_aw      = axi_ddr_aw_total;

    s_rst_n  = 1'b1;
    s_enable = 1'b1;
    repeat (200) @(negedge clk);
    $display("  [T3B] At +200 cyc (DDR waking up): first_ar_cyc=%0d, first_aw_cyc=%0d, aw_cnt_so_far=%0d",
             first_ar_cyc, first_aw_cyc, axi_ddr_aw_total - start_aw);
    s_ddr_ready = 1'b1;
    run_soc_until_done(20000, elapsed, timed_out);
    delta_aw = axi_ddr_aw_total - start_aw;

    ddr_corrupt_cnt = (ddr[64'h1_0000 >> 3] !== 64'd0) +
                      (ddr[64'h2_0000 >> 3] !== 64'd0) +
                      (ddr[64'h3_0000 >> 3] !== 64'd0) +
                      (ddr[64'h4_0000 >> 3] !== 64'd0);
    $display("  [T3B] elapsed_after_ddr=%0d, timed_out=%0d, report=0x%08h, first_ar_cyc=%0d, first_aw_cyc=%0d, aw_cnt=%0d, ddr_corrupt=%0d",
             elapsed, timed_out, mmio_report_val[31:0], first_ar_cyc, first_aw_cyc, delta_aw, ddr_corrupt_cnt);
    if (timed_out || mmio_report_val !== 64'h0000_0000_B007_0001 || delta_aw != 0 || ddr_corrupt_cnt != 0) begin
      $display("  [T3B] FAIL: CPU-ready-first boot had writeback/corruption/timeout!");
      test_fail = 1;
    end
    if (test_fail) begin
      $display("RESULT TEST 3B (CPU-ready-first): FAIL");
      fail_cnt = fail_cnt + 1;
    end else begin
      $display("RESULT TEST 3B (CPU-ready-first): PASS");
    end

    // ------------------------------------------------------------------------
    // TEST 4: Run #1 -> Halt -> Overwrite Same DDR Addr -> Run #2 + Eviction
    // ------------------------------------------------------------------------
    $display("\n=== TEST 4: Run #1 dirty -> Halt -> Overwrite DDR -> Run #2 + >256KiB Eviction ===");
    test_fail = 0;

    for (i = 0; i < 16; i = i + 1) begin
      ddr[(64'h4_0000 + i*64) >> 3] = 64'd0;
      ddr[(64'h5_0000 + i*64) >> 3] = 64'd0;
    end

    // Run #1: write 16 dirty lines at 0x8004_0000 and 16 dirty lines at 0x8005_0000
    mmio_run_mode = 64'd3;
    s_ddr_ready   = 1'b1;
    @(negedge clk);
    s_rst_n       = 1'b0;
    s_enable      = 1'b0;
    repeat (8) @(negedge clk);
    s_rst_n       = 1'b1;
    s_enable      = 1'b1;
    run_soc_until_done(50000, elapsed, timed_out);
    $display("  [T4] Run #1 done in %0d cycles (timed_out=%0d)", elapsed, timed_out);
    if (timed_out) begin
      $display("  [T4] FAIL: Run #1 timed out");
      test_fail = 1;
    end

    // Halt / Reset CPU
    @(negedge clk);
    s_enable = 1'b0;
    s_rst_n  = 1'b0;
    repeat (8) @(negedge clk);

    // Host overwrites the SAME DDR addresses with Run #2 image
    for (i = 0; i < 16; i = i + 1) begin
      ddr[(64'h4_0000 + i*64) >> 3] = 64'h0000_0000_2222_0000 + i;
      ddr[(64'h5_0000 + i*64) >> 3] = 64'h0000_0000_4444_0000 + i;
    end

    // Run #2: (a) read 0x8004_0000..0x8004_03FF, (b) read 320 KiB at 0x8010_0000..0x8014_FFC0
    mmio_run_mode = 64'd4;
    start_aw      = axi_ddr_aw_total;
    s_rst_n       = 1'b1;
    s_enable      = 1'b1;
    run_soc_until_done(500000, elapsed, timed_out);
    delta_aw = axi_ddr_aw_total - start_aw;

    // Check (a): CPU read mismatches on 0x8004_0000
    $display("  [T4a] Run #2 CPU read mismatches on overwritten DDR: %0d/16 (expected 0)", mmio_report_val);
    if (timed_out || mmio_report_val != 64'd0) begin
      $display("  [T4a] FAIL: CPU read stale Run #1 data instead of Run #2 image!");
      test_fail = 1;
    end

    // Check (b): After 320 KiB eviction sweep, verify DDR still has exact Run #2 image
    ddr_mism_a = 0;
    ddr_mism_b = 0;
    for (i = 0; i < 16; i = i + 1) begin
      if (ddr[(64'h4_0000 + i*64) >> 3] !== (64'h0000_0000_2222_0000 + i))
        ddr_mism_a = ddr_mism_a + 1;
      if (ddr[(64'h5_0000 + i*64) >> 3] !== (64'h0000_0000_4444_0000 + i))
        ddr_mism_b = ddr_mism_b + 1;
    end
    $display("  [T4b] Post-320KiB-eviction DDR check: aw_cnt=%0d, ddr_0x8004_mism=%0d/16, ddr_0x8005_mism=%0d/16 (elapsed=%0d)",
             delta_aw, ddr_mism_a, ddr_mism_b, elapsed);
    if (timed_out || delta_aw != 0 || ddr_mism_a != 0 || ddr_mism_b != 0) begin
      $display("  [T4b] FAIL: Stale Run #1 dirty eviction corrupted Run #2 DDR image!");
      test_fail = 1;
    end

    if (test_fail) begin
      $display("RESULT TEST 4: FAIL");
      fail_cnt = fail_cnt + 1;
    end else begin
      $display("RESULT TEST 4: PASS");
    end

    // Summary
    $display("\n============================================================");
    if (fail_cnt == 0) begin
      $display("ALL TESTS PASSED (0 failures)");
      $finish;
    end else begin
      $display("TESTS FAILED (%0d test group(s) failed)", fail_cnt);
      $fatal(1, "L2 reset scrub verification failed");
    end
  end

endmodule

`default_nettype wire
