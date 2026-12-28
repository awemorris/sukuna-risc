// 4-state Icarus Verilog boot and X-propagation testbench for sukuna_top.
// Leaves all DUT internal registers at their default 'bx initial state,
// verifies AXI control/address/write-data and committed retires remain free
// of X/Z, and checks that both harts retire instructions and exit cleanly.

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module tb_iverilog_xprop;

  reg clk;
  initial clk = 1'b0;
  always #5 clk = ~clk;

  reg         rst_n;
  reg         enable;
  reg  [31:0] ext_irq;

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
  ) u_dut (
    .clk_i         (clk),
    .rst_ni        (rst_n),
    .enable_i      (enable),
    .ext_irq_i     (ext_irq),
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

  // 128 KiB RAM at 0x8000_0000 .. 0x8001_FFFF (32768 x 32-bit words)
  localparam RAM_WORDS = 32768;
  reg [31:0] ram [0:RAM_WORDS-1];

  function [63:0] ram_rd64;
    input [63:0] addr;
    reg [31:0] idx;
    begin
      if (addr >= 64'h8000_0000 && addr < 64'h8002_0000) begin
        idx = (addr - 64'h8000_0000) >> 2;
        ram_rd64 = {ram[idx + 1], ram[idx]};
      end else begin
        ram_rd64 = 64'd0;
      end
    end
  endfunction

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

  reg        done;
  reg [63:0] exit_code;
  reg [63:0] report_val;
  integer    cycles;
  integer    x_errs;
  integer    h0_ret;
  integer    h1_ret;
  integer    max_cycles;

  reg [63:0] r_base;
  reg [63:0] w_base;
  reg [31:0] w_widx;
  integer    bi;

  // Hierarchical retire and writeback taps
  wire [1:0]  h0_ret_cnt = u_dut.u_core.gen_threads[0].u_thread.u_wb.retired_cnt_o;
  wire [1:0]  h1_ret_cnt = u_dut.u_core.gen_threads[1].u_thread.u_wb.retired_cnt_o;
  wire        h0_rf_we0  = u_dut.u_core.gen_threads[0].u_thread.u_wb.rf_wen_p0_o;
  wire [63:0] h0_rf_wd0  = u_dut.u_core.gen_threads[0].u_thread.u_wb.rf_wdata_p0_o;
  wire        h0_rf_we1  = u_dut.u_core.gen_threads[0].u_thread.u_wb.rf_wen_p1_o;
  wire [63:0] h0_rf_wd1  = u_dut.u_core.gen_threads[0].u_thread.u_wb.rf_wdata_p1_o;
  wire        h0_fp_we   = u_dut.u_core.gen_threads[0].u_thread.u_wb.fpr_wen_o;
  wire [63:0] h0_fp_wd   = u_dut.u_core.gen_threads[0].u_thread.u_wb.fpr_wdata_o;
  wire        h1_rf_we0  = u_dut.u_core.gen_threads[1].u_thread.u_wb.rf_wen_p0_o;
  wire [63:0] h1_rf_wd0  = u_dut.u_core.gen_threads[1].u_thread.u_wb.rf_wdata_p0_o;
  wire        h1_rf_we1  = u_dut.u_core.gen_threads[1].u_thread.u_wb.rf_wen_p1_o;
  wire [63:0] h1_rf_wd1  = u_dut.u_core.gen_threads[1].u_thread.u_wb.rf_wdata_p1_o;

  reg rst_released;

  always @(posedge clk) begin
    if (!rst_n) begin
      r_state       <= 2'd0;
      w_state       <= 2'd0;
      m_axi_arready <= 1'b0;
      m_axi_rvalid  <= 1'b0;
      m_axi_rlast   <= 1'b0;
      m_axi_rresp   <= 2'd0;
      m_axi_rid     <= 8'd0;
      m_axi_rdata   <= 128'd0;
      m_axi_awready <= 1'b0;
      m_axi_wready  <= 1'b0;
      m_axi_bvalid  <= 1'b0;
      m_axi_bresp   <= 2'd0;
      m_axi_bid     <= 8'd0;
    end else begin
      cycles <= cycles + 1;

      // Check AXI control outputs are never X/Z
      if ((m_axi_awvalid !== 1'b0 && m_axi_awvalid !== 1'b1) ||
          (m_axi_wvalid  !== 1'b0 && m_axi_wvalid  !== 1'b1) ||
          (m_axi_bready  !== 1'b0 && m_axi_bready  !== 1'b1) ||
          (m_axi_arvalid !== 1'b0 && m_axi_arvalid !== 1'b1) ||
          (m_axi_rready  !== 1'b0 && m_axi_rready  !== 1'b1)) begin
        if (x_errs < 10)
          $display("XPROP FAIL cyc=%0d: AXI valid/ready X/Z aw=%b w=%b b=%b ar=%b r=%b",
                   cycles, m_axi_awvalid, m_axi_wvalid, m_axi_bready, m_axi_arvalid, m_axi_rready);
        x_errs <= x_errs + 1;
      end

      if (m_axi_arvalid === 1'b1) begin
        if (^m_axi_araddr === 1'bx || ^m_axi_arlen === 1'bx ||
            ^m_axi_arsize === 1'bx || ^m_axi_arburst === 1'bx) begin
          if (x_errs < 10)
            $display("XPROP FAIL cyc=%0d: AXI AR payload X addr=%h len=%h size=%h",
                     cycles, m_axi_araddr, m_axi_arlen, m_axi_arsize);
          x_errs <= x_errs + 1;
        end
      end

      if (m_axi_awvalid === 1'b1) begin
        if (^m_axi_awaddr === 1'bx || ^m_axi_awlen === 1'bx ||
            ^m_axi_awsize === 1'bx || ^m_axi_awburst === 1'bx) begin
          if (x_errs < 10)
            $display("XPROP FAIL cyc=%0d: AXI AW payload X addr=%h len=%h size=%h",
                     cycles, m_axi_awaddr, m_axi_awlen, m_axi_awsize);
          x_errs <= x_errs + 1;
        end
      end

      if (m_axi_wvalid === 1'b1) begin
        if (^m_axi_wstrb === 1'bx || (m_axi_wlast !== 1'b0 && m_axi_wlast !== 1'b1)) begin
          if (x_errs < 10)
            $display("XPROP FAIL cyc=%0d: AXI W ctrl X wstrb=%h wlast=%b",
                     cycles, m_axi_wstrb, m_axi_wlast);
          x_errs <= x_errs + 1;
        end else begin
          for (bi = 0; bi < 16; bi = bi + 1) begin
            if (m_axi_wstrb[bi] === 1'b1 && (^m_axi_wdata[bi*8 +: 8] === 1'bx)) begin
              if (x_errs < 10)
                $display("XPROP FAIL cyc=%0d: AXI W data byte %0d X wdata=%h wstrb=%h",
                         cycles, bi, m_axi_wdata, m_axi_wstrb);
              x_errs <= x_errs + 1;
            end
          end
        end
      end

      // Check retire counts and writeback data are never X/Z
      if (^h0_ret_cnt === 1'bx || ^h1_ret_cnt === 1'bx) begin
        if (x_errs < 10)
          $display("XPROP FAIL cyc=%0d: retired_cnt X h0=%b h1=%b", cycles, h0_ret_cnt, h1_ret_cnt);
        x_errs <= x_errs + 1;
      end else begin
        h0_ret <= h0_ret + h0_ret_cnt;
        h1_ret <= h1_ret + h1_ret_cnt;
      end

      if ((h0_rf_we0 === 1'b1 && ^h0_rf_wd0 === 1'bx) ||
          (h0_rf_we1 === 1'b1 && ^h0_rf_wd1 === 1'bx) ||
          (h0_fp_we  === 1'b1 && ^h0_fp_wd  === 1'bx) ||
          (h1_rf_we0 === 1'b1 && ^h1_rf_wd0 === 1'bx) ||
          (h1_rf_we1 === 1'b1 && ^h1_rf_wd1 === 1'bx)) begin
        if (x_errs < 10)
          $display("XPROP FAIL cyc=%0d: WB data X h0_we0=%b(%h) h0_we1=%b(%h) h0_fp=%b(%h) h1_we0=%b(%h) h1_we1=%b(%h)",
                   cycles, h0_rf_we0, h0_rf_wd0, h0_rf_we1, h0_rf_wd1,
                   h0_fp_we, h0_fp_wd, h1_rf_we0, h1_rf_wd0, h1_rf_we1, h1_rf_wd1);
        x_errs <= x_errs + 1;
      end

      // AXI Read slave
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
          end else begin
            m_axi_arready <= 1'b1;
          end
        end
        2'd1: begin
          r_base = (r_size == 3'd4) ? ({r_addr[63:4], 4'b0000} + {52'd0, r_beat, 4'b0000})
                                    : {r_addr[63:4], 4'b0000};
          m_axi_rdata  <= {ram_rd64(r_base + 64'd8), ram_rd64(r_base)};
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

      // AXI Write slave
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
          end else begin
            m_axi_awready <= 1'b1;
          end
        end
        2'd1: begin
          if (m_axi_wvalid && m_axi_wready) begin
            w_base = (w_size == 3'd4) ? ({w_addr[63:4], 4'b0000} + {52'd0, w_beat, 4'b0000})
                                      : {w_addr[63:4], 4'b0000};
            if (w_base >= 64'h8000_0000 && w_base < 64'h8002_0000) begin
              w_widx = (w_base - 64'h8000_0000) >> 2;
              for (bi = 0; bi < 16; bi = bi + 1) begin
                if (m_axi_wstrb[bi])
                  ram[w_widx + (bi >> 2)][(bi & 3)*8 +: 8] <= m_axi_wdata[bi*8 +: 8];
              end
            end else if (w_base == 64'h1000_0100) begin
              if (|m_axi_wstrb[7:0]) begin
                report_val <= m_axi_wdata[63:0];
                $display("R %016h", m_axi_wdata[63:0]);
              end
              if (|m_axi_wstrb[15:8]) begin
                exit_code <= m_axi_wdata[127:64];
                done      <= 1'b1;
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

  reg [1023:0] hex_path;
  integer i;

  initial begin
    for (i = 0; i < RAM_WORDS; i = i + 1)
      ram[i] = 32'd0;

    if (!$value$plusargs("hex=%s", hex_path)) begin
      $display("ERROR: pass +hex=<32-bit-word-hex-file>");
      $fatal(1);
    end
    $readmemh(hex_path, ram);

    if (!$value$plusargs("max=%d", max_cycles))
      max_cycles = 10000;

    rst_n        = 1'b0;
    enable       = 1'b1;
    ext_irq      = 32'd0;
    done         = 1'b0;
    exit_code    = 64'hFFFF_FFFF_FFFF_FFFF;
    report_val   = 64'd0;
    cycles       = 0;
    x_errs       = 0;
    h0_ret       = 0;
    h1_ret       = 0;
    rst_released = 1'b0;

    repeat (8) @(negedge clk);
    rst_n        = 1'b1;
    rst_released = 1'b1;

    while (!done && cycles < max_cycles) begin
      @(posedge clk);
    end

    repeat (4) @(posedge clk);

    if (!done) begin
      $display("IVERILOG XPROP FAIL: TIMEOUT after %0d cycles (h0_ret=%0d h1_ret=%0d x_errs=%0d)",
               cycles, h0_ret, h1_ret, x_errs);
      $fatal(1);
    end
    if (exit_code !== 64'd0) begin
      $display("IVERILOG XPROP FAIL: exit_code=%0h report=%0h (cycles=%0d h0_ret=%0d h1_ret=%0d x_errs=%0d)",
               exit_code, report_val, cycles, h0_ret, h1_ret, x_errs);
      $fatal(1);
    end
    if (x_errs != 0) begin
      $display("IVERILOG XPROP FAIL: %0d X-propagation errors (cycles=%0d h0_ret=%0d h1_ret=%0d)",
               x_errs, cycles, h0_ret, h1_ret);
      $fatal(1);
    end
    if (h0_ret == 0 || h1_ret == 0) begin
      $display("IVERILOG XPROP FAIL: expected retires on both harts (h0_ret=%0d h1_ret=%0d)",
               h0_ret, h1_ret);
      $fatal(1);
    end

    $display("IVERILOG XPROP PASS: cycles=%0d h0_ret=%0d h1_ret=%0d report=%016h x_errs=0",
             cycles, h0_ret, h1_ret, report_val);
    $finish;
  end

endmodule
