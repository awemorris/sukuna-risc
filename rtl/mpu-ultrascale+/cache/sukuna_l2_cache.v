// ============================================================================
// Sukuna-RISC: Parametric N-Way Set Associative Shared L2 Cache (Verilog 2005)
// UltraScale+ Optimized:
//   - Default 256KB 4-way (128 sets x 4 ways x 64B)
//   - Strictly Inclusive of L1D/L1I (eviction back-invalidation)
//   - Sub-line write-back for L1D Write-Through Store Buffer drains
//   - Single shared 512-bit write-data & 64-bit byte-strobe bus across all ways
//   - Data BRAM uses am_bram_sdp_be(PIPE=2) with DOB_REG enabled
//   - Clean dirty eviction handshake (waits for AXI write B-resp before refill)
//   - Per-way index/read-enable FFs drive tag BRAMs; per-bank FFs drive data BRAMs
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_l2_cache #(
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS,  // 512 bits = 64 bytes
  parameter CACHE_SIZE      = `L2_SIZE_BYTES,    // 262144 bytes = 256 KB
  parameter WAYS            = `L2_WAYS           // Default 4
)(
  input  wire                       clk_i,
  input  wire                       rst_ni,

  // Request from L2 Arbiter (Word-aligned: bits [1:0] omitted)
  input  wire                       req_valid_i,
  input  wire                       req_write_i,
  input  wire [1:0]                 req_cbo_op_i,
  input  wire [3:0]                 req_source_i,
  input  wire [PADDR_WIDTH-1:2]     req_paddr_w_i,
  input  wire [CACHE_LINE_BITS-1:0] req_wdata_i,
  output wire                       req_ready_o,

  output reg                        resp_valid_o,
  output reg  [3:0]                 resp_source_o,
  output reg  [CACHE_LINE_BITS-1:0] resp_rdata_o,
  output reg                        resp_err_o,

  // Inclusive L2 Eviction Back-Invalidation Port
  output reg                        back_inv_valid_o,
  output reg  [PADDR_WIDTH-1:2]     back_inv_paddr_w_o,
  output wire                       write_pending_o,
  output wire [3:0]                 write_source_o,     // requester of write_pending_o

  // Interface to External Memory Controller (AXI4 BIU)
  output reg                        mem_req_valid_o,
  output reg                        mem_req_write_o,
  output reg  [PADDR_WIDTH-1:2]     mem_req_paddr_w_o,
  output reg  [CACHE_LINE_BITS-1:0] mem_req_wdata_o,
  input  wire                       mem_req_ready_i,
  input  wire                       mem_resp_valid_i,
  input  wire                       mem_resp_good_i,
  input  wire [WAYS-1:0]            mem_resp_good_way_i,
  input  wire [CACHE_LINE_BITS-1:0] mem_resp_rdata_i,
  input  wire                       mem_resp_err_i
);

  // --------------------------------------------------------------------------
  // Cache Geometry
  // --------------------------------------------------------------------------
  localparam SETS        = CACHE_SIZE / (WAYS * 64);
  localparam INDEX_BITS  = (SETS <= 64)   ? 6  :
                           (SETS <= 128)  ? 7  :
                           (SETS <= 256)  ? 8  :
                           (SETS <= 512)  ? 9  :
                           (SETS <= 1024) ? 10 : 11;
  localparam OFFSET_BITS = 6;
  localparam TAG_WIDTH   = PADDR_WIDTH - INDEX_BITS - OFFSET_BITS;
  localparam WAY_BITS    = (WAYS <= 2)  ? 1 :
                           (WAYS <= 4)  ? 2 :
                           (WAYS <= 8)  ? 3 : 4;
  localparam integer MAX_WAY_IDX  = WAYS - 1;
  localparam integer LAST_SET_IDX = SETS - 1;

  // --------------------------------------------------------------------------
  // State Machine
  // --------------------------------------------------------------------------
  localparam [3:0] S_IDLE        = 4'd0;
  localparam [3:0] S_READ        = 4'd1;
  localparam [3:0] S_COMPARE     = 4'd2;
  localparam [3:0] S_ACTION      = 4'd3;
  localparam [3:0] S_EVICT       = 4'd4;
  localparam [3:0] S_EVICT_WAIT  = 4'd5;
  localparam [3:0] S_REFILL      = 4'd6;
  localparam [3:0] S_CBO_WB      = 4'd7;
  localparam [3:0] S_CBO_WB_WAIT = 4'd8;
  localparam [3:0] S_CBO_SYNC    = 4'd9;
  localparam [3:0] S_INIT        = 4'd10;

  reg [3:0]             state_q;
  reg [WAY_BITS-1:0]    victim_ptr_q;

  // Latched Request Registers
  reg                   req_write_q;
  reg [1:0]             req_cbo_op_q;
  reg [3:0]             req_src_q;
  reg [INDEX_BITS-1:0]  req_idx_q;
  reg [TAG_WIDTH-1:0]   req_tag_q;
  reg [2:0]             req_dw_q;
  reg [7:0]             req_be_q;
  reg [63:0]            req_wdata64_q;

  // Registered Tag Comparison & Victim Metadata (S_COMPARE -> S_ACTION)
  reg [WAYS-1:0]        way_hit_q;
  reg [WAYS-1:0]        way_dirty_q;
  reg                   victim_valid_q;
  reg                   victim_dirty_q;
  reg [TAG_WIDTH-1:0]   victim_tag_q;
  reg [1:0]             cbo_sync_cnt_q;

  wire hit       = |way_hit_q;
  wire hit_dirty = |(way_hit_q & way_dirty_q);
  wire is_cbo    = (req_cbo_op_q != `CBO_NONE);

  assign req_ready_o     = (state_q == S_IDLE);
  assign write_pending_o = (state_q != S_IDLE) && (state_q != S_INIT) && (req_write_q || is_cbo);
  assign write_source_o  = req_src_q;

  wire [WAY_BITS-1:0] victim_ptr_next =
    (victim_ptr_q == MAX_WAY_IDX[WAY_BITS-1:0]) ? {WAY_BITS{1'b0}} : (victim_ptr_q + 1'b1);

  // --------------------------------------------------------------------------
  // Shared Write Data & Byte-Strobe Bus (ONE 512-bit merge shared across WAYS)
  // --------------------------------------------------------------------------
  reg [63:0] subline_strb64;
  always @(*) begin
    subline_strb64 = 64'd0;
    if (req_write_q)
      subline_strb64[req_dw_q*8 +: 8] = req_be_q;
  end

  wire is_init_scrub = (state_q == S_INIT);
  wire is_refill_wr  = (state_q == S_REFILL) && mem_resp_good_i;
  wire is_hit_wr_pre = (state_q == S_ACTION) && !is_cbo && req_write_q;
  wire is_cbo_tag_wr = (state_q == S_ACTION) && is_cbo && hit &&
                       ((req_cbo_op_q != `CBO_CLEAN) || hit_dirty);

  wire [63:0] shared_wstrb = is_refill_wr ? 64'hFFFF_FFFF_FFFF_FFFF : subline_strb64;

  // Unified 512-bit byte-merge bus (for both Write-Hit and Write-Allocate Refill)
  wire [CACHE_LINE_BITS-1:0] shared_wdata;
  genvar mb;
  generate
    for (mb = 0; mb < 64; mb = mb + 1) begin : gen_bmerge
      localparam integer DW_B = mb % 8;
      assign shared_wdata[mb*8 +: 8] =
        subline_strb64[mb] ? req_wdata64_q[DW_B*8 +: 8] : mem_resp_rdata_i[mb*8 +: 8];
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Tag (BRAM) and Data (4x128-bit BRAM w/ DOB_REG PIPE=2) Arrays
  // --------------------------------------------------------------------------
  wire [TAG_WIDTH+1:0]       tag_rdata     [0:WAYS-1]; // {dirty, valid, tag}
  wire [CACHE_LINE_BITS-1:0] data_rdata    [0:WAYS-1];
  wire [WAYS-1:0]            way_tag_match;
  wire [WAYS-1:0]            way_dirty_raw;

  wire ram_ren = (state_q == S_READ);
  wire [WAYS-1:0]   eq_way_idx_ok;
  wire [WAYS-1:0]   eq_way_ren_ok;
  wire [WAYS*4-1:0] eq_bank_idx_ok;
  wire [WAYS*4-1:0] eq_bank_ren_ok;

  genvar w, gb;
  generate
    for (w = 0; w < WAYS; w = w + 1) begin : gen_l2way
      // Per-way replicas of req_idx_q and (state_q == S_READ) driving the tag BRAM.
      (* dont_touch = "true" *) reg [INDEX_BITS-1:0] req_idx_way_q;
      (* dont_touch = "true" *) reg                  ram_ren_way_q;

      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          req_idx_way_q <= {INDEX_BITS{1'b0}};
          ram_ren_way_q <= 1'b0;
        end else begin
          ram_ren_way_q <= (state_q == S_IDLE) && req_valid_i;
          if (state_q == S_INIT) begin
            if (req_idx_way_q == LAST_SET_IDX[INDEX_BITS-1:0]) begin
              req_idx_way_q <= {INDEX_BITS{1'b0}};
            end else begin
              req_idx_way_q <= req_idx_way_q + {{(INDEX_BITS-1){1'b0}}, 1'b1};
            end
          end else if ((state_q == S_IDLE) && req_valid_i) begin
            req_idx_way_q <= req_paddr_w_i[5+INDEX_BITS:6];
          end
        end
      end

      assign eq_way_idx_ok[w] = (req_idx_way_q == req_idx_q);
      assign eq_way_ren_ok[w] = (ram_ren_way_q == ram_ren);

      // way_hit_q[w] implies hit, so is_hit_wr_pre && way_hit_q[w] is equivalent to is_hit_wr && way_hit_q[w].
      // mem_resp_good_way_i[w] enters directly into the final BRAM write-enable combine.
      wire way_refill_pre = (state_q == S_REFILL) && (victim_ptr_q == w[WAY_BITS-1:0]);
      wire way_hit_wen    = is_hit_wr_pre && way_hit_q[w];
      wire way_cbo_wen    = is_cbo_tag_wr && way_hit_q[w];
      wire way_data_wen   = (way_refill_pre && mem_resp_good_way_i[w]) || way_hit_wen;
      wire way_tag_wen    = way_data_wen || way_cbo_wen || is_init_scrub;
      wire tag_new_dirty  = (is_init_scrub || way_cbo_wen) ? 1'b0 : (way_hit_wen || req_write_q);
      wire tag_new_valid  = is_init_scrub ? 1'b0 : (way_cbo_wen ? (req_cbo_op_q == `CBO_CLEAN) : 1'b1);

      am_bram_sdp #(
        .W        (TAG_WIDTH + 2),
        .ADDR_W   (INDEX_BITS),
        .INIT_ZERO(1)
      ) u_l2_tag_ram (
        .clk  (clk_i),
        .we   (way_tag_wen),
        .waddr(req_idx_way_q),
        .wdata({tag_new_dirty, tag_new_valid, req_tag_q}),
        .re   (ram_ren_way_q),
        .raddr(req_idx_way_q),
        .rdata(tag_rdata[w])
      );

      // 4 x 128-bit Data BRAMs with PIPE=2 (DOB_REG enabled)
      for (gb = 0; gb < 4; gb = gb + 1) begin : gen_dbank
        // Per-bank replicas of req_idx_q and (state_q == S_READ) driving this data BRAM bank.
        (* dont_touch = "true" *) reg [INDEX_BITS-1:0] req_idx_bank_q;
        (* dont_touch = "true" *) reg                  ram_ren_bank_q;

        always @(posedge clk_i or negedge rst_ni) begin
          if (!rst_ni) begin
            req_idx_bank_q <= {INDEX_BITS{1'b0}};
            ram_ren_bank_q <= 1'b0;
          end else begin
            ram_ren_bank_q <= (state_q == S_IDLE) && req_valid_i;
            if (state_q == S_INIT) begin
              if (req_idx_bank_q == LAST_SET_IDX[INDEX_BITS-1:0]) begin
                req_idx_bank_q <= {INDEX_BITS{1'b0}};
              end else begin
                req_idx_bank_q <= req_idx_bank_q + {{(INDEX_BITS-1){1'b0}}, 1'b1};
              end
            end else if ((state_q == S_IDLE) && req_valid_i) begin
              req_idx_bank_q <= req_paddr_w_i[5+INDEX_BITS:6];
            end
          end
        end

        assign eq_bank_idx_ok[w*4 + gb] = (req_idx_bank_q == req_idx_q);
        assign eq_bank_ren_ok[w*4 + gb] = (ram_ren_bank_q == ram_ren);

        am_bram_sdp_be #(
          .W        (128),
          .AW       (INDEX_BITS),
          .DEPTH    (SETS),
          .WE_W     (16),
          .PIPE     (2),
          .INIT_ZERO(1)
        ) u_l2_data_bank (
          .clk  (clk_i),
          .we   (way_data_wen),
          .wstrb(shared_wstrb[gb*16 +: 16]),
          .waddr(req_idx_bank_q),
          .wdata(shared_wdata[gb*128 +: 128]),
          .re   (ram_ren_bank_q),
          .raddr(req_idx_bank_q),
          .rdata(data_rdata[w][gb*128 +: 128])
        );
      end

      assign way_tag_match[w] = ({tag_rdata[w][TAG_WIDTH], tag_rdata[w][TAG_WIDTH-1:0]} == {1'b1, req_tag_q});
      assign way_dirty_raw[w] = tag_rdata[w][TAG_WIDTH+1];
    end
  endgenerate

  // Single Shared 512-bit Way Read Mux (computed in S_ACTION from registered way_hit_q & victim_ptr_q)
  reg [WAY_BITS-1:0] hit_way_idx_q;
  integer hi;
  always @(*) begin
    hit_way_idx_q = {WAY_BITS{1'b0}};
    for (hi = 0; hi < WAYS; hi = hi + 1) begin
      if (way_hit_q[hi])
        hit_way_idx_q = hi[WAY_BITS-1:0];
    end
  end

  wire [WAY_BITS-1:0]        sel_way_act = hit ? hit_way_idx_q : victim_ptr_q;
  wire [CACHE_LINE_BITS-1:0] selected_line_mux;
  genvar sb;
  generate
    for (sb = 0; sb < 4; sb = sb + 1) begin : gen_sel_bank
      (* keep = "true", max_fanout = 16 *) wire [WAY_BITS-1:0] sel_way_bank = sel_way_act;
      assign selected_line_mux[sb*128 +: 128] = data_rdata[sel_way_bank][sb*128 +: 128];
    end
  endgenerate
  wire [PADDR_WIDTH-1:2]     vic_paddr_w       = {victim_tag_q, req_idx_q, 4'b0000};
  wire [PADDR_WIDTH-1:2]     ref_paddr_w       = {req_tag_q, req_idx_q, 4'b0000};

  // --------------------------------------------------------------------------
  // Main Control FSM
  // --------------------------------------------------------------------------
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q            <= S_INIT;
      victim_ptr_q       <= {WAY_BITS{1'b0}};
      req_write_q        <= 1'b0;
      req_cbo_op_q       <= `CBO_NONE;
      req_src_q          <= 4'd0;
      req_idx_q          <= {INDEX_BITS{1'b0}};
      req_tag_q          <= {TAG_WIDTH{1'b0}};
      req_dw_q           <= 3'd0;
      req_be_q           <= 8'd0;
      req_wdata64_q      <= 64'd0;
      way_hit_q          <= {WAYS{1'b0}};
      way_dirty_q        <= {WAYS{1'b0}};
      victim_valid_q     <= 1'b0;
      victim_dirty_q     <= 1'b0;
      victim_tag_q       <= {TAG_WIDTH{1'b0}};
      cbo_sync_cnt_q     <= 2'd0;
      resp_valid_o       <= 1'b0;
      resp_source_o      <= 4'd0;
      resp_rdata_o       <= {CACHE_LINE_BITS{1'b0}};
      resp_err_o         <= 1'b0;
      back_inv_valid_o   <= 1'b0;
      back_inv_paddr_w_o <= {(PADDR_WIDTH-2){1'b0}};
      mem_req_valid_o    <= 1'b0;
      mem_req_write_o    <= 1'b0;
      mem_req_paddr_w_o  <= {(PADDR_WIDTH-2){1'b0}};
      mem_req_wdata_o    <= {CACHE_LINE_BITS{1'b0}};
    end else begin
      resp_valid_o     <= 1'b0;
      resp_err_o       <= 1'b0;
      back_inv_valid_o <= 1'b0;

      case (state_q)
        S_INIT: begin
          mem_req_valid_o <= 1'b0;
          if (req_idx_q == LAST_SET_IDX[INDEX_BITS-1:0]) begin
            req_idx_q <= {INDEX_BITS{1'b0}};
            state_q   <= S_IDLE;
          end else begin
            req_idx_q <= req_idx_q + {{(INDEX_BITS-1){1'b0}}, 1'b1};
          end
        end

        S_IDLE: begin
          mem_req_valid_o <= 1'b0;
          if (req_valid_i) begin
            req_write_q   <= req_write_i;
            req_cbo_op_q  <= req_cbo_op_i;
            req_src_q     <= req_source_i;
            req_idx_q     <= req_paddr_w_i[5+INDEX_BITS:6];
            req_tag_q     <= req_paddr_w_i[PADDR_WIDTH-1:6+INDEX_BITS];
            req_dw_q      <= req_paddr_w_i[5:3];
            req_be_q      <= req_wdata_i[71:64];
            req_wdata64_q <= req_wdata_i[63:0];
            state_q       <= S_READ;
          end
        end

        S_READ: begin
          // Broadcast all-hart L1D invalidation immediately on cbo.flush / cbo.inval
          if (req_cbo_op_q == `CBO_FLUSH || req_cbo_op_q == `CBO_INVAL) begin
            back_inv_valid_o   <= 1'b1;
            back_inv_paddr_w_o <= ref_paddr_w;
          end
          state_q <= S_COMPARE;
        end

        S_COMPARE: begin
          way_hit_q      <= way_tag_match;
          way_dirty_q    <= way_dirty_raw;
          victim_valid_q <= tag_rdata[victim_ptr_q][TAG_WIDTH];
          victim_dirty_q <= tag_rdata[victim_ptr_q][TAG_WIDTH] && tag_rdata[victim_ptr_q][TAG_WIDTH+1];
          victim_tag_q   <= tag_rdata[victim_ptr_q][TAG_WIDTH-1:0];
          state_q        <= S_ACTION;
        end

        S_ACTION: begin
          if (is_cbo) begin
            if (req_cbo_op_q == `CBO_CLEAN) begin
              if (hit && hit_dirty) begin
                mem_req_valid_o   <= 1'b1;
                mem_req_write_o   <= 1'b1;
                mem_req_paddr_w_o <= ref_paddr_w;
                mem_req_wdata_o   <= selected_line_mux;
                state_q           <= S_CBO_WB;
              end else begin
                resp_valid_o  <= 1'b1;
                resp_source_o <= req_src_q;
                state_q       <= S_IDLE;
              end
            end else if (req_cbo_op_q == `CBO_FLUSH) begin
              if (hit && hit_dirty) begin
                mem_req_valid_o   <= 1'b1;
                mem_req_write_o   <= 1'b1;
                mem_req_paddr_w_o <= ref_paddr_w;
                mem_req_wdata_o   <= selected_line_mux;
                state_q           <= S_CBO_WB;
              end else begin
                cbo_sync_cnt_q <= 2'd2;
                state_q        <= S_CBO_SYNC;
              end
            end else begin
              // CBO_INVAL: tag already invalidated without writeback; wait for L1D snoop sync
              cbo_sync_cnt_q <= 2'd2;
              state_q        <= S_CBO_SYNC;
            end
          end else if (hit) begin
            if (!req_write_q) begin
              resp_valid_o  <= 1'b1;
              resp_source_o <= req_src_q;
              resp_rdata_o  <= selected_line_mux;
            end
            state_q <= S_IDLE;
          end else begin
            if (victim_valid_q) begin
              back_inv_valid_o   <= 1'b1;
              back_inv_paddr_w_o <= vic_paddr_w;
            end
            if (victim_dirty_q) begin
              mem_req_valid_o   <= 1'b1;
              mem_req_write_o   <= 1'b1;
              mem_req_paddr_w_o <= vic_paddr_w;
              mem_req_wdata_o   <= selected_line_mux;
              state_q           <= S_EVICT;
            end else begin
              mem_req_valid_o   <= 1'b1;
              mem_req_write_o   <= 1'b0;
              mem_req_paddr_w_o <= ref_paddr_w;
              state_q           <= S_REFILL;
            end
          end
        end

        S_CBO_WB: begin
          if (mem_req_ready_i) begin
            mem_req_valid_o <= 1'b0;
            state_q         <= S_CBO_WB_WAIT;
          end
        end

        S_CBO_WB_WAIT: begin
          if (mem_resp_valid_i) begin
            resp_valid_o  <= 1'b1;
            resp_source_o <= req_src_q;
            state_q       <= S_IDLE;
          end
        end

        S_CBO_SYNC: begin
          if (cbo_sync_cnt_q == 2'd0) begin
            resp_valid_o  <= 1'b1;
            resp_source_o <= req_src_q;
            state_q       <= S_IDLE;
          end else begin
            cbo_sync_cnt_q <= cbo_sync_cnt_q - 2'd1;
          end
        end

        S_EVICT: begin
          if (mem_req_ready_i) begin
            mem_req_valid_o <= 1'b0;
            state_q         <= S_EVICT_WAIT;
          end
        end

        S_EVICT_WAIT: begin
          if (mem_resp_valid_i) begin
            mem_req_valid_o   <= 1'b1;
            mem_req_write_o   <= 1'b0;
            mem_req_paddr_w_o <= ref_paddr_w;
            state_q           <= S_REFILL;
          end
        end

        S_REFILL: begin
          if (mem_req_ready_i) begin
            mem_req_valid_o <= 1'b0;
          end
          if (mem_resp_valid_i) begin
            mem_req_valid_o <= 1'b0;
            if (!mem_resp_err_i) begin
              victim_ptr_q  <= victim_ptr_next;
            end
            if (!req_write_q) begin
              resp_valid_o  <= 1'b1;
              resp_source_o <= req_src_q;
              resp_rdata_o  <= mem_resp_rdata_i;
              resp_err_o    <= mem_resp_err_i;
            end
            state_q <= S_IDLE;
          end
        end

        default: state_q <= S_IDLE;
      endcase
    end
  end

  wire _unused_l2 = &{1'b0, req_paddr_w_i[2], req_wdata_i[CACHE_LINE_BITS-1:72],
                      eq_way_idx_ok, eq_way_ren_ok, eq_bank_idx_ok, eq_bank_ren_ok, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  reg [63:0] eq_l2_rep_checks_q;
  reg [63:0] eq_l2_rep_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_l2_rep_checks_q     <= 64'd0;
      eq_l2_rep_mismatches_q <= 64'd0;
    end else begin
      eq_l2_rep_checks_q <= eq_l2_rep_checks_q + 64'd1;
      if (!(&eq_way_idx_ok)) begin
        eq_l2_rep_mismatches_q <= eq_l2_rep_mismatches_q + 64'd1;
        $display("ERROR [l2_cache] req_idx_way_q mismatch: ok=%b req_idx_q=%0x", eq_way_idx_ok, req_idx_q);
        $fatal(1, "l2_cache req_idx_way_q equivalence monitor failed");
      end
      if (!(&eq_way_ren_ok)) begin
        eq_l2_rep_mismatches_q <= eq_l2_rep_mismatches_q + 64'd1;
        $display("ERROR [l2_cache] ram_ren_way_q mismatch: ok=%b state_q=%0d", eq_way_ren_ok, state_q);
        $fatal(1, "l2_cache ram_ren_way_q equivalence monitor failed");
      end
      if (!(&eq_bank_idx_ok)) begin
        eq_l2_rep_mismatches_q <= eq_l2_rep_mismatches_q + 64'd1;
        $display("ERROR [l2_cache] req_idx_bank_q mismatch: ok=%b req_idx_q=%0x", eq_bank_idx_ok, req_idx_q);
        $fatal(1, "l2_cache req_idx_bank_q equivalence monitor failed");
      end
      if (!(&eq_bank_ren_ok)) begin
        eq_l2_rep_mismatches_q <= eq_l2_rep_mismatches_q + 64'd1;
        $display("ERROR [l2_cache] ram_ren_bank_q mismatch: ok=%b state_q=%0d", eq_bank_ren_ok, state_q);
        $fatal(1, "l2_cache ram_ren_bank_q equivalence monitor failed");
      end
    end
  end
  final begin
    if (eq_l2_rep_checks_q != 64'd0 || eq_l2_rep_mismatches_q != 64'd0) begin
      $display("EQ_MON [l2_cache]: checks=%0d mismatches=%0d", eq_l2_rep_checks_q, eq_l2_rep_mismatches_q);
    end
  end
`endif
`endif

endmodule

`default_nettype wire
