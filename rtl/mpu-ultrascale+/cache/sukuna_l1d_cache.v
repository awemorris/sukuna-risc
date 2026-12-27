// ============================================================================
// Sukuna-RISC: Parametric N-Way Set Associative L1 Data Cache (Verilog 2005)
// UltraScale+ 400 MHz Optimized:
//   - Default 16KB 2-way (128 sets x 2 ways x 64B)
//   - Tag RAM in Distributed RAM (am_ram_dist, PIPE=1 -> CLB FF output)
//   - Data RAM in 1 x 64-bit Byte-WE Block RAM per way (DEPTH = SETS*8 = 1024):
//       * Zero 8:1 doubleword read mux after BRAM (cuts ~0.45ns & ~512 LUTs!)
//       * Shared 64-bit write-data & 8-bit strobe bus across all ways
//       * 8-beat shift-register refill write (zero refill mux LUTs)
//       * Only 2 RAMB36E2 per way (4 BRAM36 total per L1D)
//   - Write-Through with 4-Entry Store Buffer + 1-Entry MSHR + Snoop + AMO Lock
//   - Pipeline port: one request register (MA2) and the response register (ALN);
//     mem_done_o and mem_err_next_o announce the response one cycle early
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_l1d_cache #(
  parameter XLEN            = `XLEN,
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS,  // 512 bits = 64 bytes
  parameter CACHE_SIZE      = `L1D_SIZE_BYTES,   // 16384 bytes
  parameter WAYS            = `L1D_WAYS,         // Default 2
  parameter HART_ID         = 0
)(
  input  wire                       clk_i,
  input  wire                       rst_ni,

  // Pipeline AGU/MA Interface (Word-aligned address & byte enable)
  input  wire                       mem_req_valid_i,
  input  wire                       mem_req_write_i,
  input  wire [3:0]                 mem_req_op_i,
  input  wire [7:0]                 mem_byte_en_i,
  input  wire [PADDR_WIDTH-1:2]     mem_paddr_w_i,
  input  wire [XLEN-1:0]            mem_wdata_i,
  input  wire                       l1d_cancel_req_i,
  output wire                       mem_req_ready_o,
  output wire                       mem_resp_valid_o,
  output wire [XLEN-1:0]            mem_rdata_o,
  output wire                       mem_resp_err_o,
  output wire                       mem_done_o,          // S2 request completes this cycle (no cancel/kill term)
  output wire                       mem_err_next_o,      // error response follows next cycle
  output wire                       sbuf_empty_o,
  output wire                       amo_lock_req_o,
  input  wire                       amo_lock_grant_i,

  // Coherence Snoop Port (All-Way Set Invalidate)
  input  wire                       snoop_req_valid_i,
  input  wire [PADDR_WIDTH-1:2]     snoop_paddr_w_i,
  input  wire                       snoop_invalidate_i,
  output wire                       snoop_hit_o,

  // L2 Refill / Write-Through Store Buffer Port
  output wire                       l2_req_valid_o,
  output wire                       l2_req_write_o,
  output wire [PADDR_WIDTH-1:2]     l2_line_paddr_w_o,
  output wire [CACHE_LINE_BITS-1:0] l2_wline_data_o,
  input  wire                       l2_req_ready_i,
  input  wire                       l2_resp_valid_i,
  input  wire [CACHE_LINE_BITS-1:0] l2_rline_data_i,
  input  wire                       l2_resp_err_i
);

  // --------------------------------------------------------------------------
  // Cache Geometry
  // --------------------------------------------------------------------------
  localparam SETS        = CACHE_SIZE / (WAYS * 64);
  localparam INDEX_BITS  = (SETS <= 8)   ? 3 :
                           (SETS <= 16)  ? 4 :
                           (SETS <= 32)  ? 5 :
                           (SETS <= 64)  ? 6 :
                           (SETS <= 128) ? 7 :
                           (SETS <= 256) ? 8 : 9;
  localparam OFFSET_BITS = 6;
  localparam TAG_WIDTH   = PADDR_WIDTH - INDEX_BITS - OFFSET_BITS;
  localparam TAG_LO_HALF = TAG_WIDTH / 2;
  localparam TAG_HI_HALF = TAG_WIDTH - TAG_LO_HALF;
  localparam PA_W        = PADDR_WIDTH - 2;
  localparam PA_G0_W     = 14;
  localparam PA_G1_W     = (PA_W - PA_G0_W) / 2;
  localparam PA_G2_W     = PA_W - PA_G0_W - PA_G1_W;
  localparam WAY_BITS    = (WAYS <= 2)  ? 1 :
                           (WAYS <= 4)  ? 2 :
                           (WAYS <= 8)  ? 3 : 4;
  localparam integer MAX_WAY_IDX = WAYS - 1;

  // --------------------------------------------------------------------------
  // Registered Snoop & Atomic Lock Inputs
  // --------------------------------------------------------------------------
  reg                       snoop_valid_q;
  reg [PADDR_WIDTH-1:6]     snoop_line_q;
  reg                       amo_lock_grant_q;
  reg                       is_sc_pipe_q;

  wire [INDEX_BITS-1:0]     snoop_index_q = snoop_line_q[5+INDEX_BITS:6];

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      snoop_valid_q    <= 1'b0;
      snoop_line_q     <= {(PADDR_WIDTH-6){1'b0}};
      amo_lock_grant_q <= 1'b0;
      is_sc_pipe_q     <= 1'b0;
    end else begin
      snoop_valid_q    <= snoop_req_valid_i && snoop_invalidate_i;
      snoop_line_q     <= snoop_paddr_w_i[PADDR_WIDTH-1:6];
      amo_lock_grant_q <= amo_lock_q && amo_lock_grant_i;
      is_sc_pipe_q     <= (mem_req_op_i == `AMO_SC);
    end
  end

  assign snoop_hit_o = snoop_valid_q;

  // --------------------------------------------------------------------------
  // State Machine & Pipeline Registers
  // --------------------------------------------------------------------------
  localparam [2:0] S_IDLE        = 3'd0;
  localparam [2:0] S_REFILL_REQ  = 3'd1;
  localparam [2:0] S_REFILL_WAIT = 3'd2;
  localparam [2:0] S_REFILL_WR   = 3'd3;
  localparam [2:0] S_REFILL_DONE = 3'd4;
  localparam [2:0] S_AMO_DRAIN   = 3'd5;

  reg [2:0]             state_q;
  reg [WAY_BITS-1:0]    victim_ptr_q;
  reg                   refill_snoop_inv_q;
  reg                   refill_snoop_line_q;
  reg [2:0]             ref_beat_q;
  reg [447:0]           refill_shift_q;
  reg                   refill_done_q;
  reg [63:0]            refill_rdata64_q;
  reg [PADDR_WIDTH-1:2] refill_paddr_w_q;

  // Stage 2 Request Registers
  reg                   req_valid_q;
  reg                   req_write_q;
  reg [3:0]             req_op_q;
  reg [7:0]             req_byte_en_q;
  reg [PADDR_WIDTH-1:2] req_paddr_w_q;
  reg [XLEN-1:0]        req_wdata_q;
  reg                   spec_in_req_q;
  // Per-way copies of the Stage 2 tag address for tag comparison
  (* dont_touch = "true" *) reg [WAYS*TAG_WIDTH-1:0] req_paddr_tag_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Store-Hit 1-Cycle Pipelined BRAM Write Registers
  reg                   wr_pipe_busy_q;
  reg [WAYS-1:0]        sw_hit_way_q;
  reg [INDEX_BITS-1:0]  sw_idx_q;
  reg [2:0]             sw_dw_q;
  reg [7:0]             sw_be_q;
  reg [XLEN-1:0]        sw_wdata_q;

  // Atomic Lock Tracking
  reg                   amo_lock_q;
  reg                   amo_rw_pend_q;

  // Stage 3 Registered Response Outputs (breaks RAMB36E2 + way-mux -> AGU byte-align @ 400 MHz)
  reg                   resp_valid_q;
  reg [63:0]            resp_rdata_q;
  reg                   resp_err_q;
  reg                   refill_err_q;

  wire [INDEX_BITS-1:0] req_idx_s2   = req_paddr_w_q[5+INDEX_BITS:6];
  wire [TAG_WIDTH-1:0]  req_tag_s2   = req_paddr_w_q[PADDR_WIDTH-1:6+INDEX_BITS];
  wire [2:0]            req_dw_s2    = req_paddr_w_q[5:3];

  wire [INDEX_BITS-1:0] mem_idx_s1   = mem_paddr_w_i[5+INDEX_BITS:6];
  wire [2:0]            mem_dw_s1    = mem_paddr_w_i[5:3];

  wire [INDEX_BITS-1:0] refill_index = refill_paddr_w_q[5+INDEX_BITS:6];
  wire [TAG_WIDTH-1:0]  refill_tag   = refill_paddr_w_q[PADDR_WIDTH-1:6+INDEX_BITS];
  wire [PADDR_WIDTH-1:6] refill_line = refill_paddr_w_q[PADDR_WIDTH-1:6];

  wire req_is_sc_s1     = (mem_req_op_i == `AMO_SC);
  wire req_is_amo_rw_s1 = (mem_req_op_i >= `AMO_SWAP && mem_req_op_i <= `AMO_MAXU);

  wire req_is_lr     = (req_op_q == `AMO_LR);
  wire req_is_sc     = (req_op_q == `AMO_SC);
  wire req_is_amo_rw = (req_op_q >= `AMO_SWAP && req_op_q <= `AMO_MAXU);
  wire req_is_atomic = req_is_lr || req_is_sc || req_is_amo_rw;

  // Error kill & speculative DTLB-invalid cancel of the request in S2
  wire l1d_resp_err_kill = resp_valid_q && resp_err_q;
  wire l1d_err_kill_now  = (refill_done_q && refill_err_q) || l1d_resp_err_kill;
  wire cancel_req_now    = l1d_cancel_req_i && spec_in_req_q;
  wire req_kill_now      = l1d_err_kill_now || cancel_req_now;

  // --------------------------------------------------------------------------
  // 4-Entry Store Buffer FIFO (Write-Through to L2; No-Write-Allocate on Store Miss)
  // --------------------------------------------------------------------------
  reg [1:0]   sbuf_wptr_q, sbuf_rptr_q;
  reg [2:0]   sbuf_count_q;
  reg [109:0] sbuf_mem_q [0:3];

  wire sbuf_empty = (sbuf_count_q == 3'd0);
  wire sbuf_full  = (sbuf_count_q == 3'd4);
  wire [2:0] sbuf_inflight = sbuf_count_q + {2'd0, req_valid_q && req_write_q};
  wire sbuf_push  = (state_q == S_IDLE) && req_valid_q && req_write_q && !sbuf_full && !req_kill_now;
  wire sbuf_pop   = !sbuf_empty && l2_req_ready_i;

  wire [109:0] sbuf_head = sbuf_mem_q[sbuf_rptr_q];

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sbuf_wptr_q   <= 2'd0;
      sbuf_rptr_q   <= 2'd0;
      sbuf_count_q  <= 3'd0;
      sbuf_mem_q[0] <= 110'd0;
      sbuf_mem_q[1] <= 110'd0;
      sbuf_mem_q[2] <= 110'd0;
      sbuf_mem_q[3] <= 110'd0;
    end else begin
      if (sbuf_push) begin
        sbuf_mem_q[sbuf_wptr_q] <= {req_paddr_w_q, req_byte_en_q, req_wdata_q};
        sbuf_wptr_q             <= sbuf_wptr_q + 2'd1;
      end
      if (sbuf_pop) begin
        sbuf_rptr_q <= sbuf_rptr_q + 2'd1;
      end
      case ({sbuf_push, sbuf_pop})
        2'b10: sbuf_count_q <= sbuf_count_q + 3'd1;
        2'b01: sbuf_count_q <= sbuf_count_q - 3'd1;
        default: ;
      endcase
    end
  end

  assign sbuf_empty_o      = sbuf_empty && !req_valid_q && !resp_valid_q && !wr_pipe_busy_q;
  assign l2_req_valid_o    = (!sbuf_empty) || (state_q == S_REFILL_REQ);
  assign l2_req_write_o    = !sbuf_empty;
  assign l2_line_paddr_w_o = (!sbuf_empty) ? sbuf_head[109:72] : {refill_paddr_w_q[PADDR_WIDTH-1:6], 4'b0000};
  assign l2_wline_data_o   = (!sbuf_empty) ? {{(CACHE_LINE_BITS-72){1'b0}}, sbuf_head[71:0]} : {CACHE_LINE_BITS{1'b0}};

  // --------------------------------------------------------------------------
  // Stage 1 Acceptance, Store->Load 2-Stage Hazard, & Lookup Address (Condition 3)
  // --------------------------------------------------------------------------
  wire wr_haz_s2    = !mem_req_write_i && req_valid_q && req_write_q &&
                      (req_idx_s2 == mem_idx_s1) && (req_dw_s2 == mem_dw_s1);
  wire wr_haz_sw    = !mem_req_write_i && wr_pipe_busy_q &&
                      (sw_idx_q == mem_idx_s1) && (sw_dw_q == mem_dw_s1);
  wire wr_haz_stall = wr_haz_s2 || wr_haz_sw;

  // A request accepted while the request in S2 stays there is dropped; the AGU sends it again
  assign mem_req_ready_o = (state_q == S_IDLE) && !(req_valid_q && req_is_atomic) &&
                           !wr_haz_stall && (sbuf_inflight < 3'd4) &&
                           (!is_sc_pipe_q || (sbuf_empty && amo_lock_grant_q)) && !l1d_err_kill_now;
  wire accept_req = mem_req_valid_i && mem_req_ready_o;

  // Atomic keeps req_idx_s2 while waiting (FF-only select)
  wire [INDEX_BITS-1:0] look_idx = (req_valid_q && req_is_atomic) ? req_idx_s2 : mem_idx_s1;
  wire [2:0]            look_dw  = (req_valid_q && req_is_atomic) ? req_dw_s2  : mem_dw_s1;

  // --------------------------------------------------------------------------
  // Shared 64-bit Write Bus to Data & Tag Arrays (8-Beat Refill or Store Hit)
  // --------------------------------------------------------------------------
  wire refill_snoop_hit      = refill_snoop_inv_q  || (snoop_valid_q && (snoop_index_q == refill_index));
  wire refill_snoop_line_hit = refill_snoop_line_q || (snoop_valid_q && (snoop_line_q  == refill_line));
  wire refill_retry_now      = refill_snoop_line_hit && req_is_amo_rw;
  wire refill_b0_fire        = (state_q == S_REFILL_WAIT) && l2_resp_valid_i && !refill_snoop_hit && !l2_resp_err_i;
  wire refill_bx_fire   = (state_q == S_REFILL_WR);
  wire refill_wr_fire   = refill_b0_fire || refill_bx_fire;
  wire refill_vld_fire  = (state_q == S_REFILL_WR) && (ref_beat_q == 3'd7) && !refill_snoop_hit;

  wire [INDEX_BITS+2:0] shared_waddr = refill_b0_fire ? {refill_index, 3'd0} :
                                       refill_bx_fire ? {refill_index, ref_beat_q} :
                                                        {sw_idx_q, sw_dw_q};
  wire [63:0]           shared_wdata = refill_b0_fire ? l2_rline_data_i[63:0] :
                                       refill_bx_fire ? refill_shift_q[63:0]  :
                                                        sw_wdata_q;
  wire [7:0]            shared_wstrb = refill_wr_fire ? 8'hFF : sw_be_q;

  // --------------------------------------------------------------------------
  // Tag (LUTRAM PIPE=1), Data (64-bit Byte-WE BRAM, 0 read DW mux), Valid
  // --------------------------------------------------------------------------
  wire [TAG_WIDTH-1:0] tag_rdata [0:WAYS-1];
  wire [63:0]          way_dword [0:WAYS-1];
  wire [WAYS-1:0]      way_hit;
  (* keep = "true" *) wire [WAYS-1:0] way_tag_lo_eq;
  (* keep = "true", max_fanout = 8 *) wire [WAYS-1:0] way_pre_hit_vec;

  genvar w;
  generate
    for (w = 0; w < WAYS; w = w + 1) begin : gen_dway
      reg [SETS-1:0] valid_q;
      reg            way_vld_s2_q;

      wire way_is_victim  = (victim_ptr_q == w[WAY_BITS-1:0]);
      wire way_tag_wen    = refill_b0_fire  && way_is_victim;
      wire way_vld_set    = refill_vld_fire && way_is_victim;
      wire way_data_wen   = (refill_wr_fire && way_is_victim) || sw_hit_way_q[w];

      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          valid_q      <= {SETS{1'b0}};
          way_vld_s2_q <= 1'b0;
        end else begin
          way_vld_s2_q <= !(snoop_valid_q && (snoop_index_q == look_idx)) && valid_q[look_idx];
          if (way_vld_set) begin
            valid_q[refill_index] <= 1'b1;
          end
          if (snoop_valid_q) begin
            valid_q[snoop_index_q] <= 1'b0;
          end
        end
      end

      am_ram_dist #(
        .W        (TAG_WIDTH),
        .ADDR_W   (INDEX_BITS),
        .DEPTH    (SETS),
        .PIPE     (1),
        .FWD_WRITE(0),
        .INIT_ZERO(1)
      ) u_dtag_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .we   (way_tag_wen),
        .waddr(refill_index),
        .wdata(refill_tag),
        .re   (1'b1),
        .raddr(look_idx),
        .rdata(tag_rdata[w])
      );

      // Single 64-bit wide Byte-WE BRAM per way (1024 x 64 = 2 RAMB36E2) — direct 64-bit output!
      am_bram_sdp_be #(
        .W        (64),
        .AW       (INDEX_BITS + 3),
        .DEPTH    (SETS * 8),
        .WE_W     (8),
        .PIPE     (1),
        .INIT_ZERO(1)
      ) u_ddata_ram (
        .clk  (clk_i),
        .we   (way_data_wen),
        .wstrb(shared_wstrb),
        .waddr(shared_waddr),
        .wdata(shared_wdata),
        .re   (1'b1),
        .raddr({look_idx, look_dw}),
        .rdata(way_dword[w])
      );

      // 24-bit lower tag compare in parallel with upper tag compare and valid
      wire [TAG_WIDTH-1:0] way_req_tag = req_paddr_tag_q[w*TAG_WIDTH +: TAG_WIDTH];
      assign way_tag_lo_eq[w]   = (tag_rdata[w][23:0] == way_req_tag[23:0]);
      assign way_pre_hit_vec[w] = way_vld_s2_q && (tag_rdata[w][TAG_WIDTH-1:24] == way_req_tag[TAG_WIDTH-1:24]);
      assign way_hit[w]         = way_pre_hit_vec[w] && way_tag_lo_eq[w];
    end
  endgenerate

  wire any_hit = |way_hit;

  // Single-LUT5 3:1 output mux for 2-way VIPT (refill vs way1 vs way0, registered at output)
  wire [63:0] resp_rdata_comb;
  generate
    if (WAYS == 2) begin : gen_dout_2w
      (* max_fanout = 16 *) wire way1_data_sel = way_hit[1];
      assign resp_rdata_comb = refill_done_q ? refill_rdata64_q :
                               way1_data_sel ? way_dword[1]     : way_dword[0];
    end else begin : gen_dout_nw
      reg [63:0] hit_way_dword;
      integer wi;
      always @(*) begin
        hit_way_dword = 64'd0;
        for (wi = 0; wi < WAYS; wi = wi + 1) begin
          if (way_hit[wi])
            hit_way_dword = hit_way_dword | way_dword[wi];
        end
      end
      assign resp_rdata_comb = refill_done_q ? refill_rdata64_q : hit_way_dword;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Completion Handshake & Per-Group Request Capture Enables
  // --------------------------------------------------------------------------
  wire atomic_ready      = sbuf_empty && !wr_pipe_busy_q && (!req_is_amo_rw || amo_lock_grant_q);
  wire load_can_complete = (state_q == S_IDLE) && req_valid_q && !req_write_q && (!req_is_atomic || atomic_ready);
  wire idle_store_done   = sbuf_push && !req_is_atomic;
  wire amo_drain_done    = (state_q == S_AMO_DRAIN) && sbuf_empty && !wr_pipe_busy_q;

  (* keep = "true", max_fanout = 8 *) wire load_can_complete_k = load_can_complete;
  (* keep = "true", max_fanout = 8 *) wire cap_en_no_hit_k     = !req_valid_q || idle_store_done || refill_done_q || amo_drain_done;
  (* keep = "true" *) wire req_done_no_hit_k = idle_store_done || refill_done_q || amo_drain_done;
  (* keep = "true" *) wire mem_done_no_hit_k = (state_q == S_IDLE && req_valid_q && req_write_q && !sbuf_full && !req_is_atomic) ||
                                               refill_done_q || amo_drain_done;

  wire req_complete_now;
  wire mem_done_w;
  (* dont_touch = "true" *) wire req_cap_en_ctrl;
  (* dont_touch = "true" *) wire req_cap_en_pa0;
  (* dont_touch = "true" *) wire req_cap_en_pa1;
  (* dont_touch = "true" *) wire req_cap_en_pa2;
  (* dont_touch = "true" *) wire req_cap_en_wd0;
  (* dont_touch = "true" *) wire req_cap_en_wd1;
  (* dont_touch = "true" *) wire req_cap_en_wd2;
  (* dont_touch = "true" *) wire req_cap_en_wd3;
  (* dont_touch = "true" *) wire req_cap_en_wd4;
  (* dont_touch = "true" *) wire [WAYS-1:0] req_cap_en_tag_lo;
  (* dont_touch = "true" *) wire [WAYS-1:0] req_cap_en_tag_hi;

  generate
    if (WAYS == 2) begin : gen_cap_2w
      assign req_complete_now = req_done_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign mem_done_w       = mem_done_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_ctrl  = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_pa0   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_pa1   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_pa2   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_wd0   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_wd1   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_wd2   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_wd3   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      assign req_cap_en_wd4   = cap_en_no_hit_k || (load_can_complete_k &&
                                ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                 (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      for (w = 0; w < 2; w = w + 1) begin : gen_tag_ce_2w
        assign req_cap_en_tag_lo[w] = cap_en_no_hit_k || (load_can_complete_k &&
                                      ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                       (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
        assign req_cap_en_tag_hi[w] = cap_en_no_hit_k || (load_can_complete_k &&
                                      ((way_pre_hit_vec[0] && way_tag_lo_eq[0]) ||
                                       (way_pre_hit_vec[1] && way_tag_lo_eq[1])));
      end
    end else begin : gen_cap_nw
      wire load_hit_done_nw = load_can_complete_k && any_hit;
      assign req_complete_now = req_done_no_hit_k || load_hit_done_nw;
      assign mem_done_w       = mem_done_no_hit_k || load_hit_done_nw;
      assign req_cap_en_ctrl  = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_pa0   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_pa1   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_pa2   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_wd0   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_wd1   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_wd2   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_wd3   = cap_en_no_hit_k || load_hit_done_nw;
      assign req_cap_en_wd4   = cap_en_no_hit_k || load_hit_done_nw;
      for (w = 0; w < WAYS; w = w + 1) begin : gen_tag_ce_nw
        assign req_cap_en_tag_lo[w] = cap_en_no_hit_k || load_hit_done_nw;
        assign req_cap_en_tag_hi[w] = cap_en_no_hit_k || load_hit_done_nw;
      end
    end
  endgenerate

  assign amo_lock_req_o   = amo_lock_q;
  assign mem_resp_valid_o = resp_valid_q;
  assign mem_rdata_o      = resp_rdata_q;
  assign mem_resp_err_o   = resp_err_q;
  assign mem_done_o       = mem_done_w;
  assign mem_err_next_o   = refill_done_q && refill_err_q;

  // --------------------------------------------------------------------------
  // 8-Beat Refill and Atomic State Machine (No MSHR; S_REFILL_REQ waits for sbuf_empty)
  // --------------------------------------------------------------------------
  wire demand_miss = (state_q == S_IDLE) && req_valid_q && !req_write_q &&
                     (!req_is_atomic || atomic_ready) && !any_hit && !req_kill_now;

  wire [WAY_BITS-1:0] victim_ptr_next =
    (victim_ptr_q == MAX_WAY_IDX[WAY_BITS-1:0]) ? {WAY_BITS{1'b0}} : (victim_ptr_q + 1'b1);

  wire amo_lock_idle  = (state_q == S_IDLE) && !req_valid_q;
  wire amo_lock_s1    = req_is_amo_rw_s1 || req_is_sc_s1;
  wire amo_lock_clr   = amo_drain_done || (amo_lock_idle && !amo_rw_pend_q && !is_sc_pipe_q && !req_is_sc_s1);
  wire amo_lock_if_v1 = (amo_lock_idle && (amo_lock_s1 || is_sc_pipe_q)) ? 1'b1 : amo_lock_q;
  wire amo_lock_if_v0 = (amo_lock_idle && is_sc_pipe_q) ? 1'b1 : (amo_lock_clr ? 1'b0 : amo_lock_q);

  integer tw;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q             <= S_IDLE;
      victim_ptr_q        <= {WAY_BITS{1'b0}};
      refill_snoop_inv_q  <= 1'b0;
      refill_snoop_line_q <= 1'b0;
      ref_beat_q          <= 3'd0;
      refill_shift_q     <= 448'd0;
      refill_done_q      <= 1'b0;
      refill_rdata64_q   <= 64'd0;
      refill_paddr_w_q   <= {(PADDR_WIDTH-2){1'b0}};
      req_valid_q        <= 1'b0;
      spec_in_req_q      <= 1'b0;
      req_write_q        <= 1'b0;
      req_op_q           <= 4'd0;
      req_byte_en_q      <= 8'd0;
      req_paddr_w_q      <= {(PADDR_WIDTH-2){1'b0}};
      req_wdata_q        <= {XLEN{1'b0}};
      req_paddr_tag_q    <= {(WAYS*TAG_WIDTH){1'b0}};
      wr_pipe_busy_q     <= 1'b0;
      sw_hit_way_q       <= {WAYS{1'b0}};
      sw_idx_q           <= {INDEX_BITS{1'b0}};
      sw_dw_q            <= 3'd0;
      sw_be_q            <= 8'd0;
      sw_wdata_q         <= {XLEN{1'b0}};
      amo_lock_q         <= 1'b0;
      amo_rw_pend_q      <= 1'b0;
      resp_valid_q       <= 1'b0;
      resp_rdata_q       <= 64'd0;
      resp_err_q         <= 1'b0;
      refill_err_q       <= 1'b0;
    end else begin
      // Registered Stage-3 response outputs (pure FF boundary to u_agu_eu; keep l1d_err_kill_now reporting!)
      resp_valid_q <= req_complete_now && !l1d_resp_err_kill && !cancel_req_now;
      resp_err_q   <= refill_done_q && refill_err_q;
      if (req_valid_q || refill_done_q) begin
        resp_rdata_q <= resp_rdata_comb;
      end
      // Pipelined store-hit write to data BRAM (1 cycle after sbuf_push; store miss writes L2 only)
      wr_pipe_busy_q <= sbuf_push && any_hit;
      sw_hit_way_q   <= sbuf_push ? way_hit : {WAYS{1'b0}};
      sw_idx_q       <= req_idx_s2;
      sw_dw_q        <= req_dw_s2;
      sw_be_q        <= req_byte_en_q;
      sw_wdata_q     <= req_wdata_q;

      // Atomic lock management (release on kill/spec-cancel, drain completion, OR refill bus error!)
      if (req_kill_now) begin
        amo_rw_pend_q <= 1'b0;
      end else if (accept_req && req_is_amo_rw_s1) begin
        amo_rw_pend_q <= 1'b1;
      end else if (amo_drain_done || (refill_done_q && refill_err_q)) begin
        amo_rw_pend_q <= 1'b0;
      end

      // Release amo_lock_q immediately on kill or speculative AMO cancel
      amo_lock_q <= req_kill_now ? 1'b0 :
                    mem_req_valid_i ? amo_lock_if_v1 : amo_lock_if_v0;

      // Stage 1 -> Stage 2 valid control (kill / cancel beats accept)
      spec_in_req_q <= 1'b0;
      if (l1d_err_kill_now || cancel_req_now) begin
        req_valid_q <= 1'b0;
      end else if (req_valid_q && !req_complete_now) begin
        req_valid_q <= 1'b1;
      end else begin
        req_valid_q   <= accept_req;
        spec_in_req_q <= accept_req;
      end

      // Per-group request capture enables
      if (req_cap_en_ctrl) begin
        req_write_q   <= mem_req_write_i;
        req_op_q      <= mem_req_op_i;
        req_byte_en_q <= mem_byte_en_i;
      end
      if (req_cap_en_pa0) begin
        req_paddr_w_q[2 +: PA_G0_W] <= mem_paddr_w_i[2 +: PA_G0_W];
      end
      if (req_cap_en_pa1) begin
        req_paddr_w_q[2 + PA_G0_W +: PA_G1_W] <= mem_paddr_w_i[2 + PA_G0_W +: PA_G1_W];
      end
      if (req_cap_en_pa2) begin
        req_paddr_w_q[2 + PA_G0_W + PA_G1_W +: PA_G2_W] <= mem_paddr_w_i[2 + PA_G0_W + PA_G1_W +: PA_G2_W];
      end
      if (req_cap_en_wd0) begin
        req_wdata_q[12:0] <= mem_wdata_i[12:0];
      end
      if (req_cap_en_wd1) begin
        req_wdata_q[25:13] <= mem_wdata_i[25:13];
      end
      if (req_cap_en_wd2) begin
        req_wdata_q[38:26] <= mem_wdata_i[38:26];
      end
      if (req_cap_en_wd3) begin
        req_wdata_q[51:39] <= mem_wdata_i[51:39];
      end
      if (req_cap_en_wd4) begin
        req_wdata_q[XLEN-1:52] <= mem_wdata_i[XLEN-1:52];
      end
      for (tw = 0; tw < WAYS; tw = tw + 1) begin
        if (req_cap_en_tag_lo[tw]) begin
          req_paddr_tag_q[tw*TAG_WIDTH +: TAG_LO_HALF] <= mem_paddr_w_i[6+INDEX_BITS +: TAG_LO_HALF];
        end
        if (req_cap_en_tag_hi[tw]) begin
          req_paddr_tag_q[tw*TAG_WIDTH + TAG_LO_HALF +: TAG_HI_HALF] <= mem_paddr_w_i[6+INDEX_BITS + TAG_LO_HALF +: TAG_HI_HALF];
        end
      end

      // Decouple 448-bit refill_shift_q CE from l2_resp_valid_i / refill_snoop_hit / ref_beat_q!
      if (state_q == S_REFILL_WAIT) begin
        refill_shift_q <= l2_rline_data_i[511:64];
      end else if (state_q == S_REFILL_WR) begin
        refill_shift_q <= {64'd0, refill_shift_q[447:64]};
      end

      // Default clear 1-cycle refill done pulse
      refill_done_q <= 1'b0;
      refill_err_q  <= 1'b0;

      // Track snoop invalidation arriving while a refill is in flight (index + full line)
      if ((state_q == S_REFILL_REQ || state_q == S_REFILL_WAIT || state_q == S_REFILL_WR) &&
          snoop_valid_q && (snoop_index_q == refill_index)) begin
        refill_snoop_inv_q <= 1'b1;
        if (snoop_line_q == refill_line) begin
          refill_snoop_line_q <= 1'b1;
        end
      end

      // Main Refill / Atomic Drain FSM
      case (state_q)
        S_IDLE: begin
          refill_snoop_inv_q  <= 1'b0;
          refill_snoop_line_q <= 1'b0;
          if (sbuf_push && req_is_atomic) begin
            state_q <= S_AMO_DRAIN;
          end else if (demand_miss) begin
            refill_paddr_w_q <= req_paddr_w_q;
            state_q          <= S_REFILL_REQ;
          end
        end

        S_REFILL_REQ: begin
          if (sbuf_empty && l2_req_ready_i) begin
            state_q <= S_REFILL_WAIT;
          end
        end

        S_REFILL_WAIT: begin
          if (l2_resp_valid_i) begin
            if (l2_resp_err_i) begin
              refill_snoop_inv_q  <= 1'b0;
              refill_snoop_line_q <= 1'b0;
              refill_done_q       <= 1'b1;
              refill_err_q        <= 1'b1;
              state_q             <= S_REFILL_DONE;
            end else if (refill_snoop_hit) begin
              refill_snoop_inv_q  <= 1'b0;
              refill_snoop_line_q <= 1'b0;
              if (refill_retry_now) begin
                state_q          <= S_REFILL_REQ;
              end else begin
                // Return L2 data without installing line (avoids refill livelock)
                refill_rdata64_q <= l2_rline_data_i[req_dw_s2*64 +: 64];
                refill_done_q    <= 1'b1;
                state_q          <= S_REFILL_DONE;
              end
            end else begin
              // Beat 0 written on this edge; capture if req_dw_s2==0 (refill_shift_q updated unconditionally above)
              if (req_dw_s2 == 3'd0) begin
                refill_rdata64_q <= l2_rline_data_i[63:0];
              end
              ref_beat_q       <= 3'd1;
              state_q          <= S_REFILL_WR;
            end
          end
        end

        S_REFILL_WR: begin
          if (ref_beat_q == req_dw_s2) begin
            refill_rdata64_q <= refill_shift_q[63:0];
          end
          if (ref_beat_q == 3'd7) begin
            if (refill_snoop_hit) begin
              refill_snoop_inv_q  <= 1'b0;
              refill_snoop_line_q <= 1'b0;
              if (refill_retry_now) begin
                state_q       <= S_REFILL_REQ;
              end else begin
                // Complete with captured L2 data without setting valid
                refill_done_q <= 1'b1;
                state_q       <= S_REFILL_DONE;
              end
            end else begin
              refill_done_q <= 1'b1;
              state_q       <= S_REFILL_DONE;
            end
          end else begin
            ref_beat_q     <= ref_beat_q + 3'd1;
          end
        end

        S_REFILL_DONE: begin
          victim_ptr_q <= victim_ptr_next;
          state_q      <= S_IDLE;
        end

        S_AMO_DRAIN: begin
          if (sbuf_empty && !wr_pipe_busy_q) begin
            state_q <= S_IDLE;
          end
        end

        default: state_q <= S_IDLE;
      endcase
    end
  end

  wire [31:0] _unused_hid = HART_ID;
  wire _unused_l1d = &{1'b0, _unused_hid, req_tag_s2, snoop_paddr_w_i[5:2], mem_paddr_w_i[2], 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  wire eq_orig_req_complete = idle_store_done || refill_done_q || amo_drain_done || (load_can_complete && any_hit);
  wire eq_orig_cap_en       = !req_valid_q || eq_orig_req_complete;
  wire eq_orig_mem_done     = (state_q == S_IDLE && req_valid_q && req_write_q && !sbuf_full && !req_is_atomic) ||
                              refill_done_q || amo_drain_done || (load_can_complete && any_hit);
  reg [63:0] eq_l1d_checks_q;
  integer eq_w;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_l1d_checks_q <= 64'd0;
    end else begin
      eq_l1d_checks_q <= eq_l1d_checks_q + 64'd1;
      for (eq_w = 0; eq_w < WAYS; eq_w = eq_w + 1) begin
        if (req_paddr_tag_q[eq_w*TAG_WIDTH +: TAG_WIDTH] !== req_tag_s2) begin
          $display("ERROR [l1d_cache hart %0d] req_paddr_tag_q[%0d]=%h != req_tag_s2=%h",
                   HART_ID, eq_w, req_paddr_tag_q[eq_w*TAG_WIDTH +: TAG_WIDTH], req_tag_s2);
          $fatal(1, "l1d_cache req_paddr_tag_q mismatch");
        end
        if ((req_cap_en_tag_lo[eq_w] !== eq_orig_cap_en) || (req_cap_en_tag_hi[eq_w] !== eq_orig_cap_en)) begin
          $fatal(1, "l1d_cache req_cap_en_tag mismatch");
        end
      end
      if ((req_cap_en_ctrl !== eq_orig_cap_en) ||
          (req_cap_en_pa0  !== eq_orig_cap_en) ||
          (req_cap_en_pa1  !== eq_orig_cap_en) ||
          (req_cap_en_pa2  !== eq_orig_cap_en) ||
          (req_cap_en_wd0  !== eq_orig_cap_en) ||
          (req_cap_en_wd1  !== eq_orig_cap_en) ||
          (req_cap_en_wd2  !== eq_orig_cap_en) ||
          (req_cap_en_wd3  !== eq_orig_cap_en) ||
          (req_cap_en_wd4  !== eq_orig_cap_en)) begin
        $fatal(1, "l1d_cache req_cap_en group mismatch");
      end
      if (req_complete_now !== eq_orig_req_complete) begin
        $fatal(1, "l1d_cache req_complete_now mismatch");
      end
      if (mem_done_o !== eq_orig_mem_done) begin
        $fatal(1, "l1d_cache mem_done_o eq mismatch");
      end
    end
  end

  always @(posedge clk_i) begin
    if (rst_ni && accept_req && (mem_req_op_i == `AMO_SC) && (!is_sc_pipe_q || !sbuf_empty || !amo_lock_grant_q)) begin
      $display("ERROR [l1d_cache hart %0d] accepted AMO_SC without lock/sbuf_empty (is_sc_pipe=%0b sbuf_empty=%0b grant=%0b)",
               HART_ID, is_sc_pipe_q, sbuf_empty, amo_lock_grant_q);
      $fatal(1, "l1d_cache accepted AMO_SC without amo_lock_grant_q");
    end
  end
  // mem_done_o is the completion term without the kill/cancel inputs; a request
  // accepted while an older one stays in S2 is a plain load or store.
  always @(posedge clk_i) begin
    if (rst_ni && !req_kill_now && (mem_done_o !== req_complete_now)) begin
      $display("ERROR [l1d_cache hart %0d] mem_done_o=%0b req_complete_now=%0b", HART_ID, mem_done_o, req_complete_now);
      $fatal(1, "l1d_cache mem_done_o mismatch");
    end
    if (rst_ni && req_valid_q && !req_complete_now && !req_kill_now && accept_req &&
        (req_is_amo_rw_s1 || req_is_sc_s1)) begin
      $display("ERROR [l1d_cache hart %0d] atomic accepted behind a waiting request op=%h", HART_ID, mem_req_op_i);
      $fatal(1, "l1d_cache atomic accepted behind a waiting request");
    end
  end
  final begin
    if (eq_l1d_checks_q != 64'd0) begin
      $display("EQ_MON [l1d_cache hart %0d]: checks=%0d mismatches=0", HART_ID, eq_l1d_checks_q);
    end
  end
`endif
`endif

endmodule

`default_nettype wire
