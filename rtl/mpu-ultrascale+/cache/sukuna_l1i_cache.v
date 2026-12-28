// ============================================================================
// Sukuna-RISC: Parametric N-Way Set Associative L1I Cache (Verilog 2005)
// UltraScale+ 400 MHz Optimized:
//   - Default 16KB 2-way (128 sets x 2 ways x 64B)
//   - Tag RAM in Distributed RAM (am_ram_dist, PIPE=1 -> CLB FF output)
//   - Data RAM in 1 x 64-bit wide Block RAM per way (DEPTH = SETS*8 = 1024):
//       * Zero 8:1 doubleword read mux after BRAM (cuts ~0.45ns & ~512 LUTs!)
//       * 8-beat shift-register refill write (zero refill mux LUTs)
//       * Only 2 RAMB36E2 per way (4 BRAM36 total per L1I)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_l1i_cache #(
  parameter PADDR_WIDTH     = `PADDR_WIDTH,
  parameter CACHE_LINE_BITS = `CACHE_LINE_BITS,  // 512 bits = 64 bytes
  parameter CACHE_SIZE      = `L1I_SIZE_BYTES,   // 16384 bytes
  parameter WAYS            = `L1I_WAYS,         // Default 2
  parameter HART_ID         = 0
)(
  input  wire                       clk_i,
  input  wire                       rst_ni,

  // Pipeline IF Interface (Word-aligned: bits [1:0] omitted)
  input  wire                       fetch_req_valid_i,
  input  wire                       adv_en_i,
  input  wire [WAYS-1:0]            ram_adv_en_i,
  input  wire [WAYS-1:0]            tag_adv_en_i,
  input  wire                       flush_i,
  input  wire [PADDR_WIDTH-1:2]     fetch_paddr_w_i,
  output wire                       fetch_resp_valid_o,
  output wire [63:0]                fetch_inst_o,
  output wire [6:0]                 fetch_meta_o,
  output wire                       fetch_err_o,
  output wire                       fetch_miss_o,
  output wire                       fetch_is_miss_o,

  // Invalidation (FENCE.I)
  input  wire                       fence_i_flush_i,

  // L2 Refill Interface (Word-aligned: bits [1:0] omitted)
  output wire                       refill_req_valid_o,
  output wire [PADDR_WIDTH-1:2]     refill_line_paddr_w_o,
  input  wire                       refill_req_ready_i,
  input  wire                       refill_resp_valid_i,
  input  wire [CACHE_LINE_BITS-1:0] refill_line_data_i,
  input  wire                       refill_resp_err_i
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
  localparam WAY_BITS    = (WAYS <= 2)  ? 1 :
                           (WAYS <= 4)  ? 2 :
                           (WAYS <= 8)  ? 3 : 4;
  localparam integer MAX_WAY_IDX = WAYS - 1;

  // --------------------------------------------------------------------------
  // Control & Pipeline Registers
  // --------------------------------------------------------------------------
  reg                   req_valid_q;
  reg                   miss_busy_q;
  reg                   ref_wr_busy_q;
  reg [2:0]             ref_beat_q;
  reg [447:0]           refill_shift_q;
  reg                   refill_req_valid_q;
  reg                   discard_refill_q;  // fence.i during the miss: the line is not installed
  reg                   miss_killed_q;     // flush during the miss: installed, but not delivered
  reg                   fence_i_flush_q;
  reg                   refill_done_q;
  reg                   refill_err_q;
  reg [6:0]             refill_meta_q;
  reg [WAY_BITS-1:0]    victim_ptr_q;
  reg [PADDR_WIDTH-1:2] s2_paddr_w_q;
  reg [PADDR_WIDTH-1:2] miss_paddr_w_q;
  reg [63:0]            refill_inst64_q;

  // Pre-compute pair eligibility and GPR/FPR rs1/rs2 read codes at refill time (7 BRAM parity bits)
  function automatic [6:0] fn_pair_meta(input [31:0] i0, input [31:0] i1);
    reg [6:0] op0, op1, f7_0, f7_1;
    reg [2:0] f3_0, f3_1;
    reg       alu0, ld1, st1, raw, waw, cp;
    reg       no_r1_0, no_r2_0, no_r1_1, no_r2_1;
    reg       ug1_0, ug2_0, ug1_1, ug2_1;
    reg       fma_0, fma_1, fpop_0, fpop_1;
    reg       uf1_0, uf2_0, uf1_1, uf2_1;
    reg [2:0] c0, c1;
    begin
      op0  = i0[6:0]; f3_0 = i0[14:12]; f7_0 = i0[31:25];
      op1  = i1[6:0]; f3_1 = i1[14:12]; f7_1 = i1[31:25];
      alu0 = (op0 == 7'b0110111) || (op0 == 7'b0010111) ||
             ((op0 == 7'b0010011) && (f3_0 != 3'b001) && (f3_0 != 3'b101)) ||
             ((op0 == 7'b0011011) && (f3_0 == 3'b000)) ||
             ((op0 == 7'b0110011) && (f3_0 != 3'b001) && (f3_0 != 3'b101) &&
              ((f7_0 == 7'b0000000) || ((f7_0 == 7'b0100000) && (f3_0 == 3'b000)))) ||
             ((op0 == 7'b0111011) && (f3_0 == 3'b000) &&
              ((f7_0 == 7'b0000000) || (f7_0 == 7'b0100000)));
      ld1  = (op1 == 7'b0000011) && (f3_1 != 3'b111);
      st1  = (op1 == 7'b0100011) && !f3_1[2];
      raw  = (i0[11:7] != 5'd0) && ((i1[19:15] == i0[11:7]) || (st1 && (i1[24:20] == i0[11:7])));
      waw  = ld1 && (i0[11:7] != 5'd0) && (i0[11:7] == i1[11:7]);
      cp   = alu0 && (ld1 || st1) && !raw && !waw;

      no_r1_0 = (op0 == 7'b0110111) || (op0 == 7'b0010111) || (op0 == 7'b1101111) ||
                ((op0 == 7'b0001111) && (f3_0 != 3'b010)) ||
                ((op0[6:4] == 3'b100) && (op0[1:0] == 2'b11)) ||
                ((op0 == 7'b1010011) && (f7_0[6:2] != 5'b11010) && (f7_0[6:2] != 5'b11110)) ||
                ((op0 == 7'b1110011) && ((f3_0 == 3'b000) || f3_0[2]));
      no_r2_0 = (op0 == 7'b0110111) || (op0 == 7'b0010111) || (op0 == 7'b1101111) ||
                (op0 == 7'b1100111) || (op0 == 7'b0000011) || (op0 == 7'b0000111) ||
                (op0 == 7'b0010011) || (op0 == 7'b0011011) || (op0 == 7'b1110011) ||
                (op0 == 7'b0001111) || ((op0[6:4] == 3'b100) && (op0[1:0] == 2'b11)) ||
                (op0 == 7'b1010011) || (op0 == 7'b0100111) ||
                ((op0 == 7'b0101111) && (f7_0[6:2] == 5'b00010));
      no_r1_1 = (op1 == 7'b0110111) || (op1 == 7'b0010111) || (op1 == 7'b1101111) ||
                ((op1 == 7'b0001111) && (f3_1 != 3'b010)) ||
                ((op1[6:4] == 3'b100) && (op1[1:0] == 2'b11)) ||
                ((op1 == 7'b1010011) && (f7_1[6:2] != 5'b11010) && (f7_1[6:2] != 5'b11110)) ||
                ((op1 == 7'b1110011) && ((f3_1 == 3'b000) || f3_1[2]));
      no_r2_1 = (op1 == 7'b0110111) || (op1 == 7'b0010111) || (op1 == 7'b1101111) ||
                (op1 == 7'b1100111) || (op1 == 7'b0000011) || (op1 == 7'b0000111) ||
                (op1 == 7'b0010011) || (op1 == 7'b0011011) || (op1 == 7'b1110011) ||
                (op1 == 7'b0001111) || ((op1[6:4] == 3'b100) && (op1[1:0] == 2'b11)) ||
                (op1 == 7'b1010011) || (op1 == 7'b0100111) ||
                ((op1 == 7'b0101111) && (f7_1[6:2] == 5'b00010));

      ug1_0 = !no_r1_0 && (i0[19:15] != 5'd0);
      ug2_0 = !no_r2_0 && (i0[24:20] != 5'd0);
      ug1_1 = !no_r1_1 && (i1[19:15] != 5'd0);
      ug2_1 = !no_r2_1 && (i1[24:20] != 5'd0);

      fma_0  = (op0[6:4] == 3'b100) && (op0[1:0] == 2'b11);
      fma_1  = (op1[6:4] == 3'b100) && (op1[1:0] == 2'b11);
      fpop_0 = (op0 == 7'b1010011);
      fpop_1 = (op1 == 7'b1010011);
      uf1_0  = fma_0 || (fpop_0 && (f7_0[6:2] != 5'b11010) && (f7_0[6:2] != 5'b11110));
      uf2_0  = fma_0 || (op0 == 7'b0100111) ||
               (fpop_0 && ((f7_0[6:2] == 5'b00000) || (f7_0[6:2] == 5'b00001) || (f7_0[6:2] == 5'b00010) ||
                           (f7_0[6:2] == 5'b00011) || (f7_0[6:2] == 5'b00100) || (f7_0[6:2] == 5'b00101) ||
                           (f7_0[6:2] == 5'b10100)));
      uf1_1  = fma_1 || (fpop_1 && (f7_1[6:2] != 5'b11010) && (f7_1[6:2] != 5'b11110));
      uf2_1  = fma_1 || (op1 == 7'b0100111) ||
               (fpop_1 && ((f7_1[6:2] == 5'b00000) || (f7_1[6:2] == 5'b00001) || (f7_1[6:2] == 5'b00010) ||
                           (f7_1[6:2] == 5'b00011) || (f7_1[6:2] == 5'b00100) || (f7_1[6:2] == 5'b00101) ||
                           (f7_1[6:2] == 5'b10100)));

      c0 = uf1_0 ? {2'b11, uf2_0} : uf2_0 ? {2'b10, ug1_0} : {1'b0, ug2_0, ug1_0};
      c1 = uf1_1 ? {2'b11, uf2_1} : uf2_1 ? {2'b10, ug1_1} : {1'b0, ug2_1, ug1_1};
      fn_pair_meta = {c1, c0, cp};
    end
  endfunction

  // Zero-MUX VIPT lookup address (directly from IF1 pc_q[11:3] for 4-way 16KB!)
  wire [INDEX_BITS-1:0]  look_idx     = fetch_paddr_w_i[5+INDEX_BITS:6];
  wire [2:0]             look_dw      = fetch_paddr_w_i[5:3];

  wire [TAG_WIDTH-1:0]   s2_tag       = s2_paddr_w_q[PADDR_WIDTH-1:6+INDEX_BITS];

  wire [INDEX_BITS-1:0]  miss_idx     = miss_paddr_w_q[5+INDEX_BITS:6];
  wire [TAG_WIDTH-1:0]   miss_tag     = miss_paddr_w_q[PADDR_WIDTH-1:6+INDEX_BITS];
  wire [2:0]             miss_dw      = miss_paddr_w_q[5:3];

  // A branch that leaves the line still lets it be written: a loop whose backward
  // branch ends a line would miss on the next line in every round otherwise
  wire refill_start = miss_busy_q && !ref_wr_busy_q && refill_resp_valid_i && !refill_resp_err_i && !discard_refill_q && !fence_i_flush_q;
  wire refill_wr_en = refill_start || (ref_wr_busy_q && !fence_i_flush_q);
  wire refill_fin   = ref_wr_busy_q && (ref_beat_q == 3'd7) && !fence_i_flush_q;

  wire [INDEX_BITS+2:0] wr_dw_addr  = {miss_idx, (ref_wr_busy_q ? ref_beat_q : 3'd0)};
  wire [63:0]           wr_dw_data  = ref_wr_busy_q ? refill_shift_q[63:0] : refill_line_data_i[63:0];
  wire [6:0]            wr_dw_meta  = fn_pair_meta(wr_dw_data[31:0], wr_dw_data[63:32]);

  // --------------------------------------------------------------------------
  // Tag (LUTRAM PIPE=1), Data (71-bit BRAM: 64b pair + 7b parity meta), and Valid Arrays
  // --------------------------------------------------------------------------
  wire [TAG_WIDTH-1:0] tag_rdata [0:WAYS-1];
  wire [70:0]          way_dword [0:WAYS-1];
  wire [WAYS-1:0]      way_tag_hit;
  wire [WAYS-1:0]      way_hit;

  genvar w;
  generate
    for (w = 0; w < WAYS; w = w + 1) begin : gen_way
      reg [SETS-1:0] valid_q;
      reg            way_vld_s2_q;

      wire way_is_vic  = (victim_ptr_q == w[WAY_BITS-1:0]);
      wire way_tag_wen = refill_start && way_is_vic;
      wire way_dat_wen = refill_wr_en && way_is_vic;
      wire way_vld_set = refill_fin   && way_is_vic;

      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          valid_q      <= {SETS{1'b0}};
          way_vld_s2_q <= 1'b0;
        end else begin
          if (tag_adv_en_i[w]) begin
            way_vld_s2_q <= !fence_i_flush_q && valid_q[look_idx];
          end
          if (fence_i_flush_q) begin
            valid_q <= {SETS{1'b0}};
          end else if (way_vld_set) begin
            valid_q[miss_idx] <= 1'b1;
          end else if (way_tag_wen) begin
            valid_q[miss_idx] <= 1'b0;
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
      ) u_tag_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .we   (way_tag_wen),
        .waddr(miss_idx),
        .wdata(miss_tag),
        .re   (tag_adv_en_i[w]),
        .raddr(look_idx),
        .rdata(tag_rdata[w])
      );

      // 71-bit wide BRAM per way (1024 x 71 = 2 RAMB36E2 using 7 parity bits)
      am_bram_sdp #(
        .W        (71),
        .ADDR_W   (INDEX_BITS + 3),
        .INIT_ZERO(1)
      ) u_data_ram (
        .clk  (clk_i),
        .we   (way_dat_wen),
        .waddr(wr_dw_addr),
        .wdata({wr_dw_meta, wr_dw_data}),
        .re   (ram_adv_en_i[w]),
        .raddr({look_idx, look_dw}),
        .rdata(way_dword[w])
      );

      // 1-CARRY8 (24-bit) + parallel high-bit tag compare for 400 MHz
      wire tag_lo_eq = (tag_rdata[w][23:0] == s2_tag[23:0]);
      wire tag_hi_eq = (tag_rdata[w][TAG_WIDTH-1:24] == s2_tag[TAG_WIDTH-1:24]);
      assign way_tag_hit[w] = way_vld_s2_q && tag_hi_eq && tag_lo_eq;
      assign way_hit[w]     = req_valid_q && way_tag_hit[w];
    end
  endgenerate

  wire any_hit = |way_hit;

  // Single-LUT5 3:1 output mux for 2-way VIPT (refill vs way1 vs way0, straight to IF2)
  wire [70:0] resp_out_comb;
  generate
    if (WAYS == 2) begin : gen_out_2w
      (* max_fanout = 16 *) wire way1_data_sel = way_tag_hit[1];
      assign resp_out_comb = refill_done_q ? {refill_meta_q, refill_inst64_q} :
                             way1_data_sel ? way_dword[1]    : way_dword[0];
    end else begin : gen_out_nw
      reg [70:0] hit_way_inst;
      integer wi;
      always @(*) begin
        hit_way_inst = 71'd0;
        for (wi = 0; wi < WAYS; wi = wi + 1) begin
          if (way_hit[wi])
            hit_way_inst = hit_way_inst | way_dword[wi];
        end
      end
      assign resp_out_comb = refill_done_q ? {refill_meta_q, refill_inst64_q} : hit_way_inst;
    end
  endgenerate

  wire is_miss_now             = req_valid_q && !miss_busy_q && !flush_i && !fence_i_flush_q && !any_hit;
  wire resp_valid_comb         = !(flush_i || fence_i_flush_q) && (refill_done_q || (req_valid_q && !miss_busy_q));
  assign fetch_resp_valid_o    = resp_valid_comb;
  assign fetch_inst_o          = resp_out_comb[63:0];
  assign fetch_meta_o          = resp_out_comb[70:64];
  assign fetch_err_o           = !(flush_i || fence_i_flush_q) && refill_done_q && refill_err_q;
  assign fetch_miss_o          = miss_busy_q;
  assign fetch_is_miss_o       = is_miss_now;
  assign refill_req_valid_o    = refill_req_valid_q;
  assign refill_line_paddr_w_o = {miss_paddr_w_q[PADDR_WIDTH-1:6], 4'b0000};

  // Dedicated 1-LUT6 next-state logic for req_valid_q
  (* keep = "true" *) wire req_valid_en_pre = !miss_busy_q && !flush_i && !fence_i_flush_q;
  wire req_valid_d;
  generate
    if (WAYS == 2) begin : gen_req_vld_2w
      (* dont_touch = "true" *) sukuna_l1i_req_vld_lut u_req_vld_d (
        .en_pre_i(req_valid_en_pre),
        .req_v_i (req_valid_q),
        .hit0_i  (way_tag_hit[0]),
        .hit1_i  (way_tag_hit[1]),
        .adv_i   (adv_en_i),
        .f_vld_i (fetch_req_valid_i),
        .o       (req_valid_d)
      );
    end else begin : gen_req_vld_nw
      assign req_valid_d = req_valid_en_pre && !is_miss_now && (adv_en_i ? fetch_req_valid_i : req_valid_q);
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Sequential Control & 8-Beat Refill State Machine
  // --------------------------------------------------------------------------
  wire [WAY_BITS-1:0] victim_ptr_next =
    (victim_ptr_q == MAX_WAY_IDX[WAY_BITS-1:0]) ? {WAY_BITS{1'b0}} : (victim_ptr_q + 1'b1);

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      req_valid_q         <= 1'b0;
      miss_busy_q         <= 1'b0;
      ref_wr_busy_q       <= 1'b0;
      ref_beat_q          <= 3'd0;
      refill_shift_q      <= 448'd0;
      refill_req_valid_q  <= 1'b0;
      discard_refill_q    <= 1'b0;
      miss_killed_q       <= 1'b0;
      fence_i_flush_q     <= 1'b0;
      refill_done_q       <= 1'b0;
      refill_err_q        <= 1'b0;
      refill_meta_q       <= 7'd0;
      victim_ptr_q        <= {WAY_BITS{1'b0}};
      s2_paddr_w_q        <= {(PADDR_WIDTH-2){1'b0}};
      miss_paddr_w_q      <= {(PADDR_WIDTH-2){1'b0}};
      refill_inst64_q     <= 64'd0;
    end else begin
      fence_i_flush_q <= fence_i_flush_i;
      req_valid_q     <= req_valid_d;
      if (adv_en_i) begin
        s2_paddr_w_q <= fetch_paddr_w_i;
      end

      // Hold refill_done_q & refill_err_q across !adv_en_i
      if (flush_i || fence_i_flush_q) begin
        refill_done_q <= 1'b0;
        refill_err_q  <= 1'b0;
      end else if (refill_fin && !miss_killed_q) begin
        refill_done_q <= 1'b1;
        refill_err_q  <= 1'b0;
      end else if (adv_en_i) begin
        refill_done_q <= 1'b0;
        refill_err_q  <= 1'b0;
      end

      // Decouple 448-bit shift register CE from flush_i / fence_i_flush_q!
      if (ref_wr_busy_q) begin
        refill_shift_q <= {64'd0, refill_shift_q[447:64]};
      end else if (miss_busy_q && refill_resp_valid_i) begin
        refill_shift_q <= refill_line_data_i[511:64];
      end

      if (!miss_busy_q && adv_en_i) begin
        miss_paddr_w_q <= s2_paddr_w_q;
      end

      miss_killed_q <= miss_busy_q && (miss_killed_q || flush_i || fence_i_flush_q);

      if (!miss_busy_q) begin
        discard_refill_q    <= 1'b0;
        ref_wr_busy_q       <= 1'b0;
        if (flush_i || fence_i_flush_q) begin
          // req_valid_q cleared by req_valid_d
        end else if (is_miss_now) begin
          miss_busy_q        <= 1'b1;
          refill_req_valid_q <= 1'b1;
          miss_paddr_w_q     <= s2_paddr_w_q;
        end
      end else if (ref_wr_busy_q) begin
        if (fence_i_flush_q) begin
          // Abort incomplete refill write immediately (valid bit was not set yet)
          ref_wr_busy_q    <= 1'b0;
          miss_busy_q      <= 1'b0;
          discard_refill_q <= 1'b0;
        end else begin
          if (ref_beat_q == miss_dw) begin
            refill_inst64_q <= refill_shift_q[63:0];
            refill_meta_q   <= wr_dw_meta;
          end
          if (ref_beat_q == 3'd7) begin
            ref_wr_busy_q <= 1'b0;
            miss_busy_q   <= 1'b0;
            victim_ptr_q  <= victim_ptr_next;
          end else begin
            ref_beat_q <= ref_beat_q + 3'd1;
          end
        end
      end else begin
        // Waiting for L2 refill response
        if (refill_req_valid_q && refill_req_ready_i) begin
          refill_req_valid_q <= 1'b0;
        end
        if (refill_resp_valid_i) begin
          refill_req_valid_q <= 1'b0;
          discard_refill_q   <= 1'b0;
          if (!discard_refill_q && !fence_i_flush_q) begin
            if (refill_resp_err_i) begin
              // Bus error on I-fetch refill: do NOT install into L1I; deliver Instruction Access Fault,
              // unless the fetch was flushed
              refill_done_q <= !miss_killed_q && !flush_i;
              refill_err_q  <= !miss_killed_q && !flush_i;
              miss_busy_q   <= 1'b0;
            end else begin
              // Beat 0 written on this edge; capture if miss_dw==0, shift beats 1..7 on subsequent cycles
              if (miss_dw == 3'd0) begin
                refill_inst64_q <= refill_line_data_i[63:0];
                refill_meta_q   <= wr_dw_meta;
              end
              ref_wr_busy_q   <= 1'b1;
              ref_beat_q      <= 3'd1;
            end
          end else begin
            // Discarded refill (fence.i arrived during the wait); IF1 holds redirected pc_q and retries next cycle
            miss_busy_q <= 1'b0;
          end
        end else if (fence_i_flush_q) begin
          discard_refill_q <= 1'b1;
        end
      end
    end
  end

`ifndef SYNTHESIS
  wire orig_req_valid_d = miss_busy_q ? 1'b0 :
                          (flush_i || fence_i_flush_q || is_miss_now) ? 1'b0 :
                          adv_en_i ? fetch_req_valid_i : req_valid_q;
  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (ram_adv_en_i !== {WAYS{adv_en_i}}) begin
        $fatal(1, "l1i_cache: ram_adv_en_i mismatch");
      end
      if (tag_adv_en_i !== {WAYS{adv_en_i}}) begin
        $fatal(1, "l1i_cache: tag_adv_en_i mismatch");
      end
      if (req_valid_d !== orig_req_valid_d) begin
        $fatal(1, "l1i_cache: req_valid_d mismatch");
      end
      if (ref_wr_busy_q && (wr_dw_meta !== fn_pair_meta(refill_shift_q[31:0], refill_shift_q[63:32]))) begin
        $fatal(1, "l1i_cache: wr_dw_meta shift mismatch");
      end
      if (!ref_wr_busy_q && (wr_dw_meta !== fn_pair_meta(refill_line_data_i[31:0], refill_line_data_i[63:32]))) begin
        $fatal(1, "l1i_cache: wr_dw_meta beat0 mismatch");
      end
    end
  end
`endif

  wire [31:0] _unused_hid = HART_ID;
  wire _unused_l1i = &{1'b0, _unused_hid, 1'b0};

endmodule

// 6-input next-state cell for L1I stage-2 valid flag
module sukuna_l1i_req_vld_lut (
  input  wire en_pre_i,
  input  wire req_v_i,
  input  wire hit0_i,
  input  wire hit1_i,
  input  wire adv_i,
  input  wire f_vld_i,
  output wire o
);
  /* verilator inline_module */
  assign o = en_pre_i && (!req_v_i || hit0_i || hit1_i) && (adv_i ? f_vld_i : req_v_i);
endmodule

`default_nettype wire
