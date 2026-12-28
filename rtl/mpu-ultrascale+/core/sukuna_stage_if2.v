// ============================================================================
// Pipeline Stage: IF2 (Zero-MUX Non-Shifting Issue with BRAM-Hold) (Verilog 2005)
//   - S (L1I BRAM output after way select) always delivers 1 even-aligned pair [8N, 8N+4]
//   - R (reg_inst0_q, reg_inst1_q): reg_inst0_q <- S[31:0], reg_inst1_q <- S[63:32] always
//   - Zero hold MUXes, zero skid buffers: S is held in L1I BRAM via if2_stall_req_o (FF)
//   - Deferred L1I miss tags per-slot reg_s0_miss_q / reg_s1_miss_q without gating data CE
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_if2 #(
  parameter HART_ID  = 0,
  parameter XLEN     = `XLEN,
  parameter RESET_PC = 64'h0000_0000_8000_0000
)(
  input  wire             clk_i,
  input  wire             rst_ni,

  // Pipeline flow controls
  input  wire             stall_i,
  input  wire             stall_n_i,
  input  wire             ex_stall_n_i,
  input  wire             flush_i,
  input  wire             id_can_pair_inv_i,

  // Inputs from IF1 stage
  input  wire             if1_valid_i,
  input  wire [XLEN-1:0]  if1_pc_i,
  input  wire             if1_odd_i,
  input  wire             if1_fault_i,
  input  wire             if1_acc_fault_i,

  // L1I Response Interface (64-bit even-aligned pair + 7-bit parity metadata)
  input  wire             l1i_resp_valid_i,
  input  wire [63:0]      l1i_inst_i,
  input  wire [6:0]       l1i_meta_i,
  input  wire             l1i_err_i,
  input  wire             l1i_miss_i,
  input  wire             l1i_is_miss_i,

  // Pure FF-driven S-hold request to L1I BRAM ENARDEN & IF1
  output wire             if2_stall_req_o,

  // Pipeline outputs to ID stage
  output wire             if2_valid0_o,
  output wire [XLEN-1:0]  if2_pc0_o,
  output wire [31:0]      if2_inst0_o,
  output wire             if2_fault0_o,
  output wire             if2_acc_fault0_o,
  output wire             if2_s0_miss_o,

  output wire             if2_valid1_o,
  output wire [XLEN-1:0]  if2_pc1_o,
  output wire [31:0]      if2_inst1_o,
  output wire             if2_fault1_o,
  output wire             if2_acc_fault1_o,
  output wire             if2_s1_miss_o,

  output wire             if2_slot1_is_older_o,
  output wire             if2_can_pair_even_o,
  output wire             if2_s0_is_fma_o,
  output wire             if2_s1_is_fma_o,
  output wire             if2_s0_ugpr1_o,
  output wire             if2_s0_ugpr2_o,
  output wire             if2_s1_ugpr1_o,
  output wire             if2_s1_ugpr2_o,
  output wire             if2_s0_ufpr1_o,
  output wire             if2_s0_ufpr2_o,
  output wire             if2_s1_ufpr1_o,
  output wire             if2_s1_ufpr2_o
);

  // Main stage registers R (direct from L1I S, zero hold MUXes)
  reg              reg_valid0_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   reg_pc0_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 16 *) reg [31:0] reg_inst0_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              reg_fault0_q;
  reg              reg_acc_fault0_q;
  reg              reg_s0_miss_q;

  reg              reg_valid1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]   reg_pc1_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 16 *) reg [31:0] reg_inst1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg              reg_fault1_q;
  reg              reg_acc_fault1_q;
  reg              reg_s1_miss_q;

  reg              reg_can_pair_even_q;
  reg              reg_s0_is_fma_q;
  reg              reg_s1_is_fma_q;
  reg              reg_s0_ugpr1_q;
  reg              reg_s0_ugpr2_q;
  reg              reg_s1_ugpr1_q;
  reg              reg_s1_ugpr2_q;
  reg              reg_s0_ufpr1_q;
  reg              reg_s0_ufpr2_q;
  reg              reg_s1_ufpr1_q;
  reg              reg_s1_ufpr2_q;
  reg              slot1_is_older_q;
  reg              s_taken_lo_q;

  wire eff_v0 = reg_valid0_q && !reg_s0_miss_q;
  wire eff_v1 = reg_valid1_q && !reg_s1_miss_q;

  // Pure FF-driven Cyc 1 S-hold: even pair in R cannot pair -> s0 <- C, s1 holds B, S holds [C,D]
  wire eff_can_pair_even = reg_can_pair_even_q;
  (* max_fanout = 16 *) wire hold_s_cyc1 = !slot1_is_older_q && eff_v0 && eff_v1 && !eff_can_pair_even;
  wire cyc2_state = slot1_is_older_q && eff_v0 && eff_v1;

  assign if2_stall_req_o = hold_s_cyc1;

  wire in_acc_fault   = if1_acc_fault_i || (l1i_resp_valid_i && l1i_err_i);
  wire resp_available = if1_valid_i && !l1i_miss_i && (l1i_resp_valid_i || if1_fault_i);

  wire ce_s0_data = ex_stall_n_i && !cyc2_state;
  wire ce_s1_data = ex_stall_n_i && !hold_s_cyc1;
  wire ce_s0_flg  = flush_i || (ex_stall_n_i && (!cyc2_state || id_can_pair_inv_i));
  wire clr_s0_flg = flush_i || cyc2_state;
  wire ce_s1_flg  = flush_i || ce_s1_data;

  // Registered outputs to ID stage
  assign if2_valid0_o         = reg_valid0_q;
  assign if2_pc0_o            = reg_pc0_q;
  assign if2_inst0_o          = reg_inst0_q;
  assign if2_fault0_o         = reg_fault0_q;
  assign if2_acc_fault0_o     = reg_acc_fault0_q;
  assign if2_s0_miss_o        = reg_s0_miss_q;

  assign if2_valid1_o         = reg_valid1_q;
  assign if2_pc1_o            = reg_pc1_q;
  assign if2_inst1_o          = reg_inst1_q;
  assign if2_fault1_o         = reg_fault1_q;
  assign if2_acc_fault1_o     = reg_acc_fault1_q;
  assign if2_s1_miss_o        = reg_s1_miss_q;

  assign if2_slot1_is_older_o = slot1_is_older_q;
  assign if2_can_pair_even_o  = eff_can_pair_even;
  assign if2_s0_is_fma_o      = reg_s0_is_fma_q;
  assign if2_s1_is_fma_o      = reg_s1_is_fma_q;
  assign if2_s0_ugpr1_o       = reg_s0_ugpr1_q;
  assign if2_s0_ugpr2_o       = reg_s0_ugpr2_q;
  assign if2_s1_ugpr1_o       = reg_s1_ugpr1_q;
  assign if2_s1_ugpr2_o       = reg_s1_ugpr2_q;
  assign if2_s0_ufpr1_o       = reg_s0_ufpr1_q;
  assign if2_s0_ufpr2_o       = reg_s0_ufpr2_q;
  assign if2_s1_ufpr1_o       = reg_s1_ufpr1_q;
  assign if2_s1_ufpr2_o       = reg_s1_ufpr2_q;

  wire in_no_flt    = !if1_fault_i && !in_acc_fault;
  wire in_s0_is_fma = (l1i_inst_i[6:4] == 3'b100) && (l1i_inst_i[1:0] == 2'b11);
  wire in_s1_is_fma = (l1i_inst_i[38:36] == 3'b100) && (l1i_inst_i[33:32] == 2'b11);
  wire [2:0] in_s0_mc = l1i_meta_i[3:1];
  wire [2:0] in_s1_mc = l1i_meta_i[6:4];
  wire in_s0_ugpr1  = in_no_flt && in_s0_mc[0] && (!in_s0_mc[2] || !in_s0_mc[1]);
  wire in_s0_ugpr2  = in_no_flt && !in_s0_mc[2] && in_s0_mc[1];
  wire in_s0_ufpr1  = in_no_flt && in_s0_mc[2] && in_s0_mc[1];
  wire in_s0_ufpr2  = in_no_flt && in_s0_mc[2] && (!in_s0_mc[1] || in_s0_mc[0]);
  wire in_s1_ugpr1  = in_no_flt && in_s1_mc[0] && (!in_s1_mc[2] || !in_s1_mc[1]);
  wire in_s1_ugpr2  = in_no_flt && !in_s1_mc[2] && in_s1_mc[1];
  wire in_s1_ufpr1  = in_no_flt && in_s1_mc[2] && in_s1_mc[1];
  wire in_s1_ufpr2  = in_no_flt && in_s1_mc[2] && (!in_s1_mc[1] || in_s1_mc[0]);

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      reg_valid0_q        <= 1'b0;
      reg_pc0_q           <= {XLEN{1'b0}};
      reg_inst0_q         <= 32'h00000013;
      reg_fault0_q        <= 1'b0;
      reg_acc_fault0_q    <= 1'b0;
      reg_s0_miss_q       <= 1'b0;
      reg_valid1_q        <= 1'b0;
      reg_pc1_q           <= {XLEN{1'b0}};
      reg_inst1_q         <= 32'h00000013;
      reg_fault1_q        <= 1'b0;
      reg_acc_fault1_q    <= 1'b0;
      reg_s1_miss_q       <= 1'b0;
      reg_can_pair_even_q <= 1'b0;
      reg_s0_is_fma_q     <= 1'b0;
      reg_s1_is_fma_q     <= 1'b0;
      reg_s0_ugpr1_q      <= 1'b0;
      reg_s0_ugpr2_q      <= 1'b0;
      reg_s1_ugpr1_q      <= 1'b0;
      reg_s1_ugpr2_q      <= 1'b0;
      reg_s0_ufpr1_q      <= 1'b0;
      reg_s0_ufpr2_q      <= 1'b0;
      reg_s1_ufpr1_q      <= 1'b0;
      reg_s1_ufpr2_q      <= 1'b0;
      slot1_is_older_q    <= 1'b0;
      s_taken_lo_q        <= 1'b0;
    end else begin
      if (ce_s0_flg) begin
        reg_fault0_q     <= clr_s0_flg ? 1'b0 : if1_fault_i;
        reg_acc_fault0_q <= clr_s0_flg ? 1'b0 : in_acc_fault;
        reg_valid0_q     <= clr_s0_flg ? 1'b0 : (resp_available && !if1_odd_i);
        reg_s0_miss_q    <= clr_s0_flg ? 1'b0 : (resp_available && l1i_is_miss_i);
        reg_s0_is_fma_q  <= clr_s0_flg ? 1'b0 : in_s0_is_fma;
        reg_s0_ugpr1_q   <= clr_s0_flg ? 1'b0 : in_s0_ugpr1;
        reg_s0_ugpr2_q   <= clr_s0_flg ? 1'b0 : in_s0_ugpr2;
        reg_s0_ufpr1_q   <= clr_s0_flg ? 1'b0 : in_s0_ufpr1;
        reg_s0_ufpr2_q   <= clr_s0_flg ? 1'b0 : in_s0_ufpr2;
      end

      if (ce_s1_flg) begin
        reg_fault1_q     <= flush_i ? 1'b0 : if1_fault_i;
        reg_acc_fault1_q <= flush_i ? 1'b0 : in_acc_fault;
        reg_valid1_q     <= flush_i ? 1'b0 : resp_available;
        reg_s1_miss_q    <= flush_i ? 1'b0 : (resp_available && l1i_is_miss_i);
        reg_s1_is_fma_q  <= flush_i ? 1'b0 : in_s1_is_fma;
        reg_s1_ugpr1_q   <= flush_i ? 1'b0 : in_s1_ugpr1;
        reg_s1_ugpr2_q   <= flush_i ? 1'b0 : in_s1_ugpr2;
        reg_s1_ufpr1_q   <= flush_i ? 1'b0 : in_s1_ufpr1;
        reg_s1_ufpr2_q   <= flush_i ? 1'b0 : in_s1_ufpr2;
      end

      if (ce_s0_data) begin
        reg_inst0_q <= l1i_inst_i[31:0];
        reg_pc0_q   <= if1_pc_i;
      end
      if (ce_s1_data) begin
        reg_inst1_q <= l1i_inst_i[63:32];
        reg_pc1_q   <= {if1_pc_i[XLEN-1:3], 3'b100};
      end

      if (flush_i) begin
        reg_can_pair_even_q <= 1'b0;
        slot1_is_older_q    <= 1'b0;
        s_taken_lo_q        <= 1'b0;
      end else if (stall_n_i) begin
        reg_can_pair_even_q <= hold_s_cyc1 ? 1'b0 : (in_no_flt && l1i_meta_i[0]);
        s_taken_lo_q        <= hold_s_cyc1 && resp_available && !l1i_is_miss_i;
        slot1_is_older_q    <= hold_s_cyc1 ? 1'b1 :
                               cyc2_state  ? id_can_pair_inv_i :
                               (resp_available && if1_odd_i);
      end
    end
  end

  wire [31:0] _unused_hart = HART_ID;
  wire _unused = &{1'b0, _unused_hart, stall_i, s_taken_lo_q, 1'b0};

`ifndef SYNTHESIS
  function automatic [3:0] fn_chk_use_flags(input [31:0] inst);
    reg [6:0] op, f7;
    reg [2:0] f3;
    reg       no_r1, no_r2, ug1, ug2, is_fma, fpop, uf1, uf2;
    begin
      op     = inst[6:0];
      f3     = inst[14:12];
      f7     = inst[31:25];
      no_r1  = (op == 7'b0110111) || (op == 7'b0010111) || (op == 7'b1101111) ||
               ((op == 7'b0001111) && (f3 != 3'b010)) ||
               ((op[6:4] == 3'b100) && (op[1:0] == 2'b11)) ||
               ((op == 7'b1010011) && (f7[6:2] != 5'b11010) && (f7[6:2] != 5'b11110)) ||
               ((op == 7'b1110011) && ((f3 == 3'b000) || f3[2]));
      no_r2  = (op == 7'b0110111) || (op == 7'b0010111) || (op == 7'b1101111) ||
               (op == 7'b1100111) || (op == 7'b0000011) || (op == 7'b0000111) ||
               (op == 7'b0010011) || (op == 7'b0011011) || (op == 7'b1110011) ||
               (op == 7'b0001111) || ((op[6:4] == 3'b100) && (op[1:0] == 2'b11)) ||
               (op == 7'b1010011) || (op == 7'b0100111) ||
               ((op == 7'b0101111) && (f7[6:2] == 5'b00010));
      ug1    = !no_r1 && (inst[19:15] != 5'd0);
      ug2    = !no_r2 && (inst[24:20] != 5'd0);
      is_fma = (op[6:4] == 3'b100) && (op[1:0] == 2'b11);
      fpop   = (op == 7'b1010011);
      uf1    = is_fma || (fpop && (f7[6:2] != 5'b11010) && (f7[6:2] != 5'b11110));
      uf2    = is_fma || (op == 7'b0100111) ||
               (fpop && ((f7[6:2] == 5'b00000) || (f7[6:2] == 5'b00001) || (f7[6:2] == 5'b00010) ||
                         (f7[6:2] == 5'b00011) || (f7[6:2] == 5'b00100) || (f7[6:2] == 5'b00101) ||
                         (f7[6:2] == 5'b10100)));
      fn_chk_use_flags = {ug1, ug2, uf1, uf2};
    end
  endfunction

  wire orig_wen_s0 = !stall_i && !cyc2_state;
  wire orig_wen_s1 = !stall_i && !hold_s_cyc1;
  reg [8:0]      sh_s0_flg_q;
  reg [8:0]      sh_s1_flg_q;
  reg            sh_can_pair_even_q;
  reg [31:0]     sh_inst0_q, sh_inst1_q;
  reg [XLEN-1:0] sh_pc0_q, sh_pc1_q;
  wire [8:0] cur_s0_flg = {reg_valid0_q, reg_fault0_q, reg_acc_fault0_q, reg_s0_miss_q,
                           reg_s0_is_fma_q, reg_s0_ugpr1_q, reg_s0_ugpr2_q, reg_s0_ufpr1_q, reg_s0_ufpr2_q};
  wire [8:0] cur_s1_flg = {reg_valid1_q, reg_fault1_q, reg_acc_fault1_q, reg_s1_miss_q,
                           reg_s1_is_fma_q, reg_s1_ugpr1_q, reg_s1_ugpr2_q, reg_s1_ufpr1_q, reg_s1_ufpr2_q};
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sh_s0_flg_q        <= 9'd0;
      sh_s1_flg_q        <= 9'd0;
      sh_can_pair_even_q <= 1'b0;
      sh_inst0_q         <= 32'h00000013;
      sh_pc0_q           <= {XLEN{1'b0}};
      sh_inst1_q         <= 32'h00000013;
      sh_pc1_q           <= {XLEN{1'b0}};
    end else if (flush_i) begin
      sh_s0_flg_q        <= 9'd0;
      sh_s1_flg_q        <= 9'd0;
      sh_can_pair_even_q <= 1'b0;
    end else if (stall_n_i) begin
      sh_can_pair_even_q <= hold_s_cyc1 ? 1'b0 : l1i_meta_i[0];
      if (orig_wen_s0) begin
        sh_inst0_q  <= l1i_inst_i[31:0];
        sh_pc0_q    <= if1_pc_i;
        sh_s0_flg_q <= {resp_available && !if1_odd_i, if1_fault_i, in_acc_fault,
                        resp_available && l1i_is_miss_i, in_s0_is_fma,
                        in_s0_ugpr1, in_s0_ugpr2,
                        in_s0_ufpr1, in_s0_ufpr2};
      end else if (id_can_pair_inv_i) begin
        sh_s0_flg_q <= 9'd0;
      end
      if (orig_wen_s1) begin
        sh_inst1_q  <= l1i_inst_i[63:32];
        sh_pc1_q    <= {if1_pc_i[XLEN-1:3], 3'b100};
        sh_s1_flg_q <= {resp_available, if1_fault_i, in_acc_fault,
                        resp_available && l1i_is_miss_i, in_s1_is_fma,
                        in_s1_ugpr1, in_s1_ugpr2,
                        in_s1_ufpr1, in_s1_ufpr2};
      end
    end
  end

  function automatic fn_chk_pair_blk(input [31:0] i0, input [31:0] i1);
    reg [6:0] op0, op1, f7_0;
    reg [2:0] f3_0, f3_1;
    reg       alu0, ld1, st1, raw, waw;
    begin
      op0  = i0[6:0]; f3_0 = i0[14:12]; f7_0 = i0[31:25];
      op1  = i1[6:0]; f3_1 = i1[14:12];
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
      fn_chk_pair_blk = alu0 && (ld1 || st1) && !raw && !waw;
    end
  endfunction

  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (stall_n_i !== !stall_i) begin
        $fatal(1, "stage_if2: stall_n_i mismatch");
      end
      if (ce_s0_data !== orig_wen_s0) begin
        $fatal(1, "stage_if2: ce_s0_data mismatch");
      end
      if (ce_s1_data !== orig_wen_s1) begin
        $fatal(1, "stage_if2: ce_s1_data mismatch");
      end
      if (cur_s0_flg !== sh_s0_flg_q) begin
        $fatal(1, "stage_if2: slot0 flag CE shadow mismatch");
      end
      if (cur_s1_flg !== sh_s1_flg_q) begin
        $fatal(1, "stage_if2: slot1 flag CE shadow mismatch");
      end
      if (reg_valid0_q && ((reg_inst0_q !== sh_inst0_q) || (reg_pc0_q !== sh_pc0_q))) begin
        $fatal(1, "stage_if2: slot0 inst/pc shadow mismatch");
      end
      if (reg_valid1_q && ((reg_inst1_q !== sh_inst1_q) || (reg_pc1_q !== sh_pc1_q))) begin
        $fatal(1, "stage_if2: slot1 inst/pc shadow mismatch");
      end
      if (eff_can_pair_even !== (sh_can_pair_even_q && !reg_fault0_q && !reg_acc_fault0_q && !reg_fault1_q && !reg_acc_fault1_q)) begin
        $fatal(1, "stage_if2: eff_can_pair_even shadow mismatch");
      end
      if (resp_available && !l1i_is_miss_i && in_no_flt) begin
        if ({in_s0_ugpr1, in_s0_ugpr2, in_s0_ufpr1, in_s0_ufpr2} !== fn_chk_use_flags(l1i_inst_i[31:0])) begin
          $fatal(1, "stage_if2: slot0 parity use-flag decode mismatch");
        end
        if ({in_s1_ugpr1, in_s1_ugpr2, in_s1_ufpr1, in_s1_ufpr2} !== fn_chk_use_flags(l1i_inst_i[63:32])) begin
          $fatal(1, "stage_if2: slot1 parity use-flag decode mismatch");
        end
      end
      if (eff_v0 && !reg_fault0_q && !reg_acc_fault0_q) begin
        if ({reg_s0_ugpr1_q, reg_s0_ugpr2_q, reg_s0_ufpr1_q, reg_s0_ufpr2_q} !== fn_chk_use_flags(reg_inst0_q)) begin
          $fatal(1, "stage_if2: slot0 registered use-flag mismatch");
        end
      end
      if (eff_v1 && !reg_fault1_q && !reg_acc_fault1_q) begin
        if ({reg_s1_ugpr1_q, reg_s1_ugpr2_q, reg_s1_ufpr1_q, reg_s1_ufpr2_q} !== fn_chk_use_flags(reg_inst1_q)) begin
          $fatal(1, "stage_if2: slot1 registered use-flag mismatch");
        end
      end
    end
    if (rst_ni && !flush_i && !stall_i) begin
      if (eff_v0 && eff_v1) begin
        if (!slot1_is_older_q && (reg_pc1_q !== (reg_pc0_q + 64'd4))) begin
          $display("ERROR [sukuna_stage_if2 hart %0d]: non-contiguous even pair pc0=0x%h pc1=0x%h",
                   HART_ID, reg_pc0_q, reg_pc1_q);
          $fatal(1, "sukuna_stage_if2: non-contiguous even pair");
        end
        if (slot1_is_older_q && (reg_pc0_q !== (reg_pc1_q + 64'd4))) begin
          $display("ERROR [sukuna_stage_if2 hart %0d]: non-contiguous odd pair pc1=0x%h pc0=0x%h",
                   HART_ID, reg_pc1_q, reg_pc0_q);
          $fatal(1, "sukuna_stage_if2: non-contiguous odd pair");
        end
        if (!slot1_is_older_q && !reg_fault0_q && !reg_acc_fault0_q && !reg_fault1_q && !reg_acc_fault1_q) begin
          if (reg_can_pair_even_q !== fn_chk_pair_blk(reg_inst0_q, reg_inst1_q)) begin
            $display("ERROR [sukuna_stage_if2 hart %0d]: parity can_pair mismatch got=%b exp=%b i0=0x%h i1=0x%h pc0=0x%h",
                     HART_ID, reg_can_pair_even_q, fn_chk_pair_blk(reg_inst0_q, reg_inst1_q),
                     reg_inst0_q, reg_inst1_q, reg_pc0_q);
            $fatal(1, "sukuna_stage_if2: parity can_pair mismatch");
          end
        end
      end
    end
  end
`endif

endmodule
