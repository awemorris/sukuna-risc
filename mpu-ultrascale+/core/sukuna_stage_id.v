// ============================================================================
// Pipeline Stage: ID (Unified Decode + RF Read + WB Bypass + FWD Pre-Decode)
// UltraScale+ 5-Stage Pipeline: IF1 -> IF2 -> ID -> EX -> WB
// Merges former ID1 + ID2 + ID3 stages into a single 400 MHz-friendly stage.
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_id #(
  parameter XLEN = `XLEN
)(
  input  wire             clk_i,
  input  wire             rst_ni,

  // Pipeline flow controls
  input  wire             stall_i,
  input  wire             flush_i,
  output wire             id_can_pair_inv_o,
  output wire             id_load_use_stall_o,

  // Inputs from IF2
  input  wire             if2_valid0_i,
  input  wire [XLEN-1:0]  if2_pc0_i,
  input  wire [31:0]      if2_inst0_i,
  input  wire             if2_fault0_i,
  input  wire             if2_acc_fault0_i,
  input  wire             if2_s0_miss_i,

  input  wire             if2_valid1_i,
  input  wire [XLEN-1:0]  if2_pc1_i,
  input  wire [31:0]      if2_inst1_i,
  input  wire             if2_fault1_i,
  input  wire             if2_acc_fault1_i,
  input  wire             if2_s1_miss_i,
  input  wire             if2_slot1_is_older_i,
  input  wire             if2_can_pair_even_i,

  // Zero-Mux Unconditioned RegFile Read Addresses (straight from IF2 FFs)
  output wire [4:0]       rf_raddr_l0_rs1_o,
  output wire [4:0]       rf_raddr_l0_rs2_o,
  output wire [4:0]       fpr_raddr_l0_rs3_o,
  output wire [4:0]       rf_raddr_l1_rs1_o,
  output wire [4:0]       rf_raddr_l1_rs2_o,

  // RegFile Read Data Inputs (asynchronous LUTRAM)
  input  wire [XLEN-1:0]  rf_rdata_l0_rs1_i,
  input  wire [XLEN-1:0]  rf_rdata_l0_rs2_i,
  input  wire [XLEN-1:0]  rf_rdata_l1_rs1_i,
  input  wire [XLEN-1:0]  rf_rdata_l1_rs2_i,

  // Floating-Point Register File Read Data & WB Forwarding
  input  wire [XLEN-1:0]  fpr_rdata_l0_rs1_i,
  input  wire [XLEN-1:0]  fpr_rdata_l0_rs2_i,
  input  wire [XLEN-1:0]  fpr_rdata_l0_rs3_i,
  input  wire             fwd_ex_fpr_val_i,
  input  wire [4:0]       fwd_ex_fpr_rd_i,
  input  wire [XLEN-1:0]  fwd_ex_fpr_data_i,

  // Forwarding destination specifiers and data from WB stage
  input  wire             fwd_wb_l0_val_i,
  input  wire [4:0]       fwd_wb_l0_rd_i,
  input  wire [XLEN-1:0]  fwd_wb_l0_data_i,
  input  wire             fwd_wb_l1_val_i,
  input  wire [4:0]       fwd_wb_l1_rd_i,
  input  wire [XLEN-1:0]  fwd_wb_l1_data_i,
  input  wire             ex_wb_slot1_older_i,

  // In-flight MA0 / MA1 / MA2A / MA2B destination specifiers from MA-EU
  input  wire             ma_s0_valid_i,
  input  wire [4:0]       ma_s0_rd_i,
  input  wire             ma_s0_is_fp_i,
  input  wire             ma_s0_has_gpr_rd_i,
  input  wire             ma_s1_valid_i,
  input  wire [4:0]       ma_s1_rd_i,
  input  wire             ma_s1_is_fp_i,
  input  wire             ma_s1_has_gpr_rd_i,
  input  wire             ma_s2a_valid_i,
  input  wire [4:0]       ma_s2a_rd_i,
  input  wire             ma_s2a_is_fp_i,
  input  wire             ma_s2a_has_gpr_rd_i,
  input  wire             ma_s2b_valid_i,
  input  wire [4:0]       ma_s2b_rd_i,
  input  wire             ma_s2b_is_fp_i,
  input  wire             ma_s2b_has_gpr_rd_i,
  input  wire             ma_s2b_resp_ok_i,

  // Direct Outputs to EX Stage (Lane 0: older, Lane 1: younger MA-only)
  output reg              ex_l0_valid_o,
  output reg  [XLEN-1:0]  ex_l0_pc_o,
  output reg  [31:0]      ex_l0_inst_o,
  output reg              ex_l0_fetch_fault_o,
  output reg              ex_l0_acc_fault_o,
  output reg              ex_l0_illegal_o,
  output reg              ex_l0_is_fp_mem_o,
  output reg  [4:0]       ex_l0_rd_o,
  output reg  [XLEN-1:0]  ex_l0_src1_o,
  output reg  [XLEN-1:0]  ex_l0_src2_o,
  output reg  [XLEN-1:0]  ex_l0_imm_o,
  output reg  [4:0]       ex_l0_alu_op_o,
  output reg  [7:0]       ex_l0_mem_op_o,
  output reg  [2:0]       ex_l0_sys_op_o,
  output reg  [2:0]       ex_l0_priv_op_o,
  (* max_fanout = 16 *) output reg [11:0] ex_l0_csr_addr_o,
  output reg              ex_l0_csr_is_imm_o,
  output reg  [2:0]       ex_l0_br_type_o,
  output reg  [1:0]       ex_l0_jump_type_o,
  output reg              ex_l0_is_word_o,
  output reg              ex_l0_use_imm_o,
  output reg              ex_l0_use_pc_o,
  output reg  [XLEN-1:0]  ex_l0_fpr_src1_o,
  output reg  [XLEN-1:0]  ex_l0_fpr_src2_o,
  output reg  [XLEN-1:0]  ex_l0_fpr_src3_o,
  output reg              ex_l0_fp_uses_rm_o,

  output reg              ex_l1_valid_o,
  output reg  [XLEN-1:0]  ex_l1_pc_o,
  output reg  [4:0]       ex_l1_rd_o,
  output reg  [XLEN-1:0]  ex_l1_src1_o,
  output reg  [XLEN-1:0]  ex_l1_src2_o,
  output reg  [XLEN-1:0]  ex_l1_imm_o,
  output reg  [7:0]       ex_l1_mem_op_o,

  // Control Enable Bits to EX
  output reg              ex_int_en_l0_o,
  output reg              ex_ma_en_l0_o,
  output reg              ex_ma_en_l1_o,
  output reg              ex_l0_is_fp_o,
  output reg              ex_l0_is_sys_o,
  output reg              ex_l0_uses_gpr_rs2_o,
  output reg              ex_l0_writes_gpr_o,

  // Source Register Specifiers for EX Hazard Detection
  output reg  [4:0]       ex_l0_rs1_o,
  output reg  [4:0]       ex_l0_rs2_o,
  output reg  [4:0]       ex_l1_rs1_o,
  output reg  [4:0]       ex_l1_rs2_o,

  // Pre-decoded Forwarding Select Signals to EX MUXes
  output reg  [1:0]       ex_fwd_sel_l0_rs1_o,
  output reg  [1:0]       ex_fwd_sel_l0_rs2_o,
  output reg  [1:0]       ex_fwd_sel_l1_rs1_o,
  output reg  [1:0]       ex_fwd_sel_l1_rs2_o,
  output reg  [1:0]       ex_fwd_sel_fpr_rs1_o,
  output reg  [1:0]       ex_fwd_sel_fpr_rs2_o,
  output reg  [1:0]       ex_fwd_sel_fpr_rs3_o
);

  // --------------------------------------------------------------------------
  // Zero-Mux Unconditioned RegFile Read Addresses (0 LUTs from IF2 FFs)
  // --------------------------------------------------------------------------
  assign rf_raddr_l0_rs1_o  = if2_inst0_i[19:15];
  assign rf_raddr_l0_rs2_o  = if2_inst0_i[24:20];
  assign rf_raddr_l1_rs1_o  = if2_inst1_i[19:15];
  assign rf_raddr_l1_rs2_o  = if2_inst1_i[24:20];

  wire eff_s0_valid = if2_valid0_i && !if2_s0_miss_i;
  wire eff_s1_valid = if2_valid1_i && !if2_s1_miss_i;

  wire            older_valid     = if2_slot1_is_older_i ? eff_s1_valid     : eff_s0_valid;
  wire [XLEN-1:0] older_pc        = if2_slot1_is_older_i ? if2_pc1_i        : if2_pc0_i;
  wire [31:0]     older_inst      = if2_slot1_is_older_i ? if2_inst1_i      : if2_inst0_i;
  wire            older_fault     = if2_slot1_is_older_i ? if2_fault1_i     : if2_fault0_i;
  wire            older_acc_fault = if2_slot1_is_older_i ? if2_acc_fault1_i : if2_acc_fault0_i;
  wire [XLEN-1:0] older_rf_rs1    = if2_slot1_is_older_i ? rf_rdata_l1_rs1_i : rf_rdata_l0_rs1_i;
  wire [XLEN-1:0] older_rf_rs2    = if2_slot1_is_older_i ? rf_rdata_l1_rs2_i : rf_rdata_l0_rs2_i;

  wire            younger_valid     = if2_slot1_is_older_i ? eff_s0_valid     : eff_s1_valid;
  wire [XLEN-1:0] younger_pc        = if2_slot1_is_older_i ? if2_pc0_i        : if2_pc1_i;
  wire [31:0]     younger_inst      = if2_slot1_is_older_i ? if2_inst0_i      : if2_inst1_i;
  wire            younger_fault     = if2_slot1_is_older_i ? if2_fault0_i     : if2_fault1_i;
  wire            younger_acc_fault = if2_slot1_is_older_i ? if2_acc_fault0_i : if2_acc_fault1_i;
  wire [XLEN-1:0] younger_rf_rs1    = if2_slot1_is_older_i ? rf_rdata_l0_rs1_i : rf_rdata_l1_rs1_i;
  wire [XLEN-1:0] younger_rf_rs2    = if2_slot1_is_older_i ? rf_rdata_l0_rs2_i : rf_rdata_l1_rs2_i;

  assign fpr_raddr_l0_rs3_o = older_inst[31:27];

  // ==========================================================================
  // Lane 0 Instruction Decode
  // ==========================================================================
  wire [6:0]  op0      = older_inst[6:0];
  wire [2:0]  funct3_0 = older_inst[14:12];
  wire [6:0]  funct7_0 = older_inst[31:25];

  wire is_op0       = (op0 == 7'b0110011);
  wire is_op_imm0   = (op0 == 7'b0010011);
  wire is_op32_0    = (op0 == 7'b0111011);
  wire is_opi32_0   = (op0 == 7'b0011011);
  wire is_fp_load0  = (op0 == 7'b0000111);
  wire is_fp_store0 = (op0 == 7'b0100111);
  wire is_fp_op0    = (op0 == 7'b1010011);
  wire is_fma0      = (op0 == 7'b1000011) || (op0 == 7'b1000111) ||
                      (op0 == 7'b1001011) || (op0 == 7'b1001111);
  wire is_load0     = (op0 == 7'b0000011) || is_fp_load0;
  wire is_store0    = (op0 == 7'b0100011) || is_fp_store0;
  wire is_branch0   = (op0 == 7'b1100011);
  wire is_jal0      = (op0 == 7'b1101111);
  wire is_jalr0     = (op0 == 7'b1100111);
  wire is_lui0      = (op0 == 7'b0110111);
  wire is_auipc0    = (op0 == 7'b0010111);
  wire is_sys0      = (op0 == 7'b1110011);
  wire is_fence0    = (op0 == 7'b0001111);
  wire is_amo0      = (op0 == 7'b0101111);
  wire [11:0] funct12_0 = older_inst[31:20];
  wire is_cbo0      = is_fence0 && (funct3_0 == 3'b010) && (older_inst[11:7] == 5'd0) &&
                      ((funct12_0 == 12'h000) || (funct12_0 == 12'h001) || (funct12_0 == 12'h002));

  reg [3:0] amo_type0;
  always @(*) begin
    if (is_cbo0) begin
      amo_type0 = (funct12_0 == 12'h000) ? `AMO_CBO_INVAL :
                  (funct12_0 == 12'h001) ? `AMO_CBO_CLEAN : `AMO_CBO_FLUSH;
    end else if (is_fp_load0 || is_fp_store0) begin
      amo_type0 = `AMO_FP;
    end else if (!is_amo0) begin
      amo_type0 = `AMO_NONE;
    end else begin
      case (funct7_0[6:2])
        5'b00010: amo_type0 = `AMO_LR;
        5'b00011: amo_type0 = `AMO_SC;
        5'b00001: amo_type0 = `AMO_SWAP;
        5'b00000: amo_type0 = `AMO_ADD;
        5'b00100: amo_type0 = `AMO_XOR;
        5'b01100: amo_type0 = `AMO_AND;
        5'b01000: amo_type0 = `AMO_OR;
        5'b10000: amo_type0 = `AMO_MIN;
        5'b10100: amo_type0 = `AMO_MAX;
        5'b11000: amo_type0 = `AMO_MINU;
        5'b11100: amo_type0 = `AMO_MAXU;
        default:  amo_type0 = `AMO_NONE;
      endcase
    end
  end
  wire is_amo_write0 = is_amo0 && (funct7_0[6:2] != 5'b00010);

  wire l0_writes_rd = is_op0 || is_op_imm0 || is_op32_0 || is_opi32_0 ||
                      is_load0 || is_lui0 || is_auipc0 || is_jal0 || is_jalr0 ||
                      is_amo0 || is_fp_op0 || is_fma0 || (is_sys0 && (funct3_0 != 3'b000));

  // Immediate Formats for Lane 0
  wire [XLEN-1:0] imm_i0 = {{52{older_inst[31]}}, older_inst[31:20]};
  wire [XLEN-1:0] imm_s0 = {{52{older_inst[31]}}, older_inst[31:25], older_inst[11:7]};
  wire [XLEN-1:0] imm_b0 = {{52{older_inst[31]}}, older_inst[7], older_inst[30:25], older_inst[11:8], 1'b0};
  wire [XLEN-1:0] imm_u0 = {{32{older_inst[31]}}, older_inst[31:12], 12'b0};
  wire [XLEN-1:0] imm_j0 = {{44{older_inst[31]}}, older_inst[19:12], older_inst[20], older_inst[30:21], 1'b0};
  wire [XLEN-1:0] imm_z0 = {{(XLEN-5){1'b0}}, older_inst[19:15]};

  wire [XLEN-1:0] imm_l0 = (is_sys0 && funct3_0[2]) ? imm_z0 :
                           (is_lui0 || is_auipc0)   ? imm_u0 :
                           is_jal0                  ? imm_j0 :
                           is_branch0               ? imm_b0 :
                           is_store0                ? imm_s0 :
                           (is_amo0 || is_cbo0)     ? {XLEN{1'b0}} : imm_i0;

  // ALU Opcode for Lane 0
  reg [4:0] alu_op0_comb;
  always @(*) begin
    if (is_fp_op0 || is_fma0) begin
      alu_op0_comb = `ALU_FP;
    end else if (is_lui0 || is_auipc0 || is_load0 || is_store0 || is_jal0 || is_jalr0) begin
      alu_op0_comb = `ALU_ADD;
    end else if (is_op0 || is_op32_0) begin
      if (funct7_0 == 7'b0000001) begin
        case (funct3_0)
          3'b000:  alu_op0_comb = `ALU_MUL;
          3'b001:  alu_op0_comb = `ALU_MULH;
          3'b010:  alu_op0_comb = `ALU_MULHSU;
          3'b011:  alu_op0_comb = `ALU_MULHU;
          3'b100:  alu_op0_comb = `ALU_DIV;
          3'b101:  alu_op0_comb = `ALU_DIVU;
          3'b110:  alu_op0_comb = `ALU_REM;
          3'b111:  alu_op0_comb = `ALU_REMU;
          default: alu_op0_comb = `ALU_MUL;
        endcase
      end else begin
        case (funct3_0)
          3'b000:  alu_op0_comb = (funct7_0[5]) ? `ALU_SUB : `ALU_ADD;
          3'b001:  alu_op0_comb = `ALU_SLL;
          3'b010:  alu_op0_comb = `ALU_SLT;
          3'b011:  alu_op0_comb = `ALU_SLTU;
          3'b100:  alu_op0_comb = `ALU_XOR;
          3'b101:  alu_op0_comb = (funct7_0[5]) ? `ALU_SRA : `ALU_SRL;
          3'b110:  alu_op0_comb = `ALU_OR;
          3'b111:  alu_op0_comb = `ALU_AND;
          default: alu_op0_comb = `ALU_ADD;
        endcase
      end
    end else if (is_op_imm0 || is_opi32_0) begin
      case (funct3_0)
        3'b000:  alu_op0_comb = `ALU_ADD;
        3'b001:  alu_op0_comb = `ALU_SLL;
        3'b010:  alu_op0_comb = `ALU_SLT;
        3'b011:  alu_op0_comb = `ALU_SLTU;
        3'b100:  alu_op0_comb = `ALU_XOR;
        3'b101:  alu_op0_comb = (older_inst[30]) ? `ALU_SRA : `ALU_SRL;
        3'b110:  alu_op0_comb = `ALU_OR;
        3'b111:  alu_op0_comb = `ALU_AND;
        default: alu_op0_comb = `ALU_ADD;
      endcase
    end else begin
      alu_op0_comb = `ALU_ADD;
    end
  end

  // System & Privileged Opcode Decoding (Zicbom cbo.* routes to MA-EU, not SYS_PRIV!)
  wire [2:0] sys_op0 = (is_fence0 && !is_cbo0) ? `SYS_PRIV :
                       (!is_sys0) ? `SYS_NONE :
                       (funct3_0 == 3'b000)     ? `SYS_PRIV :
                       (funct3_0[1:0] == 2'b01) ? `SYS_CSRRW :
                       (funct3_0[1:0] == 2'b10) ? `SYS_CSRRS :
                       (funct3_0[1:0] == 2'b11) ? `SYS_CSRRC : `SYS_NONE;

  // m-7: SYSTEM funct3==000 instructions require rd==0 (and rs1==0 for ecall/ebreak/mret/sret/wfi)
  wire sys_rd_z     = (older_inst[11:7] == 5'd0);
  wire sys_rd_rs1_z = sys_rd_z && (older_inst[19:15] == 5'd0);

  wire [2:0] priv_op0 = (is_fence0 && funct3_0 == 3'b001) ? `PRIV_FENCE_I :
                        (!is_sys0 || funct3_0 != 3'b000)  ? `PRIV_NONE :
                        (sys_rd_rs1_z && funct12_0 == 12'h000) ? `PRIV_ECALL :
                        (sys_rd_rs1_z && funct12_0 == 12'h001) ? `PRIV_EBREAK :
                        (sys_rd_rs1_z && funct12_0 == 12'h302) ? `PRIV_MRET :
                        (sys_rd_rs1_z && funct12_0 == 12'h102) ? `PRIV_SRET :
                        (sys_rd_rs1_z && funct12_0 == 12'h105) ? `PRIV_WFI :
                        (sys_rd_z && funct12_0[11:5] == 7'b0001001) ? `PRIV_SFENCE_VMA : `PRIV_NONE;

  // Branch & Jump Type Decoding
  wire [2:0] br_type0 = (!is_branch0) ? `BR_NONE :
                        (funct3_0 == 3'b000) ? `BR_BEQ :
                        (funct3_0 == 3'b001) ? `BR_BNE :
                        (funct3_0 == 3'b100) ? `BR_BLT :
                        (funct3_0 == 3'b101) ? `BR_BGE :
                        (funct3_0 == 3'b110) ? `BR_BLTU :
                        (funct3_0 == 3'b111) ? `BR_BGEU : `BR_NONE;

  wire [1:0] jump_type0 = is_jal0  ? `JUMP_JAL :
                          is_jalr0 ? `JUMP_JALR : `JUMP_NONE;

  // Strict RV64G + Zicbom decode legality check (unknown/reserved encodings, invalid rm -> Illegal Instruction; FMA & FSQRT supported in hardware!)
  wire l0_op_ok      = (funct7_0 == 7'b0000000) || (funct7_0 == 7'b0000001) ||
                       ((funct7_0 == 7'b0100000) && ((funct3_0 == 3'b000) || (funct3_0 == 3'b101)));
  wire l0_op32_ok    = ((funct7_0 == 7'b0000000) && ((funct3_0 == 3'b000) || (funct3_0 == 3'b001) || (funct3_0 == 3'b101))) ||
                       ((funct7_0 == 7'b0100000) && ((funct3_0 == 3'b000) || (funct3_0 == 3'b101))) ||
                       ((funct7_0 == 7'b0000001) && ((funct3_0 == 3'b000) || (funct3_0 >= 3'b100)));
  wire l0_opimm_ok   = (funct3_0 != 3'b001 && funct3_0 != 3'b101) ||
                       ((funct3_0 == 3'b001) && (older_inst[31:26] == 6'b000000)) ||
                       ((funct3_0 == 3'b101) && ((older_inst[31:26] == 6'b000000) || (older_inst[31:26] == 6'b010000)));
  wire l0_opi32_ok   = (funct3_0 == 3'b000) ||
                       ((funct3_0 == 3'b001) && (funct7_0 == 7'b0000000)) ||
                       ((funct3_0 == 3'b101) && ((funct7_0 == 7'b0000000) || (funct7_0 == 7'b0100000)));
  wire l0_int_ld_ok  = (op0 == 7'b0000011) && (funct3_0 != 3'b111);
  wire l0_fp_ld_ok   = is_fp_load0 && ((funct3_0 == 3'b010) || (funct3_0 == 3'b011));
  wire l0_int_st_ok  = (op0 == 7'b0100011) && !funct3_0[2];
  wire l0_fp_st_ok   = is_fp_store0 && ((funct3_0 == 3'b010) || (funct3_0 == 3'b011));
  wire l0_br_ok      = is_branch0 && (funct3_0 != 3'b010) && (funct3_0 != 3'b011);
  wire l0_jalr_ok    = is_jalr0 && (funct3_0 == 3'b000);
  wire l0_fence_ok   = is_fence0 && ((funct3_0 == 3'b000) || (funct3_0 == 3'b001) || is_cbo0);
  wire l0_amo_ok     = is_amo0 && ((funct3_0 == 3'b010) || (funct3_0 == 3'b011)) && (amo_type0 != `AMO_NONE);
  wire l0_sys_ok     = is_sys0 && (funct3_0 != 3'b100) && ((funct3_0 != 3'b000) || (priv_op0 != `PRIV_NONE));
  wire l0_fp_fmt_ok  = (funct7_0[1:0] == 2'b00) || (funct7_0[1:0] == 2'b01);
  wire l0_rm_ok      = (funct3_0 != 3'b101) && (funct3_0 != 3'b110);
  wire [4:0] l0_fp5  = funct7_0[6:2];
  wire l0_fp_uses_rm = is_fma0 || (is_fp_op0 && (
                       (l0_fp5 == 5'b00000) || // FADD
                       (l0_fp5 == 5'b00001) || // FSUB
                       (l0_fp5 == 5'b00010) || // FMUL
                       (l0_fp5 == 5'b00011) || // FDIV
                       (l0_fp5 == 5'b01011) || // FSQRT
                       (l0_fp5 == 5'b01000) || // FCVT.S.D / FCVT.D.S
                       (l0_fp5 == 5'b11000) || // FCVT.int.fp
                       (l0_fp5 == 5'b11010))); // FCVT.fp.int
  wire l0_fma_ok     = is_fma0 && ((older_inst[26:25] == 2'b00) || (older_inst[26:25] == 2'b01)) && l0_rm_ok;
  wire l0_fp_op_ok   = is_fp_op0 && l0_fp_fmt_ok && (
                       ((l0_fp5 == 5'b00000) && l0_rm_ok) || // FADD
                       ((l0_fp5 == 5'b00001) && l0_rm_ok) || // FSUB
                       ((l0_fp5 == 5'b00010) && l0_rm_ok) || // FMUL
                       ((l0_fp5 == 5'b00011) && l0_rm_ok) || // FDIV
                       ((l0_fp5 == 5'b01011) && (older_inst[24:20] == 5'd0) && l0_rm_ok) || // FSQRT
                       ((l0_fp5 == 5'b00100) && (funct3_0 <= 3'b010)) || // FSGNJ/N/X
                       ((l0_fp5 == 5'b00101) && (funct3_0 <= 3'b001)) || // FMIN/FMAX
                       ((l0_fp5 == 5'b01000) && l0_rm_ok) || // FCVT.S.D / FCVT.D.S
                       ((l0_fp5 == 5'b10100) && (funct3_0 <= 3'b010)) || // FEQ/FLT/FLE
                       ((l0_fp5 == 5'b11000) && l0_rm_ok) || // FCVT.W/WU/L/LU.S/D
                       ((l0_fp5 == 5'b11010) && l0_rm_ok) || // FCVT.S/D.W/WU/L/LU
                       ((l0_fp5 == 5'b11100) && (funct3_0 <= 3'b001) && (older_inst[24:20] == 5'd0)) || // FMV.X.W/D, FCLASS
                       ((l0_fp5 == 5'b11110) && (funct3_0 == 3'b000) && (older_inst[24:20] == 5'd0)));  // FMV.W/D.X

  wire l0_legal_op   = (is_op0 && l0_op_ok) || (is_op32_0 && l0_op32_ok) ||
                       (is_op_imm0 && l0_opimm_ok) || (is_opi32_0 && l0_opi32_ok) ||
                       l0_int_ld_ok || l0_fp_ld_ok || l0_int_st_ok || l0_fp_st_ok ||
                       l0_br_ok || is_jal0 || l0_jalr_ok || is_lui0 || is_auipc0 ||
                       l0_fence_ok || l0_amo_ok || l0_sys_ok || l0_fp_op_ok || l0_fma_ok;
  wire l0_illegal_inst = !older_fault && !older_acc_fault && !l0_legal_op;
  wire l0_has_id_exc   = older_fault || older_acc_fault || l0_illegal_inst;

  wire l0_is_ma  = !l0_has_id_exc && (is_load0 || is_store0 || is_amo0 || is_cbo0);
  wire l0_is_int = !l0_has_id_exc && !l0_is_ma && !is_sys0 && !is_fence0;

  // ==========================================================================
  // Lane 1 Instruction Decode (Dual-Issue Integer Load/Store only; validate funct3!)
  // ==========================================================================
  wire [6:0] op1      = younger_inst[6:0];
  wire [2:0] funct3_1 = younger_inst[14:12];

  wire is_load1  = (op1 == 7'b0000011) && (funct3_1 != 3'b111);
  wire is_store1 = (op1 == 7'b0100011) && !funct3_1[2];
  wire l1_is_ma  = is_load1 || is_store1;

  wire [XLEN-1:0] imm_i1 = {{52{younger_inst[31]}}, younger_inst[31:20]};
  wire [XLEN-1:0] imm_s1 = {{52{younger_inst[31]}}, younger_inst[31:25], younger_inst[11:7]};
  wire [XLEN-1:0] imm_l1 = is_store1 ? imm_s1 : imm_i1;

  // Dual-Issue Pairing: Lane 0 = legal single-cycle INT ALU (no l0_legal_op / is_cbo0 chain!), Lane 1 = Integer Load/Store, no RAW/WAW
  wire l0_dual_elig = !older_fault && !older_acc_fault && (
                      is_lui0 || is_auipc0 ||
                      (is_op_imm0 && (funct3_0 != 3'b001) && (funct3_0 != 3'b101)) ||
                      (is_opi32_0 && (funct3_0 == 3'b000)) ||
                      (is_op0 && (funct3_0 != 3'b001) && (funct3_0 != 3'b101) &&
                       ((funct7_0 == 7'b0000000) || ((funct7_0 == 7'b0100000) && (funct3_0 == 3'b000)))) ||
                      (is_op32_0 && (funct3_0 == 3'b000) &&
                       ((funct7_0 == 7'b0000000) || (funct7_0 == 7'b0100000))));

  wire raw_hazard = (older_inst[11:7] != 5'd0) &&
                    ((younger_inst[19:15] == older_inst[11:7]) ||
                     (is_store1 && (younger_inst[24:20] == older_inst[11:7])));
  wire waw_hazard = is_load1 && (older_inst[11:7] != 5'd0) &&
                    (older_inst[11:7] == younger_inst[11:7]);

  wire eff_valid0 = older_valid;
  wire eff_valid1 = younger_valid;

  wire can_dual_comb = eff_valid0 && eff_valid1 &&
                       !younger_fault && !younger_acc_fault &&
                       l0_dual_elig && l1_is_ma &&
                       !raw_hazard && !waw_hazard;

  wire can_dual = if2_slot1_is_older_i ? can_dual_comb :
                  (eff_valid0 && eff_valid1 && if2_can_pair_even_i);

  assign id_can_pair_inv_o = if2_slot1_is_older_i && can_dual_comb;

  // Effective GPR source register indices (zeroed when instruction doesn't use them)
  wire no_rs1_0 = is_lui0 || is_auipc0 || is_jal0 || (is_fence0 && (funct3_0 != 3'b010)) || is_fma0 ||
                  (is_sys0 && (funct3_0 == 3'b000 || funct3_0[2]));
  wire no_rs2_0 = is_lui0 || is_auipc0 || is_jal0 || is_jalr0 || is_load0 ||
                  is_op_imm0 || is_opi32_0 || is_sys0 || is_fence0 || is_fma0 ||
                  (is_amo0 && funct7_0[6:2] == 5'b00010);

  wire [4:0] eff_rs1_0 = no_rs1_0 ? 5'd0 : older_inst[19:15];
  wire [4:0] eff_rs2_0 = no_rs2_0 ? 5'd0 : older_inst[24:20];
  wire [4:0] eff_rs1_1 = younger_inst[19:15];
  wire [4:0] eff_rs2_1 = is_store1 ? younger_inst[24:20] : 5'd0;

  // ==========================================================================
  // Forwarding Evaluation & WB Bypass
  // ==========================================================================
  localparam FWD_NONE   = 2'd0;
  localparam FWD_INT_WB = 2'd1;
  localparam FWD_MA_WB  = 2'd2;

  wire ex_l0_fp_writes_gpr = (ex_l0_csr_addr_o[11:7] == 5'b11100) ||
                             (ex_l0_csr_addr_o[11:7] == 5'b10100) ||
                             (ex_l0_csr_addr_o[11:7] == 5'b11000);
  wire ex_l0_is_int_gpr = ex_l0_valid_o && !ex_ma_en_l0_o && (ex_l0_rd_o != 5'd0) &&
                          ((ex_l0_alu_op_o != `ALU_FP) || ex_l0_fp_writes_gpr);
  wire ex_l0_is_ma_gpr  = ex_l0_valid_o && ex_ma_en_l0_o && (ex_l0_rd_o != 5'd0) &&
                          (ex_l0_mem_op_o[7:4] != `AMO_FP);
  wire ex_l1_is_ma_gpr  = ex_l1_valid_o && ex_ma_en_l1_o && (ex_l1_rd_o != 5'd0);

  wire ma_s0_has_gpr  = ma_s0_has_gpr_rd_i;
  wire ma_s1_has_gpr  = ma_s1_has_gpr_rd_i;
  wire ma_s2a_has_gpr = ma_s2a_has_gpr_rd_i;
  wire ma_s2b_wait_gpr = ma_s2b_has_gpr_rd_i && !ma_s2b_resp_ok_i;
  wire ma_s2b_ok_gpr   = ma_s2b_has_gpr_rd_i &&  ma_s2b_resp_ok_i;

  // Lane 0 RS1 (WB bypass compares raw inst[19:15] in parallel with opcode decode!)
  wire [4:0] raw_rs1_0 = older_inst[19:15];
  wire [4:0] raw_rs2_0 = older_inst[24:20];
  wire [4:0] raw_rs2_1 = younger_inst[24:20];

  // Factor ma_s2b_resp_ok_i to the final LUT of id_load_use_stall_o (cuts S2B -> IF2 by 5+ LUT levels!)
  wire l0_rs1_hit_int     = ex_l0_is_int_gpr && (ex_l0_rd_o == eff_rs1_0);
  wire l0_rs1_hit_nos2b   = (eff_rs1_0 != 5'd0) && (
                            (ex_l0_is_ma_gpr && (ex_l0_rd_o == eff_rs1_0)) ||
                            (ex_l1_is_ma_gpr && (ex_l1_rd_o == eff_rs1_0)) ||
                            (ma_s0_has_gpr   && (ma_s0_rd_i == eff_rs1_0)) ||
                            (ma_s1_has_gpr   && (ma_s1_rd_i == eff_rs1_0)) ||
                            (ma_s2a_has_gpr  && (ma_s2a_rd_i == eff_rs1_0)));
  wire l0_rs1_hit_s2b     = !l0_rs1_hit_int && !l0_rs1_hit_nos2b &&
                            (eff_rs1_0 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == eff_rs1_0);
  wire l0_rs1_lu_nos2b    = !l0_rs1_hit_int && l0_rs1_hit_nos2b;
  wire l0_rs1_hit_ma_ok   = l0_rs1_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l0_rs1_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_0);
  (* max_fanout = 16 *) wire l0_rs1_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs1_0);

  wire [1:0] sel_l0_rs1_comb = l0_rs1_hit_int   ? FWD_INT_WB :
                               l0_rs1_hit_ma_ok ? FWD_MA_WB  : FWD_NONE;

  wire [XLEN-1:0] l0_rs1_wb_mux =
    no_rs1_0                        ? {XLEN{1'b0}} :
    (l0_rs1_wb_l0 && l0_rs1_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l0_rs1_wb_l1                    ? fwd_wb_l1_data_i :
    l0_rs1_wb_l0                    ? fwd_wb_l0_data_i :
                                      older_rf_rs1;

  // Lane 0 RS2 (WB bypass compares raw inst[24:20] in parallel with opcode decode!)
  wire l0_rs2_hit_int     = ex_l0_is_int_gpr && (ex_l0_rd_o == eff_rs2_0);
  wire l0_rs2_hit_nos2b   = (eff_rs2_0 != 5'd0) && (
                            (ex_l0_is_ma_gpr && (ex_l0_rd_o == eff_rs2_0)) ||
                            (ex_l1_is_ma_gpr && (ex_l1_rd_o == eff_rs2_0)) ||
                            (ma_s0_has_gpr   && (ma_s0_rd_i == eff_rs2_0)) ||
                            (ma_s1_has_gpr   && (ma_s1_rd_i == eff_rs2_0)) ||
                            (ma_s2a_has_gpr  && (ma_s2a_rd_i == eff_rs2_0)));
  wire l0_rs2_hit_s2b     = !l0_rs2_hit_int && !l0_rs2_hit_nos2b &&
                            (eff_rs2_0 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == eff_rs2_0);
  wire l0_rs2_lu_nos2b    = !l0_rs2_hit_int && l0_rs2_hit_nos2b;
  wire l0_rs2_hit_ma_ok   = l0_rs2_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l0_rs2_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_0);
  (* max_fanout = 16 *) wire l0_rs2_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs2_0);

  wire [1:0] sel_l0_rs2_comb = l0_rs2_hit_int   ? FWD_INT_WB :
                               l0_rs2_hit_ma_ok ? FWD_MA_WB  : FWD_NONE;

  wire [XLEN-1:0] l0_rs2_wb_mux =
    no_rs2_0                        ? {XLEN{1'b0}} :
    (l0_rs2_wb_l0 && l0_rs2_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l0_rs2_wb_l1                    ? fwd_wb_l1_data_i :
    l0_rs2_wb_l0                    ? fwd_wb_l0_data_i :
                                      older_rf_rs2;

  // Lane 1 RS1 (base address of paired load/store)
  wire l1_rs1_hit_int     = ex_l0_is_int_gpr && (ex_l0_rd_o == eff_rs1_1);
  wire l1_rs1_hit_nos2b   = (eff_rs1_1 != 5'd0) && (
                            (ex_l0_is_ma_gpr && (ex_l0_rd_o == eff_rs1_1)) ||
                            (ex_l1_is_ma_gpr && (ex_l1_rd_o == eff_rs1_1)) ||
                            (ma_s0_has_gpr   && (ma_s0_rd_i == eff_rs1_1)) ||
                            (ma_s1_has_gpr   && (ma_s1_rd_i == eff_rs1_1)) ||
                            (ma_s2a_has_gpr  && (ma_s2a_rd_i == eff_rs1_1)));
  wire l1_rs1_hit_s2b     = !l1_rs1_hit_int && !l1_rs1_hit_nos2b &&
                            (eff_rs1_1 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == eff_rs1_1);
  wire l1_rs1_lu_nos2b    = !l1_rs1_hit_int && l1_rs1_hit_nos2b;
  wire l1_rs1_hit_ma_ok   = l1_rs1_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l1_rs1_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == eff_rs1_1);
  (* max_fanout = 16 *) wire l1_rs1_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == eff_rs1_1);

  wire [1:0] sel_l1_rs1_comb = l1_rs1_hit_int   ? FWD_INT_WB :
                               l1_rs1_hit_ma_ok ? FWD_MA_WB  : FWD_NONE;

  wire [XLEN-1:0] l1_rs1_wb_mux =
    (l1_rs1_wb_l0 && l1_rs1_wb_l1) ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l1_rs1_wb_l1                   ? fwd_wb_l1_data_i :
    l1_rs1_wb_l0                   ? fwd_wb_l0_data_i :
                                     younger_rf_rs1;

  // Lane 1 RS2 (WB bypass compares raw inst1[24:20] in parallel with is_store1 decode!)
  wire l1_rs2_hit_int     = ex_l0_is_int_gpr && (ex_l0_rd_o == eff_rs2_1);
  wire l1_rs2_hit_nos2b   = (eff_rs2_1 != 5'd0) && (
                            (ex_l0_is_ma_gpr && (ex_l0_rd_o == eff_rs2_1)) ||
                            (ex_l1_is_ma_gpr && (ex_l1_rd_o == eff_rs2_1)) ||
                            (ma_s0_has_gpr   && (ma_s0_rd_i == eff_rs2_1)) ||
                            (ma_s1_has_gpr   && (ma_s1_rd_i == eff_rs2_1)) ||
                            (ma_s2a_has_gpr  && (ma_s2a_rd_i == eff_rs2_1)));
  wire l1_rs2_hit_s2b     = !l1_rs2_hit_int && !l1_rs2_hit_nos2b &&
                            (eff_rs2_1 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == eff_rs2_1);
  wire l1_rs2_lu_nos2b    = !l1_rs2_hit_int && l1_rs2_hit_nos2b;
  wire l1_rs2_hit_ma_ok   = l1_rs2_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l1_rs2_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_1);
  (* max_fanout = 16 *) wire l1_rs2_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs2_1);

  wire [1:0] sel_l1_rs2_comb = l1_rs2_hit_int   ? FWD_INT_WB :
                               l1_rs2_hit_ma_ok ? FWD_MA_WB  : FWD_NONE;

  wire [XLEN-1:0] l1_rs2_wb_mux =
    (!is_store1)                   ? {XLEN{1'b0}} :
    (l1_rs2_wb_l0 && l1_rs2_wb_l1) ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l1_rs2_wb_l1                   ? fwd_wb_l1_data_i :
    l1_rs2_wb_l0                   ? fwd_wb_l0_data_i :
                                     younger_rf_rs2;

  // FPR Forwarding & Load-Use Stall (Condition 2: S2B forward only when s2b_resp_ok_i == 1!)
  wire ex_l0_is_fp_fpr = ex_l0_valid_o && !ex_ma_en_l0_o && (ex_l0_alu_op_o == `ALU_FP) && !ex_l0_fp_writes_gpr;
  wire ex_l0_is_ma_fpr = ex_l0_valid_o && ex_ma_en_l0_o && (ex_l0_mem_op_o[7:4] == `AMO_FP) && !ex_l0_mem_op_o[3];

  wire [4:0] fpr_rs1_idx = older_inst[19:15];
  wire [4:0] fpr_rs2_idx = older_inst[24:20];
  wire [4:0] fpr_rs3_idx = older_inst[31:27];

  // Decouple FPR load-use stall from 5-level l0_illegal decoder (cuts u_if2 -> u_if2 by 4+ LUT levels!)
  wire uses_fpr1_0 = !older_fault && !older_acc_fault && (is_fma0 || (is_fp_op0 && (l0_fp5 != 5'b11010) && (l0_fp5 != 5'b11110)));
  wire uses_fpr2_0 = !older_fault && !older_acc_fault && (is_fma0 || is_fp_store0 ||
                     (is_fp_op0 && ((l0_fp5 == 5'b00000) || (l0_fp5 == 5'b00001) || (l0_fp5 == 5'b00010) ||
                                    (l0_fp5 == 5'b00011) || (l0_fp5 == 5'b00100) || (l0_fp5 == 5'b00101) ||
                                    (l0_fp5 == 5'b10100))));
  wire uses_fpr3_0 = !older_fault && !older_acc_fault && is_fma0;

  wire fpr1_hit_int     = ex_l0_is_fp_fpr && (ex_l0_rd_o == fpr_rs1_idx);
  wire fpr1_hit_nos2b   = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs1_idx)) ||
                          (ma_s0_is_fp_i   && (ma_s0_rd_i == fpr_rs1_idx)) ||
                          (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs1_idx)) ||
                          (ma_s2a_is_fp_i  && (ma_s2a_rd_i == fpr_rs1_idx));
  wire fpr1_hit_s2b     = !fpr1_hit_int && !fpr1_hit_nos2b && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs1_idx);
  wire fpr1_lu_nos2b    = uses_fpr1_0 && !fpr1_hit_int && fpr1_hit_nos2b;
  wire fpr1_hit_ma_ok   = fpr1_hit_s2b && ma_s2b_resp_ok_i;

  wire fpr2_hit_int     = ex_l0_is_fp_fpr && (ex_l0_rd_o == fpr_rs2_idx);
  wire fpr2_hit_nos2b   = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs2_idx)) ||
                          (ma_s0_is_fp_i   && (ma_s0_rd_i == fpr_rs2_idx)) ||
                          (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs2_idx)) ||
                          (ma_s2a_is_fp_i  && (ma_s2a_rd_i == fpr_rs2_idx));
  wire fpr2_hit_s2b     = !fpr2_hit_int && !fpr2_hit_nos2b && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs2_idx);
  wire fpr2_lu_nos2b    = uses_fpr2_0 && !fpr2_hit_int && fpr2_hit_nos2b;
  wire fpr2_hit_ma_ok   = fpr2_hit_s2b && ma_s2b_resp_ok_i;

  wire fpr3_hit_int     = ex_l0_is_fp_fpr && (ex_l0_rd_o == fpr_rs3_idx);
  wire fpr3_hit_nos2b   = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs3_idx)) ||
                          (ma_s0_is_fp_i   && (ma_s0_rd_i == fpr_rs3_idx)) ||
                          (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs3_idx)) ||
                          (ma_s2a_is_fp_i  && (ma_s2a_rd_i == fpr_rs3_idx));
  wire fpr3_hit_s2b     = !fpr3_hit_int && !fpr3_hit_nos2b && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs3_idx);
  wire fpr3_lu_nos2b    = uses_fpr3_0 && !fpr3_hit_int && fpr3_hit_nos2b;
  wire fpr3_hit_ma_ok   = fpr3_hit_s2b && ma_s2b_resp_ok_i;

  wire [1:0] sel_fpr_rs1_comb = fpr1_hit_int ? FWD_INT_WB : fpr1_hit_ma_ok ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_fpr_rs2_comb = fpr2_hit_int ? FWD_INT_WB : fpr2_hit_ma_ok ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_fpr_rs3_comb = fpr3_hit_int ? FWD_INT_WB : fpr3_hit_ma_ok ? FWD_MA_WB : FWD_NONE;

  wire lu_stall_nos2b = l0_rs1_lu_nos2b || l0_rs2_lu_nos2b ||
                        fpr1_lu_nos2b || fpr2_lu_nos2b || fpr3_lu_nos2b ||
                        (can_dual && (l1_rs1_lu_nos2b || l1_rs2_lu_nos2b));
  wire lu_stall_s2b   = l0_rs1_hit_s2b || l0_rs2_hit_s2b ||
                        (uses_fpr1_0 && fpr1_hit_s2b) || (uses_fpr2_0 && fpr2_hit_s2b) || (uses_fpr3_0 && fpr3_hit_s2b) ||
                        (can_dual && (l1_rs1_hit_s2b || l1_rs2_hit_s2b));
  assign id_load_use_stall_o = eff_valid0 && (lu_stall_nos2b || (lu_stall_s2b && !ma_s2b_resp_ok_i));

  wire _unused_id_ma = &{1'b0, ma_s0_valid_i, ma_s1_valid_i, ma_s2a_valid_i, ma_s2b_valid_i, ma_s2b_wait_gpr, ma_s2b_ok_gpr, 1'b0};

  wire [XLEN-1:0] l0_fpr_src1_mux = (fwd_ex_fpr_val_i && (fwd_ex_fpr_rd_i == fpr_rs1_idx)) ? fwd_ex_fpr_data_i :
                                    fpr_rdata_l0_rs1_i;

  wire [XLEN-1:0] l0_fpr_src2_mux = (fwd_ex_fpr_val_i && (fwd_ex_fpr_rd_i == fpr_rs2_idx)) ? fwd_ex_fpr_data_i :
                                    fpr_rdata_l0_rs2_i;

  wire [XLEN-1:0] l0_fpr_src3_mux = (fwd_ex_fpr_val_i && (fwd_ex_fpr_rd_i == fpr_rs3_idx)) ? fwd_ex_fpr_data_i :
                                    fpr_rdata_l0_rs3_i;

  // EX unit enables & pre-decoded hazard flags (removes decode from EX stall critical path)
  (* max_fanout = 16 *) wire l0_src2_is_imm = is_op_imm0 || is_opi32_0 || is_lui0 || is_auipc0;
  wire next_int_en_l0     = eff_valid0 && !l0_has_id_exc && (l0_is_int || is_branch0 || is_jal0 || is_jalr0);
  wire next_ma_en_l0      = eff_valid0 && l0_is_ma;
  wire next_ma_en_l1      = can_dual;
  wire l0_fp_writes_gpr_d = is_fp_op0 && ((funct7_0[6:2] == 5'b11100) || (funct7_0[6:2] == 5'b10100) || (funct7_0[6:2] == 5'b11000));
  wire next_l0_uses_rs2   = !is_fp_op0 && !is_fma0 && !is_fp_store0;
  wire next_l0_writes_gpr = !l0_has_id_exc && l0_writes_rd && !is_fp_load0 && !is_fma0 && (!is_fp_op0 || l0_fp_writes_gpr_d) && (older_inst[11:7] != 5'd0);

  // ==========================================================================
  // Pipeline Registers to EX Stage
  // ==========================================================================
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ex_l0_valid_o        <= 1'b0;
      ex_l0_pc_o           <= {XLEN{1'b0}};
      ex_l0_inst_o         <= 32'h00000013;
      ex_l0_fetch_fault_o  <= 1'b0;
      ex_l0_acc_fault_o    <= 1'b0;
      ex_l0_illegal_o      <= 1'b0;
      ex_l0_is_fp_mem_o    <= 1'b0;
      ex_l0_rd_o           <= 5'd0;
      ex_l0_src1_o         <= {XLEN{1'b0}};
      ex_l0_src2_o         <= {XLEN{1'b0}};
      ex_l0_imm_o          <= {XLEN{1'b0}};
      ex_l0_alu_op_o       <= 5'd0;
      ex_l0_mem_op_o       <= 8'd0;
      ex_l0_sys_op_o       <= `SYS_NONE;
      ex_l0_priv_op_o      <= `PRIV_NONE;
      ex_l0_csr_addr_o     <= 12'd0;
      ex_l0_csr_is_imm_o   <= 1'b0;
      ex_l0_br_type_o      <= `BR_NONE;
      ex_l0_jump_type_o    <= `JUMP_NONE;
      ex_l0_is_word_o      <= 1'b0;
      ex_l0_use_imm_o      <= 1'b0;
      ex_l0_use_pc_o       <= 1'b0;
      ex_l0_fpr_src1_o     <= {XLEN{1'b0}};
      ex_l0_fpr_src2_o     <= {XLEN{1'b0}};
      ex_l0_fpr_src3_o     <= {XLEN{1'b0}};
      ex_l0_fp_uses_rm_o   <= 1'b0;

      ex_l1_valid_o        <= 1'b0;
      ex_l1_pc_o           <= {XLEN{1'b0}};
      ex_l1_rd_o           <= 5'd0;
      ex_l1_src1_o         <= {XLEN{1'b0}};
      ex_l1_src2_o         <= {XLEN{1'b0}};
      ex_l1_imm_o          <= {XLEN{1'b0}};
      ex_l1_mem_op_o       <= 8'd0;

      ex_int_en_l0_o       <= 1'b0;
      ex_ma_en_l0_o        <= 1'b0;
      ex_ma_en_l1_o        <= 1'b0;
      ex_l0_is_fp_o        <= 1'b0;
      ex_l0_is_sys_o       <= 1'b0;
      ex_l0_uses_gpr_rs2_o <= 1'b0;
      ex_l0_writes_gpr_o   <= 1'b0;
      ex_l0_rs1_o          <= 5'd0;
      ex_l0_rs2_o          <= 5'd0;
      ex_l1_rs1_o          <= 5'd0;
      ex_l1_rs2_o          <= 5'd0;

      ex_fwd_sel_l0_rs1_o  <= FWD_NONE;
      ex_fwd_sel_l0_rs2_o  <= FWD_NONE;
      ex_fwd_sel_l1_rs1_o  <= FWD_NONE;
      ex_fwd_sel_l1_rs2_o  <= FWD_NONE;
      ex_fwd_sel_fpr_rs1_o <= FWD_NONE;
      ex_fwd_sel_fpr_rs2_o <= FWD_NONE;
      ex_fwd_sel_fpr_rs3_o <= FWD_NONE;
    end else begin
      ex_l0_valid_o  <= !flush_i && (stall_i ? ex_l0_valid_o  : (eff_valid0 && !id_load_use_stall_o));
      ex_l1_valid_o  <= !flush_i && (stall_i ? ex_l1_valid_o  : (can_dual && !id_load_use_stall_o));
      ex_int_en_l0_o <= !flush_i && (stall_i ? ex_int_en_l0_o : (next_int_en_l0 && !id_load_use_stall_o));
      ex_ma_en_l0_o  <= !flush_i && (stall_i ? ex_ma_en_l0_o  : (next_ma_en_l0 && !id_load_use_stall_o));
      ex_ma_en_l1_o  <= !flush_i && (stall_i ? ex_ma_en_l1_o  : (next_ma_en_l1 && !id_load_use_stall_o));

      if (!stall_i) begin
        // Lane 0 (pre-mux AUIPC PC and ALU-imm into src1/src2 to eliminate EX post-fwd muxes!)
        ex_l0_pc_o           <= older_pc;
        ex_l0_inst_o         <= older_inst;
        ex_l0_fetch_fault_o  <= older_fault;
        ex_l0_acc_fault_o    <= older_acc_fault;
        ex_l0_illegal_o      <= l0_illegal_inst;
        ex_l0_is_fp_mem_o    <= !older_fault && !older_acc_fault && (l0_fp_ld_ok || l0_fp_st_ok);
        ex_l0_rd_o           <= (!l0_has_id_exc && l0_writes_rd) ? older_inst[11:7] : 5'd0;
        ex_l0_rs1_o          <= eff_rs1_0;
        ex_l0_rs2_o          <= eff_rs2_0;
        ex_l0_src1_o         <= is_auipc0 ? older_pc : l0_rs1_wb_mux;
        ex_l0_src2_o         <= l0_src2_is_imm ? imm_l0 : l0_rs2_wb_mux;
        ex_l0_fpr_src1_o     <= l0_fpr_src1_mux;
        ex_l0_fpr_src2_o     <= l0_fpr_src2_mux;
        ex_l0_fpr_src3_o     <= l0_fpr_src3_mux;
        ex_l0_fp_uses_rm_o   <= !older_fault && !older_acc_fault && (l0_fp_op_ok || l0_fma_ok) && l0_fp_uses_rm && (funct3_0 == 3'b111);
        ex_l0_imm_o          <= imm_l0;
        ex_l0_alu_op_o       <= alu_op0_comb;
        ex_l0_mem_op_o       <= {amo_type0, (is_store0 || is_amo_write0), funct3_0};
        ex_l0_sys_op_o       <= (!older_fault && !older_acc_fault && (l0_sys_ok || l0_fence_ok)) ? sys_op0 : `SYS_NONE;
        ex_l0_priv_op_o      <= (!older_fault && !older_acc_fault && (l0_sys_ok || l0_fence_ok)) ? priv_op0 : `PRIV_NONE;
        // For R4-type FMA, synthesize internal funct7 = {3'b100, op0[3:2], fmt[1:0]} so rs3 never aliases OP-FP!
        ex_l0_csr_addr_o     <= is_fma0 ? {3'b100, op0[3:2], older_inst[26:25], 5'd0} : funct12_0;
        ex_l0_csr_is_imm_o   <= is_sys0 && funct3_0[2];
        ex_l0_br_type_o      <= (!older_fault && !older_acc_fault && l0_br_ok) ? br_type0 : `BR_NONE;
        ex_l0_jump_type_o    <= (!older_fault && !older_acc_fault && (is_jal0 || l0_jalr_ok)) ? jump_type0 : `JUMP_NONE;
        ex_l0_is_word_o      <= is_op32_0 || is_opi32_0;
        ex_l0_use_imm_o      <= is_op_imm0 || is_opi32_0 || is_lui0 || is_auipc0 ||
                                is_load0 || is_store0 || is_amo0 || is_cbo0 || is_jal0 || is_jalr0;
        ex_l0_use_pc_o       <= is_auipc0 || is_jal0;
        ex_l0_is_fp_o        <= !older_fault && !older_acc_fault && (l0_fp_op_ok || l0_fma_ok);
        ex_l0_is_sys_o       <= !older_fault && !older_acc_fault && (l0_sys_ok || l0_fence_ok) && (sys_op0 != `SYS_NONE);
        ex_l0_uses_gpr_rs2_o <= next_l0_uses_rs2;
        ex_l0_writes_gpr_o   <= next_l0_writes_gpr;

        // Lane 1 (MA-only)
        ex_l1_pc_o           <= younger_pc;
        ex_l1_rd_o           <= is_load1 ? younger_inst[11:7] : 5'd0;
        ex_l1_rs1_o          <= eff_rs1_1;
        ex_l1_rs2_o          <= eff_rs2_1;
        ex_l1_src1_o         <= l1_rs1_wb_mux;
        ex_l1_src2_o         <= l1_rs2_wb_mux;
        ex_l1_imm_o          <= imm_l1;
        ex_l1_mem_op_o       <= {4'd0, is_store1, funct3_1};

        // Pre-decoded EX Forwarding Selects
        ex_fwd_sel_l0_rs1_o  <= sel_l0_rs1_comb;
        ex_fwd_sel_l0_rs2_o  <= sel_l0_rs2_comb;
        ex_fwd_sel_l1_rs1_o  <= sel_l1_rs1_comb;
        ex_fwd_sel_l1_rs2_o  <= sel_l1_rs2_comb;
        ex_fwd_sel_fpr_rs1_o <= sel_fpr_rs1_comb;
        ex_fwd_sel_fpr_rs2_o <= sel_fpr_rs2_comb;
        ex_fwd_sel_fpr_rs3_o <= sel_fpr_rs3_comb;
      end
    end
  end

endmodule
