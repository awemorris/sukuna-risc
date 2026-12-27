// ============================================================================
// RV64G + Zicbom Combinational Instruction Decoder (Single Lane)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_id_dec #(
  parameter XLEN = `XLEN
)(
  input  wire [31:0]      inst_i,
  input  wire             fault_i,
  input  wire             acc_fault_i,

  output wire             illegal_o,
  output wire             has_id_exc_o,
  output wire             is_ma_o,
  output wire             is_int_o,
  output wire             is_fp_o,
  output wire             is_fp_mem_o,
  output wire             is_sys_o,
  output wire             is_auipc_o,
  output wire             src2_is_imm_o,
  output wire             writes_rd_o,
  output wire             writes_gpr_o,
  output wire             uses_gpr_rs2_o,
  output wire             no_rs1_o,
  output wire             no_rs2_o,
  output wire [4:0]       eff_rs1_o,
  output wire [4:0]       eff_rs2_o,
  output wire             uses_fpr1_o,
  output wire             uses_fpr2_o,
  output wire             uses_fpr3_o,
  output wire             fp_uses_rm_dyn_o,
  output wire [XLEN-1:0]  imm_o,
  output wire [4:0]       alu_op_o,
  output wire [7:0]       mem_op_o,
  output wire [2:0]       sys_op_o,
  output wire [2:0]       priv_op_o,
  output wire [11:0]      csr_addr_o,
  output wire             csr_is_imm_o,
  output wire [2:0]       br_type_o,
  output wire [1:0]       jump_type_o,
  output wire             is_word_o,
  output wire             use_imm_o,
  output wire             use_pc_o,
  output wire             int_en_elig_o,
  output wire             dual_alu_elig_o,
  output wire             dual_ma_elig_o,
  output wire             is_load_int_o,
  output wire             is_store_int_o
);

  wire [6:0]  op      = inst_i[6:0];
  wire [2:0]  funct3  = inst_i[14:12];
  wire [6:0]  funct7  = inst_i[31:25];
  wire [11:0] funct12 = inst_i[31:20];

  wire is_op       = (op == 7'b0110011);
  wire is_op_imm   = (op == 7'b0010011);
  wire is_op32     = (op == 7'b0111011);
  wire is_opi32    = (op == 7'b0011011);
  wire is_fp_load  = (op == 7'b0000111);
  wire is_fp_store = (op == 7'b0100111);
  wire is_fp_op    = (op == 7'b1010011);
  wire is_fma      = (op == 7'b1000011) || (op == 7'b1000111) ||
                     (op == 7'b1001011) || (op == 7'b1001111);
  wire is_load     = (op == 7'b0000011) || is_fp_load;
  wire is_store    = (op == 7'b0100011) || is_fp_store;
  wire is_branch   = (op == 7'b1100011);
  wire is_jal      = (op == 7'b1101111);
  wire is_jalr     = (op == 7'b1100111);
  wire is_lui      = (op == 7'b0110111);
  wire is_auipc    = (op == 7'b0010111);
  wire is_sys      = (op == 7'b1110011);
  wire is_fence    = (op == 7'b0001111);
  wire is_amo      = (op == 7'b0101111);
  wire is_cbo      = is_fence && (funct3 == 3'b010) && (inst_i[11:7] == 5'd0) &&
                     ((funct12 == 12'h000) || (funct12 == 12'h001) || (funct12 == 12'h002));

  reg [3:0] amo_type;
  always @(*) begin
    if (is_cbo) begin
      amo_type = (funct12 == 12'h000) ? `AMO_CBO_INVAL :
                 (funct12 == 12'h001) ? `AMO_CBO_CLEAN : `AMO_CBO_FLUSH;
    end else if (is_fp_load || is_fp_store) begin
      amo_type = `AMO_FP;
    end else if (!is_amo) begin
      amo_type = `AMO_NONE;
    end else begin
      case (funct7[6:2])
        5'b00010: amo_type = `AMO_LR;
        5'b00011: amo_type = `AMO_SC;
        5'b00001: amo_type = `AMO_SWAP;
        5'b00000: amo_type = `AMO_ADD;
        5'b00100: amo_type = `AMO_XOR;
        5'b01100: amo_type = `AMO_AND;
        5'b01000: amo_type = `AMO_OR;
        5'b10000: amo_type = `AMO_MIN;
        5'b10100: amo_type = `AMO_MAX;
        5'b11000: amo_type = `AMO_MINU;
        5'b11100: amo_type = `AMO_MAXU;
        default:  amo_type = `AMO_NONE;
      endcase
    end
  end
  wire is_amo_write = is_amo && (funct7[6:2] != 5'b00010);

  wire writes_rd = is_op || is_op_imm || is_op32 || is_opi32 ||
                   is_load || is_lui || is_auipc || is_jal || is_jalr ||
                   is_amo || is_fp_op || is_fma || (is_sys && (funct3 != 3'b000));

  wire [XLEN-1:0] imm_i = {{52{inst_i[31]}}, inst_i[31:20]};
  wire [XLEN-1:0] imm_s = {{52{inst_i[31]}}, inst_i[31:25], inst_i[11:7]};
  wire [XLEN-1:0] imm_b = {{52{inst_i[31]}}, inst_i[7], inst_i[30:25], inst_i[11:8], 1'b0};
  wire [XLEN-1:0] imm_u = {{32{inst_i[31]}}, inst_i[31:12], 12'b0};
  wire [XLEN-1:0] imm_j = {{44{inst_i[31]}}, inst_i[19:12], inst_i[20], inst_i[30:21], 1'b0};
  wire [XLEN-1:0] imm_z = {{(XLEN-5){1'b0}}, inst_i[19:15]};

  assign imm_o = (is_sys && funct3[2]) ? imm_z :
                 (is_lui || is_auipc)  ? imm_u :
                 is_jal                ? imm_j :
                 is_branch             ? imm_b :
                 is_store              ? imm_s :
                 (is_amo || is_cbo)    ? {XLEN{1'b0}} : imm_i;

  reg [4:0] alu_op_r;
  always @(*) begin
    if (is_fp_op || is_fma) begin
      alu_op_r = `ALU_FP;
    end else if (is_lui || is_auipc || is_load || is_store || is_jal || is_jalr) begin
      alu_op_r = `ALU_ADD;
    end else if (is_op || is_op32) begin
      if (funct7 == 7'b0000001) begin
        case (funct3)
          3'b000:  alu_op_r = `ALU_MUL;
          3'b001:  alu_op_r = `ALU_MULH;
          3'b010:  alu_op_r = `ALU_MULHSU;
          3'b011:  alu_op_r = `ALU_MULHU;
          3'b100:  alu_op_r = `ALU_DIV;
          3'b101:  alu_op_r = `ALU_DIVU;
          3'b110:  alu_op_r = `ALU_REM;
          3'b111:  alu_op_r = `ALU_REMU;
          default: alu_op_r = `ALU_MUL;
        endcase
      end else begin
        case (funct3)
          3'b000:  alu_op_r = (funct7[5]) ? `ALU_SUB : `ALU_ADD;
          3'b001:  alu_op_r = `ALU_SLL;
          3'b010:  alu_op_r = `ALU_SLT;
          3'b011:  alu_op_r = `ALU_SLTU;
          3'b100:  alu_op_r = `ALU_XOR;
          3'b101:  alu_op_r = (funct7[5]) ? `ALU_SRA : `ALU_SRL;
          3'b110:  alu_op_r = `ALU_OR;
          3'b111:  alu_op_r = `ALU_AND;
          default: alu_op_r = `ALU_ADD;
        endcase
      end
    end else if (is_op_imm || is_opi32) begin
      case (funct3)
        3'b000:  alu_op_r = `ALU_ADD;
        3'b001:  alu_op_r = `ALU_SLL;
        3'b010:  alu_op_r = `ALU_SLT;
        3'b011:  alu_op_r = `ALU_SLTU;
        3'b100:  alu_op_r = `ALU_XOR;
        3'b101:  alu_op_r = (inst_i[30]) ? `ALU_SRA : `ALU_SRL;
        3'b110:  alu_op_r = `ALU_OR;
        3'b111:  alu_op_r = `ALU_AND;
        default: alu_op_r = `ALU_ADD;
      endcase
    end else begin
      alu_op_r = `ALU_ADD;
    end
  end
  assign alu_op_o = alu_op_r;

  wire [2:0] sys_op = (is_fence && !is_cbo) ? `SYS_PRIV :
                      (!is_sys) ? `SYS_NONE :
                      (funct3 == 3'b000)     ? `SYS_PRIV :
                      (funct3[1:0] == 2'b01) ? `SYS_CSRRW :
                      (funct3[1:0] == 2'b10) ? `SYS_CSRRS :
                      (funct3[1:0] == 2'b11) ? `SYS_CSRRC : `SYS_NONE;

  wire sys_rd_z     = (inst_i[11:7] == 5'd0);
  wire sys_rd_rs1_z = sys_rd_z && (inst_i[19:15] == 5'd0);

  wire [2:0] priv_op = (is_fence && funct3 == 3'b001) ? `PRIV_FENCE_I :
                       (!is_sys || funct3 != 3'b000)  ? `PRIV_NONE :
                       (sys_rd_rs1_z && funct12 == 12'h000) ? `PRIV_ECALL :
                       (sys_rd_rs1_z && funct12 == 12'h001) ? `PRIV_EBREAK :
                       (sys_rd_rs1_z && funct12 == 12'h302) ? `PRIV_MRET :
                       (sys_rd_rs1_z && funct12 == 12'h102) ? `PRIV_SRET :
                       (sys_rd_rs1_z && funct12 == 12'h105) ? `PRIV_WFI :
                       (sys_rd_z && funct12[11:5] == 7'b0001001) ? `PRIV_SFENCE_VMA : `PRIV_NONE;

  wire [2:0] br_type = (!is_branch) ? `BR_NONE :
                       (funct3 == 3'b000) ? `BR_BEQ :
                       (funct3 == 3'b001) ? `BR_BNE :
                       (funct3 == 3'b100) ? `BR_BLT :
                       (funct3 == 3'b101) ? `BR_BGE :
                       (funct3 == 3'b110) ? `BR_BLTU :
                       (funct3 == 3'b111) ? `BR_BGEU : `BR_NONE;

  wire [1:0] jump_type = is_jal  ? `JUMP_JAL :
                         is_jalr ? `JUMP_JALR : `JUMP_NONE;

  wire op_ok     = (funct7 == 7'b0000000) || (funct7 == 7'b0000001) ||
                   ((funct7 == 7'b0100000) && ((funct3 == 3'b000) || (funct3 == 3'b101)));
  wire op32_ok   = ((funct7 == 7'b0000000) && ((funct3 == 3'b000) || (funct3 == 3'b001) || (funct3 == 3'b101))) ||
                   ((funct7 == 7'b0100000) && ((funct3 == 3'b000) || (funct3 == 3'b101))) ||
                   ((funct7 == 7'b0000001) && ((funct3 == 3'b000) || (funct3 >= 3'b100)));
  wire opimm_ok  = (funct3 != 3'b001 && funct3 != 3'b101) ||
                   ((funct3 == 3'b001) && (inst_i[31:26] == 6'b000000)) ||
                   ((funct3 == 3'b101) && ((inst_i[31:26] == 6'b000000) || (inst_i[31:26] == 6'b010000)));
  wire opi32_ok  = (funct3 == 3'b000) ||
                   ((funct3 == 3'b001) && (funct7 == 7'b0000000)) ||
                   ((funct3 == 3'b101) && ((funct7 == 7'b0000000) || (funct7 == 7'b0100000)));
  wire int_ld_ok = (op == 7'b0000011) && (funct3 != 3'b111);
  wire fp_ld_ok  = is_fp_load && ((funct3 == 3'b010) || (funct3 == 3'b011));
  wire int_st_ok = (op == 7'b0100011) && !funct3[2];
  wire fp_st_ok  = is_fp_store && ((funct3 == 3'b010) || (funct3 == 3'b011));
  wire br_ok     = is_branch && (funct3 != 3'b010) && (funct3 != 3'b011);
  wire jalr_ok   = is_jalr && (funct3 == 3'b000);
  wire fence_ok  = is_fence && ((funct3 == 3'b000) || (funct3 == 3'b001) || is_cbo);
  wire amo_ok    = is_amo && ((funct3 == 3'b010) || (funct3 == 3'b011)) && (amo_type != `AMO_NONE);
  wire sys_ok    = is_sys && (funct3 != 3'b100) && ((funct3 != 3'b000) || (priv_op != `PRIV_NONE));
  wire fp_fmt_ok = (funct7[1:0] == 2'b00) || (funct7[1:0] == 2'b01);
  wire rm_ok     = (funct3 != 3'b101) && (funct3 != 3'b110);
  wire [4:0] fp5 = funct7[6:2];
  wire fp_uses_rm = is_fma || (is_fp_op && (
                    (fp5 == 5'b00000) || (fp5 == 5'b00001) || (fp5 == 5'b00010) ||
                    (fp5 == 5'b00011) || (fp5 == 5'b01011) || (fp5 == 5'b01000) ||
                    (fp5 == 5'b11000) || (fp5 == 5'b11010)));
  wire fma_ok   = is_fma && ((inst_i[26:25] == 2'b00) || (inst_i[26:25] == 2'b01)) && rm_ok;
  wire fp_op_ok = is_fp_op && fp_fmt_ok && (
                  ((fp5 == 5'b00000) && rm_ok) ||
                  ((fp5 == 5'b00001) && rm_ok) ||
                  ((fp5 == 5'b00010) && rm_ok) ||
                  ((fp5 == 5'b00011) && rm_ok) ||
                  ((fp5 == 5'b01011) && (inst_i[24:20] == 5'd0) && rm_ok) ||
                  ((fp5 == 5'b00100) && (funct3 <= 3'b010)) ||
                  ((fp5 == 5'b00101) && (funct3 <= 3'b001)) ||
                  ((fp5 == 5'b01000) && rm_ok) ||
                  ((fp5 == 5'b10100) && (funct3 <= 3'b010)) ||
                  ((fp5 == 5'b11000) && rm_ok) ||
                  ((fp5 == 5'b11010) && rm_ok) ||
                  ((fp5 == 5'b11100) && (funct3 <= 3'b001) && (inst_i[24:20] == 5'd0)) ||
                  ((fp5 == 5'b11110) && (funct3 == 3'b000) && (inst_i[24:20] == 5'd0)));

  wire legal_op = (is_op && op_ok) || (is_op32 && op32_ok) ||
                  (is_op_imm && opimm_ok) || (is_opi32 && opi32_ok) ||
                  int_ld_ok || fp_ld_ok || int_st_ok || fp_st_ok ||
                  br_ok || is_jal || jalr_ok || is_lui || is_auipc ||
                  fence_ok || amo_ok || sys_ok || fp_op_ok || fma_ok;

  assign illegal_o        = !fault_i && !acc_fault_i && !legal_op;
  assign has_id_exc_o     = fault_i || acc_fault_i || illegal_o;
  assign is_ma_o          = !has_id_exc_o && (is_load || is_store || is_amo || is_cbo);
  assign is_int_o         = !has_id_exc_o && !is_ma_o && !is_sys && !is_fence;
  assign is_fp_o          = !fault_i && !acc_fault_i && (fp_op_ok || fma_ok);
  assign is_fp_mem_o      = !fault_i && !acc_fault_i && (fp_ld_ok || fp_st_ok);
  assign is_sys_o         = !fault_i && !acc_fault_i && (sys_ok || fence_ok) && (sys_op != `SYS_NONE);
  assign is_auipc_o       = is_auipc;
  assign src2_is_imm_o    = is_op_imm || is_opi32 || is_lui || is_auipc;
  assign writes_rd_o      = writes_rd;
  wire fp_writes_gpr      = is_fp_op && ((fp5 == 5'b11100) || (fp5 == 5'b10100) || (fp5 == 5'b11000));
  assign writes_gpr_o     = !has_id_exc_o && writes_rd && !is_fp_load && !is_fma && (!is_fp_op || fp_writes_gpr) && (inst_i[11:7] != 5'd0);
  assign uses_gpr_rs2_o   = !is_fp_op && !is_fma && !is_fp_store;

  assign no_rs1_o = is_lui || is_auipc || is_jal || (is_fence && (funct3 != 3'b010)) || is_fma ||
                    (is_fp_op && (fp5 != 5'b11010) && (fp5 != 5'b11110)) ||
                    (is_sys && (funct3 == 3'b000 || funct3[2]));
  assign no_rs2_o = is_lui || is_auipc || is_jal || is_jalr || is_load ||
                    is_op_imm || is_opi32 || is_sys || is_fence || is_fma ||
                    is_fp_op || is_fp_store ||
                    (is_amo && funct7[6:2] == 5'b00010);
  assign eff_rs1_o = no_rs1_o ? 5'd0 : inst_i[19:15];
  assign eff_rs2_o = no_rs2_o ? 5'd0 : inst_i[24:20];

  assign uses_fpr1_o = !fault_i && !acc_fault_i && (is_fma || (is_fp_op && (fp5 != 5'b11010) && (fp5 != 5'b11110)));
  assign uses_fpr2_o = !fault_i && !acc_fault_i && (is_fma || is_fp_store ||
                       (is_fp_op && ((fp5 == 5'b00000) || (fp5 == 5'b00001) || (fp5 == 5'b00010) ||
                                     (fp5 == 5'b00011) || (fp5 == 5'b00100) || (fp5 == 5'b00101) ||
                                     (fp5 == 5'b10100))));
  assign uses_fpr3_o      = !fault_i && !acc_fault_i && is_fma;
  assign fp_uses_rm_dyn_o = !fault_i && !acc_fault_i && (fp_op_ok || fma_ok) && fp_uses_rm && (funct3 == 3'b111);

  assign mem_op_o     = {amo_type, (is_store || is_amo_write), funct3};
  assign sys_op_o     = (!fault_i && !acc_fault_i && (sys_ok || fence_ok)) ? sys_op : `SYS_NONE;
  assign priv_op_o    = (!fault_i && !acc_fault_i && (sys_ok || fence_ok)) ? priv_op : `PRIV_NONE;
  assign csr_addr_o   = is_fma ? {3'b100, op[3:2], inst_i[26:25], 5'd0} : funct12;
  assign csr_is_imm_o = is_sys && funct3[2];
  assign br_type_o    = (!fault_i && !acc_fault_i && br_ok) ? br_type : `BR_NONE;
  assign jump_type_o  = (!fault_i && !acc_fault_i && (is_jal || jalr_ok)) ? jump_type : `JUMP_NONE;
  assign is_word_o    = is_op32 || is_opi32;
  assign use_imm_o    = is_op_imm || is_opi32 || is_lui || is_auipc ||
                        is_load || is_store || is_amo || is_cbo || is_jal || is_jalr;
  assign use_pc_o     = is_auipc || is_jal;
  assign int_en_elig_o = !has_id_exc_o && (is_int_o || is_branch || is_jal || is_jalr);

  assign dual_alu_elig_o = !fault_i && !acc_fault_i && (
                           is_lui || is_auipc ||
                           (is_op_imm && (funct3 != 3'b001) && (funct3 != 3'b101)) ||
                           (is_opi32 && (funct3 == 3'b000)) ||
                           (is_op && (funct3 != 3'b001) && (funct3 != 3'b101) &&
                            ((funct7 == 7'b0000000) || ((funct7 == 7'b0100000) && (funct3 == 3'b000)))) ||
                           (is_op32 && (funct3 == 3'b000) &&
                            ((funct7 == 7'b0000000) || (funct7 == 7'b0100000))));
  assign is_load_int_o  = int_ld_ok;
  assign is_store_int_o = int_st_ok;
  assign dual_ma_elig_o = !fault_i && !acc_fault_i && (int_ld_ok || int_st_ok);

endmodule
