`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// Sukuna-RISC: instruction length class of the pipelined floating-point unit
// ============================================================================
// Combinational only.  len_o is one-hot and says how many cycles after its
// acceptance an instruction leaves sukuna_fp_pipe:
//   [0]  2  FMV.X.W/D, FMV.W/D.X, FSGNJ/N/X, FCLASS
//   [1]  3  FEQ, FLT, FLE
//   [2]  5  FMIN, FMAX, FCVT.D.S
//   [3]  6  FCVT.S.D
//   [4]  6  FCVT.W/WU/L/LU.S/D
//   [5]  7  FCVT.S/D.W/WU/L/LU
//   [6] 17  FADD, FSUB, FMUL, FMADD, FMSUB, FNMSUB, FNMADD
//   [7]     FDIV (34 .S, 63 .D), FSQRT (33 .S, 62 .D)
// The requester registers len_o together with the operands.  funct7_i is the
// {operation, format} word of the request: the fused operations arrive as
// 100xx in funct7_i[6:2].  Encodings that the decoder never issues are
// treated as the shortest class.
// ============================================================================

module sukuna_fp_len (
  input  wire [6:0] funct7_i,
  output wire [7:0] len_o
);

  wire [4:0] op5   = funct7_i[6:2];
  wire       is_sp = (funct7_i[1:0] == 2'b00);

  wire is_cmp     = (op5 == 5'b10100);
  wire is_fminmax = (op5 == 5'b00101);
  wire is_fcvt_fp = (op5 == 5'b01000);
  wire is_f2i     = (op5 == 5'b11000);
  wire is_i2f     = (op5 == 5'b11010);
  wire is_fma     = (op5[4:2] == 3'b100) || (op5 == 5'b00000) || (op5 == 5'b00001) || (op5 == 5'b00010);
  wire is_divsqrt = (op5 == 5'b00011) || (op5 == 5'b01011);

  wire [7:1] long_w;
  assign long_w[1] = is_cmp;
  assign long_w[2] = is_fminmax || (is_fcvt_fp && !is_sp);
  assign long_w[3] = is_fcvt_fp && is_sp;
  assign long_w[4] = is_f2i;
  assign long_w[5] = is_i2f;
  assign long_w[6] = is_fma;
  assign long_w[7] = is_divsqrt;

  assign len_o = {long_w, !(|long_w)};

endmodule

`default_nettype wire
