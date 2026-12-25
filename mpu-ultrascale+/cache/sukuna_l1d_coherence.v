// ============================================================================
// L1D Coherence / Invalidation Controller (Verilog 2005)
// Parameterized for NUM_HARTS >= 1 (1, 2, 3, ...)
// Broadcasts invalidation requests when any Hart executes a store or L2 evicts
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_l1d_coherence #(
  parameter NUM_HARTS   = `NUM_HARTS,
  parameter PADDR_WIDTH = `PADDR_WIDTH
)(
  input  wire                                 clk_i,
  input  wire                                 rst_ni,

  // Write notification / invalidate broadcast from each Hart's L1D (word-aligned)
  input  wire [NUM_HARTS-1:0]                 l1d_write_req_i,
  input  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] l1d_write_paddr_w_i,

  // Inclusive L2 Back-Invalidation on L2 Eviction
  input  wire                                 l2_back_inv_valid_i,
  input  wire [PADDR_WIDTH-1:2]               l2_back_inv_paddr_w_i,

  // Snoop signals to each Hart's L1D (word-aligned)
  output reg  [NUM_HARTS-1:0]                 snoop_req_valid_o,
  output wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] snoop_paddr_w_o,
  output reg  [NUM_HARTS-1:0]                 snoop_invalidate_o,
  input  wire [NUM_HARTS-1:0]                 snoop_hit_i
);

  wire _unused_snoop_hit = &{1'b0, snoop_hit_i, 1'b0};

  wire writer_valid = |l1d_write_req_i;

  reg [1:0]             active_writer;
  reg [PADDR_WIDTH-1:2] active_waddr;
  integer w;
  always @(*) begin
    active_writer = 2'd0;
    active_waddr  = l1d_write_paddr_w_i[0 +: (PADDR_WIDTH-2)];
    for (w = 0; w < NUM_HARTS; w = w + 1) begin
      if (l1d_write_req_i[w]) begin
        active_writer = w[1:0];
        active_waddr  = l1d_write_paddr_w_i[w*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)];
      end
    end
  end

  reg                   pending_back_inv_q;
  reg [PADDR_WIDTH-1:2] pending_back_inv_paddr_w_q;
  reg [PADDR_WIDTH-1:2] snoop_paddr_single_q;

  assign snoop_paddr_w_o = {NUM_HARTS{snoop_paddr_single_q}};

  integer j;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      snoop_req_valid_o          <= {NUM_HARTS{1'b0}};
      snoop_invalidate_o         <= {NUM_HARTS{1'b0}};
      pending_back_inv_q         <= 1'b0;
      pending_back_inv_paddr_w_q <= {(PADDR_WIDTH-2){1'b0}};
      snoop_paddr_single_q       <= {(PADDR_WIDTH-2){1'b0}};
    end else begin
      snoop_req_valid_o  <= {NUM_HARTS{1'b0}};
      snoop_invalidate_o <= {NUM_HARTS{1'b0}};

      if (writer_valid) begin
        snoop_paddr_single_q <= active_waddr;
        if (l2_back_inv_valid_i) begin
          pending_back_inv_q         <= 1'b1;
          pending_back_inv_paddr_w_q <= l2_back_inv_paddr_w_i;
        end
        for (j = 0; j < NUM_HARTS; j = j + 1) begin
          if (j[1:0] != active_writer) begin
            snoop_req_valid_o[j]  <= 1'b1;
            snoop_invalidate_o[j] <= 1'b1;
          end
        end
      end else if (l2_back_inv_valid_i || pending_back_inv_q) begin
        pending_back_inv_q   <= 1'b0;
        snoop_paddr_single_q <= l2_back_inv_valid_i ? l2_back_inv_paddr_w_i : pending_back_inv_paddr_w_q;
        snoop_req_valid_o    <= {NUM_HARTS{1'b1}};
        snoop_invalidate_o   <= {NUM_HARTS{1'b1}};
      end
    end
  end

endmodule

`default_nettype wire
