// ============================================================================
// Core Local Interruptor (CLINT) (Verilog 2005)
// Complies with design-rule.md
// Generates timer (MTIP) and software (MSIP) interrupts for each Hart
// Compatible with RISC-V Standard CLINT memory map (0x0200_0000)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_clint #(
  parameter NUM_HARTS = `NUM_HARTS,
  parameter XLEN      = `XLEN
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // MMIO Access Interface
  input  wire                   req_valid_i,
  input  wire                   req_write_i,
  input  wire [XLEN-1:0]        req_addr_i,
  input  wire [XLEN-1:0]        req_wdata_i,
  input  wire [(XLEN/8)-1:0]    req_wstrb_i,
  output wire                   req_ready_o,
  output reg                    resp_valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]        resp_rdata_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Interrupt outputs per Hart & global mtime counter (for rdtime CSR)
  output wire [NUM_HARTS-1:0]   timer_irq_o,     // MTIP
  output wire [NUM_HARTS-1:0]   software_irq_o,  // MSIP
  output wire [63:0]            mtime_o
);

  // --------------------------------------------------------------------------
  // CLINT Registers
  // --------------------------------------------------------------------------
  localparam [15:0] MTIMECMP_END = 16'h4000 + (NUM_HARTS[15:0] << 3);
  localparam [15:0] MSIP_END     = (NUM_HARTS[15:0] << 2);

  // 64-bit global real-time counter
  reg [63:0] mtime_q;

  // Byte-enable bitmask from req_wstrb_i (m-9: 32-bit stores preserve upper/lower half)
  wire [63:0] wstrb_mask = {
    {8{req_wstrb_i[7]}}, {8{req_wstrb_i[6]}}, {8{req_wstrb_i[5]}}, {8{req_wstrb_i[4]}},
    {8{req_wstrb_i[3]}}, {8{req_wstrb_i[2]}}, {8{req_wstrb_i[1]}}, {8{req_wstrb_i[0]}}
  };

  // Per-Hart 64-bit mtimecmp registers (instantiated via am_reg_wide)
  wire [63:0] mtimecmp_q [0:NUM_HARTS-1];
  wire [NUM_HARTS-1:0] mtimecmp_wen;
  genvar gh;
  generate
    for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin : gen_mtimecmp
      assign mtimecmp_wen[gh] = req_valid_i && req_write_i &&
                                (offset >= 16'h4000 && offset < MTIMECMP_END) &&
                                (offset[5:3] == gh[2:0]);
      wire [63:0] mtimecmp_next = (mtimecmp_q[gh] & ~wstrb_mask) | (req_wdata_i & wstrb_mask);
      am_reg_wide #(
        .W        (64),
        .RESET_VAL(64'hFFFF_FFFF_FFFF_FFFF),
        .RST_DATA (1)
      ) u_mtimecmp_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (mtimecmp_wen[gh]),
        .d    (mtimecmp_next),
        .q    (mtimecmp_q[gh])
      );
    end
  endgenerate

  // Per-Hart 1-bit timer interrupt registers
  reg [NUM_HARTS-1:0] timer_irq_q;

  // Per-Hart 1-bit msip registers
  reg [NUM_HARTS-1:0] msip_q;

  // --------------------------------------------------------------------------
  // Interrupt Output Generation
  // --------------------------------------------------------------------------
  genvar h;
  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_irq
      assign timer_irq_o[h]    = timer_irq_q[h];
      assign software_irq_o[h] = msip_q[h];
    end
  endgenerate

  assign req_ready_o = 1'b1;
  assign mtime_o     = mtime_q;

  // --------------------------------------------------------------------------
  // MMIO Address Decoding (Offset from CLINT Base 0x0200_0000)
  // --------------------------------------------------------------------------
  wire [15:0] offset = req_addr_i[15:0];

  // Read Multiplexer
  reg [63:0] rdata_comb;
  integer r;
  always @(*) begin
    rdata_comb = 64'd0;
    if (offset[15:3] == 13'h17FF) begin
      rdata_comb = mtime_q;
    end else if (offset >= 16'h4000 && offset < MTIMECMP_END) begin
      for (r = 0; r < NUM_HARTS; r = r + 1) begin
        if (offset[5:3] == r[2:0]) rdata_comb = mtimecmp_q[r];
      end
    end else if (offset < MSIP_END) begin
      for (r = 0; r < NUM_HARTS; r = r + 1) begin
        if (offset[3:2] == r[1:0])
          rdata_comb = offset[2] ? {31'd0, msip_q[r], 32'd0} : {63'd0, msip_q[r]};
      end
    end
  end

  // --------------------------------------------------------------------------
  // Register Updates
  // --------------------------------------------------------------------------
  integer i;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mtime_q      <= 64'd0;
      msip_q       <= {NUM_HARTS{1'b0}};
      timer_irq_q  <= {NUM_HARTS{1'b0}};
      resp_valid_o <= 1'b0;
      resp_rdata_o <= {XLEN{1'b0}};
    end else begin
      // Free-running timer increment
      mtime_q <= mtime_q + 1'b1;

      // Registered timer interrupt evaluation
      for (i = 0; i < NUM_HARTS; i = i + 1) begin
        timer_irq_q[i] <= (mtime_q >= mtimecmp_q[i]);
      end

      // Single-cycle MMIO response
      resp_valid_o <= req_valid_i;
      resp_rdata_o <= rdata_comb;

      // MMIO Write Handling (byte-strobe masked per m-9)
      if (req_valid_i && req_write_i) begin
        if (offset[15:3] == 13'h17FF) begin
          mtime_q <= (mtime_q & ~wstrb_mask) | (req_wdata_i & wstrb_mask);
        end else if (offset < MSIP_END) begin
          for (i = 0; i < NUM_HARTS; i = i + 1) begin
            if (offset[3:2] == i[1:0]) begin
              if (offset[2] ? req_wstrb_i[4] : req_wstrb_i[0]) begin
                msip_q[i] <= offset[2] ? req_wdata_i[32] : req_wdata_i[0];
              end
            end
          end
        end
      end
    end
  end

endmodule
