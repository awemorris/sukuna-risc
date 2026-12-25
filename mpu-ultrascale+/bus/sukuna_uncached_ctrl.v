// ============================================================================
// Sukuna-RISC: Dedicated Uncached Access & MMIO Controller (Verilog 2005)
// Complies with design-rule.md & style.md (ASIC 5nm 1.5GHz & Kintex-7)
// ============================================================================
// Responsibilities:
//   - Receives uncacheable memory requests (PMA < 0x8000_0000) from MA1 stage
//   - Completely bypasses L1D and L2 cache hierarchies (prevents cache pollution)
//   - Routes on-chip MMIO (CLINT @ 0x0200_0000, PLIC @ 0x0C00_0000)
//   - Routes external uncached device registers (UART @ 0x6000_0000, etc.)
//   - Latches responses and returns clean 1-cycle pulses to MA2 holding registers
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_uncached_ctrl #(
  parameter NUM_HARTS   = `NUM_HARTS,
  parameter XLEN        = `XLEN,
  parameter PADDR_WIDTH = `PADDR_WIDTH
)(
  input  wire                               clk_i,
  input  wire                               rst_ni,

  // Core Request Interfaces from Threads (MA1 stage)
  input  wire [NUM_HARTS-1:0]               core_req_valid_i,
  input  wire [NUM_HARTS-1:0]               core_req_write_i,
  input  wire [NUM_HARTS*4-1:0]             core_req_op_i,
  input  wire [NUM_HARTS*8-1:0]             core_req_byte_en_i,
  input  wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] core_req_paddr_w_i,
  input  wire [NUM_HARTS*XLEN-1:0]          core_req_wdata_i,
  output wire [NUM_HARTS-1:0]               core_req_ready_o,

  // Core Response Interfaces to Threads (MA2 stage)
  output reg  [NUM_HARTS-1:0]               core_resp_valid_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [NUM_HARTS*XLEN-1:0]          core_resp_rdata_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [NUM_HARTS-1:0]               core_resp_err_o,

  // On-chip MMIO Interface (to sukuna_interrupt_subsys: CLINT / PLIC)
  output reg                                mmio_req_valid_o,  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                                mmio_req_write_o,  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]                    mmio_req_addr_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]                    mmio_req_wdata_o,  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [(XLEN/8)-1:0]                mmio_req_wstrb_o,  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  input  wire                               mmio_req_ready_i,
  input  wire                               mmio_resp_valid_i,
  input  wire [XLEN-1:0]                    mmio_resp_rdata_i,

  // External Uncached Device Interface (Single-beat AXI / BIU)
  output reg                                ext_req_valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg                                ext_req_write_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]                    ext_req_addr_o,    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0]                    ext_req_wdata_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [(XLEN/8)-1:0]                ext_req_wstrb_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  input  wire                               ext_req_ready_i,
  input  wire                               ext_resp_valid_i,
  input  wire [XLEN-1:0]                    ext_resp_rdata_i,
  input  wire                               ext_resp_err_i
);

  // States
  localparam S_IDLE = 2'd0;
  localparam S_MMIO = 2'd1;
  localparam S_EXT  = 2'd2;

  reg [1:0] state_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0] active_hart_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0] rr_hart_q;

  // Fast 1-LUT Round-Robin arbiter among harts (removes 32-bit loop compare from mmio_req/CE!)
  wire [1:0]             grant_hart;
  wire                   grant_valid;
  wire [PADDR_WIDTH-1:2] sel_paddr_w;
  wire [XLEN-1:0]        sel_wdata;
  wire [7:0]             sel_wstrb;
  wire                   sel_write;

  generate
    if (NUM_HARTS == 1) begin : gen_arb_1h
      assign grant_valid = core_req_valid_i[0];
      assign grant_hart  = 2'd0;
      assign sel_paddr_w = core_req_paddr_w_i[0 +: (PADDR_WIDTH-2)];
      assign sel_wdata   = core_req_wdata_i[0 +: XLEN];
      assign sel_wstrb   = core_req_byte_en_i[0 +: 8];
      assign sel_write   = core_req_write_i[0];
    end else if (NUM_HARTS == 2) begin : gen_arb_2h
      wire pick_h1 = rr_hart_q[0] ? core_req_valid_i[1] : (!core_req_valid_i[0] && core_req_valid_i[1]);
      assign grant_valid = core_req_valid_i[0] || core_req_valid_i[1];
      assign grant_hart  = {1'b0, pick_h1};
      assign sel_paddr_w = pick_h1 ? core_req_paddr_w_i[(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)] : core_req_paddr_w_i[0 +: (PADDR_WIDTH-2)];
      assign sel_wdata   = pick_h1 ? core_req_wdata_i[XLEN +: XLEN]                         : core_req_wdata_i[0 +: XLEN];
      assign sel_wstrb   = pick_h1 ? core_req_byte_en_i[8 +: 8]                             : core_req_byte_en_i[0 +: 8];
      assign sel_write   = pick_h1 ? core_req_write_i[1]                                    : core_req_write_i[0];
    end else begin : gen_arb_nh
      reg [1:0]             gh_r;
      reg                   gv_r;
      reg [PADDR_WIDTH-1:2] sp_r;
      reg [XLEN-1:0]        sw_r;
      reg [7:0]             sb_r;
      reg                   sr_r;
      integer ha, ch;
      always @(*) begin
        gh_r = 2'd0; gv_r = 1'b0;
        sp_r = {(PADDR_WIDTH-2){1'b0}}; sw_r = {XLEN{1'b0}}; sb_r = 8'd0; sr_r = 1'b0;
        for (ha = 0; ha < NUM_HARTS; ha = ha + 1) begin
          ch = {30'd0, rr_hart_q} + ha;
          if (ch >= NUM_HARTS) ch = ch - NUM_HARTS;
          if (!gv_r && core_req_valid_i[ch]) begin
            gh_r = ch[1:0]; gv_r = 1'b1;
            sp_r = core_req_paddr_w_i[ch*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)];
            sw_r = core_req_wdata_i[ch*XLEN +: XLEN];
            sb_r = core_req_byte_en_i[ch*8 +: 8];
            sr_r = core_req_write_i[ch];
          end
        end
      end
      assign grant_hart  = gh_r;
      assign grant_valid = gv_r;
      assign sel_paddr_w = sp_r;
      assign sel_wdata   = sw_r;
      assign sel_wstrb   = sb_r;
      assign sel_write   = sr_r;
    end
  endgenerate

  integer h;

  wire [1:0] next_rr_hart = (grant_hart + 2'd1 >= NUM_HARTS[1:0]) ? 2'd0 : (grant_hart + 2'd1);

  // Recover exact byte offset [1:0] for 1B/2B/4B/8B external MMIO transfers (e.g. UART 1B RX/TX)
  wire [3:0] sel_wstrb_word = sel_paddr_w[2] ? sel_wstrb[7:4] : sel_wstrb[3:0];
  wire [1:0] sel_byte_off   = (sel_wstrb_word == 4'b0010) ? 2'd1 :
                              (sel_wstrb_word == 4'b0100 || sel_wstrb_word == 4'b1100) ? 2'd2 :
                              (sel_wstrb_word == 4'b1000) ? 2'd3 : 2'd0;

  wire [XLEN-1:0] sel_addr     = {{(XLEN-PADDR_WIDTH){1'b0}}, sel_paddr_w, 2'b00};
  wire [XLEN-1:0] sel_ext_addr = {{(XLEN-PADDR_WIDTH){1'b0}}, sel_paddr_w, sel_byte_off};

  // Address Decoding (PMA): Full upper-address check so >4 GiB PCIe MMIO never aliases CLINT/PLIC!
  // CLINT @ 0x0_0200_0000, PLIC @ 0x0_0C00_0000
  wire is_onchip_mmio = (sel_addr[XLEN-1:32] == {(XLEN-32){1'b0}}) &&
                        ((sel_addr[31:24] == 8'h02) || (sel_addr[31:24] == 8'h0C));

  genvar gh;
  generate
    for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin : gen_req_ready
      assign core_req_ready_o[gh] = (state_q == S_IDLE) && grant_valid && (grant_hart == gh[1:0]);
    end
  endgenerate

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q           <= S_IDLE;
      active_hart_q     <= 2'd0;
      rr_hart_q         <= 2'd0;
      core_resp_valid_o <= {NUM_HARTS{1'b0}};
      core_resp_rdata_o <= {(NUM_HARTS*XLEN){1'b0}};
      core_resp_err_o   <= {NUM_HARTS{1'b0}};
      mmio_req_valid_o  <= 1'b0;
      mmio_req_write_o  <= 1'b0;
      mmio_req_addr_o   <= {XLEN{1'b0}};
      mmio_req_wdata_o  <= {XLEN{1'b0}};
      mmio_req_wstrb_o  <= 8'd0;
      ext_req_valid_o   <= 1'b0;
      ext_req_write_o   <= 1'b0;
      ext_req_addr_o    <= {XLEN{1'b0}};
      ext_req_wdata_o   <= {XLEN{1'b0}};
      ext_req_wstrb_o   <= 8'd0;
    end else begin
      // Default: clear single-cycle response pulses
      core_resp_valid_o <= {NUM_HARTS{1'b0}};
      core_resp_err_o   <= {NUM_HARTS{1'b0}};

      // Decouple 130+ datapath FF clock enables to pure (state_q == S_IDLE) (0 logic levels on CE!)
      if (state_q == S_IDLE) begin
        mmio_req_write_o <= sel_write;
        mmio_req_addr_o  <= sel_addr;
        mmio_req_wdata_o <= sel_wdata;
        mmio_req_wstrb_o <= sel_wstrb;
        ext_req_write_o  <= sel_write;
        ext_req_addr_o   <= sel_ext_addr;
        ext_req_wdata_o  <= sel_wdata;
        ext_req_wstrb_o  <= sel_wstrb;
      end

      case (state_q)
        S_IDLE: begin
          if (grant_valid) begin
            active_hart_q <= grant_hart;
            rr_hart_q     <= next_rr_hart;
            if (is_onchip_mmio) begin
              mmio_req_valid_o <= 1'b1;
              state_q          <= S_MMIO;
            end else begin
              ext_req_valid_o  <= 1'b1;
              state_q          <= S_EXT;
            end
          end
        end

        S_MMIO: begin
          if (mmio_req_ready_i) begin
            mmio_req_valid_o <= 1'b0;
          end
          if (mmio_resp_valid_i) begin
            for (h = 0; h < NUM_HARTS; h = h + 1) begin
              if (active_hart_q == h[1:0]) begin
                core_resp_valid_o[h]              <= 1'b1;
                core_resp_rdata_o[h*XLEN +: XLEN] <= mmio_resp_rdata_i;
                core_resp_err_o[h]                <= 1'b0;
              end
            end
            mmio_req_valid_o <= 1'b0;
            state_q          <= S_IDLE;
          end
        end

        S_EXT: begin
          if (ext_req_ready_i) begin
            ext_req_valid_o <= 1'b0;
          end
          if (ext_resp_valid_i) begin
            for (h = 0; h < NUM_HARTS; h = h + 1) begin
              if (active_hart_q == h[1:0]) begin
                core_resp_valid_o[h]              <= 1'b1;
                core_resp_rdata_o[h*XLEN +: XLEN] <= ext_resp_rdata_i;
                core_resp_err_o[h]                <= ext_resp_err_i;
              end
            end
            ext_req_valid_o <= 1'b0;
            state_q         <= S_IDLE;
          end
        end

        default: state_q <= S_IDLE;
      endcase
    end
  end

  // Silence unused variable warnings
  wire _unused = &{1'b0, core_req_op_i, 1'b0};

endmodule

`default_nettype wire
