/*
 * LR/SC reservation against a snoop in every cycle of the LR and the SC.
 *
 * sukuna_agu_eu alone, with a DTLB and an L1D stub. Each trial runs LR.d,
 * then SC.d to the same address, and injects one or two snoop invalidations
 * at a chosen cycle offset from the S1 cycle in which the LR reads.
 *
 *   same line, offset 0 .. SC store request   the SC must fail
 *   same line, after the SC store request     the SC must succeed
 *   other line with the same bits [11:6]      the SC must succeed
 *   two consecutive cycles, one of them same line, inside the window: fail
 *
 * Configurations: L1D hit or miss, DTLB miss on the first lookup, L1D not
 * ready at first. The stage each same-line snoop hit is counted; S1, S2,
 * waiting (for a miss), aligning and writeback of the LR must all be hit.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module tb_agu_lr_snoop;
  localparam XLEN  = `XLEN;
  localparam VADDR = `VADDR_WIDTH;
  localparam PADDR = `PADDR_WIDTH;

  localparam [PADDR-1:0] LINE_A     = 40'h00_8000_1040;
  localparam [PADDR-1:0] LINE_OTHER = 40'h00_8000_2040;   // same bits [11:6]
  localparam [7:0]       OP_LR_D    = {`AMO_LR, 4'b0011};
  localparam [7:0]       OP_SC_D    = {`AMO_SC, 4'b1011};
  localparam             NONE       = -1000;

  reg clk = 1'b0;
  always #5 clk = ~clk;
  reg rst_n = 1'b0;

  // Trial configuration
  integer cfg_lat  = 0;   // extra L1D cycles (0 = hit)
  integer cfg_miss = 0;   // DTLB misses the first lookup
  integer cfg_busy = 0;   // L1D not ready for this many cycles from the LR's EX cycle

  // Snoop schedule (absolute cycle numbers)
  integer cyc = 0;
  integer snp_c0 = NONE, snp_c1 = NONE;
  reg     snp_same0 = 1'b0, snp_same1 = 1'b0;
  integer ex_cyc = NONE;

  reg             req_valid = 1'b0;
  reg [7:0]       req_op    = 8'd0;
  reg [4:0]       req_seq   = 5'd0;
  reg [XLEN-1:0]  req_wdata = {XLEN{1'b0}};

  wire                 snoop_v = (cyc == snp_c0) || (cyc == snp_c1);
  wire                 snoop_same = (cyc == snp_c0) ? snp_same0 : snp_same1;
  wire [PADDR-1:0]     snoop_addr = snoop_same ? LINE_A : LINE_OTHER;

  wire                 accept_rdy, busy, l1d_cancel;
  wire                 dtlb_lookup;
  wire [VADDR-1:2]     dtlb_vaddr_w;
  reg                  dtlb_missed = 1'b0;
  wire                 dtlb_hit = dtlb_lookup && !(cfg_miss != 0 && !dtlb_missed);
  wire                 l1d_req_v;

  reg             lq_v    = 1'b0;
  reg             lq_just = 1'b0;
  integer         lq_cnt  = 0;
  reg             resp_v  = 1'b0;
  wire            cancel  = l1d_cancel && lq_just;
  wire            done    = lq_v && (lq_cnt == 0) && !cancel;
  wire            forced_busy = (ex_cyc != NONE) && (cyc < ex_cyc + cfg_busy);
  wire            l1d_ready = (!lq_v || done) && !forced_busy;

  wire            resp_valid_o;
  wire [4:0]      resp_seq_o;
  wire [XLEN-1:0] resp_rdata_o;
  wire            resp_exc_o;

  sukuna_agu_eu dut (
    .clk_i (clk), .rst_ni (rst_n), .trap_flush_i (1'b0),
    .req_valid_i (req_valid), .req_pc_i ({XLEN{1'b0}}), .req_seq_i (req_seq),
    .req_op_i (req_op), .req_rd_i (5'd5),
    .req_base_i ({{(XLEN-PADDR){1'b0}}, LINE_A}), .req_offset_i ({XLEN{1'b0}}),
    .req_wdata_i (req_wdata),
    .busy_o (busy), .ma_accept_rdy_o (accept_rdy), .ma_hold_o (), .l1d_cancel_req_o (l1d_cancel),
    .s1_valid_o (), .s1_rd_o (), .s1_is_fp_o (), .s1_has_gpr_rd_o (),
    .s2_valid_o (), .s2_rd_o (), .s2_is_fp_o (), .s2_has_gpr_rd_o (),
    .ma_issue_seq_o (), .ma_safe_seq_o (), .al_safe_o (), .fpr_slot_i (6'd0),
    .snoop_inv_valid_i (snoop_v), .snoop_inv_paddr_w_i (snoop_addr[PADDR-1:2]),
    .dtlb_lookup_valid_o (dtlb_lookup), .dtlb_is_store_o (), .dtlb_vaddr_w_o (dtlb_vaddr_w),
    .dtlb_hit_i (dtlb_hit), .dtlb_paddr_w_i (dtlb_vaddr_w[PADDR-1:2]),
    .dtlb_is_uncached_i (1'b0), .dtlb_cached_ok_i (dtlb_hit), .dtlb_fault_i (1'b0),
    .dtlb_acc_fault_i (1'b0),
    .l1d_req_valid_o (l1d_req_v), .l1d_req_write_o (), .l1d_req_op_o (), .l1d_req_byte_en_o (),
    .l1d_paddr_w_o (), .l1d_wdata_o (),
    .l1d_req_ready_i (l1d_ready), .l1d_resp_valid_i (resp_v), .l1d_rdata_i (64'h1234),
    .l1d_resp_err_i (1'b0), .l1d_done_i (done), .l1d_err_next_i (1'b0),
    .uncached_req_valid_o (), .uncached_req_write_o (), .uncached_req_op_o (),
    .uncached_req_byte_en_o (), .uncached_req_paddr_w_o (), .uncached_req_wdata_o (),
    .uncached_req_ready_i (1'b0), .uncached_resp_valid_i (1'b0),
    .uncached_resp_rdata_i ({XLEN{1'b0}}), .uncached_resp_err_i (1'b0),
    .cbo_req_valid_o (), .cbo_req_op_o (), .cbo_paddr_w_o (),
    .cbo_req_ready_i (1'b0), .cbo_resp_valid_i (1'b0),
    .resp_valid_o (resp_valid_o), .resp_pc_o (), .resp_seq_o (resp_seq_o), .resp_rd_o (),
    .resp_rdata_o (resp_rdata_o), .resp_rdata_agu_o (), .resp_writes_fpr_o (), .resp_exc_o (resp_exc_o),
    .resp_cause_o (), .resp_tval_o ()
  );

  // L1D: one request at a time, completion lq_cnt cycles after the lookup cycle
  always @(posedge clk) begin
    if (!rst_n) begin
      lq_v <= 1'b0; lq_just <= 1'b0; lq_cnt <= 0; resp_v <= 1'b0; dtlb_missed <= 1'b0;
    end else begin
      resp_v <= done;
      if (l1d_req_v && l1d_ready) begin
        lq_v <= 1'b1; lq_just <= 1'b1; lq_cnt <= cfg_lat;
      end else begin
        lq_just <= 1'b0;
        if (done || cancel) lq_v <= 1'b0;
        else if (lq_v && (lq_cnt > 0)) lq_cnt <= lq_cnt - 1;
      end
      if (dtlb_lookup) dtlb_missed <= 1'b1;
    end
    cyc <= cyc + 1;
  end

  // All stimulus and observation run in one process: drive after the falling
  // edge, sample 1 ns before the rising edge
  integer t_s1_last, t_s2, t_acc;                 // absolute cycles
  integer lr_resp_cyc, sc_resp_cyc;
  integer sc_result;
  integer phase_of_snoop;                         // of the first same-line snoop
  localparam P_EARLY = 0, P_S1 = 1, P_S2 = 2, P_M = 3, P_ALN = 4, P_WB = 5, P_LATER = 6;
  integer phase_cnt [0:6];
  reg taken_now;

  wire is_lr_s1 = dut.s1_valid_q && (dut.s1_op_q[7:4] == `AMO_LR);
  wire is_lr_s2 = dut.s2_valid_q && dut.s2_is_lr_q;
  wire is_lr_m  = dut.hold_q && dut.hd_is_lr_q;
  wire is_lr_al = dut.al_go && dut.hd_is_lr_q;
  wire is_lr_wb = resp_valid_o && (resp_seq_o == 5'd1);

  task observe;
    begin
      taken_now = req_valid && accept_rdy;
      if (is_lr_s1) t_s1_last = cyc;
      if (is_lr_s2) t_s2 = cyc;
      if ((dut.agu_state_q == 2'd1) && l1d_req_v && l1d_ready) t_acc = cyc;
      if (snoop_v && snoop_same && (phase_of_snoop < 0)) begin
        if (is_lr_s1) phase_of_snoop = P_S1;
        else if (is_lr_s2) phase_of_snoop = P_S2;
        else if (is_lr_m) phase_of_snoop = P_M;
        else if (is_lr_al) phase_of_snoop = P_ALN;
        else if (is_lr_wb) phase_of_snoop = P_WB;
        else if (lr_resp_cyc == NONE) phase_of_snoop = P_EARLY;
        else phase_of_snoop = P_LATER;
      end
      if (resp_valid_o) begin
        if (resp_exc_o) $fatal(1, "unexpected exception");
        if (resp_seq_o == 5'd1) lr_resp_cyc = cyc;
        else begin
          sc_resp_cyc = cyc;
          sc_result = resp_rdata_o[31:0];
        end
      end
    end
  endtask

  task step;
    begin
      @(negedge clk);
      req_valid = 1'b0;
      #4;
      observe;
    end
  endtask

  // Present op until accepted. The LR's EX cycle anchors the snoop schedule
  task send(input [7:0] op, input [4:0] seq, input integer base,
            input integer o0, input reg same0, input integer o1, input reg same1);
    integer guard;
    begin
      taken_now = 1'b0;
      guard = 0;
      while (!taken_now) begin
        @(negedge clk);
        if ((op == OP_LR_D) && (guard == 0)) begin
          ex_cyc = cyc;
          if (o0 != NONE) begin snp_c0 = cyc + base + o0; snp_same0 = same0; end
          if (o1 != NONE) begin snp_c1 = cyc + base + o1; snp_same1 = same1; end
        end
        req_valid = 1'b1; req_op = op; req_seq = seq; req_wdata = 64'h55;
        #4;
        observe;
        guard = guard + 1;
        if (guard > 100) $fatal(1, "request not accepted");
      end
    end
  endtask

  // Snoops at offsets o0, o1 (NONE = no snoop) from cycle base
  task trial(input integer base, input integer o0, input reg same0,
             input integer o1, input reg same1);
    integer guard;
    begin
      @(negedge clk);
      rst_n = 1'b0; req_valid = 1'b0;
      ex_cyc = NONE; snp_c0 = NONE; snp_c1 = NONE;
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
      lr_resp_cyc = NONE; sc_resp_cyc = NONE; sc_result = -1;
      t_s1_last = NONE; t_s2 = NONE; t_acc = NONE; phase_of_snoop = -1;
      send(OP_LR_D, 5'd1, base, o0, same0, o1, same1);
      guard = 0;
      while (lr_resp_cyc == NONE) begin
        step; guard = guard + 1;
        if (guard > 100) $fatal(1, "no LR response");
      end
      step;
      send(OP_SC_D, 5'd2, base, NONE, 1'b0, NONE, 1'b0);
      guard = 0;
      while (sc_resp_cyc == NONE) begin
        step; guard = guard + 1;
        if (guard > 100) begin
          $display("cfg lat=%0d miss=%0d busy=%0d base=%0d o0=%0d same0=%b o1=%0d same1=%b state=%0d",
                   cfg_lat, cfg_miss, cfg_busy, base, o0, same0, o1, same1, dut.agu_state_q);
          $fatal(1, "no SC response");
        end
      end
    end
  endtask

  integer errors = 0, trials = 0;
  integer rel_s1, rel_acc;

  task expect_result(input integer want, input integer k, input [255:0] what);
    begin
      trials = trials + 1;
      if (sc_result != want) begin
        errors = errors + 1;
        $display("FAIL lat=%0d miss=%0d busy=%0d offset=%0d %0s: SC result %0d, want %0d",
                 cfg_lat, cfg_miss, cfg_busy, k, what, sc_result, want);
      end
    end
  endtask

  task sweep(input integer lat, input integer miss, input integer busy_n);
    integer k, early_ok, early_fail, start;
    begin
      cfg_lat = lat; cfg_miss = miss; cfg_busy = busy_n;
      // Dry run: find the S1 cycle that reads and the SC store request
      trial(0, NONE, 1'b0, NONE, 1'b0);
      rel_s1  = t_s2 - 1 - ex_cyc;
      rel_acc = t_acc - ex_cyc - rel_s1;
      if (t_s1_last != t_s2 - 1) $fatal(1, "S2 does not follow S1");
      expect_result(0, 0, "no snoop");
      early_ok = 0; early_fail = 0;
      start = -rel_s1;
      for (k = start; k <= rel_acc + 3; k = k + 1) begin
        trial(rel_s1, k, 1'b1, NONE, 1'b0);
        if (phase_of_snoop >= 0) phase_cnt[phase_of_snoop] = phase_cnt[phase_of_snoop] + 1;
        if (k < 0) begin
          // before the read: either result is correct
          trials = trials + 1;
          if (sc_result == 0) early_ok = early_ok + 1; else early_fail = early_fail + 1;
        end else
          expect_result((k <= rel_acc) ? 1 : 0, k, "same line");
        trial(rel_s1, k, 1'b0, NONE, 1'b0);
        expect_result(0, k, "other line");
        trial(rel_s1, k, 1'b1, k + 1, 1'b0);
        if (k >= 0) expect_result((k <= rel_acc) ? 1 : 0, k, "same then other");
        trial(rel_s1, k, 1'b0, k + 1, 1'b1);
        if (k + 1 >= 0) expect_result((k + 1 <= rel_acc) ? 1 : 0, k, "other then same");
      end
      $display("lat=%0d miss=%0d busy=%0d: LR reads at EX+%0d, SC request at +%0d, earlier snoops: %0d succeed %0d fail",
               lat, miss, busy_n, rel_s1, rel_acc, early_ok, early_fail);
    end
  endtask

  integer i;
  initial begin
    for (i = 0; i < 7; i = i + 1) phase_cnt[i] = 0;
    sweep(0, 0, 0);
    sweep(6, 0, 0);
    sweep(0, 1, 0);
    sweep(6, 1, 0);
    sweep(0, 0, 3);
    sweep(6, 0, 3);
    $display("same-line snoops by LR stage: before=%0d S1=%0d S2=%0d M=%0d ALN=%0d WB=%0d later=%0d",
             phase_cnt[P_EARLY], phase_cnt[P_S1], phase_cnt[P_S2], phase_cnt[P_M],
             phase_cnt[P_ALN], phase_cnt[P_WB], phase_cnt[P_LATER]);
    if (phase_cnt[P_S1] == 0 || phase_cnt[P_S2] == 0 || phase_cnt[P_M] == 0 || phase_cnt[P_ALN] == 0 ||
        phase_cnt[P_WB] == 0) begin
      $display("FAIL a stage was never hit");
      errors = errors + 1;
    end
    if (errors != 0) $fatal(1, "FAIL: %0d of %0d trials", errors, trials);
    $display("PASS: %0d trials", trials);
    $finish;
  end
endmodule

`default_nettype wire
