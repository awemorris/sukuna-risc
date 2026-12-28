/*
 * L1 TLB refill against changes of satp and SFENCE.VMA.
 *
 * sukuna_l1_tlb (data side) alone; the testbench plays the L2 TLB. A walk
 * translates with the ASID it was granted with, so each response carries that
 * ASID and the PPN of that ASID's page table. Checked: whether an entry is
 * written, and that every later lookup returns the translation of the current
 * ASID (or misses), with faults delivered only to the walk that faulted.
 *
 * SFENCE.VMA of every form (all, ASID, address) reaches this module as the
 * same full flush.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module tb_l1_tlb_refill;
  localparam VADDR = `VADDR_WIDTH;
  localparam PADDR = `PADDR_WIDTH;

  localparam [3:0]  BARE   = 4'd0;
  localparam [3:0]  SV39   = 4'd8;
  localparam [6:0]  PERM   = 7'b1100011;  // {D, A, G, U, X, W, R}: supervisor read/write
  localparam [6:0]  PERM_G = 7'b1110011;  // the same, global

  reg clk = 1'b0;
  always #5 clk = ~clk;
  reg rst_n = 1'b0;

  reg [3:0]         satp_mode = SV39;
  reg [15:0]        satp_asid = 16'd1;
  reg               lookup_valid = 1'b0;
  reg               lookup_nostall = 1'b0;
  reg [VADDR-1:2]   vaddr_w = {(VADDR-2){1'b0}};
  reg               resp_valid = 1'b0;
  reg [1:0]         resp_id = 2'd0;
  reg [3:0]         resp_mode = SV39;
  reg [15:0]        resp_asid = 16'd0;
  reg [PADDR-1:2]   resp_paddr_w = {(PADDR-2){1'b0}};
  reg [6:0]         resp_perm = 7'd0;
  reg               resp_fault = 1'b0;
  reg               resp_acc = 1'b0;
  reg               flush = 1'b0;

  wire              hit, page_fault, acc_fault, refill_req;
  wire [PADDR-1:2]  paddr_w;
  wire [1:0]        refill_id;
  wire [VADDR-1:2]  refill_vaddr_w;

  sukuna_l1_tlb #(.IS_ITLB(0)) dut (
    .clk_i (clk), .rst_ni (rst_n),
    .satp_mode_i (satp_mode), .satp_asid_i (satp_asid), .priv_mode_i (2'b01),
    .mstatus_sum_i (1'b0), .mstatus_mxr_i (1'b0),
    .lookup_valid_i (lookup_valid), .lookup_valid_nostall_i (lookup_nostall),
    .is_store_i (1'b0), .vaddr_w_i (vaddr_w),
    .hit_o (hit), .paddr_w_o (paddr_w), .is_uncached_o (), .cached_ok_o (), .fetch_ok_o (),
    .page_fault_o (page_fault), .acc_fault_o (acc_fault),
    .refill_req_o (refill_req), .refill_req_id_o (refill_id), .refill_vaddr_w_o (refill_vaddr_w),
    .refill_resp_valid_i (resp_valid), .refill_resp_id_i (resp_id),
    .refill_resp_satp_mode_i (resp_mode), .refill_resp_asid_i (resp_asid),
    .refill_paddr_w_i (resp_paddr_w), .refill_perm_i (resp_perm),
    .refill_fault_i (resp_fault), .refill_acc_fault_i (resp_acc),
    .flush_i (flush)
  );

  integer errors = 0;
  integer checks = 0;

  task check(input cond, input [639:0] what);
    begin
      checks = checks + 1;
      if (cond !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL: %0s (time %0t)", what, $time);
      end
    end
  endtask

  // Page tables: the PPN of (ASID, page); global pages are the same in all
  function [PADDR-13:0] ppn_of(input [15:0] asid, input [7:0] page);
    ppn_of = 28'h0080000 + {4'd0, asid[7:0], page, 8'h00};
  endfunction

  function [VADDR-1:2] va_of(input [7:0] page);
    va_of = {{(VADDR-22){1'b0}}, page, 12'h040 >> 2};
  endfunction

  // One cycle: inputs are set after the falling edge
  task tick;
    begin
      @(posedge clk);
      @(negedge clk);
    end
  endtask

  task set_asid(input [15:0] asid);
    begin
      satp_asid = asid;
      tick;
      tick;
    end
  endtask

  task reset_dut;
    begin
      rst_n = 1'b0;
      satp_mode = SV39;
      satp_asid = 16'd1;
      lookup_valid = 1'b0; lookup_nostall = 1'b0;
      resp_valid = 1'b0; flush = 1'b0;
      tick;
      tick;
      rst_n = 1'b1;
      tick;
    end
  endtask

  // Observe the lookup of a page without any side effect
  task probe(input [7:0] page);
    begin
      vaddr_w = va_of(page);
      lookup_nostall = 1'b1;
      #1;
    end
  endtask

  task expect_hit(input [7:0] page, input [15:0] asid, input [639:0] what);
    begin
      probe(page);
      check(hit && !page_fault, what);
      check(paddr_w == {ppn_of(asid, page), 10'h010}, what);
      lookup_nostall = 1'b0;
      #1;
    end
  endtask

  task expect_miss(input [7:0] page, input [639:0] what);
    begin
      probe(page);
      check(!hit && !page_fault && !acc_fault, what);
      lookup_nostall = 1'b0;
      #1;
    end
  endtask

  // A real access that misses: it starts the refill
  task miss(input [7:0] page);
    begin
      vaddr_w = va_of(page);
      lookup_valid = 1'b1; lookup_nostall = 1'b1;
      #1;
      check(!hit, "access that should miss");
      tick;
      lookup_valid = 1'b0; lookup_nostall = 1'b0;
      check(refill_req, "refill not started");
      check(refill_vaddr_w == va_of(page), "refill address");
    end
  endtask

  // Drive the response for the outstanding request during one cycle
  task set_resp(input [15:0] walk_asid, input [7:0] page, input [6:0] perm,
                input fault, input acc);
    begin
      resp_valid = 1'b1;
      resp_id = refill_id;
      resp_mode = SV39;
      resp_asid = walk_asid;
      resp_paddr_w = {ppn_of(perm[4] ? 16'd1 : walk_asid, page), 10'h000};
      resp_perm = perm;
      resp_fault = fault;
      resp_acc = acc;
    end
  endtask

  task respond(input [15:0] walk_asid, input [7:0] page, input [6:0] perm,
               input fault, input acc);
    begin
      set_resp(walk_asid, page, perm, fault, acc);
      tick;
      resp_valid = 1'b0;
    end
  endtask

  // Count of valid entries; after a response, whether the slot the response
  // went to holds the walk's ASID
  function integer nvalid(input unused);
    integer k;
    begin
      nvalid = 0;
      for (k = 0; k < `L1_TLB_ENTRIES; k = k + 1)
        nvalid = nvalid + dut.entry_valid_q[k];
    end
  endfunction

  integer nvalid_before;
  integer slot;

  task mark;
    begin
      nvalid_before = nvalid(1'b0);
      slot = dut.repl_ptr_q;
    end
  endtask

  task expect_written(input [15:0] walk_asid, input [639:0] what);
    begin
      check(nvalid(1'b0) == nvalid_before + 1, what);
      check(dut.entry_valid_q[slot] && (dut.entry_asid_q[slot] == walk_asid), what);
    end
  endtask

  task expect_not_written(input [639:0] what);
    begin
      check(nvalid(1'b0) == nvalid_before, what);
    end
  endtask

  // Fill one translation with no disturbance
  task fill(input [15:0] asid, input [7:0] page, input [6:0] perm);
    begin
      miss(page);
      mark;
      respond(asid, page, perm, 1'b0, 1'b0);
      expect_written(asid, "plain fill");
      tick;
    end
  endtask

  integer k;

  initial begin
    // (1) satp.ASID changes during the refill, then changes back
    reset_dut;
    miss(8'h11);
    set_asid(16'd2);
    mark;
    respond(16'd1, 8'h11, PERM, 1'b0, 1'b0);
    expect_written(16'd1, "(1) response under another ASID");
    check(!refill_req, "(1) refill still busy");
    expect_miss(8'h11, "(1) other ASID hits the entry");
    tick;
    expect_miss(8'h11, "(1) other ASID hits the entry later");
    set_asid(16'd1);
    expect_hit(8'h11, 16'd1, "(1) entry after the ASID returns");
    // the other ASID fills the same page; both translations stay right
    set_asid(16'd2);
    fill(16'd2, 8'h11, PERM);
    expect_hit(8'h11, 16'd2, "(1) second ASID");
    set_asid(16'd1);
    expect_hit(8'h11, 16'd1, "(1) first ASID again");
    // the ASID returns before the response
    miss(8'h12);
    set_asid(16'd2);
    set_asid(16'd1);
    respond(16'd1, 8'h12, PERM, 1'b0, 1'b0);
    expect_hit(8'h12, 16'd1, "(1) ASID back before the response");

    // (2) response and satp change in the same cycle
    reset_dut;
    miss(8'h21);
    mark;
    set_resp(16'd1, 8'h21, PERM, 1'b0, 1'b0);
    satp_asid = 16'd2;                       // new value seen by the response
    tick;
    resp_valid = 1'b0;
    expect_written(16'd1, "(2) satp changes with the response");
    expect_miss(8'h21, "(2) new ASID hits at once");
    set_asid(16'd1);
    expect_hit(8'h21, 16'd1, "(2) old ASID");
    miss(8'h22);
    set_resp(16'd1, 8'h22, PERM, 1'b0, 1'b0);
    tick;                                     // satp changes on the installing edge
    resp_valid = 1'b0;
    satp_asid = 16'd2;
    tick;
    expect_miss(8'h22, "(2) ASID changed after the install");
    set_asid(16'd1);
    expect_hit(8'h22, 16'd1, "(2) old ASID after the install");

    // (3) SFENCE.VMA during the refill: before, with and after the response
    reset_dut;
    fill(16'd1, 8'h30, PERM);
    miss(8'h31);
    flush = 1'b1;
    tick;
    flush = 1'b0;
    check(!refill_req, "(3) flush keeps the refill");
    check(nvalid(1'b0) == 0, "(3) flush keeps entries");
    resp_id = refill_id - 2'd1;              // the cancelled request
    resp_valid = 1'b1; resp_asid = 16'd1; resp_fault = 1'b0;
    resp_paddr_w = {ppn_of(16'd1, 8'h31), 10'h000}; resp_perm = PERM;
    tick;
    resp_valid = 1'b0;
    check(nvalid(1'b0) == 0, "(3) late response installed after flush");
    expect_miss(8'h31, "(3) late response hits");
    miss(8'h32);
    set_resp(16'd1, 8'h32, PERM, 1'b0, 1'b0);
    flush = 1'b1;
    tick;
    resp_valid = 1'b0; flush = 1'b0;
    check(nvalid(1'b0) == 0, "(3) response with flush installed");
    expect_miss(8'h32, "(3) response with flush hits");
    set_asid(16'd2);
    miss(8'h33);
    set_resp(16'd1, 8'h33, PERM, 1'b0, 1'b0);  // walk ASID differs as well
    flush = 1'b1;
    tick;
    resp_valid = 1'b0; flush = 1'b0;
    set_asid(16'd1);
    check(nvalid(1'b0) == 0, "(3) other-ASID response with flush installed");
    expect_miss(8'h33, "(3) other-ASID response with flush hits");
    fill(16'd1, 8'h34, PERM);
    flush = 1'b1;
    tick;
    flush = 1'b0;
    check(nvalid(1'b0) == 0, "(3) flush after install");
    expect_miss(8'h34, "(3) flush after install hits");

    // (4) MODE goes bare during the refill and back to Sv39
    reset_dut;
    miss(8'h41);
    satp_mode = BARE;
    tick;
    mark;
    respond(16'd1, 8'h41, PERM, 1'b0, 1'b0);
    expect_not_written("(4) response while bare");
    check(!refill_req, "(4) refill still busy");
    probe(8'h41);
    check(hit && !page_fault && (paddr_w == {va_of(8'h41)}), "(4) bare identity");
    lookup_nostall = 1'b0;
    satp_mode = SV39;
    tick;
    expect_miss(8'h41, "(4) miss after returning to Sv39");
    fill(16'd1, 8'h41, PERM);
    expect_hit(8'h41, 16'd1, "(4) refill after returning");
    miss(8'h42);
    satp_mode = BARE;
    tick;
    satp_mode = SV39;
    tick;
    respond(16'd1, 8'h42, PERM, 1'b0, 1'b0);
    expect_hit(8'h42, 16'd1, "(4) back to Sv39 before the response");

    // (5) a global entry is used by any ASID
    reset_dut;
    fill(16'd1, 8'h51, PERM_G);
    set_asid(16'd3);
    expect_hit(8'h51, 16'd1, "(5) global entry from another ASID");
    miss(8'h52);
    set_asid(16'd4);
    respond(16'd3, 8'h52, PERM_G, 1'b0, 1'b0);
    expect_hit(8'h52, 16'd1, "(5) global entry installed under another ASID");

    // (6) the cases of (1) to (4) with a faulting response
    for (k = 0; k < 2; k = k + 1) begin       // k = 1: PTW access fault
      reset_dut;
      miss(8'h61);
      set_asid(16'd2);
      mark;
      respond(16'd1, 8'h61, PERM, 1'b1, k[0]);
      expect_not_written("(6.1) fault entry written");
      expect_miss(8'h61, "(6.1) fault of another ASID delivered");
      set_asid(16'd1);
      expect_miss(8'h61, "(6.1) discarded fault delivered later");
      miss(8'h61);
      set_asid(16'd2);
      set_asid(16'd1);
      respond(16'd1, 8'h61, PERM, 1'b1, k[0]);
      probe(8'h61);
      check(hit && page_fault && (acc_fault == k[0]), "(6.1) fault not delivered");
      lookup_nostall = 1'b0;

      reset_dut;
      miss(8'h62);
      set_resp(16'd1, 8'h62, PERM, 1'b1, k[0]);
      satp_asid = 16'd2;
      tick;
      resp_valid = 1'b0;
      expect_miss(8'h62, "(6.2) fault delivered to the new ASID");
      miss(8'h63);
      set_resp(16'd2, 8'h63, PERM, 1'b1, k[0]);
      tick;
      resp_valid = 1'b0;
      satp_asid = 16'd1;
      tick;
      expect_miss(8'h63, "(6.2) held fault delivered to another ASID");

      reset_dut;
      miss(8'h64);
      flush = 1'b1;
      tick;
      flush = 1'b0;
      resp_id = refill_id - 2'd1;
      resp_valid = 1'b1; resp_asid = 16'd1; resp_mode = SV39; resp_fault = 1'b1; resp_acc = k[0];
      tick;
      resp_valid = 1'b0;
      expect_miss(8'h64, "(6.3) late fault after flush delivered");
      miss(8'h65);
      set_resp(16'd1, 8'h65, PERM, 1'b1, k[0]);
      flush = 1'b1;
      tick;
      resp_valid = 1'b0; flush = 1'b0;
      expect_miss(8'h65, "(6.3) fault with flush delivered");

      reset_dut;
      miss(8'h66);
      satp_mode = BARE;
      tick;
      respond(16'd1, 8'h66, PERM, 1'b1, k[0]);
      satp_mode = SV39;
      tick;
      expect_miss(8'h66, "(6.4) fault walked while bare delivered");
      miss(8'h66);
      satp_mode = BARE;
      tick;
      satp_mode = SV39;
      tick;
      respond(16'd1, 8'h66, PERM, 1'b1, k[0]);
      probe(8'h66);
      check(hit && page_fault && (acc_fault == k[0]), "(6.4) fault after returning not delivered");
      lookup_nostall = 1'b0;
    end

    if (errors != 0) $fatal(1, "tb_l1_tlb_refill: %0d of %0d checks failed", errors, checks);
    $display("PASS tb_l1_tlb_refill: %0d checks", checks);
    $finish;
  end

  initial begin
    #100000;
    $fatal(1, "tb_l1_tlb_refill: timeout");
  end

endmodule

`default_nettype wire
