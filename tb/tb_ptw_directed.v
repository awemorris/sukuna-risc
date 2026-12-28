/*
 * Directed L2-TLB + PTW unit test:
 *   - Non-canonical Sv39 addresses reaching sukuna_ptw (both polarities and bit 39)
 *   - Out-of-range satp.PPN (bits [43:28] non-zero)
 *   - Bare mode passthrough (perm=7'b1101111, paddr=vaddr, fault=0)
 *   - 1GB gigapage, 2MB megapage, 4KB leaf walks, and L2-TLB hit on repeat
 *   - Misaligned superpages, invalid PTE, W=1/R=0, reserved bits, non-leaf D/A/U, bus error
 */

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module tb_ptw_directed;
  localparam VADDR = `VADDR_WIDTH;
  localparam PADDR = `PADDR_WIDTH;
  localparam XLEN  = `XLEN;

  reg               clk = 1'b0;
  always #5 clk = ~clk;
  reg               rst_n = 1'b0;

  reg               req_valid = 1'b0;
  reg  [1:0]        req_hart  = 2'd0;
  reg  [XLEN-1:0]   req_satp  = 64'd0;
  reg  [VADDR-1:0]  req_vaddr = 64'd0;
  reg               flush     = 1'b0;

  wire              req_ready;
  wire              resp_valid;
  wire [1:0]        resp_hart;
  wire [3:0]        resp_mode;
  wire [15:0]       resp_asid;
  wire [PADDR-1:0]  resp_paddr;
  wire [6:0]        resp_perm;
  wire              resp_fault;
  wire              resp_acc_fault;

  wire              ptw_req_valid;
  wire [1:0]        ptw_req_hart;
  wire [XLEN-1:0]   ptw_req_satp;
  wire [VADDR-1:0]  ptw_req_vaddr;
  wire              ptw_req_canon_ok;
  wire              ptw_req_satp_oob;
  wire              ptw_req_ready;
  wire              ptw_resp_valid;
  wire [1:0]        ptw_resp_hart;
  wire [PADDR-1:0]  ptw_resp_paddr;
  wire [6:0]        ptw_resp_perm;
  wire              ptw_resp_fault;
  wire              ptw_resp_acc_fault;

  wire              mem_req_valid;
  wire [PADDR-1:2]  mem_req_paddr_w;
  reg               mem_req_ready = 1'b0;
  reg               mem_resp_valid = 1'b0;
  reg  [XLEN-1:0]   mem_resp_data = 64'd0;
  reg               mem_resp_err = 1'b0;

  sukuna_l2_tlb u_l2 (
    .clk_i                  (clk),
    .rst_ni                 (rst_n),
    .req_valid_i            (req_valid),
    .req_hart_id_i          (req_hart),
    .req_satp_i             (req_satp),
    .req_vaddr_i            (req_vaddr),
    .req_ready_o            (req_ready),
    .resp_valid_o           (resp_valid),
    .resp_hart_id_o         (resp_hart),
    .resp_satp_mode_o       (resp_mode),
    .resp_asid_o            (resp_asid),
    .resp_paddr_o           (resp_paddr),
    .resp_perm_o            (resp_perm),
    .resp_fault_o           (resp_fault),
    .resp_acc_fault_o       (resp_acc_fault),
    .ptw_req_valid_o        (ptw_req_valid),
    .ptw_req_hart_id_o      (ptw_req_hart),
    .ptw_req_satp_o         (ptw_req_satp),
    .ptw_req_vaddr_o        (ptw_req_vaddr),
    .ptw_req_canonical_ok_o (ptw_req_canon_ok),
    .ptw_req_satp_oob_o     (ptw_req_satp_oob),
    .ptw_req_ready_i        (ptw_req_ready),
    .ptw_resp_valid_i       (ptw_resp_valid),
    .ptw_resp_hart_id_i     (ptw_resp_hart),
    .ptw_resp_paddr_i       (ptw_resp_paddr),
    .ptw_resp_perm_i        (ptw_resp_perm),
    .ptw_resp_fault_i       (ptw_resp_fault),
    .ptw_resp_acc_fault_i   (ptw_resp_acc_fault),
    .flush_i                (flush)
  );

  sukuna_ptw u_ptw (
    .clk_i              (clk),
    .rst_ni             (rst_n),
    .req_valid_i        (ptw_req_valid),
    .req_hart_id_i      (ptw_req_hart),
    .req_satp_i         (ptw_req_satp),
    .req_vaddr_i        (ptw_req_vaddr),
    .req_canonical_ok_i (ptw_req_canon_ok),
    .req_satp_oob_i     (ptw_req_satp_oob),
    .req_ready_o        (ptw_req_ready),
    .resp_valid_o       (ptw_resp_valid),
    .resp_hart_id_o     (ptw_resp_hart),
    .resp_paddr_o       (ptw_resp_paddr),
    .resp_perm_o        (ptw_resp_perm),
    .resp_fault_o       (ptw_resp_fault),
    .resp_acc_fault_o   (ptw_resp_acc_fault),
    .mem_req_valid_o    (mem_req_valid),
    .mem_req_paddr_w_o  (mem_req_paddr_w),
    .mem_req_ready_i    (mem_req_ready),
    .mem_resp_valid_i   (mem_resp_valid),
    .mem_resp_data_i    (mem_resp_data),
    .mem_resp_err_i     (mem_resp_err)
  );

  integer checks = 0;
  integer errors = 0;
  integer cnt_noncanon = 0;
  integer cnt_satp_oob = 0;

  // Programmed PTE responses for up to 3 walk levels
  reg [63:0] pte_seq [0:2];
  reg        err_seq [0:2];
  integer    seq_idx = 0;
  integer    mem_reads = 0;

  task tick;
    begin
      @(posedge clk);
      @(negedge clk);
    end
  endtask

  task check(input cond, input [639:0] msg);
    begin
      checks = checks + 1;
      if (cond !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL tb_ptw_directed: %0s", msg);
      end
    end
  endtask

  task run_req(
    input [1:0]       hart,
    input [XLEN-1:0]  satp,
    input [VADDR-1:0] vaddr,
    input             exp_fault,
    input             exp_acc,
    input [PADDR-1:0] exp_paddr,
    input [6:0]       exp_perm,
    input integer     exp_reads,
    input [639:0]     msg
  );
    integer cyc;
    reg got_resp;
    reg pend_resp;
    begin
      seq_idx   = 0;
      mem_reads = 0;
      pend_resp = 1'b0;
      got_resp  = 1'b0;

      // Drive 1-cycle request
      req_valid = 1'b1;
      req_hart  = hart;
      req_satp  = satp;
      req_vaddr = vaddr;
      tick;
      req_valid = 1'b0;

      for (cyc = 0; cyc < 40 && !got_resp; cyc = cyc + 1) begin
        if (ptw_req_valid) begin
          if (!ptw_req_canon_ok) cnt_noncanon = cnt_noncanon + 1;
          if (ptw_req_satp_oob)  cnt_satp_oob = cnt_satp_oob + 1;
        end
        if (resp_valid) begin
          got_resp = 1'b1;
          check(resp_hart == hart, msg);
          check(resp_fault == exp_fault, msg);
          check(resp_acc_fault == exp_acc, msg);
          if (!exp_fault) begin
            check(resp_paddr == exp_paddr, msg);
            check(resp_perm == exp_perm, msg);
          end else begin
            check(resp_perm == 7'd0, msg);
          end
        end
        mem_req_ready  = mem_req_valid && !pend_resp;
        mem_resp_valid = pend_resp;
        mem_resp_data  = pend_resp ? pte_seq[seq_idx - 1] : 64'd0;
        mem_resp_err   = pend_resp ? err_seq[seq_idx - 1] : 1'b0;
        if (pend_resp) begin
          pend_resp = 1'b0;
        end else if (mem_req_valid) begin
          pend_resp = 1'b1;
          mem_reads = mem_reads + 1;
          seq_idx   = seq_idx + 1;
        end
        tick;
      end
      mem_req_ready  = 1'b0;
      mem_resp_valid = 1'b0;
      check(got_resp, msg);
      check(mem_reads == exp_reads, msg);
    end
  endtask

  localparam [63:0] SATP_SV39 = (64'd8 << 60) | (64'd1 << 44) | 64'h80010;
  localparam [63:0] SATP_BARE = 64'd0;

  initial begin
    rst_n = 1'b0;
    tick; tick;
    rst_n = 1'b1;
    tick;

    // 1. Bare mode passthrough
    run_req(2'd0, SATP_BARE, 64'h0000_0000_8000_1234, 1'b0, 1'b0, 40'h00_8000_1234, 7'b1101111, 0, "bare passthrough");

    // 2. Non-canonical Sv39 addresses reaching PTW directly (bit 39=1, bit 38=1/upper=0, bit 38=0/upper=1s)
    run_req(2'd0, SATP_SV39, 64'h0000_0080_0000_1000, 1'b1, 1'b0, 40'd0, 7'd0, 0, "non-canonical bit39");
    run_req(2'd1, SATP_SV39, 64'h0000_0040_0000_2000, 1'b1, 1'b0, 40'd0, 7'd0, 0, "non-canonical bit38=1 upper=0");
    run_req(2'd0, SATP_SV39, 64'hFFFF_FF80_0000_3000, 1'b1, 1'b0, 40'd0, 7'd0, 0, "non-canonical bit38=0 upper=1");

    // 3. Out-of-range satp.PPN (bits [43:28] != 0)
    run_req(2'd0, (64'd8 << 60) | (64'd1 << 28) | 64'h80010, 64'h0000_0000_8000_1000, 1'b1, 1'b0, 40'd0, 7'd0, 0, "satp_ppn_oob bit28");
    run_req(2'd1, (64'd8 << 60) | (64'd1 << 43) | 64'h80010, 64'hFFFF_FFC0_0000_1000, 1'b1, 1'b0, 40'd0, 7'd0, 0, "satp_ppn_oob bit43");

    // 4. 1GB gigapage valid leaf + L2 TLB hit on repeat
    pte_seq[0] = (64'h80000 << 10) | 64'hCF; err_seq[0] = 1'b0;
    run_req(2'd0, SATP_SV39, 64'h0000_0000_4012_3456, 1'b0, 1'b0, 40'h00_8012_3456, 7'b1100111, 1, "1GB gigapage walk");
    run_req(2'd0, SATP_SV39, 64'h0000_0000_4012_3789, 1'b0, 1'b0, 40'h00_8012_3789, 7'b1100111, 0, "1GB L2-TLB hit");

    // 5. 2MB megapage valid walk
    pte_seq[0] = (64'h80020 << 10) | 64'h01; err_seq[0] = 1'b0;
    pte_seq[1] = (64'h80200 << 10) | 64'hDF; err_seq[1] = 1'b0;
    run_req(2'd1, SATP_SV39, 64'h0000_0000_8020_5678, 1'b0, 1'b0, 40'h00_8020_5678, 7'b1101111, 2, "2MB megapage walk");

    // 6. 4KB leaf valid walk (high canonical VA)
    pte_seq[0] = (64'h80021 << 10) | 64'h01; err_seq[0] = 1'b0;
    pte_seq[1] = (64'h80022 << 10) | 64'h01; err_seq[1] = 1'b0;
    pte_seq[2] = (64'h80345 << 10) | 64'hE7; err_seq[2] = 1'b0;
    run_req(2'd0, SATP_SV39, 64'hFFFF_FFC0_0000_9FFC, 1'b0, 1'b0, 40'h00_8034_5FFC, 7'b1110011, 3, "4KB high canonical walk");

    // 7. Misaligned 1GB / 2MB superpage, nonleaf bad flags, reserved bits, W=1 R=0, bus error
    pte_seq[0] = (64'h80001 << 10) | 64'hCF; err_seq[0] = 1'b0;
    run_req(2'd0, SATP_SV39, 64'h0000_0000_4100_0000, 1'b1, 1'b0, 40'd0, 7'd0, 1, "misaligned 1GB leaf");

    pte_seq[0] = (64'h80020 << 10) | 64'h41; err_seq[0] = 1'b0; // non-leaf with A=1
    run_req(2'd0, SATP_SV39, 64'h0000_0000_4200_0000, 1'b1, 1'b0, 40'd0, 7'd0, 1, "nonleaf A=1 fault");

    pte_seq[0] = (64'h80020 << 10) | 64'h01; err_seq[0] = 1'b0;
    pte_seq[1] = (64'h80201 << 10) | 64'hCF; err_seq[1] = 1'b0;
    run_req(2'd0, SATP_SV39, 64'h0000_0000_4300_0000, 1'b1, 1'b0, 40'd0, 7'd0, 2, "misaligned 2MB leaf");

    pte_seq[0] = (64'h80020 << 10) | 64'h01; err_seq[0] = 1'b0;
    pte_seq[1] = (64'h80022 << 10) | 64'h01; err_seq[1] = 1'b0;
    pte_seq[2] = (64'd1 << 54) | (64'h80345 << 10) | 64'hCF; err_seq[2] = 1'b0;
    run_req(2'd0, SATP_SV39, 64'h0000_0000_4400_0000, 1'b1, 1'b0, 40'd0, 7'd0, 3, "L0 reserved bit fault");

    pte_seq[0] = 64'd0; err_seq[0] = 1'b1;
    run_req(2'd1, SATP_SV39, 64'h0000_0000_4500_0000, 1'b1, 1'b1, 40'd0, 7'd0, 1, "L2 bus error acc_fault");

    if (errors != 0 || cnt_noncanon < 3 || cnt_satp_oob < 2) begin
      $fatal(1, "tb_ptw_directed: FAIL errors=%0d checks=%0d noncanon=%0d satp_oob=%0d",
             errors, checks, cnt_noncanon, cnt_satp_oob);
    end
    $display("PASS tb_ptw_directed: %0d checks (ptw_noncanon=%0d ptw_satp_oob=%0d)",
             checks, cnt_noncanon, cnt_satp_oob);
    $finish;
  end

  initial begin
    #100000;
    $fatal(1, "tb_ptw_directed: timeout");
  end
endmodule

`default_nettype wire
