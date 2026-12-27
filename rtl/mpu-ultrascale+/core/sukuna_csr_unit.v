// ============================================================================
// Per-Hart Control and Status Register (CSR) Unit (Verilog 2005)
// Complies with design-rule.md
// Implements RISC-V Privileged Architecture (Machine & Supervisor Modes):
//   - CSRs: mstatus, misa, medeleg, mideleg, mie, mtvec, mscratch, mepc,
//           mcause, mtval, mip, mhartid
//   - S-mode CSRs: sstatus, sie, sip, stvec, sscratch, sepc, scause, stval, satp
//   - Trap entry (M-mode / S-mode delegated) and return (MRET / SRET)
//   - WFI (Wait For Interrupt) low-power sleep / wakeup
//   - Privilege check (U / S / M) and Illegal Instruction generation
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_csr_unit #(
  parameter HART_ID = 0,
  parameter XLEN    = `XLEN
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // --------------------------------------------------------------------------
  // Pipeline CSR Read / Pre-Check Interface (Lane 0 EX stage)
  // --------------------------------------------------------------------------
  input  wire                   csr_req_valid_i,
  input  wire [11:0]            csr_raddr_i,
  input  wire                   csr_rwen_i,       // 1 if instruction intends to write
  output reg  [XLEN-1:0]        csr_rdata_o,
  output wire                   csr_illegal_o,

  // --------------------------------------------------------------------------
  // Pipeline CSR Commit Interface (Lane 0 WB stage)
  // --------------------------------------------------------------------------
  input  wire                   csr_commit_wen_i,
  input  wire                   csr_commit_flushes_i, // Pre-decoded flush on mstatus/sstatus/mie/sie/mip/sip/mideleg/satp
  input  wire [11:0]            csr_commit_addr_i,
  input  wire [XLEN-1:0]        csr_commit_wdata_i,

  // Global mtime & retired instruction / FP dirty & fflags notifications
  input  wire [63:0]            mtime_i,
  input  wire [1:0]             retired_cnt_i,     // lane 0 and lane 1 commits
  input  wire [1:0]             fp_retire_i,       // FP operations retired from the queue
  input  wire                   fpr_load_wen_i,
  input  wire                   fp_commit_flags_i, // a GPR-writing FP commit with flags
  input  wire                   fp_fflags_wen_i,
  input  wire [4:0]             fp_fflags_i,

  // --------------------------------------------------------------------------
  // Interrupt Signals from CLINT / PLIC
  // --------------------------------------------------------------------------
  input  wire                   meip_i,          // Machine External Interrupt
  input  wire                   seip_i,          // Supervisor External Interrupt
  input  wire                   mtip_i,          // Machine Timer Interrupt
  input  wire                   msip_i,          // Machine Software Interrupt

  // --------------------------------------------------------------------------
  // Trap / Exception / Privileged Instruction Interface from Pipeline
  // --------------------------------------------------------------------------
  input  wire                   exception_valid_i,
  input  wire                   exception_is_irq_i,
  input  wire                   exception_irq_deleg_i,
  input  wire [3:0]             exception_irq_cause_i,
  input  wire [3:0]             exception_exc_code_i,
  input  wire [5:0]             exception_cause_i,
  input  wire [XLEN-1:0]        exception_pc_i,
  input  wire [XLEN-1:0]        flush_next_pc_i,
  input  wire [XLEN-1:0]        exception_tval_i,

  input  wire                   mret_valid_i,
  input  wire                   sret_valid_i,
  input  wire                   wfi_valid_i,
  input  wire                   sfence_valid_i,
  input  wire                   fence_i_valid_i,

  // --------------------------------------------------------------------------
  // Control outputs to Frontend / MMU / Pipeline
  // --------------------------------------------------------------------------
  output wire                   trap_flush_o,
  output wire [XLEN-1:0]        trap_target_pc_o,
  output reg  [XLEN-1:0]        satp_o,          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) output reg [19:0] satp_itlb_ma_o,
  (* dont_touch = "true" *) output reg [19:0] satp_dtlb_ma_o,
  output reg  [1:0]             priv_mode_o,     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */ // 11: M, 01: S, 00: U
  output wire                   mstatus_mprv_o,
  output wire [1:0]             mstatus_mpp_o,
  output wire                   mstatus_sum_o,
  output wire                   mstatus_mxr_o,
  output wire [1:0]             mstatus_fs_o,
  output wire                   mstatus_tvm_o,
  output wire                   mstatus_tsr_o,
  output wire                   mip_seip_sw_o,
  output wire [2:0]             fcsr_frm_o,
  output wire [1:0]             menvcfg_cbie_o,
  output wire                   menvcfg_cbcfe_o,
  output wire [1:0]             senvcfg_cbie_o,
  output wire                   senvcfg_cbcfe_o,
  // Legality of CBO and FP instructions under the current privilege and CSRs,
  // held in flip-flops that change in the same cycle as their sources
  (* dont_touch = "true" *) output reg                    cbo_inval_ill_o,  // cbo.inval is illegal
  (* dont_touch = "true" *) output reg                    cbo_cf_ill_o,     // cbo.clean / cbo.flush are illegal
  (* dont_touch = "true" *) output reg                    fp_off_o,         // mstatus.FS is Off
  (* dont_touch = "true" *) output reg                    frm_bad_o,        // frm holds a reserved rounding mode
  output wire                   sfence_flush_o,
  output reg                    wfi_sleep_o,     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Asynchronous interrupt notification to Hazard Unit
  output wire                   interrupt_pending_o,
  output wire [5:0]             interrupt_cause_o,
  output wire                   interrupt_deleg_o
);

  // --------------------------------------------------------------------------
  // CSR Register Storage
  // --------------------------------------------------------------------------
  // Machine-mode registers
  reg [XLEN-1:0] mstatus_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [15:0]     medeleg_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [15:0]     mideleg_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [11:0]     mie_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] mtvec_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] mscratch_q;/* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] mepc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] mcause_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] mtval_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0]     mcounteren_q;
  reg [63:0]     mcycle_q;
  reg [63:0]     minstret_q;

  // Supervisor-mode registers
  reg [XLEN-1:0] stvec_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] sscratch_q;/* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] sepc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] scause_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0] stval_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0]     scounteren_q;

  // Software-writable Supervisor interrupt pending bits (SSIP, STIP, SEIP_SW)
  reg ssip_q;               /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg stip_q;
  reg seip_sw_q;

  // Floating-point CSR storage (fcsr, frm, fflags)
  reg [7:0] fcsr_q;         /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Zicbom Environment Configuration CSRs (menvcfg 0x30A, senvcfg 0x10A): {CBCFE[6], CBIE[5:4]}
  reg [2:0] menvcfg_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0] senvcfg_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // 1-cycle pipelined retired instruction count (decouples WB/AGU -> 64b minstret CARRY8 chain @ 400 MHz)
  reg [2:0] retired_cnt_q;

  // Status exports to MMU / EX
  assign mstatus_mprv_o  = mstatus_q[17];
  assign mstatus_mpp_o   = mstatus_q[12:11];
  assign mstatus_sum_o   = mstatus_q[18];
  assign mstatus_mxr_o   = mstatus_q[19];
  assign mstatus_fs_o    = mstatus_q[14:13];
  assign mstatus_tvm_o   = mstatus_q[20];
  assign mstatus_tsr_o   = mstatus_q[22];
  assign mip_seip_sw_o   = seip_sw_q;
  assign fcsr_frm_o      = fcsr_q[7:5];
  assign menvcfg_cbcfe_o = menvcfg_q[2];
  assign menvcfg_cbie_o  = menvcfg_q[1:0];
  assign senvcfg_cbcfe_o = senvcfg_q[2];
  assign senvcfg_cbie_o  = senvcfg_q[1:0];

  // --------------------------------------------------------------------------
  // MIP & MIE Bitmap Definitions (with SD reflection on mstatus/sstatus bit 63)
  // --------------------------------------------------------------------------
  wire mstatus_sd = (mstatus_q[14:13] == 2'b11);
  wire [XLEN-1:0] mstatus_view = {mstatus_sd, mstatus_q[62:0]};

  wire [XLEN-1:0] mip_wire = {
    {(XLEN-12){1'b0}},
    meip_i,                // 11: MEIP
    1'b0,                  // 10: Reserved
    (seip_i || seip_sw_q), //  9: SEIP (external OR software-injected)
    1'b0,                  //  8: Reserved
    mtip_i,                //  7: MTIP
    1'b0,                  //  6: Reserved
    stip_q,                //  5: STIP (M-mode writable for S-mode timer injection)
    1'b0,                  //  4: Reserved
    msip_i,                //  3: MSIP
    1'b0,                  //  2: Reserved
    ssip_q,                //  1: SSIP
    1'b0                   //  0: Reserved
  };

  wire [XLEN-1:0] mie_wire = {{(XLEN-12){1'b0}}, mie_q};

  // S-mode view of status, ie, ip (S-mode mask of mstatus including SD bit 63)
  wire [XLEN-1:0] sstatus_wire = mstatus_view & 64'h80000003_000DE162;

  wire [XLEN-1:0] sie_wire = mie_wire & {{(XLEN-16){1'b0}}, mideleg_q};
  wire [XLEN-1:0] sip_wire = mip_wire & {{(XLEN-16){1'b0}}, mideleg_q};

  // --------------------------------------------------------------------------
  // Privilege Level & Legality Checking (incl. FS=0, TVM, mcounteren/scounteren)
  // --------------------------------------------------------------------------
  wire [1:0] csr_min_priv  = csr_raddr_i[9:8];
  wire       csr_read_only = (csr_raddr_i[11:10] == 2'b11);

  wire priv_insufficient = (priv_mode_o < csr_min_priv);
  wire write_to_ro       = csr_rwen_i && csr_read_only;

  wire is_fp_csr    = (csr_raddr_i == 12'h001) || (csr_raddr_i == 12'h002) || (csr_raddr_i == 12'h003);
  wire fp_csr_off   = is_fp_csr && (mstatus_q[14:13] == 2'b00);
  wire tvm_satp_ill = (csr_raddr_i == 12'h180) && (priv_mode_o == 2'b01) && mstatus_q[20];

  wire is_ucnt_csr  = (csr_raddr_i == 12'hC00) || (csr_raddr_i == 12'hC01) || (csr_raddr_i == 12'hC02);
  wire mcnt_en_bit  = (csr_raddr_i[1:0] == 2'd0) ? mcounteren_q[0] :
                      (csr_raddr_i[1:0] == 2'd1) ? mcounteren_q[1] : mcounteren_q[2];
  wire scnt_en_bit  = (csr_raddr_i[1:0] == 2'd0) ? scounteren_q[0] :
                      (csr_raddr_i[1:0] == 2'd1) ? scounteren_q[1] : scounteren_q[2];
  wire ucnt_ill     = is_ucnt_csr && (
                      ((priv_mode_o == 2'b01) && !mcnt_en_bit) ||
                      ((priv_mode_o == 2'b00) && (!mcnt_en_bit || !scnt_en_bit)));

  reg csr_exists;
  always @(*) begin
    case (csr_raddr_i)
      12'h001, 12'h002, 12'h003,
      12'h300, 12'h301, 12'h302, 12'h303, 12'h304, 12'h305, 12'h306, 12'h30A, 12'h320,
      12'h340, 12'h341, 12'h342, 12'h343, 12'h344,
      12'hB00, 12'hB02,
      12'hC00, 12'hC01, 12'hC02,
      12'hF11, 12'hF12, 12'hF13, 12'hF14,
      12'h100, 12'h104, 12'h105, 12'h106, 12'h10A, 12'h140, 12'h141, 12'h142,
      12'h143, 12'h144, 12'h180: csr_exists = 1'b1;
      default:                    csr_exists = 1'b0;
    endcase
  end

  assign csr_illegal_o = csr_req_valid_i && (!csr_exists || priv_insufficient || write_to_ro ||
                                             fp_csr_off || tvm_satp_ill || ucnt_ill);

  // --------------------------------------------------------------------------
  // Balanced 2-Level Hierarchical CSR Read Mux (4 parallel banks by raddr[11:8])
  // Cuts flat 37-way 12-bit case chain from 10 LUT levels to 4 LUT levels!
  // --------------------------------------------------------------------------
  reg [XLEN-1:0] csr_rd_bank0; // 12'h0xx (FP CSRs)
  reg [XLEN-1:0] csr_rd_bank1; // 12'h1xx (S-mode CSRs)
  reg [XLEN-1:0] csr_rd_bank3; // 12'h3xx (M-mode CSRs)
  reg [XLEN-1:0] csr_rd_bankc; // 12'hBxx / 12'hCxx / 12'hFxx (Counters & IDs)

  always @(*) begin
    case (csr_raddr_i[7:0])
      8'h01:   csr_rd_bank0 = {{(XLEN-5){1'b0}}, fcsr_q[4:0]};
      8'h02:   csr_rd_bank0 = {{(XLEN-3){1'b0}}, fcsr_q[7:5]};
      8'h03:   csr_rd_bank0 = {{(XLEN-8){1'b0}}, fcsr_q[7:0]};
      default: csr_rd_bank0 = 64'd0;
    endcase

    case (csr_raddr_i[7:0])
      8'h00:   csr_rd_bank1 = sstatus_wire;
      8'h04:   csr_rd_bank1 = sie_wire;
      8'h05:   csr_rd_bank1 = stvec_q;
      8'h06:   csr_rd_bank1 = {32'd0, scounteren_q};
      8'h0A:   csr_rd_bank1 = {{(XLEN-7){1'b0}}, senvcfg_q, 4'b0000};
      8'h40:   csr_rd_bank1 = sscratch_q;
      8'h41:   csr_rd_bank1 = sepc_q;
      8'h42:   csr_rd_bank1 = scause_q;
      8'h43:   csr_rd_bank1 = stval_q;
      8'h44:   csr_rd_bank1 = sip_wire;
      8'h80:   csr_rd_bank1 = satp_o;
      default: csr_rd_bank1 = 64'd0;
    endcase

    case (csr_raddr_i[7:0])
      8'h00:   csr_rd_bank3 = mstatus_view;
      8'h01:   csr_rd_bank3 = 64'h80000000_00141129; // RV64IMAFDSU
      8'h02:   csr_rd_bank3 = {{(XLEN-16){1'b0}}, medeleg_q};
      8'h03:   csr_rd_bank3 = {{(XLEN-16){1'b0}}, mideleg_q};
      8'h04:   csr_rd_bank3 = mie_wire;
      8'h05:   csr_rd_bank3 = mtvec_q;
      8'h06:   csr_rd_bank3 = {32'd0, mcounteren_q};
      8'h0A:   csr_rd_bank3 = {{(XLEN-7){1'b0}}, menvcfg_q, 4'b0000};
      8'h40:   csr_rd_bank3 = mscratch_q;
      8'h41:   csr_rd_bank3 = mepc_q;
      8'h42:   csr_rd_bank3 = mcause_q;
      8'h43:   csr_rd_bank3 = mtval_q;
      8'h44:   csr_rd_bank3 = mip_wire;
      default: csr_rd_bank3 = 64'd0;
    endcase

    case (csr_raddr_i)
      12'hB00,
      12'hC00: csr_rd_bankc = mcycle_q;
      12'hC01: csr_rd_bankc = mtime_i;
      12'hB02,
      12'hC02: csr_rd_bankc = minstret_q;
      12'hF14: csr_rd_bankc = {{(XLEN-2){1'b0}}, HART_ID[1:0]}; // mhartid
      default: csr_rd_bankc = 64'd0;
    endcase

    case (csr_raddr_i[11:8])
      4'h0:    csr_rdata_o = csr_rd_bank0;
      4'h1:    csr_rdata_o = csr_rd_bank1;
      4'h3:    csr_rdata_o = csr_rd_bank3;
      4'hB,
      4'hC,
      4'hF:    csr_rdata_o = csr_rd_bankc;
      default: csr_rdata_o = 64'd0;
    endcase
  end

  // --------------------------------------------------------------------------
  // Delegation & Trap Destination Determination
  // --------------------------------------------------------------------------
  reg       interrupt_pending_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0] interrupt_cause_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       irq_deleg_q;         /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire is_interrupt_trap = exception_cause_i[5]; // Bit 5 denotes interrupt

  // Decouple 16:1 medeleg_q MUX from irq_taken (exception_exc_code_i & exception_irq_deleg_i are FF-driven!)
  wire exc_deleg = medeleg_q[exception_exc_code_i];
  (* max_fanout = 16 *) wire trap_to_s = (priv_mode_o < 2'b11) &&
                                         (exception_is_irq_i ? exception_irq_deleg_i : exc_deleg);
  (* max_fanout = 16 *) wire trap_m_en = exception_valid_i && !trap_to_s;
  (* max_fanout = 16 *) wire trap_s_en = exception_valid_i &&  trap_to_s;

  assign trap_flush_o   = exception_valid_i || mret_valid_i || sret_valid_i ||
                          sfence_valid_i    || fence_i_valid_i || (csr_commit_wen_i && csr_commit_flushes_i);
  assign sfence_flush_o = sfence_valid_i;

  // Full-width vectored trap PC addition (m-6): compute vectored sum purely from FFs via am_add so
  // exception_is_irq_i NEVER enters the 64-bit CARRY8 chain (0 CARRY8 levels after WB @ 400 MHz)!
  wire [XLEN-1:0] s_tvec_base = {stvec_q[XLEN-1:2], 2'b00};
  wire [XLEN-1:0] m_tvec_base = {mtvec_q[XLEN-1:2], 2'b00};
  wire [XLEN-1:0] irq_vec_off = {{(XLEN-6){1'b0}}, exception_irq_cause_i, 2'b00};
  wire [XLEN-1:0] s_tvec_vec;
  wire [XLEN-1:0] m_tvec_vec;
  am_add #(.W(XLEN), .USE_DSP(0)) u_stvec_add (.a(s_tvec_base), .b(irq_vec_off), .ci(1'b0), .s(s_tvec_vec), .co());
  am_add #(.W(XLEN), .USE_DSP(0)) u_mtvec_add (.a(m_tvec_base), .b(irq_vec_off), .ci(1'b0), .s(m_tvec_vec), .co());

  wire [XLEN-1:0] s_trap_pc = (stvec_q[1:0] == 2'b01 && exception_is_irq_i) ? s_tvec_vec : s_tvec_base;
  wire [XLEN-1:0] m_trap_pc = (mtvec_q[1:0] == 2'b01 && exception_is_irq_i) ? m_tvec_vec : m_tvec_base;

  // Non-exception flushes (sfence.vma / fence.i / flushing CSR) always originate on Lane 0
  // and redirect to pre-registered flush_next_pc_i (int_pc_q + 4), removing the 64-bit CARRY8
  // adder from the WB irq_taken / ma_busy -> redirect_pc_q critical path.
  assign trap_target_pc_o = exception_valid_i ? (trap_to_s ? s_trap_pc : m_trap_pc) :
                            mret_valid_i      ? mepc_q :
                            sret_valid_i      ? sepc_q :
                            flush_next_pc_i;

  // --------------------------------------------------------------------------
  // Interrupt Evaluation & Prioritization
  // --------------------------------------------------------------------------
  wire m_int_enable = (priv_mode_o < 2'b11) || (priv_mode_o == 2'b11 && mstatus_q[3]); // mstatus.MIE
  wire s_int_enable = (priv_mode_o < 2'b01) || (priv_mode_o == 2'b01 && mstatus_q[1]); // mstatus.SIE

  wire [XLEN-1:0] m_pending_masked = mip_wire & mie_wire & ~{{(XLEN-16){1'b0}}, mideleg_q};
  wire [XLEN-1:0] s_pending_masked = mip_wire & mie_wire & {{(XLEN-16){1'b0}}, mideleg_q};

  wire has_m_interrupt = m_int_enable && (|m_pending_masked);
  wire has_s_interrupt = s_int_enable && (|s_pending_masked);

  wire       interrupt_pending_d = (has_m_interrupt || has_s_interrupt) && !wfi_sleep_o;
  // Privileged §3.1.9 priority: MEI > MSI > MTI > SEI > SSI > STI (including non-delegated S IRQs to M!)
  wire [5:0] interrupt_cause_d   = has_m_interrupt ?
    (m_pending_masked[11] ? {1'b1, 5'd11} : // MEIP
     m_pending_masked[3]  ? {1'b1, 5'd3}  : // MSIP
     m_pending_masked[7]  ? {1'b1, 5'd7}  : // MTIP
     m_pending_masked[9]  ? {1'b1, 5'd9}  : // SEIP (non-delegated -> M)
     m_pending_masked[1]  ? {1'b1, 5'd1}  : // SSIP (non-delegated -> M)
     m_pending_masked[5]  ? {1'b1, 5'd5}  : // STIP (non-delegated -> M)
     {1'b1, 5'd0}) :
    (s_pending_masked[9]  ? {1'b1, 5'd9}  : // SEIP
     s_pending_masked[1]  ? {1'b1, 5'd1}  : // SSIP
     s_pending_masked[5]  ? {1'b1, 5'd5}  : // STIP
     {1'b1, 5'd0});

  assign interrupt_pending_o = interrupt_pending_q;
  assign interrupt_cause_o   = interrupt_cause_q;
  assign interrupt_deleg_o   = irq_deleg_q;

  // --------------------------------------------------------------------------
  // CBO / FP legality from the next values of their sources. These mirror the
  // update rules of priv_mode_o, menvcfg_q, senvcfg_q, mstatus.FS and frm
  // below. The FS Dirty update cannot change whether FS is Off
  // --------------------------------------------------------------------------
  wire       csr_wr_go  = !exception_valid_i && csr_commit_wen_i;
  wire       mret_go    = mret_valid_i && (priv_mode_o == 2'b11);
  wire       sret_go    = sret_valid_i && (priv_mode_o >= 2'b01);
  wire [1:0] priv_next  = exception_valid_i ? (trap_to_s ? 2'b01 : 2'b11) :
                          mret_go           ? mstatus_q[12:11] :
                          sret_go           ? {1'b0, mstatus_q[8]} :
                                              priv_mode_o;
  wire [2:0] envcfg_wval  = {csr_commit_wdata_i[6],
                             (csr_commit_wdata_i[5:4] == 2'b10) ? 2'b00 : csr_commit_wdata_i[5:4]};
  wire [2:0] menvcfg_next = (csr_wr_go && (csr_commit_addr_i == 12'h30A)) ? envcfg_wval : menvcfg_q;
  wire [2:0] senvcfg_next = (csr_wr_go && (csr_commit_addr_i == 12'h10A)) ? envcfg_wval : senvcfg_q;
  wire       fs_write     = csr_wr_go && !mret_go && !sret_go &&
                            ((csr_commit_addr_i == 12'h300) || (csr_commit_addr_i == 12'h100));
  wire       fp_off_next  = fs_write ? (csr_commit_wdata_i[14:13] == 2'b00) : (mstatus_q[14:13] == 2'b00);
  wire [2:0] frm_next     = (csr_wr_go && (csr_commit_addr_i == 12'h002)) ? csr_commit_wdata_i[2:0] :
                            (csr_wr_go && (csr_commit_addr_i == 12'h003)) ? csr_commit_wdata_i[7:5] :
                                                                            fcsr_q[7:5];
  wire cbo_inval_ill_next = (priv_next == 2'b11) ? 1'b0 :
                            (priv_next == 2'b01) ? (menvcfg_next[1:0] == 2'b00) :
                            ((menvcfg_next[1:0] == 2'b00) || (senvcfg_next[1:0] == 2'b00));
  wire cbo_cf_ill_next    = (priv_next == 2'b11) ? 1'b0 :
                            (priv_next == 2'b01) ? !menvcfg_next[2] :
                            (!menvcfg_next[2] || !senvcfg_next[2]);

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cbo_inval_ill_o <= 1'b0;
      cbo_cf_ill_o    <= 1'b0;
      fp_off_o        <= 1'b1;
      frm_bad_o       <= 1'b0;
    end else begin
      cbo_inval_ill_o <= cbo_inval_ill_next;
      cbo_cf_ill_o    <= cbo_cf_ill_next;
      fp_off_o        <= fp_off_next;
      frm_bad_o       <= (frm_next >= 3'd5);
    end
  end

`ifndef SYNTHESIS
  // A CSR instruction that writes the flags waits for every FPU result first
  always @(posedge clk_i) begin
    if (rst_ni && fp_fflags_wen_i && !exception_valid_i && csr_commit_wen_i &&
        (csr_commit_addr_i == 12'h001 || csr_commit_addr_i == 12'h003)) begin
      $fatal(1, "csr_unit: flags written by a CSR instruction and the FPU in the same cycle");
    end
  end

  // The flip-flops above must equal the same functions of the current values
  wire chk_inval_ill = (priv_mode_o == 2'b11) ? 1'b0 :
                       (priv_mode_o == 2'b01) ? (menvcfg_q[1:0] == 2'b00) :
                       ((menvcfg_q[1:0] == 2'b00) || (senvcfg_q[1:0] == 2'b00));
  wire chk_cf_ill    = (priv_mode_o == 2'b11) ? 1'b0 :
                       (priv_mode_o == 2'b01) ? !menvcfg_q[2] :
                       (!menvcfg_q[2] || !senvcfg_q[2]);
  always @(posedge clk_i) begin
    if (rst_ni && ((cbo_inval_ill_o !== chk_inval_ill) || (cbo_cf_ill_o !== chk_cf_ill) ||
                   (fp_off_o !== (mstatus_q[14:13] == 2'b00)) || (frm_bad_o !== (fcsr_q[7:5] >= 3'd5)))) begin
      $display("ERROR [csr_unit]: legality bits %b%b%b%b priv=%b menvcfg=%b senvcfg=%b fs=%b frm=%b",
               cbo_inval_ill_o, cbo_cf_ill_o, fp_off_o, frm_bad_o,
               priv_mode_o, menvcfg_q, senvcfg_q, mstatus_q[14:13], fcsr_q[7:5]);
      $fatal(1, "csr_unit CBO/FP legality bits out of date");
    end
  end
`endif

  // --------------------------------------------------------------------------
  // State Machine & Register Updates
  // --------------------------------------------------------------------------
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      priv_mode_o      <= 2'b11; // Reset to Machine-mode
      mstatus_q        <= 64'h0000000a_00001800; // UXL=64, SXL=64, MPP=M
      medeleg_q        <= 16'd0;
      mideleg_q        <= 16'd0;
      mie_q            <= 12'd0;
      mtvec_q          <= 64'h00000000_80000004; // Standard boot trap handler
      mscratch_q       <= {XLEN{1'b0}};
      mepc_q           <= {XLEN{1'b0}};
      mcause_q         <= {XLEN{1'b0}};
      mtval_q          <= {XLEN{1'b0}};
      mcounteren_q     <= 32'd0;
      mcycle_q         <= 64'd0;
      minstret_q       <= 64'd0;

      stvec_q          <= 64'h00000000_80000000;
      sscratch_q       <= {XLEN{1'b0}};
      sepc_q           <= {XLEN{1'b0}};
      scause_q         <= {XLEN{1'b0}};
      stval_q          <= {XLEN{1'b0}};
      scounteren_q     <= 32'd0;
      satp_o           <= {XLEN{1'b0}};
      satp_itlb_ma_o   <= 20'd0;
      satp_dtlb_ma_o   <= 20'd0;

      ssip_q              <= 1'b0;
      stip_q              <= 1'b0;
      seip_sw_q           <= 1'b0;
      fcsr_q              <= 8'd0;
      menvcfg_q           <= 3'd0;
      senvcfg_q           <= 3'd0;
      retired_cnt_q       <= 3'd0;
      wfi_sleep_o         <= 1'b0;
      interrupt_pending_q <= 1'b0;
      interrupt_cause_q   <= 6'd0;
      irq_deleg_q         <= 1'b0;
    end else begin
      // Hardware performance counters (overridden below on M-mode CSR write)
      mcycle_q      <= mcycle_q + 64'd1;
      retired_cnt_q <= (!exception_valid_i && csr_commit_wen_i && (csr_commit_addr_i == 12'hB02)) ? 3'd0 :
                       ({1'b0, retired_cnt_i} + {1'b0, fp_retire_i});
      minstret_q    <= minstret_q + {61'd0, retired_cnt_q};

      // Pipelined interrupt pending evaluation (cleared for 1 cycle on trap/ret/CSR write)
      if (exception_valid_i || mret_valid_i || sret_valid_i || csr_commit_wen_i) begin
        interrupt_pending_q <= 1'b0;
      end else begin
        interrupt_pending_q <= interrupt_pending_d;
      end
      interrupt_cause_q <= interrupt_cause_d;
      irq_deleg_q       <= mideleg_q[interrupt_cause_d[3:0]];

      // WFI sleep management
      if (wfi_valid_i) begin
        wfi_sleep_o <= 1'b0; // RISC-V spec: WFI is a hint that can legally execute without hanging
      end else if (| (mip_wire & mie_wire)) begin
        wfi_sleep_o <= 1'b0; // Wakeup on any pending & enabled interrupt
      end

      // The flags of an FPU result are added when it is written, whatever
      // traps now: its instruction has retired
      if (fp_fflags_wen_i) begin
        fcsr_q[4:0] <= fcsr_q[4:0] | fp_fflags_i;
      end

      // 4. CSR Write / Commit (non-trap CSRs, gated by !exception_valid_i)
      if (!exception_valid_i && csr_commit_wen_i) begin
        case (csr_commit_addr_i)
          12'h001: fcsr_q[4:0]  <= csr_commit_wdata_i[4:0];
          12'h002: fcsr_q[7:5]  <= csr_commit_wdata_i[2:0];
          12'h003: fcsr_q[7:0]  <= csr_commit_wdata_i[7:0];
          // m-8 & r-6: WARL masks for medeleg (no bit 11/10/14), mideleg (only S bits 1/5/9), mie (1/3/5/7/9/11), mtvec/stvec (MODE 0/1)
          12'h302: medeleg_q    <= csr_commit_wdata_i[15:0] & 16'hB3FF;
          12'h303: mideleg_q    <= csr_commit_wdata_i[15:0] & 16'h0222;
          12'h304: mie_q        <= csr_commit_wdata_i[11:0] & 12'hAAA;
          12'h305: mtvec_q      <= {csr_commit_wdata_i[XLEN-1:2], 1'b0, (csr_commit_wdata_i[1] ? 1'b0 : csr_commit_wdata_i[0])};
          12'h306: mcounteren_q <= csr_commit_wdata_i[31:0];
          // Zicbom menvcfg (0x30A): CBCFE[6] + CBIE[5:4] (WARL: reserved 2'b10 maps to 2'b00)
          12'h30A: menvcfg_q    <= {csr_commit_wdata_i[6],
                                    (csr_commit_wdata_i[5:4] == 2'b10) ? 2'b00 : csr_commit_wdata_i[5:4]};
          12'h340: mscratch_q   <= csr_commit_wdata_i;
          12'h344: begin
            ssip_q    <= csr_commit_wdata_i[1]; // S-software interrupt
            stip_q    <= csr_commit_wdata_i[5]; // S-timer interrupt (Item 3!)
            seip_sw_q <= csr_commit_wdata_i[9]; // S-external software-injected interrupt
          end
          12'hB00: mcycle_q     <= csr_commit_wdata_i;
          12'hB02: minstret_q   <= csr_commit_wdata_i;
          12'h104: mie_q        <= (mie_q & ~mideleg_q[11:0]) | (csr_commit_wdata_i[11:0] & mideleg_q[11:0] & 12'hAAA);
          12'h105: stvec_q      <= {csr_commit_wdata_i[XLEN-1:2], 1'b0, (csr_commit_wdata_i[1] ? 1'b0 : csr_commit_wdata_i[0])};
          12'h106: scounteren_q <= csr_commit_wdata_i[31:0];
          // Zicbom senvcfg (0x10A): CBCFE[6] + CBIE[5:4] (WARL: reserved 2'b10 maps to 2'b00)
          12'h10A: senvcfg_q    <= {csr_commit_wdata_i[6],
                                    (csr_commit_wdata_i[5:4] == 2'b10) ? 2'b00 : csr_commit_wdata_i[5:4]};
          12'h140: sscratch_q   <= csr_commit_wdata_i;
          // m-5: sip.SSIP write only effective when mideleg[1]==1 (Priv §4.1.3)
          12'h144: if (mideleg_q[1]) ssip_q <= csr_commit_wdata_i[1];
          12'h180: begin
            // Privileged Spec §4.1.11: unsupported satp.MODE writes are ignored (WARL: Bare=0, Sv39=8).
            // Replicated MODE+ASID registers for ITLB and DTLB share the exact same update condition.
            if (csr_commit_wdata_i[63:60] == 4'd0 || csr_commit_wdata_i[63:60] == 4'd8) begin
              satp_o         <= csr_commit_wdata_i;
              satp_itlb_ma_o <= csr_commit_wdata_i[63:44];
              satp_dtlb_ma_o <= csr_commit_wdata_i[63:44];
            end
          end
          default: ;
        endcase
      end

      // Trap-target CSRs (mepc/mcause/mtval & sepc/scause/stval) decoupled from mret/sret CE chain!
      if (trap_s_en) begin
        sepc_q   <= exception_pc_i;
        scause_q <= {is_interrupt_trap, {(XLEN-6){1'b0}}, exception_cause_i[4:0]};
        stval_q  <= exception_tval_i;
      end else if (!exception_valid_i && csr_commit_wen_i) begin
        case (csr_commit_addr_i)
          12'h141: sepc_q   <= {csr_commit_wdata_i[XLEN-1:2], 2'b00};
          12'h142: scause_q <= csr_commit_wdata_i;
          12'h143: stval_q  <= csr_commit_wdata_i;
          default: ;
        endcase
      end

      if (trap_m_en) begin
        mepc_q   <= exception_pc_i;
        mcause_q <= {is_interrupt_trap, {(XLEN-6){1'b0}}, exception_cause_i[4:0]};
        mtval_q  <= exception_tval_i;
      end else if (!exception_valid_i && csr_commit_wen_i) begin
        case (csr_commit_addr_i)
          12'h341: mepc_q   <= {csr_commit_wdata_i[XLEN-1:2], 2'b00};
          12'h342: mcause_q <= csr_commit_wdata_i;
          12'h343: mtval_q  <= csr_commit_wdata_i;
          default: ;
        endcase
      end

      // Mark mstatus.FS Dirty on a retired FP operation, an FP load, FP flags of
      // a commit, or an fcsr write (when FS != Off)
      if (((|fp_retire_i) || fpr_load_wen_i || fp_commit_flags_i ||
           (!exception_valid_i && csr_commit_wen_i &&
           (csr_commit_addr_i == 12'h001 || csr_commit_addr_i == 12'h002 || csr_commit_addr_i == 12'h003))) &&
          (mstatus_q[14:13] != 2'b00)) begin
        mstatus_q[14:13] <= 2'b11;
      end

      // Privilege mode & mstatus/sstatus updates
      if (exception_valid_i) begin
        if (trap_to_s) begin
          mstatus_q[8]     <= priv_mode_o[0];    // SPP <= previous priv
          mstatus_q[5]     <= mstatus_q[1];      // SPIE <= SIE
          mstatus_q[1]     <= 1'b0;              // SIE <= 0
          priv_mode_o      <= 2'b01;             // To S-mode
        end else begin
          mstatus_q[12:11] <= priv_mode_o;       // MPP <= previous priv
          mstatus_q[7]     <= mstatus_q[3];      // MPIE <= MIE
          mstatus_q[3]     <= 1'b0;              // MIE <= 0
          priv_mode_o      <= 2'b11;             // To M-mode
        end
      end else if (mret_valid_i && (priv_mode_o == 2'b11)) begin
        priv_mode_o      <= mstatus_q[12:11]; // Restore priv from MPP
        mstatus_q[3]     <= mstatus_q[7];     // MIE <= MPIE
        mstatus_q[7]     <= 1'b1;             // MPIE <= 1
        mstatus_q[12:11] <= 2'b00;            // MPP <= U
        if (mstatus_q[12:11] != 2'b11) begin
          mstatus_q[17]  <= 1'b0;             // RISC-V Spec §3.1.6.3: clear MPRV when returning to < M
        end
      end else if (sret_valid_i && (priv_mode_o >= 2'b01)) begin // TSR enforced as illegal inst in EX for S-mode only (m-2)
        priv_mode_o      <= {1'b0, mstatus_q[8]}; // Restore priv from SPP
        mstatus_q[1]     <= mstatus_q[5];         // SIE <= SPIE
        mstatus_q[5]     <= 1'b1;                 // SPIE <= 1
        mstatus_q[8]     <= 1'b0;                 // SPP <= U
        mstatus_q[17]    <= 1'b0;                 // Clear MPRV when returning to S/U
      end else if (csr_commit_wen_i) begin
        case (csr_commit_addr_i)
          12'h300: begin // mstatus (Bug E + Blocker B + m-3 WARL MPP!=2'b10)
            mstatus_q[1]     <= csr_commit_wdata_i[1];     // SIE
            mstatus_q[3]     <= csr_commit_wdata_i[3];     // MIE
            mstatus_q[5]     <= csr_commit_wdata_i[5];     // SPIE
            mstatus_q[7]     <= csr_commit_wdata_i[7];     // MPIE
            mstatus_q[8]     <= csr_commit_wdata_i[8];     // SPP
            if (csr_commit_wdata_i[12:11] != 2'b10) begin
              mstatus_q[12:11] <= csr_commit_wdata_i[12:11]; // MPP (WARL)
            end
            mstatus_q[14:13] <= csr_commit_wdata_i[14:13]; // FS
            mstatus_q[17]    <= csr_commit_wdata_i[17];    // MPRV
            mstatus_q[18]    <= csr_commit_wdata_i[18];    // SUM
            mstatus_q[19]    <= csr_commit_wdata_i[19];    // MXR
            mstatus_q[20]    <= csr_commit_wdata_i[20];    // TVM
            mstatus_q[21]    <= csr_commit_wdata_i[21];    // TW
            mstatus_q[22]    <= csr_commit_wdata_i[22];    // TSR
          end
          12'h100: begin // sstatus
            mstatus_q[1]     <= csr_commit_wdata_i[1];     // SIE
            mstatus_q[5]     <= csr_commit_wdata_i[5];     // SPIE
            mstatus_q[8]     <= csr_commit_wdata_i[8];     // SPP
            mstatus_q[14:13] <= csr_commit_wdata_i[14:13]; // FS
            mstatus_q[18]    <= csr_commit_wdata_i[18];    // SUM
            mstatus_q[19]    <= csr_commit_wdata_i[19];    // MXR
          end
          default: ;
        endcase
      end
    end
  end

  wire eq_satp_itlb_ok = (satp_itlb_ma_o == satp_o[63:44]);
  wire eq_satp_dtlb_ok = (satp_dtlb_ma_o == satp_o[63:44]);
  wire _unused_csr_rep = &{1'b0, eq_satp_itlb_ok, eq_satp_dtlb_ok, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  reg [63:0] eq_satp_rep_checks_q;
  reg [63:0] eq_satp_rep_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_satp_rep_checks_q     <= 64'd0;
      eq_satp_rep_mismatches_q <= 64'd0;
    end else begin
      eq_satp_rep_checks_q <= eq_satp_rep_checks_q + 64'd1;
      if (satp_itlb_ma_o !== satp_o[63:44] || satp_dtlb_ma_o !== satp_o[63:44]) begin
        eq_satp_rep_mismatches_q <= eq_satp_rep_mismatches_q + 64'd1;
        $display("ERROR [hart %0d] satp replica mismatch: orig=%05x itlb=%05x dtlb=%05x",
                 HART_ID, satp_o[63:44], satp_itlb_ma_o, satp_dtlb_ma_o);
        $fatal(1, "csr satp replica equivalence monitor failed");
      end
    end
  end
  final begin
    if (eq_satp_rep_checks_q != 64'd0 || eq_satp_rep_mismatches_q != 64'd0) begin
      $display("EQ_MON [csr_satp_rep hart %0d]: checks=%0d mismatches=%0d",
               HART_ID, eq_satp_rep_checks_q, eq_satp_rep_mismatches_q);
    end
  end
`endif
  reg [63:0] eq_flush_pc_checks_q;
  reg [63:0] eq_flush_pc_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_flush_pc_checks_q     <= 64'd0;
      eq_flush_pc_mismatches_q <= 64'd0;
    end else if (trap_flush_o && !exception_valid_i) begin
      eq_flush_pc_checks_q <= eq_flush_pc_checks_q + 64'd1;
      if (flush_next_pc_i !== (exception_pc_i + 64'd4)) begin
        eq_flush_pc_mismatches_q <= eq_flush_pc_mismatches_q + 64'd1;
        $display("ERROR [hart %0d] flush_next_pc_i mismatch: got=%016x exp=%016x",
                 HART_ID, flush_next_pc_i, exception_pc_i + 64'd4);
        $fatal(1, "flush_next_pc_i equivalence monitor failed");
      end
    end
  end
  final begin
    if (eq_flush_pc_checks_q != 64'd0 || eq_flush_pc_mismatches_q != 64'd0) begin
      $display("EQ_MON [hart %0d]: checks=%0d mismatches=%0d",
               HART_ID, eq_flush_pc_checks_q, eq_flush_pc_mismatches_q);
    end
  end
`endif

endmodule
