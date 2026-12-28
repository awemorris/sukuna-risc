/*
 * Directed 2-hart Sv39 MMU/TLB test:
 *   - 4KB page boundary crossing (fetch & data)
 *   - Non-canonical virtual addresses (fetch, load, store, both polarities)
 *   - Out-of-range satp.PPN (PTW satp_ppn_oob check)
 *   - Permission faults (X=0, W=0, R=0, X-only with MXR=0/1, U=1 with SUM=0/1)
 *   - A=0 (fetch/load/store) and D=0 (store) PTE bit faults
 *   - ITLB miss immediately after sfence.vma
 *   - 2-hart simultaneous ITLB and DTLB misses across sfence.vma and 4KB boundaries
 */

.section .text.start
.globl _start
_start:
    csrr    a0, mhartid
    bnez    a0, hart1_wait

    li      sp, 0x80020000
    li      s11, 0x10000100     /* TB MMIO: +0 report, +8 exit */
    li      s10, 0x80040000     /* Sv39 L2 root page table */
    li      s9,  0x80050000     /* Shared sync/scratch page */

    lla     t0, trap_handler_h0
    csrw    mtvec, t0
    csrw    medeleg, zero

    /* Clear sync page + 3 page-table pages (0x80040000..0x80042FFF) */
    sd      zero, 0(s9)         /* h0_ready / pt_ready */
    sd      zero, 8(s9)         /* barrier epoch */
    sd      zero, 16(s9)        /* barrier h0 */
    sd      zero, 24(s9)        /* barrier h1 */
    sd      zero, 32(s9)        /* h1_done */
    sd      zero, 40(s9)        /* h1_err */

    mv      t0, s10
    li      t1, 1536
clr_pt:
    sd      zero, 0(t0)
    addi    t0, t0, 8
    addi    t1, t1, -1
    bnez    t1, clr_pt

    /* L2[2] -> L1 @ 0x80041000; L1[0] -> L0 @ 0x80042000 */
    li      t1, (0x80041 << 10) | 0x01
    sd      t1, 16(s10)
    li      t2, 0x80041000
    li      t1, (0x80042 << 10) | 0x01
    sd      t1, 0(t2)

    /* L0[0..95]: identity 0x80000000..0x8005FFFF, RWX D=1 A=1 V=1 (0xCF) */
    li      t3, 0x80042000
    li      t4, 0x80000
    li      t5, 96
fill_l0:
    slli    t1, t4, 10
    ori     t1, t1, 0xCF
    sd      t1, 0(t3)
    addi    t3, t3, 8
    addi    t4, t4, 1
    addi    t5, t5, -1
    bnez    t5, fill_l0

    /* L0[100] (0x80064000): A=0, D=1, RWX V=1 -> 0x8F */
    li      t3, 0x80042000 + 100*8
    li      t1, (0x80064 << 10) | 0x8F
    sd      t1, 0(t3)

    /* L0[101] (0x80065000): A=1, D=0, RWX V=1 -> 0x4F */
    li      t1, (0x80065 << 10) | 0x4F
    sd      t1, 8(t3)

    /* L0[102] (0x80066000): A=1, D=1, R=1 W=0 X=0 V=1 -> 0xC3 */
    li      t1, (0x80066 << 10) | 0xC3
    sd      t1, 16(t3)

    /* L0[103] (0x80067000): A=1, D=1, R=0 W=0 X=1 V=1 -> 0xC9 */
    li      t1, (0x80067 << 10) | 0xC9
    sd      t1, 24(t3)

    /* L0[104] (0x80068000): A=1, D=1, U=1 RWX V=1 -> 0xDF */
    li      t1, (0x80068 << 10) | 0xDF
    sd      t1, 32(t3)

    /* L0[105..112] (0x80069000..0x80070000): valid RWX pages for 2-hart miss & boundary */
    li      t4, 0x80069
    li      t5, 8
    addi    t3, t3, 40
fill_extra:
    slli    t1, t4, 10
    ori     t1, t1, 0xCF
    sd      t1, 0(t3)
    addi    t3, t3, 8
    addi    t4, t4, 1
    addi    t5, t5, -1
    bnez    t5, fill_extra

    /* Populate test stubs & data in physical memory */
    /* 0x80064000 (A=0), 0x80065000 (D=0), 0x80066000 (RO), 0x80067000 (X-only), 0x80068000 (U=1):
     * put `addi a5, a5, 1; ret` at offset 0 and test data at offset 0x100 */
    li      t0, 0x80064000
    li      t2, 5
init_stubs:
    li      t1, 0x00178793      /* addi a5, a5, 1 */
    sw      t1, 0(t0)
    li      t1, 0x00008067      /* ret */
    sw      t1, 4(t0)
    li      t1, 0x123456789ABCDEF0
    sd      t1, 0x100(t0)
    li      t1, 0x1000
    add     t0, t0, t1
    addi    t2, t2, -1
    bnez    t2, init_stubs

    /* Hart 0 4KB boundary stub: 0x80069FF8..0x80069FFC falls into 0x8006A000 */
    li      t0, 0x80069FF8
    li      t1, 0x00178793      /* addi a5, a5, 1 */
    sw      t1, 0(t0)
    li      t1, 0x00000013      /* nop at 0xFFC */
    sw      t1, 4(t0)
    li      t0, 0x8006A000
    li      t1, 0x00278793      /* addi a5, a5, 2 */
    sw      t1, 0(t0)
    li      t1, 0x00008067      /* ret */
    sw      t1, 4(t0)

    /* Hart 1 4KB boundary stub: 0x8006DFF8..0x8006DFFC falls into 0x8006E000 */
    li      t0, 0x8006DFF8
    li      t1, 0x00178793      /* addi a5, a5, 1 */
    sw      t1, 0(t0)
    li      t1, 0x00000013      /* nop at 0xFFC */
    sw      t1, 4(t0)
    li      t0, 0x8006E000
    li      t1, 0x00278793      /* addi a5, a5, 2 */
    sw      t1, 0(t0)
    li      t1, 0x00008067      /* ret */
    sw      t1, 4(t0)

    /* Data sentinels for 2-hart DTLB miss pages */
    li      t0, 0x8006B000
    li      t1, 0xAA000001
    sd      t1, 0(t0)
    li      t0, 0x8006C000
    li      t1, 0xAA000002
    sd      t1, 0(t0)
    li      t0, 0x8006F000
    li      t1, 0xBB000001
    sd      t1, 0(t0)
    li      t0, 0x80070000
    li      t1, 0xBB000002
    sd      t1, 0(t0)

    fence   rw, rw
    fence.i

    /* Signal hart 1 that page tables and stubs are ready */
    li      t0, 1
    sd      t0, 0(s9)
    fence   rw, rw

    /* ======================================================================
     * Phase 1 (M-mode with MPRV=1, MPP=S): Test satp.PPN out-of-range (PTW)
     * ====================================================================== */
    li      t0, (8ULL << 60) | (1ULL << 30) | 0x80040
    csrw    satp, t0
    sfence.vma

    /* MPRV=1 (bit 17), MPP=S (01 at [12:11]) */
    li      t0, (1 << 17) | (1 << 11)
    li      t1, (3 << 11)
    csrc    mstatus, t1
    csrs    mstatus, t0

    lla     s7, ret_oob_ld
    li      s2, 0x80065100
    ld      t2, 0(s2)           /* PTW satp_ppn_oob -> cause 13 */
    j       fail_oob
ret_oob_ld:
    li      t0, 13
    bne     a2, t0, fail_oob
    bne     a3, s2, fail_oob

    /* Disable MPRV, restore valid Sv39 satp */
    li      t0, (1 << 17)
    csrc    mstatus, t0
    li      t0, (8ULL << 60) | (1ULL << 44) | 0x80040
    csrw    satp, t0
    sfence.vma

    /* Drop Hart 0 to S-mode */
    li      t0, 0x1800
    csrc    mstatus, t0
    li      t0, 0x0800
    csrs    mstatus, t0
    lla     t0, h0_smode
    csrw    mepc, t0
    mret

.balign 8
h0_smode:
    li      a5, 0

    /* ======================================================================
     * Phase 2: Non-canonical addresses (load, store, fetch, both polarities)
     * ====================================================================== */
    /* 2a. Load non-canonical (bit 38=1, upper=0) -> cause 13 */
    li      s2, 0x0000004080000000
    lla     s7, ret_nc_ld1
    ld      t0, 0(s2)
    j       fail_nc
ret_nc_ld1:
    li      t0, 13
    bne     a2, t0, fail_nc
    bne     a3, s2, fail_nc

    /* 2b. Store non-canonical (upper mixed) -> cause 15 */
    li      s2, 0x00007FFF80000000
    lla     s7, ret_nc_st
    sd      zero, 0(s2)
    j       fail_nc
ret_nc_st:
    li      t0, 15
    bne     a2, t0, fail_nc
    bne     a3, s2, fail_nc

    /* 2c. Load non-canonical high polarity (bit 38=0, upper=1s) -> cause 13 */
    li      s2, 0xFFFFFF8080000000
    lla     s7, ret_nc_ld2
    ld      t0, 0(s2)
    j       fail_nc
ret_nc_ld2:
    li      t0, 13
    bne     a2, t0, fail_nc
    bne     a3, s2, fail_nc

    /* 2d. Fetch non-canonical -> cause 12 */
    li      s2, 0x0000004080000000
    lla     s7, ret_nc_if
    jalr    zero, s2, 0
    j       fail_nc
ret_nc_if:
    li      t0, 12
    bne     a2, t0, fail_nc
    bne     a1, s2, fail_nc
    bne     a3, s2, fail_nc

    /* ======================================================================
     * Phase 3: A=0 and D=0 bit faults
     * ====================================================================== */
    /* 3a. A=0 page (0x80064000): fetch -> 12, load -> 13, store -> 15 */
    sfence.vma
    li      s2, 0x80064000
    lla     s7, ret_a0_if
    jalr    zero, s2, 0
    j       fail_ad
ret_a0_if:
    li      t0, 12
    bne     a2, t0, fail_ad

    li      s2, 0x80064100
    lla     s7, ret_a0_ld
    ld      t0, 0(s2)
    j       fail_ad
ret_a0_ld:
    li      t0, 13
    bne     a2, t0, fail_ad

    lla     s7, ret_a0_st
    sd      zero, 0(s2)
    j       fail_ad
ret_a0_st:
    li      t0, 15
    bne     a2, t0, fail_ad

    /* 3b. D=0 page (0x80065000): fetch OK, load OK, store -> 15 */
    li      s2, 0x80065000
    sfence.vma
    jalr    ra, s2, 0           /* a5 = 1 */
    li      t0, 1
    bne     a5, t0, fail_ad
    li      s2, 0x80065100
    ld      t0, 0(s2)
    li      t1, 0x123456789ABCDEF0
    bne     t0, t1, fail_ad
    lla     s7, ret_d0_st
    sd      t1, 0(s2)           /* D=0 store -> cause 15 */
    j       fail_ad
ret_d0_st:
    li      t0, 15
    bne     a2, t0, fail_ad

    /* ======================================================================
     * Phase 4: Permission faults (RO/NX, X-only MXR=0/1, U=1 SUM=0/1)
     * ====================================================================== */
    /* 4a. RO/NX page (0x80066000): load OK, store -> 15, fetch -> 12 */
    sfence.vma
    li      s2, 0x80066100
    ld      t0, 0(s2)
    li      t1, 0x123456789ABCDEF0
    bne     t0, t1, fail_perm
    lla     s7, ret_ro_st
    sd      t1, 0(s2)
    j       fail_perm
ret_ro_st:
    li      t0, 15
    bne     a2, t0, fail_perm
    li      s2, 0x80066000
    lla     s7, ret_ro_if
    jalr    zero, s2, 0
    j       fail_perm
ret_ro_if:
    li      t0, 12
    bne     a2, t0, fail_perm

    /* 4b. X-only page (0x80067000): fetch OK, load MXR=0 -> 13, load MXR=1 OK */
    li      s2, 0x80067000
    sfence.vma
    jalr    ra, s2, 0           /* a5 = 2 */
    li      t0, 2
    bne     a5, t0, fail_perm
    li      s2, 0x80067100
    lla     s7, ret_xo_ld
    ld      t0, 0(s2)           /* MXR=0 -> cause 13 */
    j       fail_perm
ret_xo_ld:
    li      t0, 13
    bne     a2, t0, fail_perm
    li      t0, (1 << 19)       /* sstatus.MXR = 1 */
    csrs    sstatus, t0
    ld      t2, 0(s2)
    csrc    sstatus, t0
    li      t1, 0x123456789ABCDEF0
    bne     t2, t1, fail_perm

    /* 4c. U=1 page (0x80068000): S-mode fetch -> 12, load SUM=0 -> 13, load+store SUM=1 OK */
    sfence.vma
    li      s2, 0x80068000
    lla     s7, ret_u_if
    jalr    zero, s2, 0
    j       fail_perm
ret_u_if:
    li      t0, 12
    bne     a2, t0, fail_perm
    li      s2, 0x80068100
    lla     s7, ret_u_ld
    ld      t0, 0(s2)           /* SUM=0 -> cause 13 */
    j       fail_perm
ret_u_ld:
    li      t0, 13
    bne     a2, t0, fail_perm
    li      t0, (1 << 18)       /* sstatus.SUM = 1 */
    csrs    sstatus, t0
    ld      t2, 0(s2)
    li      t1, 0x123456789ABCDEF0
    bne     t2, t1, fail_perm
    li      t1, 0x0FEDCBA987654321
    sd      t1, 0(s2)
    ld      t2, 0(s2)
    csrc    sstatus, t0
    bne     t2, t1, fail_perm

    /* ======================================================================
     * Phase 5: 2-hart simultaneous ITLB + DTLB miss immediately after
     *          sfence.vma and across 4KB page boundaries (16 rounds)
     * ====================================================================== */
    li      s5, 1               /* round = 1..16 */
    li      s6, 16
h0_sync_loop:
    sd      s5, 16(s9)          /* h0 arrived at round s5 */
    fence   rw, rw
h0_wait_h1:
    ld      t0, 24(s9)
    blt     t0, s5, h0_wait_h1

    /* Immediately after barrier: sfence.vma -> 4KB boundary ITLB miss + DTLB misses */
    li      t4, 0x80069FF8      /* 4KB boundary 0xFFC -> 0x8006A000 (a5 += 3) */
    sfence.vma
    jalr    ra, t4, 0
    li      t0, 0x8006B000
    ld      t1, 0(t0)
    li      t2, 0xAA000001
    bne     t1, t2, fail_2hart
    li      t0, 0x8006C000
    ld      t1, 0(t0)
    li      t2, 0xAA000002
    bne     t1, t2, fail_2hart

    addi    s5, s5, 1
    ble     s5, s6, h0_sync_loop

    /* Expected a5 = 2 + 16*3 = 50 */
    li      t0, 50
    bne     a5, t0, fail_2hart

    /* Wait for hart 1 done */
h0_wait_done:
    ld      t0, 32(s9)
    beqz    t0, h0_wait_done
    ld      t0, 40(s9)
    bnez    t0, fail_2hart

    /* Return to M-mode via ecall */
    lla     s7, h0_done_mmode
    ecall

h0_done_mmode:
    csrw    satp, zero
    sfence.vma
    li      t0, 5
    sd      t0, 0(s11)
    sd      zero, 8(s11)
    j       park

fail_oob:
    li      s3, 0x501
    j       fail_common
fail_nc:
    li      s3, 0x502
    j       fail_common
fail_ad:
    li      s3, 0x503
    j       fail_common
fail_perm:
    li      s3, 0x504
    j       fail_common
fail_2hart:
    li      s3, 0x505
fail_common:
    lla     s7, exit_fail_m
    ecall
exit_fail_m:
    csrw    satp, zero
    sfence.vma
    sd      s3, 8(s11)
    j       park

.balign 8
trap_handler_h0:
    csrr    a1, mepc
    csrr    a2, mcause
    csrr    a3, mtval
    lla     t0, h0_done_mmode
    beq     s7, t0, h0_to_m
    lla     t0, exit_fail_m
    beq     s7, t0, h0_to_m
    j       1f
h0_to_m:
    li      t0, 0x1800
    csrs    mstatus, t0
1:  csrw    mepc, s7
    mret

/* ==========================================================================
 * Hart 1: Wait for page tables, enter Sv39 S-mode, run 16 synchronized
 *         rounds of simultaneous ITLB + DTLB miss after sfence.vma
 * ========================================================================== */
.balign 8
hart1_wait:
    li      sp, 0x80028000
    li      s9, 0x80050000
    lla     t0, trap_handler_h1
    csrw    mtvec, t0
    csrw    medeleg, zero

h1_spin_ready:
    ld      t0, 0(s9)
    beqz    t0, h1_spin_ready
    fence   rw, rw

    /* Enable Sv39 with ASID=2 and drop to S-mode */
    li      t0, (8ULL << 60) | (2ULL << 44) | 0x80040
    csrw    satp, t0
    sfence.vma
    li      t0, 0x1800
    csrc    mstatus, t0
    li      t0, 0x0800
    csrs    mstatus, t0
    lla     t0, h1_smode
    csrw    mepc, t0
    mret

.balign 8
h1_smode:
    li      a5, 0
    li      s5, 1
    li      s6, 16
h1_sync_loop:
    sd      s5, 24(s9)          /* h1 arrived at round s5 */
    fence   rw, rw
h1_wait_h0:
    ld      t0, 16(s9)
    blt     t0, s5, h1_wait_h0

    /* Simultaneous sfence.vma -> 4KB boundary ITLB miss + DTLB misses */
    li      t4, 0x8006DFF8      /* 4KB boundary 0xFFC -> 0x8006E000 (a5 += 3) */
    sfence.vma
    jalr    ra, t4, 0
    li      t0, 0x8006F000
    ld      t1, 0(t0)
    li      t2, 0xBB000001
    bne     t1, t2, h1_fail
    li      t0, 0x80070000
    ld      t1, 0(t0)
    li      t2, 0xBB000002
    bne     t1, t2, h1_fail

    addi    s5, s5, 1
    ble     s5, s6, h1_sync_loop

    li      t0, 48
    bne     a5, t0, h1_fail
    li      t0, 1
    sd      t0, 32(s9)
    fence   rw, rw
    j       park

h1_fail:
    li      t0, 1
    sd      t0, 40(s9)
    sd      t0, 32(s9)
    fence   rw, rw
    j       park

.balign 8
trap_handler_h1:
    j       h1_fail

park:
    wfi
    j       park
