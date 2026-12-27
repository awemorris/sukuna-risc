/*
 * Moonphaser SoC v1 — DDR Uncached Alias Acceptance Test Firmware (Tests 1-5)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <stdint.h>

/* Mailbox / Test Control at M2 (0x1000_0000) */
#define MB_BASE        0x10000000ULL
#define MB_WIN_BASE_LO (*(volatile uint32_t *)(MB_BASE + 0x00))
#define MB_WIN_BASE_HI (*(volatile uint32_t *)(MB_BASE + 0x04))
#define MB_TEST_MASK   (*(volatile uint32_t *)(MB_BASE + 0x08))
#define MB_SEED        (*(volatile uint32_t *)(MB_BASE + 0x0C))
#define MB_ITERS       (*(volatile uint32_t *)(MB_BASE + 0x10))
#define MB_CMD_ARG0    (*(volatile uint32_t *)(MB_BASE + 0x14))
#define MB_CMD_ARG1    (*(volatile uint32_t *)(MB_BASE + 0x18))
#define MB_CMD_ARG2    (*(volatile uint32_t *)(MB_BASE + 0x1C))
#define MB_CMD_REQ     (*(volatile uint32_t *)(MB_BASE + 0x20))
#define MB_CMD_RES0    (*(volatile uint32_t *)(MB_BASE + 0x24))
#define MB_CMD_RES1    (*(volatile uint32_t *)(MB_BASE + 0x28))
#define MB_CMD_STATUS  (*(volatile uint32_t *)(MB_BASE + 0x2C))
#define MB_TEST_PASS   (*(volatile uint32_t *)(MB_BASE + 0x30))
#define MB_TEST_FAIL   (*(volatile uint32_t *)(MB_BASE + 0x34))
#define MB_TEST_DONE   (*(volatile uint32_t *)(MB_BASE + 0x38))
#define MB_HART1_GO    (*(volatile uint32_t *)(MB_BASE + 0x3C))
#define MB_HART1_DONE  (*(volatile uint32_t *)(MB_BASE + 0x40))
#define MB_NUM_SEEDS   (*(volatile uint32_t *)(MB_BASE + 0x44))

/* SysRegs at M3 (0x1001_0000) */
#define SYSREGS_BASE   0x10010000ULL
#define SYS_SOC_ID     (*(volatile uint32_t *)(SYSREGS_BASE + 0x00))
#define SYS_SCRATCH0   (*(volatile uint32_t *)(SYSREGS_BASE + 0x28))
#define SYS_SCRATCH1   (*(volatile uint32_t *)(SYSREGS_BASE + 0x2C))
#define SYS_CAPS       (*(volatile uint32_t *)(SYSREGS_BASE + 0x40))

#define DDR_BASE       0x0000000080000000ULL

/* Mailbox command codes */
#define CMD_FILL_LINE_PAT   1  /* arg0=ddr_off, arg1=seed_byte -> fill 64B line in DDR directly */
#define CMD_CHECK_LINE_MOD  2  /* arg0=ddr_off, arg1=(size<<16)|off, arg2=val_lo; RES0=val_hi passed? Use separate cmd for 64b */
#define CMD_SET_VAL_HI      3  /* arg0=val_hi for 8B check */
#define CMD_WRITE_DDR_U64   4  /* arg0=ddr_off, arg1=lo, arg2=hi -> direct DDR 64b write */
#define CMD_S0_READ_U64     5  /* arg0=ddr_off (64B aligned) -> S0 512b read, return word at arg1 (0..7) in RES0/RES1 */
#define CMD_S2_READ_U64     6  /* arg0=ddr_off (8B aligned) -> S2 64b read, return in RES0/RES1 */
#define CMD_S0_WRITE_LINE   7  /* arg0=ddr_off (64B aligned), arg1=lo, arg2=hi -> S0 writes 8x same u64 (or +i) */
#define CMD_S2_WRITE_U64    8  /* arg0=ddr_off (8B aligned), arg1=lo, arg2=hi -> S2 writes u64 */
#define CMD_T5_START_SEED   9  /* arg0=seed -> zero DDR T5 regions, enable random DDR stalls */
#define CMD_T5_VERIFY_SEED  10 /* arg0=seed -> replay PRNG & verify all DDR T5 bytes */
#define CMD_T5_STOP_STALLS  11 /* disable random DDR stalls */
#define CMD_READ_DDR_U64    12 /* arg0=ddr_off -> direct DDR 64b read in RES0/RES1 */
#define CMD_S0_READ_WIN     13 /* arg0=ddr_off -> S0 512b read at win_base+ddr_off, expect DECERR */
#define CMD_S0_WRITE_WIN    14 /* arg0=ddr_off, arg1=lo, arg2=hi -> S0 512b write at win_base+ddr_off */
#define CMD_S2_READ_WIN     15 /* arg0=ddr_off -> S2 64b read at win_base+ddr_off */
#define CMD_S2_WRITE_WIN    16 /* arg0=ddr_off, arg1=lo, arg2=hi -> S2 64b write at win_base+ddr_off */
#define CMD_SET_DDR_SLVERR  17 /* arg0=enable, arg1=ddr_off_match -> inject SLVERR on DDR slave */

/* DDR offsets for Tests 1-9 (well above code/data/stacks) */
#define OFF_T1     0x00100000U
#define OFF_T2A    0x00101000U
#define OFF_T2B    0x00102000U
#define OFF_T3     0x00103000U
#define OFF_T4A    0x00104000U
#define OFF_T4B    0x00105000U
#define OFF_T6     0x00106000U
#define OFF_T7     0x00107000U
#define OFF_T7_PT  0x00108000U
#define OFF_T8     0x00109000U
#define OFF_T5_H0  0x00200000U /* 4 KiB window region for Hart 0 */
#define OFF_T5_H1  0x00300000U /* 16 KiB normal DDR region for Hart 1 */

extern volatile uint64_t g_trap_taken;
extern volatile uint64_t g_trap_mcause;
extern volatile uint64_t g_trap_mepc;
extern volatile uint64_t g_trap_mtval;
extern volatile uint64_t g_trap_resume;

extern uint64_t try_ld(uint64_t addr);
extern void     try_sd(uint64_t addr, uint64_t val);
extern uint64_t try_amoadd_w(uint64_t addr, uint32_t val);
extern uint64_t try_amoadd_d(uint64_t addr, uint64_t val);
extern uint64_t try_lr_d(uint64_t addr);
extern uint64_t try_sc_d(uint64_t addr, uint64_t val);
extern void     try_ifetch(uint64_t addr);
extern void     try_ptw_ld(uint64_t mstatus_mprv, uint64_t addr, uint64_t mstatus_orig);
extern void     try_ptw_smode_ifetch(void);

#define T5_H0_SIZE 4096U
#define T5_H1_SIZE 16384U

static uint8_t golden_h0[T5_H0_SIZE] __attribute__((aligned(64)));
static uint8_t golden_h1[T5_H1_SIZE] __attribute__((aligned(64)));

static inline void fence_rw(void) {
	__asm__ volatile ("fence iorw, iorw" ::: "memory");
}

static inline void cbo_flush(uint64_t addr) {
	__asm__ volatile ("cbo.flush 0(%0)" :: "r"(addr) : "memory");
}

static inline void cbo_clean(uint64_t addr) {
	__asm__ volatile ("cbo.clean 0(%0)" :: "r"(addr) : "memory");
}

static inline void cbo_inval(uint64_t addr) {
	__asm__ volatile ("cbo.inval 0(%0)" :: "r"(addr) : "memory");
}

static inline void fsw_u32(uint64_t addr, uint32_t val) {
	float f;
	__asm__ volatile ("fmv.w.x %0, %1" : "=f"(f) : "r"(val));
	__asm__ volatile ("fsw %0, 0(%1)" :: "f"(f), "r"(addr) : "memory");
}

static inline uint32_t flw_u32(uint64_t addr) {
	float f;
	uint32_t val;
	__asm__ volatile ("flw %0, 0(%1)" : "=f"(f) : "r"(addr) : "memory");
	__asm__ volatile ("fmv.x.w %0, %1" : "=r"(val) : "f"(f));
	return val;
}

static inline void fsd_u64(uint64_t addr, uint64_t val) {
	double d;
	__asm__ volatile ("fmv.d.x %0, %1" : "=f"(d) : "r"(val));
	__asm__ volatile ("fsd %0, 0(%1)" :: "f"(d), "r"(addr) : "memory");
}

static inline uint64_t fld_u64(uint64_t addr) {
	double d;
	uint64_t val;
	__asm__ volatile ("fld %0, 0(%1)" : "=f"(d) : "r"(addr) : "memory");
	__asm__ volatile ("fmv.x.d %0, %1" : "=r"(val) : "f"(d));
	return val;
}

static void fail(uint32_t test_id, uint32_t code) {
	MB_TEST_FAIL = (test_id << 16) | (code & 0xFFFFU);
	for (;;) {}
}

static uint32_t mb_cmd(uint32_t cmd, uint32_t a0, uint32_t a1, uint32_t a2) {
	MB_CMD_ARG0 = a0;
	MB_CMD_ARG1 = a1;
	MB_CMD_ARG2 = a2;
	fence_rw();
	MB_CMD_REQ = cmd;
	while (MB_CMD_REQ != 0) {}
	return MB_CMD_STATUS;
}

static uint64_t mb_res64(void) {
	return ((uint64_t)MB_CMD_RES1 << 32) | (uint64_t)MB_CMD_RES0;
}

static uint64_t xorshift64(uint64_t *s) {
	uint64_t x = *s;
	x ^= x << 13;
	x ^= x >> 7;
	x ^= x << 17;
	*s = x;
	return x;
}

/* ============================================================================
 * Test 1: 1/2/4/8-byte integer & FP loads/stores at all aligned offsets in 64B
 * ============================================================================ */
static void run_test1(uint64_t win_base) {
	uint64_t line = win_base + OFF_T1;
	uint32_t off;

	/* 1-byte: sb / lbu / lb at offsets 0..63 */
	for (off = 0; off < 64; off++) {
		uint8_t val = (uint8_t)(0x81U + off * 3U);
		if (mb_cmd(CMD_FILL_LINE_PAT, OFF_T1, 0x30U + off, 0) != 0) fail(1, 0x10);
		*(volatile uint8_t *)(line + off) = val;
		fence_rw();
		if (mb_cmd(CMD_CHECK_LINE_MOD, OFF_T1, (1U << 16) | off, val) != 0) fail(1, 0x11);
		uint8_t u8 = *(volatile uint8_t *)(line + off);
		int8_t  s8 = *(volatile int8_t *)(line + off);
		if (u8 != val || (int64_t)s8 != (int64_t)(int8_t)val) fail(1, 0x12);
	}

	/* 2-byte: sh / lhu / lh at offsets 0,2..62 */
	for (off = 0; off < 64; off += 2) {
		uint16_t val = (uint16_t)(0x8123U + off * 0x0103U);
		if (mb_cmd(CMD_FILL_LINE_PAT, OFF_T1, 0x40U + off, 0) != 0) fail(1, 0x20);
		*(volatile uint16_t *)(line + off) = val;
		fence_rw();
		if (mb_cmd(CMD_CHECK_LINE_MOD, OFF_T1, (2U << 16) | off, val) != 0) fail(1, 0x21);
		uint16_t u16 = *(volatile uint16_t *)(line + off);
		int16_t  s16 = *(volatile int16_t *)(line + off);
		if (u16 != val || (int64_t)s16 != (int64_t)(int16_t)val) fail(1, 0x22);
	}

	/* 4-byte: sw / lwu / lw at offsets 0,4..60 */
	for (off = 0; off < 64; off += 4) {
		uint32_t val = 0x89AB0001U ^ (off * 0x01030507U);
		if (mb_cmd(CMD_FILL_LINE_PAT, OFF_T1, 0x50U + off, 0) != 0) fail(1, 0x30);
		*(volatile uint32_t *)(line + off) = val;
		fence_rw();
		if (mb_cmd(CMD_CHECK_LINE_MOD, OFF_T1, (4U << 16) | off, val) != 0) fail(1, 0x31);
		uint32_t u32 = *(volatile uint32_t *)(line + off);
		int32_t  s32 = *(volatile int32_t *)(line + off);
		if (u32 != val || (int64_t)s32 != (int64_t)(int32_t)val) fail(1, 0x32);
	}

	/* 8-byte: sd / ld at offsets 0,8..56 */
	for (off = 0; off < 64; off += 8) {
		uint64_t val = 0xFEDCBA9876543210ULL ^ ((uint64_t)off * 0x0102030405060708ULL);
		if (mb_cmd(CMD_FILL_LINE_PAT, OFF_T1, 0x60U + off, 0) != 0) fail(1, 0x40);
		*(volatile uint64_t *)(line + off) = val;
		fence_rw();
		mb_cmd(CMD_SET_VAL_HI, (uint32_t)(val >> 32), 0, 0);
		if (mb_cmd(CMD_CHECK_LINE_MOD, OFF_T1, (8U << 16) | off, (uint32_t)val) != 0) fail(1, 0x41);
		uint64_t u64 = *(volatile uint64_t *)(line + off);
		if (u64 != val) fail(1, 0x42);
	}

	/* FP 4-byte: fsw / flw at offsets 0,4..60 */
	for (off = 0; off < 64; off += 4) {
		uint32_t val = 0x3F800000U + off * 0x00110003U;
		if (mb_cmd(CMD_FILL_LINE_PAT, OFF_T1, 0x70U + off, 0) != 0) fail(1, 0x50);
		fsw_u32(line + off, val);
		fence_rw();
		if (mb_cmd(CMD_CHECK_LINE_MOD, OFF_T1, (4U << 16) | off, val) != 0) fail(1, 0x51);
		uint32_t r32 = flw_u32(line + off);
		if (r32 != val) fail(1, 0x52);
	}

	/* FP 8-byte: fsd / fld at offsets 0,8..56 */
	for (off = 0; off < 64; off += 8) {
		uint64_t val = 0x400921FB54442D18ULL ^ ((uint64_t)off * 0x1122334455667788ULL);
		if (mb_cmd(CMD_FILL_LINE_PAT, OFF_T1, 0x80U + off, 0) != 0) fail(1, 0x60);
		fsd_u64(line + off, val);
		fence_rw();
		mb_cmd(CMD_SET_VAL_HI, (uint32_t)(val >> 32), 0, 0);
		if (mb_cmd(CMD_CHECK_LINE_MOD, OFF_T1, (8U << 16) | off, (uint32_t)val) != 0) fail(1, 0x61);
		uint64_t r64 = fld_u64(line + off);
		if (r64 != val) fail(1, 0x62);
	}

	MB_TEST_PASS = 1;
}

/* ============================================================================
 * Test 2: Dirty L2 control check + cbo.flush + cbo.clean
 * ============================================================================ */
static void run_test2(void) {
	const uint64_t old_a = 0x1122334455667788ULL;
	const uint64_t new_a = 0xAABBCCDDEEFF0011ULL;
	const uint64_t old_b = 0x2233445566778899ULL;
	const uint64_t new_b = 0xCCDDEEFF00112233ULL;

	/* Line A: prefill DDR directly */
	mb_cmd(CMD_WRITE_DDR_U64, OFF_T2A, (uint32_t)old_a, (uint32_t)(old_a >> 32));
	/* CPU writes normal cached addr -> dirty in L1/L2 */
	*(volatile uint64_t *)(DDR_BASE + OFF_T2A) = new_a;
	fence_rw();

	/* (a) Control check: without flush, S0 and S2 MUST read OLD value */
	if (mb_cmd(CMD_S0_READ_U64, OFF_T2A, 0, 0) != 0) fail(2, 0x10);
	if (mb_res64() != old_a) fail(2, 0x11);
	if (mb_cmd(CMD_S2_READ_U64, OFF_T2A, 0, 0) != 0) fail(2, 0x12);
	if (mb_res64() != old_a) fail(2, 0x13);

	/* (b) After cbo.flush + fence, S0 and S2 MUST read NEW value */
	cbo_flush(DDR_BASE + OFF_T2A);
	fence_rw();
	if (mb_cmd(CMD_S0_READ_U64, OFF_T2A, 0, 0) != 0) fail(2, 0x20);
	if (mb_res64() != new_a) fail(2, 0x21);
	if (mb_cmd(CMD_S2_READ_U64, OFF_T2A, 0, 0) != 0) fail(2, 0x22);
	if (mb_res64() != new_a) fail(2, 0x23);

	/* Line B: prefill DDR directly, write normal addr, control check, then cbo.clean */
	mb_cmd(CMD_WRITE_DDR_U64, OFF_T2B, (uint32_t)old_b, (uint32_t)(old_b >> 32));
	*(volatile uint64_t *)(DDR_BASE + OFF_T2B) = new_b;
	fence_rw();

	if (mb_cmd(CMD_S0_READ_U64, OFF_T2B, 0, 0) != 0) fail(2, 0x30);
	if (mb_res64() != old_b) fail(2, 0x31);
	if (mb_cmd(CMD_S2_READ_U64, OFF_T2B, 0, 0) != 0) fail(2, 0x32);
	if (mb_res64() != old_b) fail(2, 0x33);

	/* (c) After cbo.clean + fence, S0 and S2 MUST read NEW value */
	cbo_clean(DDR_BASE + OFF_T2B);
	fence_rw();
	if (mb_cmd(CMD_S0_READ_U64, OFF_T2B, 0, 0) != 0) fail(2, 0x40);
	if (mb_res64() != new_b) fail(2, 0x41);
	if (mb_cmd(CMD_S2_READ_U64, OFF_T2B, 0, 0) != 0) fail(2, 0x42);
	if (mb_res64() != new_b) fail(2, 0x43);

	MB_TEST_PASS = 2;
}

/* ============================================================================
 * Test 3: CPU writes window + fence -> S0/S2 read NEW value without cache ops
 * ============================================================================ */
static void run_test3(uint64_t win_base) {
	uint32_t w;
	for (w = 0; w < 8; w++) {
		uint64_t old_v = 0x5555555500000000ULL | w;
		mb_cmd(CMD_WRITE_DDR_U64, OFF_T3 + w * 8U, (uint32_t)old_v, (uint32_t)(old_v >> 32));
	}

	/* CPU writes all 8 doublewords via uncached window + fence (no CBO!) */
	for (w = 0; w < 8; w++) {
		uint64_t new_v = 0xCAFEBABE12340000ULL ^ ((uint64_t)w * 0x0101010101010101ULL);
		*(volatile uint64_t *)(win_base + OFF_T3 + w * 8U) = new_v;
	}
	fence_rw();

	/* S0 (512-bit) and S2 (64-bit) read all 8 doublewords */
	for (w = 0; w < 8; w++) {
		uint64_t exp_v = 0xCAFEBABE12340000ULL ^ ((uint64_t)w * 0x0101010101010101ULL);
		if (mb_cmd(CMD_S0_READ_U64, OFF_T3, w, 0) != 0) fail(3, 0x10 + w);
		if (mb_res64() != exp_v) fail(3, 0x20 + w);
		if (mb_cmd(CMD_S2_READ_U64, OFF_T3 + w * 8U, 0, 0) != 0) fail(3, 0x30 + w);
		if (mb_res64() != exp_v) fail(3, 0x40 + w);
	}

	MB_TEST_PASS = 3;
}

/* ============================================================================
 * Test 4: S0/S2 write -> CPU reads via window immediately; cached normal addr
 *         sees NEW value after cbo.inval
 * ============================================================================ */
static void run_test4(uint64_t win_base) {
	const uint64_t init_a = 0x1010202030304040ULL;
	const uint64_t s0_val = 0xDEADBEEF11223344ULL;
	const uint64_t init_b = 0x5050606070708080ULL;
	const uint64_t s2_val = 0x0123456789ABCDEFULL;

	/* --- S0 (512-bit) --- */
	mb_cmd(CMD_WRITE_DDR_U64, OFF_T4A, (uint32_t)init_a, (uint32_t)(init_a >> 32));
	/* CPU loads normal addr to cache the line */
	if (*(volatile uint64_t *)(DDR_BASE + OFF_T4A) != init_a) fail(4, 0x10);
	/* S0 writes new value to DDR */
	if (mb_cmd(CMD_S0_WRITE_LINE, OFF_T4A, (uint32_t)s0_val, (uint32_t)(s0_val >> 32)) != 0) fail(4, 0x11);
	/* CPU reads window immediately -> must see s0_val */
	if (*(volatile uint64_t *)(win_base + OFF_T4A) != s0_val) fail(4, 0x12);
	/* Normal addr is still cached -> should still see init_a */
	if (*(volatile uint64_t *)(DDR_BASE + OFF_T4A) != init_a) fail(4, 0x13);
	/* After cbo.inval + fence -> normal addr must see s0_val */
	cbo_inval(DDR_BASE + OFF_T4A);
	fence_rw();
	if (*(volatile uint64_t *)(DDR_BASE + OFF_T4A) != s0_val) fail(4, 0x14);

	/* --- S2 (64-bit) --- */
	mb_cmd(CMD_WRITE_DDR_U64, OFF_T4B, (uint32_t)init_b, (uint32_t)(init_b >> 32));
	if (*(volatile uint64_t *)(DDR_BASE + OFF_T4B) != init_b) fail(4, 0x20);
	if (mb_cmd(CMD_S2_WRITE_U64, OFF_T4B, (uint32_t)s2_val, (uint32_t)(s2_val >> 32)) != 0) fail(4, 0x21);
	if (*(volatile uint64_t *)(win_base + OFF_T4B) != s2_val) fail(4, 0x22);
	if (*(volatile uint64_t *)(DDR_BASE + OFF_T4B) != init_b) fail(4, 0x23);
	cbo_inval(DDR_BASE + OFF_T4B);
	fence_rw();
	if (*(volatile uint64_t *)(DDR_BASE + OFF_T4B) != s2_val) fail(4, 0x24);

	MB_TEST_PASS = 4;
}

/* ============================================================================
 * Test 5: Dual-hart concurrent random stress (Hart 0 window, Hart 1 normal+MMIO)
 * ============================================================================ */
static void run_test5_hart0(uint64_t win_base) {
	uint32_t num_seeds = MB_NUM_SEEDS;
	uint32_t iters = MB_ITERS;
	uint32_t s;

	for (s = 1; s <= num_seeds; s++) {
		uint32_t i;
		uint64_t rng = 0x9E3779B97F4A7C15ULL ^ ((uint64_t)s * 0xBF58476D1CE4E5B9ULL);

		/* Prepare DDR & enable random stalls */
		if (mb_cmd(CMD_T5_START_SEED, s, 0, 0) != 0) fail(5, 0x01);
		for (i = 0; i < T5_H0_SIZE; i++) golden_h0[i] = 0;
		fence_rw();

		/* Release Hart 1 */
		MB_HART1_DONE = 0;
		fence_rw();
		MB_HART1_GO = s;

		/* Hart 0: random 1/2/4/8B loads & stores to uncached window */
		for (i = 0; i < iters; i++) {
			uint64_t r = xorshift64(&rng);
			uint32_t sz_code = (uint32_t)(r & 3U);
			uint32_t sz = 1U << sz_code;
			uint32_t off = (uint32_t)((r >> 2) & (T5_H0_SIZE - 1U)) & ~(sz - 1U);
			uint32_t is_wr = (uint32_t)((r >> 16) & 1U);
			uint64_t addr = win_base + OFF_T5_H0 + off;

			if (is_wr) {
				uint64_t val = xorshift64(&rng);
				if (sz == 1) {
					*(volatile uint8_t *)addr = (uint8_t)val;
					golden_h0[off] = (uint8_t)val;
				} else if (sz == 2) {
					*(volatile uint16_t *)addr = (uint16_t)val;
					*(uint16_t *)&golden_h0[off] = (uint16_t)val;
				} else if (sz == 4) {
					*(volatile uint32_t *)addr = (uint32_t)val;
					*(uint32_t *)&golden_h0[off] = (uint32_t)val;
				} else {
					*(volatile uint64_t *)addr = val;
					*(uint64_t *)&golden_h0[off] = val;
				}
			} else {
				if (sz == 1) {
					if (*(volatile uint8_t *)addr != golden_h0[off]) fail(5, 0x10);
				} else if (sz == 2) {
					if (*(volatile uint16_t *)addr != *(uint16_t *)&golden_h0[off]) fail(5, 0x11);
				} else if (sz == 4) {
					if (*(volatile uint32_t *)addr != *(uint32_t *)&golden_h0[off]) fail(5, 0x12);
				} else {
					if (*(volatile uint64_t *)addr != *(uint64_t *)&golden_h0[off]) fail(5, 0x13);
				}
			}
		}
		fence_rw();

		/* Wait for Hart 1 to finish this seed */
		while (MB_HART1_DONE != s) {}

		/* Independent C++ DDR scoreboard verification for both harts */
		if (mb_cmd(CMD_T5_VERIFY_SEED, s, 0, 0) != 0) fail(5, 0x20 + s);
	}

	mb_cmd(CMD_T5_STOP_STALLS, 0, 0, 0);
	MB_TEST_PASS = 5;
}

void hart1_main(void) {
	uint32_t last_seed = 0;
	for (;;) {
		uint32_t s = MB_HART1_GO;
		if (s == 0 || s == last_seed) continue;
		last_seed = s;

		uint32_t iters = MB_ITERS;
		uint32_t i;
		uint64_t rng = 0xD1B54A32D192ED03ULL ^ ((uint64_t)s * 0x94D049BB133111EBULL);
		uint32_t sc0_shadow = 0;
		uint32_t sc1_shadow = 0;

		/* Clear shadow & invalidate normal DDR region so we start cleanly from 0 */
		for (i = 0; i < T5_H1_SIZE; i++) golden_h1[i] = 0;
		for (i = 0; i < T5_H1_SIZE; i += 64) {
			cbo_inval(DDR_BASE + OFF_T5_H1 + i);
		}
		SYS_SCRATCH0 = 0;
		SYS_SCRATCH1 = 0;
		fence_rw();

		/* Hart 1: concurrent random normal DDR (75%) + SysRegs MMIO (25%) */
		for (i = 0; i < iters; i++) {
			uint64_t r = xorshift64(&rng);
			if ((r & 3U) == 0U) {
				/* MMIO access to SysRegs */
				uint32_t op = (uint32_t)((r >> 2) & 3U);
				if (op == 0) {
					if (SYS_SOC_ID != 0x4D505331U) fail(5, 0x40);
				} else if (op == 1) {
					uint32_t v = (uint32_t)xorshift64(&rng);
					SYS_SCRATCH0 = v;
					sc0_shadow = v;
				} else if (op == 2) {
					uint32_t v = (uint32_t)xorshift64(&rng);
					SYS_SCRATCH1 = v;
					sc1_shadow = v;
				} else {
					if (SYS_SCRATCH0 != sc0_shadow) fail(5, 0x41);
					if (SYS_SCRATCH1 != sc1_shadow) fail(5, 0x42);
				}
			} else {
				/* Normal cached DDR access */
				uint32_t sz_code = (uint32_t)((r >> 2) & 3U);
				uint32_t sz = 1U << sz_code;
				uint32_t off = (uint32_t)((r >> 4) & (T5_H1_SIZE - 1U)) & ~(sz - 1U);
				uint32_t is_wr = (uint32_t)((r >> 20) & 1U);
				uint64_t addr = DDR_BASE + OFF_T5_H1 + off;

				if (is_wr) {
					uint64_t val = xorshift64(&rng);
					if (sz == 1) {
						*(volatile uint8_t *)addr = (uint8_t)val;
						golden_h1[off] = (uint8_t)val;
					} else if (sz == 2) {
						*(volatile uint16_t *)addr = (uint16_t)val;
						*(uint16_t *)&golden_h1[off] = (uint16_t)val;
					} else if (sz == 4) {
						*(volatile uint32_t *)addr = (uint32_t)val;
						*(uint32_t *)&golden_h1[off] = (uint32_t)val;
					} else {
						*(volatile uint64_t *)addr = val;
						*(uint64_t *)&golden_h1[off] = val;
					}
				} else {
					if (sz == 1) {
						if (*(volatile uint8_t *)addr != golden_h1[off]) fail(5, 0x50);
					} else if (sz == 2) {
						if (*(volatile uint16_t *)addr != *(uint16_t *)&golden_h1[off]) fail(5, 0x51);
					} else if (sz == 4) {
						if (*(volatile uint32_t *)addr != *(uint32_t *)&golden_h1[off]) fail(5, 0x52);
					} else {
						if (*(volatile uint64_t *)addr != *(uint64_t *)&golden_h1[off]) fail(5, 0x53);
					}
				}
			}
		}

		/* Flush Hart 1's normal DDR region so C++ TB can verify all 16 KiB in DDR */
		for (i = 0; i < T5_H1_SIZE; i += 64) {
			cbo_flush(DDR_BASE + OFF_T5_H1 + i);
		}
		fence_rw();
		MB_HART1_DONE = s;
	}
}

/* ============================================================================
 * Test 6: AMO/LR/SC to window -> access faults (7, 7, 5, 7) & DDR unchanged;
 *         normal DDR AMO/LR/SC works as before
 * ============================================================================ */
static void run_test6(uint64_t win_base) {
	const uint64_t orig = 0x123456789ABCDEF0ULL;
	uint64_t waddr = win_base + OFF_T6;
	uint64_t naddr = DDR_BASE + OFF_T6;

	mb_cmd(CMD_WRITE_DDR_U64, OFF_T6, (uint32_t)orig, (uint32_t)(orig >> 32));

	/* amoadd.w to window -> cause 7 */
	(void)try_amoadd_w(waddr, 1U);
	if (!g_trap_taken || g_trap_mcause != 7 || g_trap_mtval != waddr) fail(6, 0x10);
	mb_cmd(CMD_READ_DDR_U64, OFF_T6, 0, 0);
	if (mb_res64() != orig) fail(6, 0x11);

	/* amoadd.d to window -> cause 7 */
	(void)try_amoadd_d(waddr, 1ULL);
	if (!g_trap_taken || g_trap_mcause != 7 || g_trap_mtval != waddr) fail(6, 0x20);
	mb_cmd(CMD_READ_DDR_U64, OFF_T6, 0, 0);
	if (mb_res64() != orig) fail(6, 0x21);

	/* lr.d to window -> cause 5 */
	(void)try_lr_d(waddr);
	if (!g_trap_taken || g_trap_mcause != 5 || g_trap_mtval != waddr) fail(6, 0x30);
	mb_cmd(CMD_READ_DDR_U64, OFF_T6, 0, 0);
	if (mb_res64() != orig) fail(6, 0x31);

	/* sc.d to window -> cause 7 */
	(void)try_sc_d(waddr, 0x55AAULL);
	if (!g_trap_taken || g_trap_mcause != 7 || g_trap_mtval != waddr) fail(6, 0x40);
	mb_cmd(CMD_READ_DDR_U64, OFF_T6, 0, 0);
	if (mb_res64() != orig) fail(6, 0x41);

	/* Normal DDR AMO/LR/SC works as before */
	uint32_t old32 = 0;
	__asm__ volatile ("amoadd.w %0, %1, 0(%2)" : "=r"(old32) : "r"(0x10U), "r"(naddr) : "memory");
	if (old32 != (uint32_t)orig) fail(6, 0x50);

	uint64_t old64 = 0;
	__asm__ volatile ("amoadd.d %0, %1, 0(%2)" : "=r"(old64) : "r"(0x100ULL), "r"(naddr) : "memory");
	if (old64 != (orig + 0x10ULL)) fail(6, 0x51);
	if (*(volatile uint64_t *)naddr != (orig + 0x110ULL)) fail(6, 0x52);

	uint64_t lr_val = 0, sc_res = 1;
	__asm__ volatile ("lr.d %0, 0(%1)" : "=r"(lr_val) : "r"(naddr) : "memory");
	__asm__ volatile ("sc.d %0, %1, 0(%2)" : "=r"(sc_res) : "r"(0xCAFEBABE00001234ULL), "r"(naddr) : "memory");
	if (lr_val != (orig + 0x110ULL) || sc_res != 0) fail(6, 0x53);
	if (*(volatile uint64_t *)naddr != 0xCAFEBABE00001234ULL) fail(6, 0x54);

	MB_TEST_PASS = 6;
}

/* ============================================================================
 * Test 7: Window instruction fetch -> cause 1; satp PTW in window -> access fault;
 *         S0 & S2 accesses to window -> DECERR
 * ============================================================================ */
static void run_test7(uint64_t win_base) {
	uint64_t waddr = win_base + OFF_T7;
	uint64_t orig7 = 0x0000806700008067ULL; /* two 'ret' instructions */

	/* Write valid instructions into DDR at OFF_T7 */
	*(volatile uint64_t *)waddr = orig7;
	fence_rw();
	__asm__ volatile ("fence.i" ::: "memory");

	/* (a) Instruction fetch from window -> cause 1 */
	try_ifetch(waddr);
	if (!g_trap_taken || g_trap_mcause != 1 || g_trap_mtval != waddr) fail(7, 0x10);

	/* (b) Window address as satp page table root -> access fault */
	/* Populate a valid Sv39 root PTE in DDR at OFF_T7_PT (identity 1 GiB leaf at idx 2) */
	for (uint32_t i = 0; i < 512; i++) {
		*(volatile uint64_t *)(win_base + OFF_T7_PT + i * 8U) = 0;
	}
	/* VPN[2] = 2 -> VA 0x8000_0000..0xBFFF_FFFF, PPN = 0x80000 (PA 0x8000_0000), DAGUXWRV = 0xCF */
	*(volatile uint64_t *)(win_base + OFF_T7_PT + 2U * 8U) = ((0x80000ULL << 10) | 0xCFULL);
	fence_rw();

	uint64_t satp_win = (8ULL << 60) | ((win_base + OFF_T7_PT) >> 12);
	__asm__ volatile ("csrw satp, %0; sfence.vma" :: "r"(satp_win) : "memory");

	/* Use MPRV=1, MPP=S (1) to trigger Sv39 data PTW through satp_win -> Load Access Fault (cause 5) */
	uint64_t mstatus_orig;
	__asm__ volatile ("csrr %0, mstatus" : "=r"(mstatus_orig));
	uint64_t mstatus_mprv = (mstatus_orig & ~(3ULL << 11)) | (1ULL << 11) | (1ULL << 17);
	try_ptw_ld(mstatus_mprv, DDR_BASE + OFF_T7, mstatus_orig);
	__asm__ volatile ("csrw satp, zero; sfence.vma" ::: "memory");
	if (!g_trap_taken || g_trap_mcause != 5) fail(7, 0x20);

	/* Also test S-mode instruction fetch with satp_win -> Instruction Access Fault (cause 1) */
	__asm__ volatile ("csrw satp, %0; sfence.vma" :: "r"(satp_win) : "memory");
	try_ptw_smode_ifetch();
	__asm__ volatile ("csrw satp, zero; sfence.vma" ::: "memory");
	if (!g_trap_taken || g_trap_mcause != 1) fail(7, 0x21);

	/* (c) S0 (GPU 512-bit) and S2 (ETH 64-bit) accesses to window -> DECERR (3) */
	if (mb_cmd(CMD_S0_READ_WIN, OFF_T7, 0, 0) != 3) fail(7, 0x30);
	if (mb_cmd(CMD_S0_WRITE_WIN, OFF_T7, 0xBAD0BAD0U, 0xDEADDEADU) != 3) fail(7, 0x31);
	if (mb_cmd(CMD_S2_READ_WIN, OFF_T7, 0, 0) != 3) fail(7, 0x32);
	if (mb_cmd(CMD_S2_WRITE_WIN, OFF_T7, 0xBAD0BAD0U, 0xDEADDEADU) != 3) fail(7, 0x33);
	mb_cmd(CMD_READ_DDR_U64, OFF_T7, 0, 0);
	if (mb_res64() != orig7) fail(7, 0x34);

	MB_TEST_PASS = 7;
}

/* ============================================================================
 * Test 8: DDR SLVERR on window -> load cause 5, store cause 7
 * ============================================================================ */
static void run_test8(uint64_t win_base) {
	uint64_t waddr = win_base + OFF_T8;

	mb_cmd(CMD_SET_DDR_SLVERR, 1, OFF_T8, 0);

	/* Window load -> cause 5, mtval == waddr */
	(void)try_ld(waddr);
	if (!g_trap_taken || g_trap_mcause != 5 || g_trap_mtval != waddr) fail(8, 0x10);

	/* Window store -> cause 7, mtval == waddr */
	try_sd(waddr, 0x12345678ULL);
	if (!g_trap_taken || g_trap_mcause != 7 || g_trap_mtval != waddr) fail(8, 0x20);

	mb_cmd(CMD_SET_DDR_SLVERR, 0, 0, 0);
	MB_TEST_PASS = 8;
}

/* ============================================================================
 * Test 9: Boundaries & CAPS == 0x13
 * ============================================================================ */
static void check_access_fault(uint64_t addr, uint32_t code) {
	(void)try_ld(addr);
	if (!g_trap_taken || g_trap_mcause != 5 || g_trap_mtval != addr) fail(9, code);

	try_sd(addr, 0x55AA55AA55AA55AAULL);
	if (!g_trap_taken || g_trap_mcause != 7 || g_trap_mtval != addr) fail(9, code + 1U);
}

static void run_test9(uint64_t win_base) {
	/* Verify SysRegs CAPS == 0x13 */
	if (SYS_CAPS != 0x00000013U) fail(9, 0x01);

	/* Out-of-bounds edges & 1-bit-flipped neighbors of [35:30]==6'b10_0001 */
	check_access_fault(0x000000083FFFFFF8ULL, 0x10);
	check_access_fault(0x0000000880000000ULL, 0x12);
	check_access_fault(0x0000001080000000ULL, 0x14);
	/* 1-bit-flipped neighbors of 6'b10_0001 */
	check_access_fault(0x0000000040000000ULL, 0x20); /* 6'b00_0001 (PCIe disabled -> DECERR) */
	check_access_fault(0x0000000C40000000ULL, 0x22); /* 6'b11_0001 */
	check_access_fault(0x0000000A40000000ULL, 0x24); /* 6'b10_1001 */
	check_access_fault(0x0000000940000000ULL, 0x26); /* 6'b10_0101 */
	check_access_fault(0x00000008C0000000ULL, 0x28); /* 6'b10_0011 */
	check_access_fault(0x0000000800000000ULL, 0x2A); /* 6'b10_0000 */

	/* Window start (0x8_4000_0000) == DDR offset 0x0000_0000 */
	mb_cmd(CMD_READ_DDR_U64, 0x00000000U, 0, 0);
	uint64_t ddr0_orig = mb_res64();
	if (*(volatile uint64_t *)(win_base + 0x00000000ULL) != ddr0_orig) fail(9, 0x30);
	const uint64_t pat_start = 0xA1B2C3D4E5F60718ULL;
	*(volatile uint64_t *)(win_base + 0x00000000ULL) = pat_start;
	fence_rw();
	mb_cmd(CMD_READ_DDR_U64, 0x00000000U, 0, 0);
	if (mb_res64() != pat_start) fail(9, 0x31);
	if (*(volatile uint64_t *)(win_base + 0x00000000ULL) != pat_start) fail(9, 0x32);
	*(volatile uint64_t *)(win_base + 0x00000000ULL) = ddr0_orig;
	fence_rw();

	/* Window end (0x8_7FFF_FFF8) == DDR offset 0x3FFF_FFF8 */
	const uint64_t pat_end = 0x9988776655443322ULL;
	*(volatile uint64_t *)(win_base + 0x3FFFFFF8ULL) = pat_end;
	fence_rw();
	mb_cmd(CMD_READ_DDR_U64, 0x3FFFFFF8U, 0, 0);
	if (mb_res64() != pat_end) fail(9, 0x40);
	if (*(volatile uint64_t *)(win_base + 0x3FFFFFF8ULL) != pat_end) fail(9, 0x41);

	MB_TEST_PASS = 9;
}

void hart0_main(void) {
	uint64_t win_base = ((uint64_t)MB_WIN_BASE_HI << 32) | (uint64_t)MB_WIN_BASE_LO;
	uint32_t mask = MB_TEST_MASK;

	if (mask & (1U << 1)) run_test1(win_base);
	if (mask & (1U << 2)) run_test2();
	if (mask & (1U << 3)) run_test3(win_base);
	if (mask & (1U << 4)) run_test4(win_base);
	if (mask & (1U << 5)) run_test5_hart0(win_base);
	if (mask & (1U << 6)) run_test6(win_base);
	if (mask & (1U << 7)) run_test7(win_base);
	if (mask & (1U << 8)) run_test8(win_base);
	if (mask & (1U << 9)) run_test9(win_base);

	MB_TEST_DONE = 1;
	for (;;) {}
}
