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

/* DDR offsets for Tests 1-5 (well above code/data/stacks) */
#define OFF_T1   0x00100000U
#define OFF_T2A  0x00101000U
#define OFF_T2B  0x00102000U
#define OFF_T3   0x00103000U
#define OFF_T4A  0x00104000U
#define OFF_T4B  0x00105000U
#define OFF_T5_H0 0x00200000U /* 4 KiB window region for Hart 0 */
#define OFF_T5_H1 0x00300000U /* 16 KiB normal DDR region for Hart 1 */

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

void hart0_main(void) {
	uint64_t win_base = ((uint64_t)MB_WIN_BASE_HI << 32) | (uint64_t)MB_WIN_BASE_LO;
	uint32_t mask = MB_TEST_MASK;

	if (mask & (1U << 1)) run_test1(win_base);
	if (mask & (1U << 2)) run_test2();
	if (mask & (1U << 3)) run_test3(win_base);
	if (mask & (1U << 4)) run_test4(win_base);
	if (mask & (1U << 5)) run_test5_hart0(win_base);

	MB_TEST_DONE = 1;
	for (;;) {}
}
