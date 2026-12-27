/* SPDX-License-Identifier: Zlib */
/* Copyright (C) 2026 Awe Morris */

/*
 * Rows of RV64FD instruction checks.
 *
 * A row is one instruction with one rounding mode.  fp_row_run() executes it on
 * a reproducible sequence of operands and returns a hash of the 64-bit results
 * and the exception flags.  The same rows run on the RTL and on a reference
 * (qemu), and the hashes must be equal.
 */

#ifndef FP_ROWS_H
#define FP_ROWS_H

#include <stdint.h>

struct fp_row {
	const char *name;
	uint64_t (*fn)(uint64_t a, uint64_t b, uint64_t c, uint64_t *flags);
	char kind;	/* 'd', 's': FP operands, 'i': integer operand */
	int frm;	/* value for frm, or -1 to rotate it (dynamic rounding) */
};

/* Every function clears the flags, executes one instruction and reads them. */
#define FP_FN(id, load, insn, store) \
static __attribute__((noinline)) uint64_t id(uint64_t a, uint64_t b, \
    uint64_t c, uint64_t *flags) \
{ \
	uint64_t r, f; \
	__asm__ volatile(load "\n fsflags x0\n " insn "\n frflags %1\n " store \
	    : "=&r"(r), "=&r"(f) : "r"(a), "r"(b), "r"(c) \
	    : "ft0", "ft1", "ft2", "ft3"); \
	*flags = f; \
	return r; \
}

#define FP_LD	"fmv.d.x ft1,%2\n fmv.d.x ft2,%3\n fmv.d.x ft3,%4"
#define FP_X	"fmv.x.d %0,ft0"
#define FP_NOP	"nop"

/* One instruction in the five static rounding modes and in the dynamic one. */
#define FP_RM(id, load, insn, store) \
	FP_FN(id##_rne, load, insn ",rne", store) \
	FP_FN(id##_rtz, load, insn ",rtz", store) \
	FP_FN(id##_rdn, load, insn ",rdn", store) \
	FP_FN(id##_rup, load, insn ",rup", store) \
	FP_FN(id##_rmm, load, insn ",rmm", store) \
	FP_FN(id##_dyn, load, insn ",dyn", store)

/* frm holds another mode than the static one, so that a mix-up shows. */
#define FP_RM_ROWS(id, kind) \
	{ #id "_rne", id##_rne, kind, 1 }, { #id "_rtz", id##_rtz, kind, 2 }, \
	{ #id "_rdn", id##_rdn, kind, 3 }, { #id "_rup", id##_rup, kind, 4 }, \
	{ #id "_rmm", id##_rmm, kind, 0 }, { #id "_dyn", id##_dyn, kind, -1 }

#define FP_ARITH(f) \
	FP_RM(fadd_##f, FP_LD, "fadd." #f " ft0,ft1,ft2", FP_X) \
	FP_RM(fsub_##f, FP_LD, "fsub." #f " ft0,ft1,ft2", FP_X) \
	FP_RM(fmul_##f, FP_LD, "fmul." #f " ft0,ft1,ft2", FP_X) \
	FP_RM(fdiv_##f, FP_LD, "fdiv." #f " ft0,ft1,ft2", FP_X) \
	FP_RM(fsqrt_##f, FP_LD, "fsqrt." #f " ft0,ft1", FP_X) \
	FP_RM(fmadd_##f, FP_LD, "fmadd." #f " ft0,ft1,ft2,ft3", FP_X) \
	FP_RM(fmsub_##f, FP_LD, "fmsub." #f " ft0,ft1,ft2,ft3", FP_X) \
	FP_RM(fnmsub_##f, FP_LD, "fnmsub." #f " ft0,ft1,ft2,ft3", FP_X) \
	FP_RM(fnmadd_##f, FP_LD, "fnmadd." #f " ft0,ft1,ft2,ft3", FP_X) \
	FP_RM(fcvt_w_##f, FP_LD, "fcvt.w." #f " %0,ft1", FP_NOP) \
	FP_RM(fcvt_wu_##f, FP_LD, "fcvt.wu." #f " %0,ft1", FP_NOP) \
	FP_RM(fcvt_l_##f, FP_LD, "fcvt.l." #f " %0,ft1", FP_NOP) \
	FP_RM(fcvt_lu_##f, FP_LD, "fcvt.lu." #f " %0,ft1", FP_NOP) \
	FP_RM(fcvt_##f##_l, FP_NOP, "fcvt." #f ".l ft0,%2", FP_X) \
	FP_RM(fcvt_##f##_lu, FP_NOP, "fcvt." #f ".lu ft0,%2", FP_X) \
	FP_FN(fmin_##f, FP_LD, "fmin." #f " ft0,ft1,ft2", FP_X) \
	FP_FN(fmax_##f, FP_LD, "fmax." #f " ft0,ft1,ft2", FP_X) \
	FP_FN(fsgnj_##f, FP_LD, "fsgnj." #f " ft0,ft1,ft2", FP_X) \
	FP_FN(fsgnjn_##f, FP_LD, "fsgnjn." #f " ft0,ft1,ft2", FP_X) \
	FP_FN(fsgnjx_##f, FP_LD, "fsgnjx." #f " ft0,ft1,ft2", FP_X) \
	FP_FN(feq_##f, FP_LD, "feq." #f " %0,ft1,ft2", FP_NOP) \
	FP_FN(flt_##f, FP_LD, "flt." #f " %0,ft1,ft2", FP_NOP) \
	FP_FN(fle_##f, FP_LD, "fle." #f " %0,ft1,ft2", FP_NOP) \
	FP_FN(fclass_##f, FP_LD, "fclass." #f " %0,ft1", FP_NOP)

#define FP_ARITH_ROWS(f, kind) \
	FP_RM_ROWS(fadd_##f, kind), FP_RM_ROWS(fsub_##f, kind), \
	FP_RM_ROWS(fmul_##f, kind), FP_RM_ROWS(fdiv_##f, kind), \
	FP_RM_ROWS(fsqrt_##f, kind), FP_RM_ROWS(fmadd_##f, kind), \
	FP_RM_ROWS(fmsub_##f, kind), FP_RM_ROWS(fnmsub_##f, kind), \
	FP_RM_ROWS(fnmadd_##f, kind), FP_RM_ROWS(fcvt_w_##f, kind), \
	FP_RM_ROWS(fcvt_wu_##f, kind), FP_RM_ROWS(fcvt_l_##f, kind), \
	FP_RM_ROWS(fcvt_lu_##f, kind), FP_RM_ROWS(fcvt_##f##_l, 'i'), \
	FP_RM_ROWS(fcvt_##f##_lu, 'i'), \
	{ "fmin_" #f, fmin_##f, kind, 0 }, { "fmax_" #f, fmax_##f, kind, 0 }, \
	{ "fsgnj_" #f, fsgnj_##f, kind, 0 }, \
	{ "fsgnjn_" #f, fsgnjn_##f, kind, 0 }, \
	{ "fsgnjx_" #f, fsgnjx_##f, kind, 0 }, \
	{ "feq_" #f, feq_##f, kind, 0 }, { "flt_" #f, flt_##f, kind, 0 }, \
	{ "fle_" #f, fle_##f, kind, 0 }, { "fclass_" #f, fclass_##f, kind, 0 }

FP_ARITH(d)
FP_ARITH(s)
FP_RM(fcvt_s_w, FP_NOP, "fcvt.s.w ft0,%2", FP_X)
FP_RM(fcvt_s_wu, FP_NOP, "fcvt.s.wu ft0,%2", FP_X)
FP_FN(fcvt_d_w, FP_NOP, "fcvt.d.w ft0,%2", FP_X)
FP_FN(fcvt_d_wu, FP_NOP, "fcvt.d.wu ft0,%2", FP_X)
FP_RM(fcvt_s_d, FP_LD, "fcvt.s.d ft0,ft1", FP_X)
FP_FN(fcvt_d_s, FP_LD, "fcvt.d.s ft0,ft1", FP_X)
FP_FN(fmv_x_w, FP_LD, "fmv.x.w %0,ft1", FP_NOP)
FP_FN(fmv_x_d, FP_LD, "fmv.x.d %0,ft1", FP_NOP)
FP_FN(fmv_w_x, FP_NOP, "fmv.w.x ft0,%2", FP_X)
FP_FN(fmv_d_x, FP_NOP, "fmv.d.x ft0,%2", FP_X)

static const struct fp_row fp_rows[] = {
	FP_ARITH_ROWS(d, 'd'),
	FP_ARITH_ROWS(s, 's'),
	FP_RM_ROWS(fcvt_s_w, 'i'), FP_RM_ROWS(fcvt_s_wu, 'i'),
	{ "fcvt_d_w", fcvt_d_w, 'i', 0 }, { "fcvt_d_wu", fcvt_d_wu, 'i', 0 },
	FP_RM_ROWS(fcvt_s_d, 'd'), { "fcvt_d_s", fcvt_d_s, 's', 0 },
	{ "fmv_x_w", fmv_x_w, 's', 0 }, { "fmv_x_d", fmv_x_d, 'd', 0 },
	{ "fmv_w_x", fmv_w_x, 'i', 0 }, { "fmv_d_x", fmv_d_x, 'i', 0 },
};

#define FP_NROWS	(sizeof(fp_rows) / sizeof(fp_rows[0]))

static const uint64_t fp_edge_d[] = {
	0x0000000000000000, 0x0000000000000001, 0x000fffffffffffff,
	0x0010000000000000, 0x0010000000000001, 0x3ca0000000000000,
	0x3fdfffffffffffff, 0x3fe0000000000000, 0x3fe0000000000001,
	0x3fefffffffffffff, 0x3ff0000000000000, 0x3ff0000000000001,
	0x3ff8000000000000, 0x4004000000000000, 0x41dfffffffc00000,
	0x41dfffffffe00000, 0x41e0000000000000, 0x41efffffffe00000,
	0x41effffffff00000, 0x41f0000000000000, 0x43dfffffffffffff,
	0x43e0000000000000, 0x43efffffffffffff, 0x43f0000000000000,
	0x380fffffe0000000, 0x36a0000000000000, 0x47efffffe0000000,
	0x47efffffefffffff, 0x47effffff0000000, 0x7fefffffffffffff,
	0x7ff0000000000000, 0x7ff0000000000001, 0x7ff8000000000000,
	0x7fffffffffffffff,
};

static const uint32_t fp_edge_s[] = {
	0x00000000, 0x00000001, 0x007fffff, 0x00800000, 0x00800001,
	0x33800000, 0x3effffff, 0x3f000000, 0x3f000001, 0x3f7fffff,
	0x3f800000, 0x3f800001, 0x3fc00000, 0x40200000, 0x4effffff,
	0x4f000000, 0x4f7fffff, 0x4f800000, 0x5effffff, 0x5f000000,
	0x5f7fffff, 0x5f800000, 0x7f7fffff, 0x7f800000, 0x7f800001,
	0x7fc00000, 0x7fffffff,
};

static const uint64_t fp_edge_i[] = {
	0, 1, 2, 5, 0x7fffffff, 0x80000000, 0x80000001, 0xffffffff,
	0x100000000, 0x1000001, 0x1000003, 0x1ffffffffffffff,
	0x20000000000001, 0x20000000000003, 0x7fffffffffffffff,
	0x8000000000000000, 0x8000000000000001, 0xffffffff80000000,
	0xffffffff7fffffff, 0xfffffffffffffc00, 0xfffffffffffffbff,
	0xffffffffffffff9c, 0xffffffffffffffff, 25446000000,
};

#define FP_COUNT(t)	(sizeof(t) / sizeof((t)[0]))

static uint64_t
fp_random(uint64_t *state)
{
	uint64_t x = *state;

	x ^= x << 13;
	x ^= x >> 7;
	x ^= x << 17;
	*state = x;
	return x * 0x9e3779b97f4a7c15;
}

/* An operand: half edge values, the rest random; near is a close partner. */
static uint64_t
fp_operand(char kind, uint64_t *state, uint64_t near)
{
	uint64_t pick = fp_random(state);
	uint64_t value = fp_random(state);
	unsigned how = (unsigned)(pick & 15);

	pick >>= 8;
	if (kind == 'i') {
		if (how < 8)
			return fp_edge_i[pick % FP_COUNT(fp_edge_i)];
		return (uint64_t)((int64_t)value >> (pick & 63));
	}
	if (kind == 'd') {
		if (how < 8)
			return fp_edge_d[pick % FP_COUNT(fp_edge_d)] | (value & (1ULL << 63));
		if (how < 11)
			return near ^ (value & 0x8000000000000007);
		if (how < 14)
			return (value & 0x800fffffffffffff) | ((0x3e0 + (pick & 63)) << 52);
		return value;
	}

	/* A single is NaN-boxed; now and then it is not, and must read as NaN. */
	if (how < 8)
		value = fp_edge_s[pick % FP_COUNT(fp_edge_s)] | (value & 0x80000000);
	else if (how < 11)
		value = near ^ (value & 0x80000007);
	else if (how < 14)
		value = (value & 0x807fffff) | ((0x60 + (pick & 63)) << 23);
	value &= 0xffffffff;
	if ((pick >> 32 & 31) == 0)
		return value | 0x3ff0000000000000;
	return value | 0xffffffff00000000;
}

/* Runs one row; report, when given, receives every item. */
static uint64_t
fp_row_run(const struct fp_row *row, uint64_t seed, unsigned count,
    void (*report)(const uint64_t item[5]))
{
	uint64_t state = seed * 0x100000001b3 | 1;
	uint64_t hash = 0xcbf29ce484222325;
	uint64_t item[5];
	uint64_t saved;
	unsigned i;

	__asm__ volatile("frcsr %0" : "=r"(saved));
	for (i = 0; i < count; i++) {
		uint64_t frm = row->frm < 0 ? i % 5 : (uint64_t)row->frm;

		item[0] = fp_operand(row->kind, &state, 0);
		item[1] = fp_operand(row->kind, &state, item[0]);
		item[2] = fp_operand(row->kind, &state, item[1]);
		__asm__ volatile("fsrm x0,%0" : : "r"(frm));
		item[3] = row->fn(item[0], item[1], item[2], &item[4]);
		hash = (hash ^ item[3]) * 0x100000001b3;
		hash = (hash ^ (hash >> 29) ^ item[4]) * 0x100000001b3;
		if (report != 0)
			report(item);
	}
	__asm__ volatile("fscsr x0,%0" : : "r"(saved));
	return hash;
}

#endif
