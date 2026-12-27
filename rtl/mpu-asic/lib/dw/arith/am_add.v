/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_add (DesignWare wrapper): W-bit adder with carry in and out,
 * {co, s} = a + b + ci. Wraps Synopsys DW01_add.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_add #(
	parameter W = 32,
	/* verilator lint_off UNUSEDPARAM */
	parameter USE_DSP = 0
	/* verilator lint_on UNUSEDPARAM */
) (
	input wire [W-1:0] a,
	input wire [W-1:0] b,
	input wire ci,
	output wire [W-1:0] s,
	output wire co
);
	DW01_add #(
		.width(W)
	) u_dw_add (
		.A(a),
		.B(b),
		.CI(ci),
		.SUM(s),
		.CO(co)
	);
endmodule

`default_nettype wire
