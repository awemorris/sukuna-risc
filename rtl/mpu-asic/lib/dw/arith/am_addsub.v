/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_addsub (DesignWare wrapper): W-bit adder-subtractor,
 * s = sub ? a - b : a + b, co = carry out of a + (sub ? ~b : b) + sub
 * (1 means no borrow in subtraction). Wraps Synopsys DW01_addsub.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_addsub #(
	parameter W = 32,
	/* verilator lint_off UNUSEDPARAM */
	parameter USE_DSP = 0
	/* verilator lint_on UNUSEDPARAM */
) (
	input wire [W-1:0] a,
	input wire [W-1:0] b,
	input wire sub,
	output wire [W-1:0] s,
	output wire co
);
	wire dw_co;
	DW01_addsub #(
		.width(W)
	) u_dw_addsub (
		.A(a),
		.B(b),
		.CI(1'b0),
		.ADD_SUB(sub),
		.SUM(s),
		.CO(dw_co)
	);
	assign co = sub ? ~dw_co : dw_co;
endmodule

`default_nettype wire
