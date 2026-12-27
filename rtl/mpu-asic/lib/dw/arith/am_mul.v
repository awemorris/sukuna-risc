/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_mul (DesignWare wrapper): AW x BW multiplier, p = a * b.
 * Wraps Synopsys DW02_mult (LAT == 0) and DW_mult_pipe (LAT > 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module am_mul #(
	parameter AW = 18,
	parameter BW = 18,
	parameter SIGNED = 0,
	parameter LAT = 0
) (
	input wire clk,
	input wire en,
	input wire [AW-1:0] a,
	input wire [BW-1:0] b,
	output wire [AW+BW-1:0] p
);
	localparam TC_VAL = (SIGNED != 0) ? 1'b1 : 1'b0;

	generate
	if (LAT == 0) begin : g_c
		wire unused_clk_en = &{1'b0, clk, en};
		DW02_mult #(
			.A_width(AW),
			.B_width(BW)
		) u_dw_mult (
			.A(a),
			.B(b),
			.TC(TC_VAL),
			.PRODUCT(p)
		);
	end else begin : g_p
		DW_mult_pipe #(
			.a_width(AW),
			.b_width(BW),
			.num_stages(LAT + 1),
			.stall_mode(1),
			.rst_mode(0),
			.op_iso_mode(0)
		) u_dw_mult_pipe (
			.clk(clk),
			.rst_n(1'b1),
			.en(en),
			.tc(TC_VAL),
			.a(a),
			.b(b),
			.product(p)
		);
	end
	endgenerate
endmodule

`default_nettype wire
