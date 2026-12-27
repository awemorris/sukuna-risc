/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_ram_dist: UltraScale+ Distributed RAM (SLICEM LUTRAM: RAM64M8 / RAM64X1D).
 *
 * Synchronous write, asynchronous (PIPE = 0) or registered (PIPE = 1) read.
 * Supports read enable (re), async active-low reset for registered output
 * (rst_n when PIPE = 1), optional same-cycle write-to-read forwarding
 * (FWD_WRITE = 1), and optional simulation/bitstream zero-initialization
 * (INIT_ZERO = 1).
 */

`timescale 1ns / 1ps
`default_nettype none


module am_ram_dist #(
	parameter W = 32,
	parameter ADDR_W = 5,
	parameter DEPTH = 1 << ADDR_W,
	parameter PIPE = 0,	/* 0: combinational asynchronous read, 1: registered read */
	parameter FWD_WRITE = 0,/* 1: same-cycle write-to-read forwarding */
	parameter INIT_ZERO = 0	/* 1: initialize array to zero */
) (
	input wire clk,
	input wire rst_n,
	/* Write port */
	input wire we,
	input wire [ADDR_W-1:0] waddr,
	input wire [W-1:0] wdata,
	/* Read port */
	input wire re,
	input wire [ADDR_W-1:0] raddr,
	output wire [W-1:0] rdata
);
	(* ram_style = "distributed" *)
	/* synthesis syn_ramstyle = "distributed" */
	reg [W-1:0] mem [0:DEPTH-1];

	generate
	if (INIT_ZERO != 0) begin : g_init
		integer init_i;
		initial begin
			for (init_i = 0; init_i < DEPTH; init_i = init_i + 1)
				mem[init_i] = {W{1'b0}};
		end
	end
	endgenerate

	always @(posedge clk) begin
		if (we)
			mem[waddr] <= wdata;
	end

	wire [W-1:0] rd_mux;
	generate
	if (FWD_WRITE != 0) begin : g_fwd
		assign rd_mux = (we && (waddr == raddr)) ? wdata : mem[raddr];
	end else begin : g_nofwd
		assign rd_mux = mem[raddr];
	end

	if (PIPE != 0) begin : g_pipe
		reg [W-1:0] rdata_reg;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				rdata_reg <= {W{1'b0}};
			else if (re)
				rdata_reg <= rd_mux;
		end
		assign rdata = rdata_reg;
	end else begin : g_async
		assign rdata = rd_mux;
		wire unused_ok = &{1'b0, rst_n, re};
	end
	endgenerate
endmodule

`default_nettype wire
