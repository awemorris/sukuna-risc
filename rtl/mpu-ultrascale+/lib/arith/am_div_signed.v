/*
 * Amaterrace GPU / Sukuna MPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_div_signed: UltraScale+-optimized W-bit signed/unsigned integer divider.
 * Non-restoring iteration (1 quotient bit per cycle) using am_addsub of W+2 bits
 * with no restoring MUX on the critical path (single CARRY8 chain per cycle).
 *
 * Handshake & semantics (RISC-V M-extension compliant):
 *   - start (1 cycle while !busy): captures signed_mode, a (dividend), b (divisor).
 *   - flush (synchronous): aborts any in-flight division back to S_IDLE, clears
 *     busy and done.
 *   - Divide-by-zero (b == 0): 1-cycle early exit with q = {W{1'b1}}, r = a,
 *     div_by_zero = 1.
 *   - Signed overflow (signed_mode && a == INT_MIN && b == -1): 1-cycle early
 *     exit with q = INT_MIN, r = 0, div_by_zero = 0.
 *   - Normal division: W iterations in S_CALC plus 1-2 cycles of remainder
 *     correction / sign restoration (strictly one carry chain per cycle), then
 *     done pulses for 1 cycle with registered q, r, and div_by_zero = 0.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_div_signed #(
	parameter W = 64
) (
	input  wire         clk,
	input  wire         rst_n,
	input  wire         flush,
	input  wire         start,
	input  wire         signed_mode,
	input  wire [W-1:0] a,
	input  wire [W-1:0] b,
	output reg          busy,
	output reg          done,
	output reg  [W-1:0] q,
	output reg  [W-1:0] r,
	output reg          div_by_zero
);
	localparam integer CW = (W <= 2)  ? 1 :
	                        (W <= 4)  ? 2 :
	                        (W <= 8)  ? 3 :
	                        (W <= 16) ? 4 :
	                        (W <= 32) ? 5 :
	                        (W <= 64) ? 6 : 7;

	localparam integer  CNT_INIT_INT = W - 1;
	localparam [CW-1:0] CNT_INIT     = CNT_INIT_INT[CW-1:0];
	localparam [W-1:0]  INT_MIN      = {1'b1, {(W-1){1'b0}}};
	localparam [W-1:0]  ALL_ONES     = {W{1'b1}};

	localparam [1:0] S_IDLE = 2'd0;
	localparam [1:0] S_CALC = 2'd1;
	localparam [1:0] S_CORR = 2'd2;
	localparam [1:0] S_SIGN = 2'd3;

	/* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
	reg [1:0]    state;
	reg [W+1:0]  rem;	/* W+2 bits signed partial remainder */
	reg [W-1:0]  quo;	/* remaining dividend bits, then unsigned quotient */
	reg [W-1:0]  div;	/* unsigned divisor magnitude */
	reg [CW-1:0] cnt;
	reg          neg_quo;
	reg          neg_rem;

	/* Input classification & magnitude conversion (single CARRY8 chain) */
	wire is_div_zero = (b == {W{1'b0}});
	wire is_ovf      = signed_mode && (a == INT_MIN) && (b == ALL_ONES);
	wire a_is_neg    = signed_mode && a[W-1];
	wire b_is_neg    = signed_mode && b[W-1];

	wire [W-1:0] neg_a;
	wire [W-1:0] neg_b;
	wire neg_a_bo_u, neg_b_bo_u;
	am_sub #(.W(W)) u_neg_a (
		.a({W{1'b0}}), .b(a), .bi(1'b0), .d(neg_a), .bo(neg_a_bo_u)
	);
	am_sub #(.W(W)) u_neg_b (
		.a({W{1'b0}}), .b(b), .bi(1'b0), .d(neg_b), .bo(neg_b_bo_u)
	);

	wire [W-1:0] abs_a = a_is_neg ? neg_a : a;
	wire [W-1:0] abs_b = b_is_neg ? neg_b : b;

	/* Non-restoring step: trial = {rem[W:0], quo[W-1]} +/- div */
	wire [W+1:0] trial = {rem[W:0], quo[W-1]};
	wire [W+1:0] next_rem;
	wire step_co_u;
	am_addsub #(.W(W + 2)) u_step (
		.a  (trial),
		.b  ({2'b00, div}),
		.sub(!rem[W+1]),
		.s  (next_rem),
		.co (step_co_u)
	);

	/* Step counter decrement */
	wire [CW-1:0] next_cnt;
	wire cnt_bo_u;
	am_sub #(.W(CW)) u_cnt_dec (
		.a  (cnt),
		.b  ({{(CW-1){1'b0}}, 1'b1}),
		.bi (1'b0),
		.d  (next_cnt),
		.bo (cnt_bo_u)
	);

	/* Final remainder correction (if partial remainder < 0) */
	wire [W-1:0] rem_corr;
	wire corr_co_u;
	am_add #(.W(W)) u_rem_corr (
		.a  (rem[W-1:0]),
		.b  (div),
		.ci (1'b0),
		.s  (rem_corr),
		.co (corr_co_u)
	);

	/* Final sign negation (single CARRY8 chain each) */
	wire [W-1:0] quo_neg;
	wire [W-1:0] rem_neg;
	wire qn_bo_u, rn_bo_u;
	am_sub #(.W(W)) u_quo_neg (
		.a({W{1'b0}}), .b(quo), .bi(1'b0), .d(quo_neg), .bo(qn_bo_u)
	);
	am_sub #(.W(W)) u_rem_neg (
		.a({W{1'b0}}), .b(rem[W-1:0]), .bi(1'b0), .d(rem_neg), .bo(rn_bo_u)
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state       <= S_IDLE;
			busy        <= 1'b0;
			done        <= 1'b0;
			q           <= {W{1'b0}};
			r           <= {W{1'b0}};
			div_by_zero <= 1'b0;
			rem         <= {(W+2){1'b0}};
			quo         <= {W{1'b0}};
			div         <= {W{1'b0}};
			cnt         <= {CW{1'b0}};
			neg_quo     <= 1'b0;
			neg_rem     <= 1'b0;
		end else if (flush) begin
			state       <= S_IDLE;
			busy        <= 1'b0;
			done        <= 1'b0;
			div_by_zero <= 1'b0;
		end else begin
			done <= 1'b0;

			case (state)
				S_IDLE: begin
					if (start && !busy) begin
						if (is_div_zero) begin
							q           <= ALL_ONES;
							r           <= a;
							div_by_zero <= 1'b1;
							done        <= 1'b1;
							busy        <= 1'b0;
							state       <= S_IDLE;
						end else if (is_ovf) begin
							q           <= INT_MIN;
							r           <= {W{1'b0}};
							div_by_zero <= 1'b0;
							done        <= 1'b1;
							busy        <= 1'b0;
							state       <= S_IDLE;
						end else begin
							rem         <= {(W+2){1'b0}};
							quo         <= abs_a;
							div         <= abs_b;
							cnt         <= CNT_INIT;
							neg_quo     <= a_is_neg ^ b_is_neg;
							neg_rem     <= a_is_neg;
							div_by_zero <= 1'b0;
							busy        <= 1'b1;
							state       <= S_CALC;
						end
					end
				end

				S_CALC: begin
					rem <= next_rem;
					quo <= {quo[W-2:0], !next_rem[W+1]};
					cnt <= next_cnt;
					if (cnt == {CW{1'b0}})
						state <= S_CORR;
				end

				S_CORR: begin
					q <= neg_quo ? quo_neg : quo;
					if (!neg_rem) begin
						r     <= rem[W+1] ? rem_corr : rem[W-1:0];
						done  <= 1'b1;
						busy  <= 1'b0;
						state <= S_IDLE;
					end else if (!rem[W+1]) begin
						r     <= rem_neg;
						done  <= 1'b1;
						busy  <= 1'b0;
						state <= S_IDLE;
					end else begin
						rem   <= {2'b00, rem_corr};
						state <= S_SIGN;
					end
				end

				S_SIGN: begin
					r     <= rem_neg;
					done  <= 1'b1;
					busy  <= 1'b0;
					state <= S_IDLE;
				end
			endcase
		end
	end

	wire unused_ok = &{1'b0, neg_a_bo_u, neg_b_bo_u, step_co_u, cnt_bo_u, corr_co_u, qn_bo_u, rn_bo_u};
endmodule

`default_nettype wire
