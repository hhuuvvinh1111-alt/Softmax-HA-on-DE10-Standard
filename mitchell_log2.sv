module mitchell_log2 #(
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int OUT_SHIFT = 3,
	parameter int INT_W = DATA_W - FRAC_W,
	parameter int N_MAX = 32768,
	parameter int D_W = FRAC_W + 1 + $clog2(N_MAX) + OUT_SHIFT,
	parameter int POS_W = $clog2(D_W)
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [D_W - 1:0] i_data,
	output logic o_valid,
	output logic [DATA_W - 1:0] o_data
);
	localparam int D_FRAC_W = FRAC_W + OUT_SHIFT;
	localparam int G_BITS = OUT_SHIFT;
	localparam int WORK_FRAC_W = FRAC_W + G_BITS;
	
	//s1
	logic [POS_W - 1:0] msb_pos;
	logic valid_s1;
	logic [D_W - 1:0] data_s1;
	
	lod #(
	.DATA_W(DATA_W),
	.FRAC_W(D_FRAC_W),
	.N_MAX(N_MAX),
	.D_W(D_W),
	.POS_W(POS_W)
	) u_lod (
	.clk(clk),
	.rst_n(rst_n),
	.i_valid(i_valid),
	.i_stall(i_stall),
	.i_data(i_data),
	.o_valid(valid_s1),
	.msb_pos(msb_pos)
	);
	
	shift_reg #(
	.WIDTH(D_W),
	.DEPTH(1)
	) u_sr1 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(i_data),
	.o_data(data_s1)
	);
	
	//s2
	//logic [FRAC_W - 1:0] k_frac_s2;
	logic [WORK_FRAC_W - 1:0] k_frac_s2;
	logic [INT_W - 1:0] k_int_s2;
	logic valid_s2;
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			k_frac_s2 <= '0;
			k_int_s2 <= '0;
			valid_s2 <= 1'b0;
		end else if (!i_stall) begin
			valid_s2 <= valid_s1;
			if (valid_s1) begin
				//k_int_s2 <= INT_W'(msb_pos - FRAC_W);
				k_int_s2 <= INT_W'($signed({1'b0, msb_pos}) - $signed(D_FRAC_W));
				/*if (msb_pos >= FRAC_W) begin
					k_frac_s2 <= data_s1 >> (msb_pos - FRAC_W);
				end else begin
					k_frac_s2 <= data_s1 << (FRAC_W - msb_pos);
				end*/
				if (msb_pos >= POS_W'(WORK_FRAC_W)) begin
					k_frac_s2 <= WORK_FRAC_W'(data_s1 >> (msb_pos - POS_W'(WORK_FRAC_W)));
				end else begin
					k_frac_s2 <= WORK_FRAC_W'(data_s1 << (POS_W'(WORK_FRAC_W) - msb_pos));
				end
			end
		end
	end
	
	//s3
	logic valid_s3;
	
	//logic [FRAC_W + 2:0] v_s3;
	//logic [FRAC_W - 1:0] k_frac_s3;
	
	logic signed [WORK_FRAC_W + 2:0] v_s3;
	logic [WORK_FRAC_W - 1:0] k_frac_s3;
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			valid_s3 <= 1'b0;
		end else if (!i_stall) begin
			valid_s3 <= valid_s2;
			if (valid_s2) begin
				automatic logic signed [WORK_FRAC_W + 2:0] f_ext = $signed({3'b000, k_frac_s2});
				/*case (k_frac_s2[FRAC_W - 1 -: 3])
					3'd0: v_s3 <= 15'sd0 + (k_frac_s2 >>> 2) + (k_frac_s2 >>> 5) - (k_frac_s2 >>> 8);
					3'd1: v_s3 <= 15'sd35 + (k_frac_s2 >>> 2) - (k_frac_s2 >>> 5) - (k_frac_s2 >>> 7);
					3'd2: v_s3 <= 15'sd107 + (k_frac_s2 >>> 3) + (k_frac_s2 >>> 5) - (k_frac_s2 >>> 6);
					3'd3: v_s3 <= 15'sd226 + (k_frac_s2 >>> 2) - (k_frac_s2 >>> 3) - (k_frac_s2 >>> 4);
					3'd4: v_s3 <= 15'sd402 - (k_frac_s2 >>> 5) + (k_frac_s2 >>> 6) - (k_frac_s2 >>> 7);
					3'd5: v_s3 <= 15'sd642 - (k_frac_s2 >>> 3) + (k_frac_s2 >>> 6) - (k_frac_s2 >>> 7);
					3'd6: v_s3 <= 15'sd955 - (k_frac_s2 >>> 3) - (k_frac_s2 >>> 4) - (k_frac_s2 >>> 5);
					default: v_s3 <= 15'sd1344 - (k_frac_s2 >>> 2) - (k_frac_s2 >>> 4) - (k_frac_s2 >>> 6);
				endcase*/
				case (k_frac_s2[WORK_FRAC_W - 1 -: 3])
					3'd0: v_s3 <= (18'sd0 <<< G_BITS) + (f_ext >>> 2) + (f_ext >>> 5) - (f_ext >>> 8);
					3'd1: v_s3 <= (18'sd35 <<< G_BITS) + (f_ext >>> 2) - (f_ext >>> 5) - (f_ext >>> 7);
					3'd2: v_s3 <= (18'sd107 <<< G_BITS) + (f_ext >>> 3) + (f_ext >>> 5) - (f_ext >>> 6);
					3'd3: v_s3 <= (18'sd226 <<< G_BITS) + (f_ext >>> 2) - (f_ext >>> 3) - (f_ext >>> 4);
					3'd4: v_s3 <= (18'sd402 <<< G_BITS) - (f_ext >>> 5) + (f_ext >>> 6) - (f_ext >>> 7);
					3'd5: v_s3 <= (18'sd642 <<< G_BITS) - (f_ext >>> 3) + (f_ext >>> 6) - (f_ext >>> 7);
					3'd6: v_s3 <= (18'sd955 <<< G_BITS) - (f_ext >>> 3) - (f_ext >>> 4) - (f_ext >>> 5);
					default: v_s3 <= (18'sd1344 <<< G_BITS) - (f_ext >>> 2) - (f_ext >>> 4) - (f_ext >>> 6);
				endcase
			end
		end
	end
	
	shift_reg #(
	.WIDTH(WORK_FRAC_W),
	.DEPTH(1)
	) u_sr2 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(k_frac_s2),
	.o_data(k_frac_s3)
	);
	
	//s4
	logic valid_s4;
	logic [INT_W - 1:0] k_int_s4;
	//logic [DATA_W - 1:0] k_frac_comp_s4;
	logic [WORK_FRAC_W:0] k_frac_comp_s4;
	
	shift_reg #(
	.WIDTH(INT_W),
	.DEPTH(2)
	) u_sr3 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(k_int_s2),
	.o_data(k_int_s4)
	);
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			k_frac_comp_s4 <= '0;
			valid_s4 <= 1'b0;
		end else if (!i_stall) begin
			valid_s4 <= valid_s3;
			if (valid_s3) begin
				//k_frac_comp_s4 <= k_frac_s3 + v_s3;
				automatic logic signed [WORK_FRAC_W + 2:0] sum_frac = $signed({3'b000, k_frac_s3}) + v_s3;
				k_frac_comp_s4 <= (WORK_FRAC_W + 1)'(sum_frac);
			end
		end
	end
	
	//s5
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_data <= '0;
			o_valid <= 1'b0;
		end else if (!i_stall) begin
			o_valid <= valid_s4;
			if (valid_s4) begin
				//o_data <= DATA_W'({k_int_s4, {FRAC_W{1'b0}}}) + k_frac_comp_s4;
				automatic logic [FRAC_W:0] rounded_frac;
				if (G_BITS > 0) begin
					automatic logic [WORK_FRAC_W:0] rnd = (WORK_FRAC_W + 1)'(1) << (G_BITS - 1);
					rounded_frac = (FRAC_W + 1)'((k_frac_comp_s4 + rnd) >> G_BITS);
				end else begin
					rounded_frac = (FRAC_W + 1)'(k_frac_comp_s4);
				end
				
				o_data <= DATA_W'({k_int_s4, {FRAC_W{1'b0}}}) + DATA_W'(rounded_frac);
			end
		end
	end
	
endmodule
	