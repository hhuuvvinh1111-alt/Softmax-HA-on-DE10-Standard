module pass2_top #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int FRAC_O_W = 15,
	parameter int INT_W = DATA_W - FRAC_W,
	parameter int N_MAX = 32768,
	parameter int D_W = FRAC_W + 1 + $clog2(N_MAX),
	parameter int POS_W = $clog2(D_W)
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic signed [K_DIM - 1:0][DATA_W - 1:0] i_data,
	input logic signed [DATA_W - 1:0] i_m_final,
	input logic [D_W - 1:0] i_d_final,
	output logic o_valid,
	output logic [K_DIM -1:0][DATA_W - 1:0] o_data //q1.15
);
	localparam int LOG_LAT = 5;
	
	//s1
	logic signed [K_DIM - 1:0][DATA_W - 1:0] data_s1;
	logic signed [DATA_W - 1:0] m_final_s1;
	logic [DATA_W - 1:0] k_s1;
	logic valid_s1;
	
	shift_reg #(
	.WIDTH(DATA_W*K_DIM),
	.DEPTH(LOG_LAT)
	) u_sr1 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(i_data),
	.o_data(data_s1)
	);
	
	shift_reg #(
	.WIDTH(DATA_W),
	.DEPTH(LOG_LAT)
	) u_sr2 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(i_m_final),
	.o_data(m_final_s1)
	);
	
	mitchell_log2 #(
	.DATA_W(DATA_W),
	.FRAC_W(FRAC_W),
	.OUT_SHIFT(3),
	.INT_W(INT_W),
	.N_MAX(N_MAX),
	.D_W(D_W),
	.POS_W(POS_W)
	) u_mitchell_log2 (
	.clk(clk),
	.rst_n(rst_n),
	.i_valid(i_valid),
	.i_stall(i_stall),
	.i_data(i_d_final),
	.o_valid(valid_s1),
	.o_data(k_s1)
	);
	
	//s2
	logic signed [K_DIM - 1:0][DATA_W + 1:0] s_s2;
	logic valid_s2;
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			valid_s2 <= 1'b0;
			s_s2 <= '0;
		end else if (!i_stall) begin
			valid_s2 <= valid_s1;
			if (valid_s1) begin
				for (int i = 0; i < K_DIM; i++) begin
					s_s2[i] <= $signed(data_s1[i]) - m_final_s1 - $signed({1'b0, k_s1});
				end
			end
		end
	end
	
	//s3
	logic [K_DIM - 1:0][DATA_W - 1:0] exp2_s3;
	logic valid_s3;
	
	mitchell_exp2_array #(
	.K_DIM(K_DIM),
	.DATA_W(DATA_W),
	.Z_W(DATA_W + 2),
	.FRAC_W(FRAC_W),
	.OUT_SHIFT(FRAC_O_W - FRAC_W)
	) u_mitchell_exp2_array (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_valid(valid_s2),
	.i_z(s_s2),
	.o_valid(valid_s3),
	.o_exp(exp2_s3)
	);
	
	always_comb begin
		o_valid = valid_s3;
		o_data = exp2_s3;
	end
endmodule
	
	