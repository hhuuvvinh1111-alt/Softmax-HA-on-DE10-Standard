module block_processor #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int OUT_SHIFT = 3
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [K_DIM - 1:0][DATA_W - 1:0] i_data,
	output logic o_valid_m,
	output logic o_valid_d,
	output logic [DATA_W - 1:0] o_m_block,
	output logic [DATA_W + $clog2(K_DIM) - 1:0] o_d_block
);
	//delay
	localparam int M_DELAY = $clog2(K_DIM);
	
	//z width
	localparam int Z_W = DATA_W + 1; // x_i - x_max need 1 more bit
	
	logic m_valid;
	logic signed [DATA_W - 1:0] m_block; //max of block
	logic signed [DATA_W - 1:0] m_floor;
	
	//find max
	max_finder #(
	.K_DIM(K_DIM),
	.DATA_W(DATA_W)
	) u_max_finder (
	.clk(clk),
	.rst_n(rst_n),
	.i_valid(i_valid),
	.i_stall(i_stall),
	.i_data(i_data),
	.o_valid(m_valid),
	.o_max(m_block)
	);
	
	assign m_floor = {m_block[DATA_W - 1:FRAC_W], {FRAC_W{1'b0}}};
	
	//shift reg for delay
	logic [K_DIM - 1:0][DATA_W - 1:0] delayed_data;
	
	shift_reg #(
	.WIDTH(K_DIM * DATA_W),
	.DEPTH(M_DELAY)
	) u_sr (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(i_data),
	.o_data(delayed_data)
	);
	
	//data for minus step
	logic signed [K_DIM- 1:0][Z_W - 1:0] z;
	logic sub_valid;
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			z <= '0;
			sub_valid <= '0;
		end else if (!i_stall) begin
			sub_valid <= m_valid;
			if (m_valid) begin
				for (int i = 0; i < K_DIM; i++) begin
					z[i] <= $signed(delayed_data[i]) - $signed(m_floor);
				end
			end
		end
	end
	
	//2^z
	logic [K_DIM - 1:0][DATA_W - 1:0] exp_data;
	logic exp_valid;
	
	mitchell_exp2_array #(
	.K_DIM(K_DIM),
	.DATA_W(DATA_W),
	.Z_W(DATA_W + 1),
	.FRAC_W(FRAC_W),
	.OUT_SHIFT(OUT_SHIFT)
	) u_mitchell_exp2_array (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_valid(sub_valid),
	.i_z(z),
	.o_valid(exp_valid),
	.o_exp(exp_data)	
	);

	
	//adder
	adder_tree #(
		.K_DIM(K_DIM),
		.DATA_W(DATA_W)
	) u_adder_tree (
		.clk(clk),
		.rst_n(rst_n),
		.i_valid(exp_valid),
		.i_stall(i_stall),
		.i_data(exp_data),
		.o_valid(o_valid_d),
		.o_sum(o_d_block)
	);
	
	assign o_valid_m = m_valid;
	assign o_m_block = m_floor;
	
endmodule
	
	