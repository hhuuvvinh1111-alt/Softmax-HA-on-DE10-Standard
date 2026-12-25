module adder_tree #(
	parameter K_DIM = 32,
	parameter DATA_W = 16
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [K_DIM - 1:0][DATA_W - 1:0] i_data,
	output logic o_valid,
	output logic [DATA_W + $clog2(K_DIM)- 1:0] o_sum
);

	localparam int STAGES = $clog2(K_DIM);
	localparam int SUM_W = DATA_W + STAGES;
	
	logic [STAGES:0][K_DIM - 1:0][SUM_W - 1:0] tree_data;
	logic [STAGES - 1:0] valid_pipe;
	
	//valid signal
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			valid_pipe <= '0;
		end else if (!i_stall) begin
			valid_pipe <= {valid_pipe[STAGES - 2:0], i_valid};
		end
	end
	
	genvar s, i;
	generate 
		for (s = 0; s < STAGES; s++) begin: gen_stage
			localparam int NODES = K_DIM >> (s + 1);
			for (i = 0; i < NODES; i++) begin: gen_node
				logic [SUM_W - 1:0] a, b;
				if (s ==0) begin
					assign a = SUM_W'(i_data[2*i]);
					assign b = SUM_W'(i_data[2*i+1]);
				end else begin
					assign a = tree_data[s][2*i];
					assign b = tree_data[s][2*i+1];
				end
				always_ff @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						tree_data[s + 1][i] <= '0;
					end else if (!i_stall) begin
						tree_data[s + 1][i] <= a + b;
					end
				end
			end
		end
	endgenerate
	
	assign o_sum = tree_data[STAGES][0];
	assign o_valid = valid_pipe[STAGES - 1];
	
endmodule
			
	