module max_finder #(
	parameter K_DIM = 32,
	parameter DATA_W = 16
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [K_DIM - 1:0][DATA_W - 1:0] i_data,
	output logic o_valid,
	output logic [DATA_W - 1:0] o_max
);
	localparam int STAGES = $clog2(K_DIM);
	
	logic [STAGES:1][K_DIM - 1:0][DATA_W - 1:0] tree_data;
	logic [STAGES - 1:0] valid_pipe;
	
	//valid signal
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			valid_pipe <= 0;
		end else if (!i_stall) begin
			valid_pipe <= {valid_pipe[STAGES - 2:0], i_valid}; //valid each stage
		end
	end
	
	//max finder tree
	genvar s, i;
	generate
		for (s = 0; s < STAGES; s++) begin: gen_stage 
			localparam int NODES = K_DIM >> (s + 1); //nodes per stage
			for (i = 0; i < NODES; i++) begin: gen_node
				logic signed [DATA_W - 1:0] a, b;
				if (s == 0) begin: g_in
					assign a = i_data[2*i];
					assign b = i_data[2*i + 1];
				end else begin: g_reg
					assign a = tree_data[s][2*i];
					assign b = tree_data[s][2*i+1];
				end
				always_ff @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						tree_data[s + 1][i] <= '0;
					end else if (!i_stall) begin
						tree_data[s + 1][i] <= (a > b) ? a : b;
					end
				end
			end
		end
	endgenerate
	
	assign o_max = tree_data[STAGES][0];
	assign o_valid = valid_pipe[STAGES - 1]; //last stage valid

endmodule
			
	