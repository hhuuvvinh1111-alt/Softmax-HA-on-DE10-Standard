module shift_reg #(
	parameter int WIDTH = 1,
	parameter int DEPTH = 1
)(
	input logic clk,
	input logic rst_n,
	input logic i_stall,
	input logic [WIDTH - 1:0] i_data,
	output logic [WIDTH - 1:0] o_data
);
	generate 
		if (DEPTH == 0) begin: bypass
			assign o_data = i_data;
		end else begin: g_sr
			logic [DEPTH - 1:0][WIDTH - 1:0] sr;
			always_ff @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					sr <= '0;
				end else if (!i_stall) begin
					sr[0] <= i_data;
					for (int i = 1; i < DEPTH; i++) begin
						sr[i] <= sr[i - 1];
					end
				end
			end
			assign o_data = sr[DEPTH - 1];
		end
	endgenerate
endmodule