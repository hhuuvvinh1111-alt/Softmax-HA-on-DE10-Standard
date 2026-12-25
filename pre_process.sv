module pre_process #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [K_DIM - 1:0][DATA_W - 1:0] i_data,
	output logic o_valid,
	output logic [K_DIM - 1:0][DATA_W - 1:0] o_data
);
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_valid <= 1'b0;
			o_data <= '0;
		end else if (!i_stall) begin
			o_valid <= i_valid;
			if (i_valid) begin
				for (int i = 0; i < K_DIM; i++) begin	
					automatic logic signed [DATA_W + 3:0] data_ext = (DATA_W + 4)'($signed(i_data[i]));
					automatic logic signed [DATA_W + 3:0] data_mul;
					
					data_mul = data_ext + (data_ext >>> 2) + (data_ext >>> 3) 
										 + (data_ext >>> 4) + (data_ext >>> 8)
										 + (data_ext >>> 12);
					o_data[i] <= DATA_W'(data_mul);
				end
			end
		end
	end
endmodule