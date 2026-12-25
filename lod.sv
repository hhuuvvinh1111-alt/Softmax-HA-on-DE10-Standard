module lod #(
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int N_MAX = 32768,
	parameter int D_W = FRAC_W + 1 + $clog2(N_MAX),
	parameter int POS_W = $clog2(D_W)
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [D_W - 1:0] i_data,
	output logic o_valid,
	output logic [POS_W - 1:0] msb_pos
);
	logic [POS_W - 1:0] msb_pos_next;
	
	always_comb begin
		msb_pos_next = '0;
		for (int i = 0; i < D_W; i++) begin
			if (i_data[i] == 1'b1) begin
				msb_pos_next = POS_W'(i);
			end
		end
	end
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_valid <= 1'b0;
			msb_pos <= '0;
		end else if (!i_stall) begin
			o_valid <= i_valid;
			if (i_valid) begin
				msb_pos <= msb_pos_next;
			end
		end
	end
endmodule