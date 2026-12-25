module calc_d #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int N_MAX = 32768,
	parameter int SH_W = DATA_W - FRAC_W,
	parameter int BLK_W = DATA_W + $clog2(K_DIM),
	parameter int D_W = FRAC_W + 1 + $clog2(N_MAX)
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic i_first,
	input logic i_last,
	input logic [BLK_W - 1:0] i_d_blk,
	input logic [SH_W - 1:0] i_dm1,
	input logic [SH_W - 1:0] i_dm2,
	input logic signed [DATA_W - 1:0] i_max,
	output logic o_valid,
	output logic [D_W - 1:0] o_d_final,
	output logic [DATA_W - 1:0] o_m_final
);
	logic [D_W -  1:0] d_blk_s1;
	logic [SH_W - 1:0] dm1_s1;
	logic signed [DATA_W - 1:0] m_s1;
	logic valid_s1, first_s1, last_s1;

	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			d_blk_s1 <= '0;
			dm1_s1 <= '0;
			m_s1 <= '0;
			valid_s1 <= 1'b0;
			first_s1 <= 1'b0;
			last_s1 <= 1'b0;
		end else if (!i_stall) begin
			valid_s1 <= i_valid;
			if (i_valid) begin
				automatic logic [D_W:0] d_blk_ext = (D_W + 1)'(i_d_blk);
				automatic logic [D_W:0] rnd_blk = (i_dm2 > 0) ? ((D_W + 1)'(1) << (i_dm2 - 1'b1)) : '0;
				d_blk_s1 <= D_W'((d_blk_ext + rnd_blk) >> i_dm2);
				dm1_s1 <= i_dm1;
				m_s1 <= i_max;
				first_s1 <= i_first;
				last_s1 <= i_last;
			end
		end
	end
	
	logic [D_W - 1:0] d_acc;
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			d_acc <= '0;
			o_d_final <= '0;
			o_m_final <= '0;
			o_valid <= 1'b0;
		end else if (!i_stall) begin
			o_valid <= valid_s1 & last_s1;
			if (valid_s1) begin
				automatic logic [D_W - 1:0] d_prev = first_s1 ? '0 : d_acc;
				automatic logic [D_W:0] d_prev_ext = (D_W + 1)'(d_prev);
				automatic logic [D_W:0] rnd_prev = (dm1_s1 > 0) ? ((D_W + 1)'(1) << (dm1_s1 - 1'b1)) : '0;
				automatic logic [D_W - 1:0] d_prev_shift = D_W'((d_prev_ext + rnd_prev) >> dm1_s1);
				automatic logic [D_W - 1:0] d_next = d_blk_s1 + d_prev_shift;
				d_acc <= d_next;
				if (last_s1) begin
					o_d_final <= d_next;
					o_m_final <= m_s1;
				end
			end
		end
	end

endmodule
