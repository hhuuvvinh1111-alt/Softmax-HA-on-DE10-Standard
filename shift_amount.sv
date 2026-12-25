module shift_amount #(
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int SH_W = DATA_W - FRAC_W
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic i_first,
	input logic i_last,
	input logic signed [DATA_W - 1:0] i_max,
	output logic o_valid,
	output logic o_first,
	output logic o_last,
	output logic [DATA_W - 1:0] o_max,
	output logic [SH_W - 1:0] o_dm1,
	output logic [SH_W - 1:0] o_dm2
);
	logic signed [DATA_W - 1:0] m_glob;

	logic signed [DATA_W - 1:0] m_old_s1, m_new_s1, m_blk_s1;
	logic valid_s1, first_s1, last_s1;
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			m_glob <= {1'b1, {(DATA_W - 1){1'b0}}};
			m_old_s1 <= '0;
			m_new_s1 <= '0;
			m_blk_s1 <= '0;
			valid_s1 <= 1'b0;
			first_s1 <= 1'b0;
			last_s1 <= 1'b0;
		end else if (!i_stall) begin
			valid_s1 <= i_valid;
			if (i_valid) begin
				automatic logic signed [DATA_W - 1:0] m_old = (i_first) ? i_max : m_glob;
				automatic logic signed [DATA_W - 1:0] m_new = (i_max > m_old) ? i_max : m_old;
				m_glob <= m_new;
				m_new_s1 <= m_new;
				m_old_s1 <= m_old;
				m_blk_s1 <= i_max;
				first_s1 <= i_first;
				last_s1 <= i_last;
			end
		end
	end
	
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_valid <= 1'b0;
			o_first <= 1'b0;
			o_last <= 1'b0;
			o_max <= '0;
			o_dm1 <= '0;
			o_dm2 <= '0;
		end else if (!i_stall) begin
			o_valid <= valid_s1;
			if (valid_s1) begin
				automatic logic [DATA_W - 1:0] d1 = DATA_W'(m_new_s1 - m_old_s1);
				automatic logic [DATA_W - 1:0] d2 = DATA_W'(m_new_s1 - m_blk_s1);
				o_max <= m_new_s1;
				o_dm1 <= d1[FRAC_W +: SH_W];
				o_dm2 <= d2[FRAC_W +: SH_W];
				o_first <= first_s1;
				o_last <= last_s1;
			end
		end
	end
	
endmodule
	
	