module softmax_top #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int FRAC_O_W = 15,
	parameter int N_MAX = 32768,
	parameter int N_W = $clog2(N_MAX + 1),
	parameter int SH_W = DATA_W - FRAC_W,
	parameter int D_W = FRAC_W + 1 + $clog2(N_MAX) + 3,
	parameter int INT_W = DATA_W - FRAC_W,
	parameter int POS_W = $clog2(D_W)
)(
	input logic clk,
	input logic rst_n,
	input logic i_valid,
	input logic i_stall,
	input logic [N_W - 1:0] i_n,
	input logic signed [K_DIM - 1:0][DATA_W - 1:0] i_data,
	output logic o_valid,
	output logic [K_DIM - 1:0][DATA_W - 1:0] o_data,
	output logic o_err
);
	localparam int FIFO_DEPTH = (N_MAX + K_DIM - 1) / K_DIM;
    localparam int FIFO_W = K_DIM * DATA_W + 1;
	
	//s1
	logic valid_s1;
	logic [N_W - 1:0] n_s1;
	logic [K_DIM - 1:0][DATA_W - 1:0] data_s1; 
	
	pre_process #(
		.K_DIM(K_DIM),
		.DATA_W(DATA_W)
	) u_pre_process (
		.clk(clk),
		.rst_n(rst_n),
		.i_valid(i_valid),
		.i_stall(i_stall),
		.i_data(i_data),
		.o_valid(valid_s1),
		.o_data(data_s1)
	);
	
	shift_reg #(
		.WIDTH(N_W),
		.DEPTH(1)
	) u_sr1 (
		.clk(clk),
		.rst_n(rst_n),
		.i_stall(i_stall),
		.i_data(i_n),
		.o_data(n_s1)
	);
	
	//s2
	logic p1_valid_out;
	logic signed [DATA_W - 1:0] p1_m_final;
	logic [D_W - 1:0] p1_d_final;
	logic p1_last_blk, p1_last_val;
	logic p1_err;
	assign o_err = p1_err;
	
	pass1_top #(
		.K_DIM(K_DIM),
        .DATA_W(DATA_W),
        .FRAC_W(FRAC_W),
        .N_MAX(N_MAX),
        .N_W(N_W),
        .SH_W(SH_W),
        .D_W(D_W),
		.OUT_SHIFT(3)
    ) u_pass1 (
        .clk(clk),
        .rst_n(rst_n),
        .i_stall(i_stall),
        .i_valid(valid_s1),
        .i_n(n_s1),
        .i_data(data_s1),
        .o_valid(p1_valid_out),
        .o_m_final(p1_m_final),
        .o_d_final(p1_d_final),
		.o_last_blk(p1_last_blk),
		.o_last_val(p1_last_val),
        .o_err(p1_err)
    );
	
	logic [FIFO_W - 1:0] fifo_din;
	assign fifo_din = {p1_last_blk, data_s1};
	
	logic [FIFO_W - 1:0] fifo_dout;
	logic [K_DIM - 1:0][DATA_W - 1:0] p2_i_data;
	
	logic p2_last_blk;
	assign {p2_last_blk, p2_i_data} = fifo_dout;
	
	logic p2_active;
	logic p2_done;
	logic p2_valid;
	
	assign p2_done = p2_valid && p2_last_blk;
	
	logic signed [DATA_W - 1:0] latched_m;
	logic [D_W - 1:0] latched_d;
	
	logic fifo_wr_en, fifo_rd_en, fifo_empty, fifo_full;
	assign fifo_wr_en = !i_stall && valid_s1 && !fifo_full;
	assign fifo_rd_en = !i_stall && p2_active && !fifo_empty && !p2_done;
	
	fifo #(
		.WIDTH(FIFO_W),
		.DEPTH(FIFO_DEPTH)
	) u_data_fifo (
		.clk(clk),
		.rst_n(rst_n),
		.i_stall(i_stall),
		.i_wr_en(fifo_wr_en),
		.i_data(fifo_din),
		.i_rd_en(fifo_rd_en),
		.o_data(fifo_dout),
		.o_empty(fifo_empty),
		.o_full(fifo_full)
    );
	
	//latch 
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			latched_m <= '0;
			latched_d <= '0;
			p2_active <= '0;
		end else if (!i_stall) begin
			if (p1_valid_out && p1_last_val) begin
				latched_m <= p1_m_final;
				latched_d <= p1_d_final;
				p2_active <= 1'b1;
			end else if (p2_done) begin
				p2_active <= 1'b0;
			end
		end
	end
	
	//sync data with valid
	
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p2_valid <= 1'b0;
        end else if (!i_stall) begin
            p2_valid <= fifo_rd_en;
        end
    end
	
	pass2_top #(
		.K_DIM(K_DIM),
		.DATA_W(DATA_W),
		.FRAC_W(FRAC_W),
		.FRAC_O_W(FRAC_O_W),
		.INT_W(INT_W),
		.N_MAX(N_MAX),
		.D_W(D_W),
		.POS_W(POS_W)
	) u_pass2 (
		.clk(clk),
		.rst_n(rst_n),
		.i_valid(p2_valid), 
		.i_stall(i_stall),
		.i_data(p2_i_data),
		.i_m_final(latched_m),
		.i_d_final(latched_d),
		.o_valid(o_valid),
		.o_data(o_data)
    );

endmodule
	
	
	
	
	