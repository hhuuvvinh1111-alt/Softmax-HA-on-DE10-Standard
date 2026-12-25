module pass1_top #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16,
	parameter int FRAC_W = 12,
	parameter int N_MAX = 32768,
	parameter int N_W = $clog2(N_MAX + 1),
	parameter int SH_W = DATA_W - FRAC_W,
	parameter int OUT_SHIFT = 3,
	parameter int D_W = FRAC_W + 1 + $clog2(N_MAX) + OUT_SHIFT
)(
	input logic clk,
	input logic rst_n,
	input logic i_stall,
	input logic i_valid,
	input logic [N_W - 1:0] i_n,
	input logic [K_DIM - 1:0][DATA_W - 1:0] i_data,
	output logic o_valid,
	output logic signed [DATA_W - 1:0] o_m_final,
	output logic [D_W - 1:0] o_d_final,
	output logic o_last_blk,
	output logic o_last_val,
	output logic o_err
);
	localparam int LOGK = $clog2(K_DIM);
	localparam int M_LAT = LOGK; //max_finder
	localparam int SUB_LAT = 1; //z = x - x_max
	localparam int EXP_LAT = 4; //mitchell exp
	localparam int SUM_LAT = LOGK; //adder tree
	localparam int SA_LAT = 2; //shift amount;
	localparam int ALIGN = SUB_LAT + EXP_LAT + SUM_LAT - SA_LAT;
	localparam int CNT_W = (N_W > LOGK) ? (N_W - LOGK) : 1;
	
	//slicing
	logic in_vec;
	logic [CNT_W - 1:0] blk_cnt;
	logic [CNT_W - 1:0] nblk_m1_q;
	logic err_q;
	
	logic [N_W - 1:0] n_m1;
	logic [CNT_W - 1:0] nblk_m1_new;
	logic is_first, is_last, accept;
	logic [CNT_W - 1:0] nblk_m1;
	
	assign n_m1 = i_n - 1'b1;
	assign nblk_m1_new = CNT_W'(n_m1 >> LOGK);
	assign is_first = ~in_vec;
	assign nblk_m1 = is_first ? nblk_m1_new : nblk_m1_q;
	assign is_last = (blk_cnt == nblk_m1);
	assign accept = i_valid & ~i_stall;
	
	assign o_last_blk = is_last;
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_vec <= 1'b0;
			blk_cnt <= '0;
			nblk_m1_q <= '0;
			err_q <= 1'b0;
		end else if (accept) begin
			if (is_first) begin
				nblk_m1_q <= nblk_m1_new;
				if (i_n == '0 || i_n > N_W'(N_MAX)) err_q <= 1'b1;
			end
			if (is_last) begin
				in_vec <= 1'b0;
				blk_cnt <= '0;
			end else begin
				in_vec <= 1'b1;
				blk_cnt <= blk_cnt + 1'b1;
			end
		end
	end
	
	assign o_err = err_q;
	
	logic bp_valid_m, bp_valid_d;
	logic signed [DATA_W - 1:0] bp_m;
	logic [DATA_W - 1 + $clog2(K_DIM):0] bp_d;
	
	block_processor #(
	.K_DIM(K_DIM),
	.DATA_W(DATA_W),
	.FRAC_W(FRAC_W),
	.OUT_SHIFT(OUT_SHIFT)
	) u_bp (
	.clk(clk),
	.rst_n(rst_n),
	.i_valid(i_valid),
	.i_stall(i_stall),
	.i_data(i_data),
	.o_valid_m(bp_valid_m),
	.o_valid_d(bp_valid_d),
	.o_m_block(bp_m),
	.o_d_block(bp_d)
	);
	
	logic [1:0] fl_m;
	shift_reg #(
	.WIDTH(2),
	.DEPTH(M_LAT)
	) u_sr1 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data({is_first, is_last}),
	.o_data(fl_m)
	);
	
	logic sa_valid, sa_first, sa_last;
	logic signed [DATA_W - 1:0] sa_max;
	logic [SH_W - 1:0] sa_dm1, sa_dm2;
	
	shift_amount #(
	.DATA_W(DATA_W), 
	.FRAC_W(FRAC_W)
	) u_sa (
	.clk(clk), 
	.rst_n(rst_n), 
	.i_valid(bp_valid_m), 
	.i_stall(i_stall),
	.i_first(fl_m[1]), 
	.i_last(fl_m[0]), 
	.i_max(bp_m),
	.o_valid(sa_valid), 
	.o_first(sa_first), 
	.o_last(sa_last),
	.o_max(sa_max), 
	.o_dm1(sa_dm1),
	.o_dm2(sa_dm2)
	);
	
	localparam int PK_W = 3 + DATA_W + 2*SH_W;
	logic [PK_W - 1:0] pk_in, pk_out;
	assign pk_in = {sa_valid, sa_first, sa_last, sa_max, sa_dm1, sa_dm2};
	
	shift_reg #(
	.WIDTH(PK_W),
	.DEPTH(ALIGN)
	) u_sr2 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(pk_in),
	.o_data(pk_out)
	);
	
	logic al_valid, al_first, al_last;
	logic signed [DATA_W - 1:0] al_max;
	logic [SH_W - 1:0] al_dm1, al_dm2;
	assign {al_valid, al_first, al_last, al_max, al_dm1, al_dm2} = pk_out;
	
	calc_d #(
	.K_DIM(K_DIM), 
	.DATA_W(DATA_W), 
	.FRAC_W(FRAC_W), 
	.N_MAX(N_MAX),
	.D_W(D_W)
	) u_calc_d (
	.clk(clk), 
	.rst_n(rst_n), 
	.i_valid(bp_valid_d), 
	.i_stall(i_stall),
	.i_first(al_first),
	.i_last(al_last), 
	.i_d_blk(bp_d),
	.i_dm1(al_dm1), 
	.i_dm2(al_dm2), 
	.i_max(al_max),
	.o_valid(o_valid), 
	.o_d_final(o_d_final), 
	.o_m_final(o_m_final)
	);
	
	shift_reg #(
	.WIDTH(1),
	.DEPTH(2)
	) u_sr3 (
	.clk(clk),
	.rst_n(rst_n),
	.i_stall(i_stall),
	.i_data(al_last),
	.o_data(o_last_val)
	);
endmodule
	
		