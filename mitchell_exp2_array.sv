module mitchell_exp2_array #(
	parameter int K_DIM = 32,
	parameter int DATA_W = 16,
	parameter int Z_W = DATA_W + 1,
	parameter int FRAC_W = 12,
	parameter int OUT_SHIFT = 0
)(
	input logic clk,
	input logic rst_n,
	input logic i_stall,
	input logic i_valid,
	input logic signed [K_DIM - 1:0][Z_W - 1:0] i_z,
	output logic o_valid,
	output logic [K_DIM - 1:0][DATA_W - 1:0] o_exp
);
	localparam int ZI_W = Z_W - FRAC_W;
	localparam int G_BITS = 3;
	
	
	//-------------------------------------------------------
	// z = x - x_max <= 0; z_int <= 0; 0 <= z_frac < 1 
	// 2^z ~= 2^(z_int + z_frac) 
	// 2^(z_frac) =1 + 2^f - v(f) 
	//-------------------------------------------------------
	
	//STAGE 1: |z_int| and z_frac
	logic valid_s1;
	logic signed [ZI_W - 1:0] abs_z_int_s1 [K_DIM];
	logic [FRAC_W - 1:0] z_frac_s1 [K_DIM];
	
	always_ff @(posedge clk or negedge rst_n) begin 
		if (!rst_n) begin
			valid_s1 <= '0;
			for (int i = 0; i < K_DIM; i++) begin
				abs_z_int_s1[i] <= '0;
				z_frac_s1[i] <= '0;
			end
		end else if (!i_stall) begin
			valid_s1 <= i_valid;
			if (i_valid) begin
				for (int i = 0; i < K_DIM; i++) begin
					automatic logic signed [Z_W - 1:0] z_i = i_z[i];
					abs_z_int_s1[i] <= z_i[Z_W - 1] ? (~z_i[Z_W - 1:FRAC_W] + 1'b1) : z_i[Z_W - 1:FRAC_W];
					z_frac_s1[i] <= z_i[FRAC_W - 1:0];
				end
			end
		end
	end
	
	//STAGE 2: v(f)
	logic valid_s2;
	logic [ZI_W - 1:0] abs_z_int_s2 [K_DIM]; //|z_int|
	logic signed [FRAC_W + G_BITS + 2:0] v_s2 [K_DIM]; // v(f)
	logic [FRAC_W - 1:0] z_frac_s2 [K_DIM];
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			valid_s2 <= '0;
			for (int i = 0; i < K_DIM; i++) begin
				abs_z_int_s2[i] <= '0;
				z_frac_s2[i] <= '0;
				v_s2[i] <= '0;
			end
		end else if (!i_stall) begin
			valid_s2 <= valid_s1;
			if (valid_s1) begin
				for (int i = 0; i < K_DIM; i++) begin
					automatic logic signed [FRAC_W + G_BITS + 2:0] f_ext = $signed({3'b000, z_frac_s1[i], {G_BITS{1'b0}}});
					case (z_frac_s1[i][FRAC_W - 1 -: 3])
						3'd0: v_s2[i] <= (18'sd0 <<< G_BITS) + (f_ext >>> 2) + (f_ext >>> 5) - (f_ext >>> 8);
						3'd1: v_s2[i] <= (18'sd35 <<< G_BITS) + (f_ext >>> 2) - (f_ext >>> 5) - (f_ext >>> 7);
						3'd2: v_s2[i] <= (18'sd107 <<< G_BITS) + (f_ext >>> 3) + (f_ext >>> 5) - (f_ext >>> 6);
						3'd3: v_s2[i] <= (18'sd226 <<< G_BITS) + (f_ext >>> 2) - (f_ext >>> 3) - (f_ext >>> 4);
						3'd4: v_s2[i] <= (18'sd402 <<< G_BITS) - (f_ext >>> 5) + (f_ext >>> 6) - (f_ext >>> 7);
						3'd5: v_s2[i] <= (18'sd642 <<< G_BITS) - (f_ext >>> 3) + (f_ext >>> 6) - (f_ext >>> 7);
						3'd6: v_s2[i] <= (18'sd955 <<< G_BITS) - (f_ext >>> 3) - (f_ext >>> 4) - (f_ext >>> 5);
						default: v_s2[i] <= (18'sd1344 <<< G_BITS) - (f_ext >>> 2) - (f_ext >>> 4) - (f_ext >>> 6);
					endcase
					abs_z_int_s2[i] <= abs_z_int_s1[i];
					z_frac_s2[i] <= z_frac_s1[i];
				end
			end
		end
	end
	
	//STAGE 3: 1 + f - v(f)
	logic valid_s3;
	logic [ZI_W - 1:0] abs_z_int_s3 [K_DIM];
	logic signed [DATA_W + G_BITS - 1:0] base_val_s3 [K_DIM];
	
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			valid_s3 <= '0;
			for (int i = 0; i < K_DIM; i++) begin
				abs_z_int_s3[i] <= '0;
				base_val_s3[i] <= '0;
			end
		end else if (!i_stall) begin
			valid_s3 <= valid_s2;
			if (valid_s2) begin
				for (int i = 0; i < K_DIM; i++) begin
					automatic logic signed [FRAC_W + G_BITS + 2:0] one_plus_f = $signed({{(3 + ZI_W - 1){1'b0}}, 1'b1, z_frac_s2[i], {G_BITS{1'b0}}});
					automatic logic signed [FRAC_W + G_BITS + 2:0] res_s3 = one_plus_f - v_s2[i];
					//base_val_s3[i] <= $signed({(ZI_W - 1)'(1), {z_frac_s2[i]}}) - v_s2[i];
					base_val_s3[i] <= (DATA_W + G_BITS)'(res_s3);
					abs_z_int_s3[i] <= abs_z_int_s2[i];
				end
			end
		end
	end
	
	//STAGE 4: 2^z = (2^f)>>(z_int)
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_valid <= '0;
			for (int i = 0; i < K_DIM; i++) begin
				o_exp[i] <= '0;
			end
		end else if (!i_stall) begin
			o_valid <= valid_s3;
			if (valid_s3) begin
				for (int i = 0; i < K_DIM; i++) begin
					//automatic logic [DATA_W + OUT_SHIFT - 1:0] wide = (DATA_W + OUT_SHIFT)'(base_val_s3[i]);
					//o_exp[i] <= DATA_W'((wide << OUT_SHIFT) >> abs_z_int_s3[i]);
					automatic int unsigned total_shift = int'(abs_z_int_s3[i]) + G_BITS - OUT_SHIFT;
					automatic logic [DATA_W + G_BITS + OUT_SHIFT:0] wide = (DATA_W + G_BITS + OUT_SHIFT + 1)'(base_val_s3[i]);
					
					if (total_shift == 0) begin
						o_exp[i] <= DATA_W'(wide);
					end else if (total_shift >= (DATA_W + G_BITS)) begin
						o_exp[i] <= '0; 
					end else begin
						automatic logic [DATA_W + G_BITS + OUT_SHIFT:0] rnd = (DATA_W + G_BITS + OUT_SHIFT + 1)'(1) << (total_shift - 1);
						o_exp[i] <= DATA_W'((wide + rnd) >> total_shift);
					end
					
				end
			end
		end
	end
endmodule
