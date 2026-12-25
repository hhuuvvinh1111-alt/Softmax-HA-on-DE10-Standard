module fifo #(
	parameter int WIDTH = 512,
	parameter int DEPTH = 1024
)(
	input logic clk,
	input logic rst_n,
	input logic i_stall,
	input logic i_wr_en,
	input logic [WIDTH - 1:0] i_data,
	input logic i_rd_en,
	output logic [WIDTH - 1:0] o_data,
	output logic o_empty,
	output logic o_full
);
	localparam int ADDR_W = $clog2(DEPTH);
	(* ram_style = "M10K" *) logic [WIDTH-1:0] mem [0:DEPTH-1];
	
	logic [ADDR_W:0] wr_ptr, rd_ptr;
	
	assign o_empty = (wr_ptr == rd_ptr);
	assign o_full = (wr_ptr[ADDR_W - 1:0] == rd_ptr[ADDR_W - 1:0]) && (wr_ptr[ADDR_W] != rd_ptr[ADDR_W]);
	
	//wr
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wr_ptr <= '0;
		end else begin
			if (i_wr_en & !o_full) begin
				mem[wr_ptr[ADDR_W - 1:0]] <= i_data;
				wr_ptr <= wr_ptr + 1'b1;
			end
		end
	end
	
	//rd
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rd_ptr <= '0;
			o_data <= '0;
		end else begin
			if (!i_stall && i_rd_en && !o_empty) begin
				o_data <= mem[rd_ptr[ADDR_W - 1:0]];
				rd_ptr <= rd_ptr + 1'b1;
			end
		end
	end
	
endmodule