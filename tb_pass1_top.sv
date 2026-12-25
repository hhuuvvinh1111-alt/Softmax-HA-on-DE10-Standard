`timescale 1ns/1ps
// Testbench tự kiểm tra cho pass1_top.
// Đọc x.mem / n.mem / exp_m.mem / exp_d.mem do gen_vectors.py sinh ra.
// Plusarg: +STALL=<%>  xác suất i_stall mỗi chu kỳ
//          +GAP=<%>    xác suất i_valid = 0 mỗi chu kỳ
module tb_pass1_top;
	localparam int K_DIM  = 32;
	localparam int DATA_W = 16;
	localparam int FRAC_W = 12;
	localparam int N_MAX  = 32768;
	localparam int N_W    = $clog2(N_MAX + 1);
	localparam int D_W    = FRAC_W + 1 + $clog2(N_MAX);
	`include "D:/pyprojects/params.svh"   // NVEC, TOTAL_WORDS

	logic clk = 1'b0;
	logic rst_n = 1'b0;
	logic i_stall = 1'b0;
	logic i_valid = 1'b0;
	logic [N_W - 1:0] i_n = '0;
	logic [K_DIM - 1:0][DATA_W - 1:0] i_data = '0;
	wire o_valid;
	wire signed [DATA_W - 1:0] o_m_final;
	wire [D_W - 1:0] o_d_final;
	wire o_err;

	pass1_top #(.K_DIM(K_DIM), .DATA_W(DATA_W), .FRAC_W(FRAC_W), .N_MAX(N_MAX)) dut (
		.clk(clk), .rst_n(rst_n), .i_stall(i_stall), .i_valid(i_valid),
		.i_n(i_n), .i_data(i_data),
		.o_valid(o_valid), .o_m_final(o_m_final), .o_d_final(o_d_final), .o_err(o_err)
	);

	always #5 clk = ~clk;

	// ---------------- bộ nhớ vector ----------------
	logic [15:0] x_mem   [TOTAL_WORDS];
	logic [15:0] n_mem   [NVEC];
	logic [15:0] expm_mem[NVEC];
	logic [31:0] expd_mem[NVEC];

	int stall_pct = 0, gap_pct = 0;
	int errors = 0;
	int got = 0;
	bit mon_en = 1'b0;

	// ---------------- monitor ----------------
	// Lấy mẫu trước cạnh lên: negedge + 3ns (đầu vào do driver đặt ở negedge).
	// Một kết quả chỉ được tính khi o_valid=1 VÀ i_stall=0 (thanh ghi o_valid giữ nguyên khi stall).
	always @(negedge clk) begin
		#3;
		if (mon_en && rst_n) begin
			if (o_valid === 1'bx) begin
				errors++; $display("[%0t] LOI: o_valid = X", $time);
			end else if (o_valid && !i_stall) begin
				if (got >= NVEC) begin
					errors++; $display("[%0t] LOI: o_valid thua (da du %0d ket qua)", $time, NVEC);
				end else begin
					if (o_m_final !== $signed(expm_mem[got]) || o_d_final !== expd_mem[got][D_W - 1:0]) begin
						errors++;
						$display("[%0t] SAI vec %0d (N=%0d): m=%0d (kv %0d)  d=%0d (kv %0d)",
							$time, got, n_mem[got], o_m_final, $signed(expm_mem[got]),
							o_d_final, expd_mem[got][D_W - 1:0]);
					end
				end
				got++;
			end
		end
	end

	// ---------------- driver ----------------
	task automatic drive_idle_garbage();
		for (int i = 0; i < K_DIM; i++) i_data[i] = $urandom();
	endtask

	task automatic send_vector(input int v, input int woff);
		int nblk, b;
		bit accepted;
		nblk = (n_mem[v] + K_DIM - 1) / K_DIM;
		for (b = 0; b < nblk; b++) begin
			accepted = 1'b0;
			while (!accepted) begin
				@(negedge clk);
				i_stall = ($urandom_range(99) < stall_pct);
				i_valid = ($urandom_range(99) >= gap_pct);
				// i_n chỉ có ý nghĩa ở block đầu; các block sau cho rác để chứng minh DUT đã chốt N
				i_n = (b == 0) ? n_mem[v][N_W - 1:0] : N_W'($urandom());
				if (i_valid) begin
					for (int i = 0; i < K_DIM; i++) i_data[i] = x_mem[woff + b * K_DIM + i];
				end else begin
					drive_idle_garbage();      // valid=0 thì dữ liệu là rác
				end
				accepted = i_valid && !i_stall;
			end
		end
	endtask

	task automatic do_reset();
		rst_n = 1'b0; i_valid = 1'b0; i_stall = 1'b0;
		repeat (3) @(negedge clk);
		rst_n = 1'b1;
		@(negedge clk);
	endtask

	// Kiểm tra cờ lỗi: gửi 1 block với i_n cho trước
	task automatic err_check(input int n, input bit exp_err, input string name);
		do_reset();
		@(negedge clk);
		i_n = N_W'(n); i_valid = 1'b1; i_stall = 1'b0;
		for (int i = 0; i < K_DIM; i++) i_data[i] = 16'h0100 * i;
		@(negedge clk);
		i_valid = 1'b0;
		repeat (30) @(negedge clk);
		if (o_err !== exp_err) begin
			errors++; $display("LOI err-test '%s': o_err=%b (ky vong %b)", name, o_err, exp_err);
		end else $display("  err-test '%s': OK (o_err=%b)", name, o_err);
	endtask

	int woff;
	int timeout;
	initial begin
		void'($value$plusargs("STALL=%d", stall_pct));
		void'($value$plusargs("GAP=%d", gap_pct));
		$readmemh("D:/pyprojects/x.mem", x_mem);
		$readmemh("D:/pyprojects/n.mem", n_mem);
		$readmemh("D:/pyprojects/exp_m.mem", expm_mem);
		$readmemh("D:/pyprojects/exp_d.mem", expd_mem);
		$display("== tb_pass1_top: %0d vector, %0d tu, STALL=%0d%% GAP=%0d%% ==", NVEC, TOTAL_WORDS, stall_pct, gap_pct);

		do_reset();
		mon_en = 1'b1;
		woff = 0;
		for (int v = 0; v < NVEC; v++) begin
			send_vector(v, woff);
			woff += ((n_mem[v] + K_DIM - 1) / K_DIM) * K_DIM;   // ban sinh luon la boi cua 32
		end

		// xả pipeline (vẫn stall ngẫu nhiên), chờ đủ kết quả
		timeout = 0;
		while (got < NVEC && timeout < 2000) begin
			@(negedge clk);
			i_valid = 1'b0;
			i_stall = ($urandom_range(99) < stall_pct);
			timeout++;
		end
		repeat (50) @(negedge clk) i_stall = 1'b0;   // bắt thêm o_valid thừa nếu có
		mon_en = 1'b0;

		if (got != NVEC) begin
			errors++; $display("LOI: nhan %0d / %0d ket qua", got, NVEC);
		end
		if (o_err !== 1'b0) begin
			errors++; $display("LOI: o_err=1 trong luc chay hop le");
		end

		// ---- test cờ lỗi ----
		err_check(0,         1'b1, "n = 0");
		err_check(N_MAX + 1, 1'b1, "n = N_MAX+1");
		err_check(N_MAX,     1'b0, "n = N_MAX");
		err_check(32,        1'b0, "n = 32");

		if (errors == 0) $display("** PASS ** (%0d/%0d vector dung)", got, NVEC);
		else             $display("** FAIL ** (%0d loi)", errors);
		$finish;
	end

	initial begin
		#200_000_000;
		$display("** FAIL ** watchdog het gio (got=%0d/%0d)", got, NVEC);
		$finish;
	end
endmodule