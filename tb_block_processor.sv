`timescale 1ns/1ps

//==============================================================================
// Testbench self-checking cho block_processor
//
// Cách kiểm tra:
//   * Mô hình tham chiếu (golden model) mô phỏng bit-exact thuật toán:
//       m_block = max(x_i) (signed) -> o_m_block = m_floor (xoá FRAC_W bit thấp)
//       z_i = x_i - m_floor ; 2^z_i xấp xỉ Mitchell (v(f) 8 đoạn) ; d = sum(2^z_i)
//   * Scoreboard: mỗi block được nhận (i_valid & !i_stall) đẩy vào hàng đợi,
//     khi o_valid_m / o_valid_d lên và !i_stall thì lấy ra so sánh.
//   * Kiểm tra độ trễ pipeline (tính theo số cạnh clock không bị stall).
//   * Kiểm tra output giữ nguyên khi i_stall = 1.
//   * Kiểm tra reset bất đồng bộ (kể cả reset giữa chừng khi pipeline đang chạy).
//   * So sánh thêm với 2^z lý tưởng (số thực) để thống kê sai số (chỉ cảnh báo).
//
// Lưu ý: DUT hard-code bảng v(f) cho FRAC_W = 12 nên TB này dùng FRAC_W = 12.
//==============================================================================
module tb_block_processor;

	//--------------------------------------------------------------------------
	// Tham số (phải trùng với DUT)
	//--------------------------------------------------------------------------
	localparam int K_DIM   = 32;
	localparam int DATA_W  = 16;
	localparam int FRAC_W  = 12;

	localparam int STAGES  = $clog2(K_DIM);
	localparam int Z_W     = DATA_W + 1;
	localparam int ZI_W    = Z_W - FRAC_W;
	localparam int D_W     = DATA_W + STAGES;

	// Độ trễ (số cạnh clock không stall giữa lúc nhận input và lúc output được lấy)
	localparam int M_LAT   = STAGES;            // max_finder
	localparam int D_LAT   = 2 * STAGES + 5;    // max + z + 4 tầng exp + adder tree

	localparam real CLK_PERIOD = 10.0;
	localparam real REL_ERR_WARN = 0.03;        // ngưỡng cảnh báo sai số tương đối

	typedef logic [K_DIM-1:0][DATA_W-1:0] block_t;

	typedef struct {
		logic [DATA_W-1:0] m;
		logic [D_W-1:0]    d;
		int                tick;
		real               ideal;
		block_t            data;
	} exp_t;

	//--------------------------------------------------------------------------
	// DUT
	//--------------------------------------------------------------------------
	logic                clk;
	logic                rst_n;
	logic                i_valid;
	logic                i_stall;
	block_t              i_data;
	logic                o_valid_m;
	logic                o_valid_d;
	logic [DATA_W-1:0]   o_m_block;
	logic [D_W-1:0]      o_d_block;

	block_processor #(
		.K_DIM  (K_DIM),
		.DATA_W (DATA_W),
		.FRAC_W (FRAC_W)
	) dut (
		.clk       (clk),
		.rst_n     (rst_n),
		.i_valid   (i_valid),
		.i_stall   (i_stall),
		.i_data    (i_data),
		.o_valid_m (o_valid_m),
		.o_valid_d (o_valid_d),
		.o_m_block (o_m_block),
		.o_d_block (o_d_block)
	);

	//--------------------------------------------------------------------------
	// Clock
	//--------------------------------------------------------------------------
	initial clk = 1'b0;
	always #(CLK_PERIOD/2.0) clk = ~clk;

	//--------------------------------------------------------------------------
	// Mô hình tham chiếu (bit-exact với RTL)
	//--------------------------------------------------------------------------
	function automatic void ref_model(
		input  block_t              d,
		output logic [DATA_W-1:0]   m_floor_o,
		output logic [D_W-1:0]      sum_o,
		output real                 ideal_o
	);
		logic signed [DATA_W-1:0] mx, xi, mfl;
		logic signed [Z_W-1:0]    z;
		logic [ZI_W-1:0]          zint, absz;
		logic [FRAC_W-1:0]        fr;
		logic signed [14:0]       v15;
		logic [DATA_W-1:0]        base, e;
		logic [D_W-1:0]           acc;
		int                       f, v, base_i;
		real                      ideal;

		// 1) max (signed) và floor
		mx = $signed(d[0]);
		for (int i = 1; i < K_DIM; i++) begin
			xi = $signed(d[i]);
			if (xi > mx) mx = xi;
		end
		mfl = {mx[DATA_W-1:FRAC_W], {FRAC_W{1'b0}}};

		// 2) z, 2^z (Mitchell hiệu chỉnh), cộng dồn
		acc   = '0;
		ideal = 0.0;
		for (int i = 0; i < K_DIM; i++) begin
			xi   = $signed(d[i]);
			z    = $signed(xi) - $signed(mfl);
			zint = z[Z_W-1:FRAC_W];
			absz = z[Z_W-1] ? (~zint + 1'b1) : zint;
			fr   = z[FRAC_W-1:0];
			f    = fr;

			case (fr[FRAC_W-1 -: 3])
				3'd0:    v = 0    + (f >> 2) + (f >> 5) - (f >> 8);
				3'd1:    v = 35   + (f >> 2) - (f >> 5) - (f >> 7);
				3'd2:    v = 107  + (f >> 3) + (f >> 5) - (f >> 6);
				3'd3:    v = 226  + (f >> 2) - (f >> 3) - (f >> 4);
				3'd4:    v = 402  - (f >> 5) + (f >> 6) - (f >> 7);
				3'd5:    v = 642  - (f >> 3) + (f >> 6) - (f >> 7);
				3'd6:    v = 955  - (f >> 3) - (f >> 4) - (f >> 5);
				default: v = 1344 - (f >> 2) - (f >> 4) - (f >> 6);
			endcase

			v15    = v[14:0];                                  // v_s2 rộng 15 bit có dấu
			base_i = (1 << FRAC_W) + f - int'(v15);
			base   = base_i[DATA_W-1:0];
			e      = base >> absz;                             // dịch phải logic
			acc    = acc + {{STAGES{e[DATA_W-1]}}, e};         // adder_tree mở rộng dấu

			ideal += $pow(2.0, real'(int'(z)) / real'(1 << FRAC_W)) * real'(1 << FRAC_W);
		end

		m_floor_o = mfl;
		sum_o     = acc;
		ideal_o   = ideal;
	endfunction

	//--------------------------------------------------------------------------
	// Scoreboard + monitor
	//--------------------------------------------------------------------------
	exp_t m_q[$];
	exp_t d_q[$];

	int  tick;
	int  errors;
	int  warns;
	int  n_sent, n_chk_m, n_chk_d;
	real max_rel_err;

	logic [DATA_W-1:0] prev_m;
	logic [D_W-1:0]    prev_d;
	logic              prev_vm, prev_vd, prev_stall, prev_ok;

	task automatic report_err(input string msg);
		errors++;
		if (errors <= 30) $display("[%0t] ERROR: %s", $time, msg);
		else if (errors == 31) $display("[%0t] ... quá nhiều lỗi, ngừng in thêm", $time);
	endtask

	always @(posedge clk) begin
		exp_t e;
		logic [DATA_W-1:0] em;
		logic [D_W-1:0]    ed;
		real               eideal, rel;

		if (!rst_n) begin
			// đang reset: pipeline phải trống, xoá scoreboard
			if (o_valid_m !== 1'b0 || o_valid_d !== 1'b0)
				report_err("valid khác 0 trong lúc reset");
			m_q.delete();
			d_q.delete();
			tick    = 0;
			prev_ok = 1'b0;
		end else begin
			// ---- kiểm tra giữ giá trị khi stall ở cạnh trước ----
			if (prev_ok && prev_stall) begin
				if (o_valid_m !== prev_vm || o_valid_d !== prev_vd ||
				    o_m_block !== prev_m  || o_d_block !== prev_d)
					report_err("output thay đổi trong lúc i_stall = 1");
			end

			if (!i_stall) tick++;

			// ---- lấy output (trước khi push input cùng cạnh) ----
			if (!i_stall && o_valid_m) begin
				if (m_q.size() == 0) begin
					report_err("o_valid_m lên nhưng không có block nào đang chờ");
				end else begin
					e = m_q.pop_front();
					n_chk_m++;
					if (o_m_block !== e.m)
						report_err($sformatf("o_m_block sai: got=%h (%0d) exp=%h (%0d)",
						           o_m_block, $signed(o_m_block), e.m, $signed(e.m)));
					if (tick - e.tick != M_LAT)
						report_err($sformatf("độ trễ m sai: got=%0d exp=%0d", tick - e.tick, M_LAT));
				end
			end

			if (!i_stall && o_valid_d) begin
				if (d_q.size() == 0) begin
					report_err("o_valid_d lên nhưng không có block nào đang chờ");
				end else begin
					e = d_q.pop_front();
					n_chk_d++;
					if (o_d_block !== e.d)
						report_err($sformatf("o_d_block sai: got=%0d exp=%0d (m_floor=%h)",
						           o_d_block, e.d, e.m));
					if (tick - e.tick != D_LAT)
						report_err($sformatf("độ trễ d sai: got=%0d exp=%0d", tick - e.tick, D_LAT));
					// thống kê sai số so với 2^z lý tưởng
					if (e.ideal > 0.0) begin
						rel = ($itor(o_d_block) - e.ideal) / e.ideal;
						if (rel < 0.0) rel = -rel;
						if (rel > max_rel_err) max_rel_err = rel;
						if (rel > REL_ERR_WARN) begin
							warns++;
							if (warns <= 10)
								$display("[%0t] WARN: sai số so với 2^z lý tưởng = %0.3f%% (sum=%0d ideal=%0.1f)",
								         $time, rel*100.0, o_d_block, e.ideal);
						end
					end
				end
			end

			// ---- nhận input mới ----
			if (i_valid && !i_stall) begin
				ref_model(i_data, em, ed, eideal);
				e.m     = em;
				e.d     = ed;
				e.tick  = tick;
				e.ideal = eideal;
				e.data  = i_data;
				m_q.push_back(e);
				d_q.push_back(e);
				n_sent++;
			end

			// ---- lưu lại để kiểm tra stall ở cạnh sau ----
			prev_m     = o_m_block;
			prev_d     = o_d_block;
			prev_vm    = o_valid_m;
			prev_vd    = o_valid_d;
			prev_stall = i_stall;
			prev_ok    = 1'b1;
		end
	end

	//--------------------------------------------------------------------------
	// Bộ sinh stall ngẫu nhiên (độc lập với driver)
	//--------------------------------------------------------------------------
	int stall_pct   = 0;     // xác suất (%) bắt đầu stall ở mỗi cạnh
	bit stall_burst = 0;     // 1: stall kéo dài 1..20 chu kỳ
	int burst_left  = 0;

	always @(posedge clk) begin
		if (burst_left > 0) begin
			burst_left--;
			i_stall <= 1'b1;
		end else if (stall_pct > 0 && int'($urandom_range(99, 0)) < stall_pct) begin
			if (stall_burst) burst_left = $urandom_range(20, 1);
			i_stall <= 1'b1;
		end else begin
			i_stall <= 1'b0;
		end
	end

	//--------------------------------------------------------------------------
	// Driver
	//--------------------------------------------------------------------------
	// Gửi 1 block: giữ i_valid/i_data cho tới khi được nhận (i_stall = 0)
	task automatic send_block(input block_t d);
		i_valid <= 1'b1;
		i_data  <= d;
		do @(posedge clk); while (i_stall);
	endtask

	task automatic idle(input int n);
		i_valid <= 1'b0;
		repeat (n) @(posedge clk);
	endtask

	// Chờ pipeline xả hết (có timeout)
	task automatic drain(input string name);
		int t;
		i_valid <= 1'b0;
		t = 0;
		while ((m_q.size() != 0 || d_q.size() != 0) && t < 5000) begin
			@(posedge clk);
			t++;
		end
		if (m_q.size() != 0 || d_q.size() != 0)
			report_err($sformatf("%s: timeout, còn m=%0d d=%0d block chưa ra",
			           name, m_q.size(), d_q.size()));
	endtask

	task automatic do_reset(input int cycles);
		@(negedge clk);
		rst_n   = 1'b0;
		i_valid = 1'b0;
		repeat (cycles) @(posedge clk);
		@(negedge clk);
		rst_n   = 1'b1;
		@(posedge clk);
	endtask

	//--------------------------------------------------------------------------
	// Sinh dữ liệu
	//--------------------------------------------------------------------------
	function automatic block_t fill(input logic [DATA_W-1:0] v);
		block_t b;
		for (int i = 0; i < K_DIM; i++) b[i] = v;
		return b;
	endfunction

	function automatic logic [DATA_W-1:0] sat16(input int v);
		if (v >  32767) return 16'h7FFF;
		if (v < -32768) return 16'h8000;
		return v[DATA_W-1:0];
	endfunction

	// Toàn dải 16 bit
	function automatic block_t rand_full();
		block_t b;
		for (int i = 0; i < K_DIM; i++) b[i] = $urandom();
		return b;
	endfunction

	// Giá trị trong [-lim, +lim]
	function automatic block_t rand_narrow(input int lim);
		block_t b;
		for (int i = 0; i < K_DIM; i++)
			b[i] = sat16(int'($urandom_range(2*lim, 0)) - lim);
		return b;
	endfunction

	// Phần tử lớn nhất đặt ở vị trí pos, các phần tử khác thấp hơn 0..spread
	function automatic block_t rand_max_at(input int pos, input int spread);
		block_t b;
		int mv;
		mv = int'($urandom_range(40000, 0)) - 20000;
		for (int i = 0; i < K_DIM; i++)
			b[i] = sat16(mv - int'($urandom_range(spread, 0)));
		b[pos] = sat16(mv);
		return b;
	endfunction

	//--------------------------------------------------------------------------
	// Các nhóm test
	//--------------------------------------------------------------------------
	int snap_err, snap_chk;

	task automatic begin_test(input string name);
		snap_err = errors;
		snap_chk = n_chk_d;
		$display("[%0t] --- %s", $time, name);
	endtask

	task automatic end_test(input string name);
		drain(name);
		$display("[%0t]     %s: %s (%0d block, %0d lỗi)", $time, name,
		         (errors == snap_err) ? "PASS" : "FAIL",
		         n_chk_d - snap_chk, errors - snap_err);
	endtask

	// --- Directed ---
	task automatic test_directed();
		block_t b;
		begin_test("directed");

		send_block(fill(16'h0000));          // toàn 0
		send_block(fill(16'h1000));          // toàn +1.0
		send_block(fill(16'hF000));          // toàn -1.0
		send_block(fill(16'h7FFF));          // toàn max dương
		send_block(fill(16'h8000));          // toàn min âm
		send_block(fill(16'hFFFF));          // toàn -1 LSB
		send_block(fill(16'h0FFF));          // sát 1.0 (frac toàn 1)

		// 1 phần tử max, còn lại min: z_int rất âm -> dịch lớn, kết quả -> 0
		b = fill(16'h8000); b[0] = 16'h7FFF;            send_block(b);
		b = fill(16'h8000); b[K_DIM-1] = 16'h7FFF;      send_block(b);
		b = fill(16'h7FFF); b[K_DIM/2] = 16'h8000;      send_block(b);

		// 2 phần tử cùng bằng max (tie)
		b = rand_narrow(4000); b[3] = 16'h3000; b[17] = 16'h3000;
		for (int i = 0; i < K_DIM; i++) if (i != 3 && i != 17) b[i] = 16'h1000 + i;
		send_block(b);

		// ramp tăng / giảm
		for (int i = 0; i < K_DIM; i++) b[i] = sat16(-16384 + i * 1000);
		send_block(b);
		for (int i = 0; i < K_DIM; i++) b[i] = sat16(16384 - i * 1000);
		send_block(b);

		// xen kẽ max/min
		for (int i = 0; i < K_DIM; i++) b[i] = (i % 2) ? 16'h7FFF : 16'h8000;
		send_block(b);

		// toàn âm
		for (int i = 0; i < K_DIM; i++) b[i] = sat16(-30000 + i * 37);
		send_block(b);

		// phần thập phân quét qua 8 đoạn v(f): mọi block có max sát biên đoạn
		for (int s = 0; s < 8; s++) begin
			for (int i = 0; i < K_DIM; i++) b[i] = sat16(int'(s) * 512 + i * 17 - 400);
			b[0] = sat16(int'(s) * 512 + 511);
			send_block(b);
		end

		end_test("directed");
	endtask

	// --- Vị trí max đi qua toàn bộ K_DIM phần tử ---
	task automatic test_walking_max();
		begin_test("walking_max");
		for (int p = 0; p < K_DIM; p++) send_block(rand_max_at(p, 16384));
		for (int p = 0; p < K_DIM; p++) send_block(rand_max_at(p, 65535));
		end_test("walking_max");
	endtask

	// --- Random liên tục, không stall ---
	task automatic test_random_burst(input int n, input int mode);
		begin_test($sformatf("random_back2back mode=%0d", mode));
		for (int i = 0; i < n; i++) begin
			case (mode)
				0:       send_block(rand_full());
				1:       send_block(rand_narrow(8192));    // |x| <= 2.0
				default: send_block(rand_max_at($urandom_range(K_DIM-1, 0), 12288));
			endcase
		end
		end_test($sformatf("random_back2back mode=%0d", mode));
	endtask

	// --- Random có khoảng trống (bubble) ---
	task automatic test_random_gaps(input int n);
		begin_test("random_gaps");
		for (int i = 0; i < n; i++) begin
			if ($urandom_range(99, 0) < 50) idle($urandom_range(4, 1));
			send_block((i % 2) ? rand_full() : rand_narrow(8192));
		end
		end_test("random_gaps");
	endtask

	// --- Random + stall ---
	task automatic test_random_stall(input int n, input int pct, input bit burst);
		string nm;
		nm = $sformatf("random_stall pct=%0d burst=%0b", pct, burst);
		begin_test(nm);
		stall_pct   = pct;
		stall_burst = burst;
		for (int i = 0; i < n; i++) begin
			if ($urandom_range(99, 0) < 30) idle($urandom_range(3, 1));
			case (i % 3)
				0: send_block(rand_full());
				1: send_block(rand_narrow(8192));
				2: send_block(rand_max_at($urandom_range(K_DIM-1, 0), 20000));
			endcase
		end
		stall_pct   = 0;
		stall_burst = 0;
		end_test(nm);
	endtask

	// --- Stall dài khi pipeline đầy, rồi nhả ---
	task automatic test_full_stall();
		begin_test("full_stall");
		// nạp đầy pipeline
		for (int i = 0; i < 20; i++) send_block(rand_narrow(8192));
		// ép stall 40 chu kỳ liên tục (can thiệp trực tiếp bằng burst_left)
		burst_left = 40;
		for (int i = 0; i < 10; i++) send_block(rand_full());   // bị chặn tới khi hết stall
		end_test("full_stall");
	endtask

	// --- Reset giữa chừng khi pipeline đang chạy ---
	task automatic test_mid_reset();
		begin_test("mid_reset");
		for (int i = 0; i < 12; i++) send_block(rand_full());
		idle(3);
		do_reset(2);                                  // block đang bay bị huỷ
		for (int i = 0; i < 20; i++) send_block(rand_narrow(8192));
		end_test("mid_reset");

		// reset ngay khi stall
		begin_test("mid_reset_in_stall");
		stall_pct = 50;
		for (int i = 0; i < 8; i++) send_block(rand_full());
		do_reset(3);
		for (int i = 0; i < 20; i++) send_block(rand_full());
		stall_pct = 0;
		end_test("mid_reset_in_stall");
	endtask

	//--------------------------------------------------------------------------
	// Main
	//--------------------------------------------------------------------------
	initial begin
`ifdef WAVES
		$dumpfile("tb_block_processor.vcd");
		$dumpvars(0, tb_block_processor);
`endif
		rst_n      = 1'b0;
		i_valid    = 1'b0;
		i_stall    = 1'b0;
		i_data     = '0;
		errors     = 0;
		warns      = 0;
		n_sent     = 0;
		n_chk_m    = 0;
		n_chk_d    = 0;
		tick       = 0;
		max_rel_err = 0.0;
		prev_ok    = 1'b0;

		$display("=== tb_block_processor: K_DIM=%0d DATA_W=%0d FRAC_W=%0d | latency m=%0d d=%0d ===",
		         K_DIM, DATA_W, FRAC_W, M_LAT, D_LAT);

		repeat (4) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		// Sau reset, không có valid nếu chưa gửi gì
		idle(25);
		if (o_valid_m !== 1'b0 || o_valid_d !== 1'b0)
			report_err("valid lên khi chưa có input");

		test_directed();
		test_walking_max();
		test_random_burst(300, 0);
		test_random_burst(300, 1);
		test_random_burst(300, 2);
		test_random_gaps(300);
		test_random_stall(300, 20, 1'b0);
		test_random_stall(300, 60, 1'b0);
		test_random_stall(300, 15, 1'b1);
		test_full_stall();
		test_mid_reset();

		idle(10);

		//----------------------------------------------------------------------
		// Tổng kết
		//----------------------------------------------------------------------
		if (n_sent != n_chk_m || n_sent != n_chk_d)
			// các block bị huỷ do reset giữa chừng được phép thiếu; chỉ báo thông tin
			$display("INFO: đã gửi %0d block, kiểm tra m=%0d d=%0d (chênh lệch do reset giữa chừng)",
			         n_sent, n_chk_m, n_chk_d);

		$display("=== Sai số tương đối lớn nhất so với 2^z lý tưởng: %0.3f%% (%0d cảnh báo > %0.1f%%) ===",
		         max_rel_err*100.0, warns, REL_ERR_WARN*100.0);
		$display("=== Tổng: %0d block đã gửi, %0d lần so sánh m, %0d lần so sánh d ===",
		         n_sent, n_chk_m, n_chk_d);

		if (errors == 0) $display("*** TEST PASSED ***");
		else             $display("*** TEST FAILED: %0d lỗi ***", errors);
		$finish;
	end

	// Watchdog
	initial begin
		#(CLK_PERIOD * 2_000_000);
		$display("*** TIMEOUT ***");
		$fatal(1);
	end

endmodule