`timescale 1ns/1ps
//============================================================================
// Testbench toàn diện (Self-checking Testbench) cho softmax_top
//
// Tính năng:
//   - Hỗ trợ các kích thước N = 4096, 8192, 16384, 32768 (hoặc chỉ định qua +N=<n>)
//   - 9 pattern kiểm thử: P_NEG, P_POS, P_MIX, B_ALL_MAX, B_ALL_MIN, B_ZERO,
//                         B_EXTREME_MIX, B_EDGE_SAFE, B_FIRST_LAST (hoặc qua +PAT=<pat>)
//   - Hỗ trợ mô phỏng ngẫu nhiên Stall (+STALL=<%>) và Bubble/Gap (+GAP=<%>)
//   - Handshake chuẩn: nạp beat khi (i_valid && !i_stall), nhận beat khi (o_valid && !i_stall)
//   - Kiểm thử phát hiện lỗi (Error Detection): kiểm tra o_err khi N=0 hoặc N > N_MAX
//   - Kiểm thử truyền liên tục nhiều vector (Back-to-back testing) không cần reset giữa chừng
//   - Tự động fallback sinh vector nội bộ nếu không tìm thấy file vector ngoài
//   - Xuất kết quả ra file .hex phục vụ script Python đối soát
//   - Đo lường và in báo cáo độ trễ (latency) và thông lượng (throughput)
//
// Các Plusargs:
//   +SEED=<n>        : Thiết lập seed ngẫu nhiên (mặc định 1)
//   +VEC_DIR=<dir>   : Thư mục chứa vector đầu vào (mặc định D:/pyprojects/test_vectors)
//   +RES_DIR=<dir>   : Thư mục lưu kết quả xuất ra (mặc định D:/pyprojects/test_results)
//   +N=<n>           : Chạy riêng kích thước N cụ thể (VD: +N=4096)
//   +PAT=<name>      : Chạy riêng pattern cụ thể (VD: +PAT=P_MIX, +PAT=B_ALL_MAX)
//   +STALL=<%>       : Tỷ lệ phần trăm chu kỳ kích hoạt i_stall (0..99, mặc định 0)
//   +GAP=<%>         : Tỷ lệ phần trăm chu kỳ ngắt i_valid tạo bubble (0..99, mặc định 0)
//   +SAVE=<0|1>      : Bật/tắt lưu file kết quả .hex (mặc định 1)
//   +VERBOSE=<0|1>   : In chi tiết các phần tử sai số (mặc định 0)
//============================================================================
module tb_softmax_top;

	//--------------------------------------------------------------------------
	// Tham số cấu hình (Đồng bộ chuẩn xác với RTL softmax_top)
	//--------------------------------------------------------------------------
	localparam int K_DIM    = 32;
	localparam int DATA_W   = 16;
	localparam int FRAC_W   = 12;
	localparam int FRAC_O_W = 15;
	localparam int N_MAX    = 32768;
	localparam int N_W      = $clog2(N_MAX + 1);

	localparam int SAFE_LIM = 22528;   // 5.5 * 2^12 : an toàn chưa tràn ở pre_process

	// Ngưỡng sai số (theo LSB của Q1.15, 1 LSB = 1/32768)
	localparam real ABS_TOL_LSB = 2.0;    // Sai số tuyệt đối cho phép do lượng tử hóa
	localparam real REL_TOL     = 0.04;   // 4% sai số tương đối do xấp xỉ Mitchell
	localparam real SUM_TOL     = 0.04;   // Tổng phân phối xác suất không vượt quá 1.0 + 0.04

	localparam int CLK_HALF     = 5;      // Chu kỳ clock = 10ns (100 MHz)

	//--------------------------------------------------------------------------
	// Giao tiếp DUT
	//--------------------------------------------------------------------------
	logic clk, rst_n, i_valid, i_stall;
	logic [N_W - 1:0] i_n;
	logic signed [K_DIM - 1:0][DATA_W - 1:0] i_data;
	logic o_valid;
	logic [K_DIM - 1:0][DATA_W - 1:0] o_data;
	logic o_err;

	softmax_top #(
		.K_DIM(K_DIM),
		.DATA_W(DATA_W),
		.FRAC_W(FRAC_W),
		.FRAC_O_W(FRAC_O_W),
		.N_MAX(N_MAX)
	) dut (
		.clk(clk),
		.rst_n(rst_n),
		.i_valid(i_valid),
		.i_stall(i_stall),
		.i_n(i_n),
		.i_data(i_data),
		.o_valid(o_valid),
		.o_data(o_data),
		.o_err(o_err)
	);

	initial clk = 1'b0;
	always #(CLK_HALF) clk = ~clk;

	//--------------------------------------------------------------------------
	// Bộ nhớ đệm lưu trữ vector
	//--------------------------------------------------------------------------
	logic signed [DATA_W - 1:0] vec     [N_MAX];
	logic        [DATA_W - 1:0] out_vec [N_MAX];
	real p_ideal [N_MAX];
	real p_wrap  [N_MAX];

	int out_cnt;          // Số beat đầu ra đã thu được
	bit capture_en;
	int first_out_cyc;    // Chu kỳ xuất hiện beat đầu tiên
	int last_out_cyc;     // Chu kỳ xuất hiện beat cuối cùng
	int cyc;              // Đếm chu kỳ toàn cục

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) cyc <= 0;
		else        cyc <= cyc + 1;
	end

	// Bộ Monitor thu nhận dữ liệu: chỉ nhận khi o_valid bật và không bị stall
	always @(posedge clk) begin
		if (rst_n && capture_en && o_valid && !i_stall) begin
			if (out_cnt < N_MAX / K_DIM) begin
				for (int j = 0; j < K_DIM; j++) begin
					out_vec[out_cnt * K_DIM + j] <= o_data[j];
				end
			end
			if (out_cnt == 0) first_out_cyc <= cyc;
			last_out_cyc <= cyc;
			out_cnt <= out_cnt + 1;
		end
	end

	//--------------------------------------------------------------------------
	// Định nghĩa các Pattern kiểm thử
	//--------------------------------------------------------------------------
	typedef enum int {
		P_NEG, P_POS, P_MIX,
		B_ALL_MAX,      // Tất cả phần tử = 0x7FFF (+7.9997 Q4.12)
		B_ALL_MIN,      // Tất cả phần tử = 0x8000 (-8.0 Q4.12)
		B_ZERO,         // Tất cả phần tử = 0x0000
		B_EXTREME_MIX,  // Trộn cực hạn giữa 0x7FFF và 0x8000 (full-range wrap)
		B_EDGE_SAFE,    // Dải biên an toàn {+-SAFE_LIM, 0, +-1}
		B_FIRST_LAST    // Biên đầu và cuối = +SAFE_LIM, ở giữa = -SAFE_LIM
	} pat_e;

	function automatic string pat_name(pat_e p);
		case (p)
			P_NEG:         return "NEG";
			P_POS:         return "POS";
			P_MIX:         return "MIX";
			B_ALL_MAX:     return "BND_ALL_MAX";
			B_ALL_MIN:     return "BND_ALL_MIN";
			B_ZERO:        return "BND_ZERO";
			B_EXTREME_MIX: return "BND_EXTREME_MIX";
			B_EDGE_SAFE:   return "BND_EDGE_SAFE";
			B_FIRST_LAST:  return "BND_FIRST_LAST";
			default:       return "UNKNOWN";
		endcase
	endfunction

	function automatic string pat_file_name(pat_e p);
		case (p)
			P_NEG:         return "P_NEG";
			P_POS:         return "P_POS";
			P_MIX:         return "P_MIX";
			B_ALL_MAX:     return "B_ALL_MAX";
			B_ALL_MIN:     return "B_ALL_MIN";
			B_ZERO:        return "B_ZERO";
			B_EXTREME_MIX: return "B_EXTREME_MIX";
			B_EDGE_SAFE:   return "B_EDGE_SAFE";
			B_FIRST_LAST:  return "B_FIRST_LAST";
			default:       return "UNKNOWN";
		endcase
	endfunction

	function automatic bit use_wrap_ref(pat_e p);
		return (p == B_ALL_MAX) || (p == B_ALL_MIN) || (p == B_EXTREME_MIX);
	endfunction

	function automatic bit match_pattern(pat_e p, string filter);
		if (filter == "ALL" || filter == "" || filter == "*") return 1'b1;
		return (pat_file_name(p) == filter || pat_name(p) == filter);
	endfunction

	function automatic int rnd_range(int lo, int hi);
		return lo + int'($urandom % (hi - lo + 1));
	endfunction

	// Cấu hình đường dẫn và plusargs
	string vec_dir  = "D:/pyprojects/test_vectors";
	string res_dir  = "D:/pyprojects/test_results";
	string test_pat = "ALL";
	int    test_n   = 0;
	int    stall_pct= 0;
	int    gap_pct  = 0;
	int    save_en  = 1;
	int    verbose  = 0;

	//--------------------------------------------------------------------------
	// Tải file vector hoặc tự động sinh fallback
	//--------------------------------------------------------------------------
	task automatic load_vector(pat_e p, int n);
		string file_path;
		int fd;
		file_path = $sformatf("%s/vec_N%0d_%s.hex", vec_dir, n, pat_file_name(p));
		fd = $fopen(file_path, "r");
		if (fd == 0) begin
			$display("   [INFO] Khong mo duoc file: %s -> tu dong sinh vector noi bo!", file_path);
			gen_vector(p, n);
		end else begin
			$fclose(fd);
			$readmemh(file_path, vec);
		end
	endtask

	task automatic gen_vector(pat_e p, int n);
		for (int i = 0; i < n; i++) begin
			case (p)
				P_NEG:         vec[i] = 16'(rnd_range(-SAFE_LIM, -1));
				P_POS:         vec[i] = 16'(rnd_range(1, SAFE_LIM));
				P_MIX:         vec[i] = 16'(rnd_range(-SAFE_LIM, SAFE_LIM));
				B_ALL_MAX:     vec[i] = 16'sh7FFF;
				B_ALL_MIN:     vec[i] = 16'sh8000;
				B_ZERO:        vec[i] = 16'sh0000;
				B_EXTREME_MIX: vec[i] = ($urandom % 2) ? 16'sh7FFF : 16'sh8000;
				B_EDGE_SAFE: begin
					case ($urandom % 5)
						0: vec[i] = 16'(SAFE_LIM);
						1: vec[i] = 16'(-SAFE_LIM);
						2: vec[i] = 16'sd0;
						3: vec[i] = 16'sd1;
						default: vec[i] = -16'sd1;
					endcase
				end
				B_FIRST_LAST:  vec[i] = (i == 0 || i == n - 1) ? 16'(SAFE_LIM) : 16'(-SAFE_LIM);
				default:       vec[i] = '0;
			endcase
		end
	endtask

	task automatic save_result(pat_e p, int n, int valid_items);
		string file_path;
		int fd;
		if (!save_en) return;
		file_path = $sformatf("%s/res_N%0d_%s.hex", res_dir, n, pat_file_name(p));
		fd = $fopen(file_path, "w");
		if (fd == 0) begin
			$display("   [WARN] Khong tao duoc file ket qua: %s (Kiem tra thu muc da ton tai chua)", file_path);
		end else begin
			for (int i = 0; i < valid_items; i++) begin
				$fwrite(fd, "%04h\n", out_vec[i]);
			end
			$fclose(fd);
		end
	endtask

	//--------------------------------------------------------------------------
	// Mô hình toán học tham chiếu (Golden Models)
	//--------------------------------------------------------------------------
	function automatic int pre_wrap(int x);
		int m;
		logic signed [15:0] t;
		m = x + (x >>> 2) + (x >>> 3) + (x >>> 4) + (x >>> 8) + (x >>> 12);
		t = m[15:0];
		return int'(t);
	endfunction

	task automatic compute_ref(int n);
		real xmax_i, xmax_w, sum_i, sum_w, xr, xw;
		xmax_i = -1.0e30;
		xmax_w = -1.0e30;
		for (int i = 0; i < n; i++) begin
			xr = real'(int'(vec[i])) / 4096.0;
			xw = real'(pre_wrap(int'(vec[i]))) / 4096.0;
			if (xr > xmax_i) xmax_i = xr;
			if (xw > xmax_w) xmax_w = xw;
		end
		sum_i = 0.0;
		sum_w = 0.0;
		for (int i = 0; i < n; i++) begin
			xr = real'(int'(vec[i])) / 4096.0;
			xw = real'(pre_wrap(int'(vec[i]))) / 4096.0;
			p_ideal[i] = $exp(xr - xmax_i);
			p_wrap[i]  = $pow(2.0, xw - xmax_w);
			sum_i += p_ideal[i];
			sum_w += p_wrap[i];
		end
		for (int i = 0; i < n; i++) begin
			p_ideal[i] = p_ideal[i] / sum_i;
			p_wrap[i]  = p_wrap[i]  / sum_w;
		end
	endtask

	//--------------------------------------------------------------------------
	// Reset điều khiển
	//--------------------------------------------------------------------------
	task automatic do_reset();
		rst_n      = 1'b0;
		i_valid    = 1'b0;
		i_stall    = 1'b0;
		i_n        = '0;
		i_data     = '0;
		capture_en = 1'b0;
		repeat (5) @(negedge clk);
		rst_n      = 1'b1;
		repeat (2) @(negedge clk);
	endtask

	//--------------------------------------------------------------------------
	// Tác vụ nạp vector (Driver có hỗ trợ Stall và Bubble/Gap)
	//--------------------------------------------------------------------------
	task automatic drive_vector(int n);
		int nblk = n / K_DIM;
		for (int b = 0; b < nblk; b++) begin
			bit accepted = 1'b0;
			while (!accepted) begin
				@(negedge clk);
				i_stall = (stall_pct > 0) && ($urandom_range(99) < stall_pct);

				// Xử lý chèn bubble/gap
				if (gap_pct > 0 && ($urandom_range(99) < gap_pct)) begin
					i_valid = 1'b0;
					i_data  = '{default:'x};
				end else begin
					i_valid = 1'b1;
					i_n     = N_W'(n);
					for (int j = 0; j < K_DIM; j++) begin
						i_data[j] = vec[b * K_DIM + j];
					end
					accepted = !i_stall;
				end
			end
		end
		@(negedge clk);
		i_valid = 1'b0;
		i_data  = '0;
	endtask

	//--------------------------------------------------------------------------
	// Thực thi 1 ca kiểm thử hoàn chỉnh
	//--------------------------------------------------------------------------
	int total_tests  = 0;
	int failed_tests = 0;

	task automatic run_test(pat_e p, int n);
		int nblk, tmo, extra_before, captured_items, drv_start_cyc;
		bit pass, wrap_ref;
		int bad_cnt, first_bad;
		real err_lsb, tol, pref, max_err_lsb, max_err_ideal_lsb, sum_dut, ref_lsb;
		real max_rel;
		int  max_err_idx;
		bit  size_ok, err_ok, sum_ok, tol_ok;
		real sum_dev, throughput;
		int  total_latency;

		nblk     = n / K_DIM;
		wrap_ref = use_wrap_ref(p);

		// Làm sạch bộ đệm
		for (int i = 0; i < N_MAX; i++) out_vec[i] = '0;

		load_vector(p, n);
		compute_ref(n);

		do_reset();
		out_cnt       = 0;
		first_out_cyc = -1;
		last_out_cyc  = -1;
		capture_en    = 1'b1;
		drv_start_cyc = cyc;

		// 1. Nạp vector đầu vào
		drive_vector(n);

		// 2. Chờ kết quả đầu ra (timeout tính toán theo stall_pct)
		tmo = (stall_pct > 0) ? (10 * nblk + 2000) : (4 * nblk + 1200);
		for (int t = 0; t < tmo && out_cnt < nblk; t++) begin
			@(negedge clk);
			if (stall_pct > 0) i_stall = ($urandom_range(99) < stall_pct);
			else               i_stall = 1'b0;
		end

		// 3. Kiểm tra tính ổn định, không có o_valid thừa
		extra_before = out_cnt;
		repeat (150) begin
			@(negedge clk);
			if (stall_pct > 0) i_stall = ($urandom_range(99) < stall_pct);
			else               i_stall = 1'b0;
		end
		capture_en = 1'b0;
		i_stall    = 1'b0;

		// 4. Lưu kết quả
		captured_items = (out_cnt * K_DIM > N_MAX) ? N_MAX : (out_cnt * K_DIM);
		save_result(p, n, captured_items);

		size_ok = (extra_before == nblk) && (out_cnt == nblk);
		err_ok  = (o_err == 1'b0);

		// 5. Đánh giá sai số so với Golden Model
		max_err_lsb       = 0.0;
		max_err_ideal_lsb = 0.0;
		max_rel           = 0.0;
		max_err_idx       = 0;
		bad_cnt           = 0;
		first_bad         = -1;
		sum_dut           = 0.0;

		if (extra_before >= nblk) begin
			for (int i = 0; i < n; i++) begin
				real dut_lsb, e_ref, e_idl;
				dut_lsb = real'(int'(out_vec[i]));
				sum_dut += dut_lsb;
				pref    = wrap_ref ? p_wrap[i] : p_ideal[i];
				ref_lsb = pref * 32768.0;
				e_ref   = (dut_lsb > ref_lsb) ? (dut_lsb - ref_lsb) : (ref_lsb - dut_lsb);
				e_idl   = p_ideal[i] * 32768.0;
				e_idl   = (dut_lsb > e_idl) ? (dut_lsb - e_idl) : (e_idl - dut_lsb);

				if (e_ref > max_err_lsb) begin
					max_err_lsb = e_ref;
					max_err_idx = i;
				end
				if (e_idl > max_err_ideal_lsb) max_err_ideal_lsb = e_idl;
				if (ref_lsb > 16.0 && (e_ref / ref_lsb) > max_rel) max_rel = e_ref / ref_lsb;

				tol = ABS_TOL_LSB + REL_TOL * ref_lsb;
				if (e_ref > tol) begin
					bad_cnt++;
					if (first_bad < 0) first_bad = i;
				end
			end
		end

		sum_dev       = (sum_dut / 32768.0) - 1.0;
		sum_ok        = (sum_dev <= SUM_TOL);
		tol_ok        = (bad_cnt == 0);
		total_latency = (last_out_cyc >= drv_start_cyc) ? (last_out_cyc - drv_start_cyc) : 0;
		throughput    = (total_latency > 0) ? (real'(n) / real'(total_latency)) : 0.0;

		pass = size_ok && err_ok && sum_ok && tol_ok;

		total_tests++;
		if (!pass) failed_tests++;

		$display("[%s] N=%-5d %-16s | beats=%0d/%0d err=%0b | maxErr=%6.2f LSB (idl:%6.2f) maxRel=%5.2f%% | sum=%7.5f | bad=%0d | lat=%0dcyc (%4.2f items/c)",
			pass ? "PASS" : "FAIL", n, pat_name(p),
			out_cnt, nblk, o_err, max_err_lsb, max_err_ideal_lsb,
			max_rel * 100.0, sum_dut / 32768.0, bad_cnt, total_latency, throughput);

		if (!pass || verbose) begin
			if (!size_ok) $display("       -> LOI: So beat dau ra sai: nhan %0d, ky vong %0d", out_cnt, nblk);
			if (!err_ok)  $display("       -> LOI: o_err duoc bat len (o_err = 1)");
			if (!sum_ok)  $display("       -> LOI: Tong dau ra vuot 1.0 mot luong %0.4f (> tol %0.4f)", sum_dev, SUM_TOL);
			if (!tol_ok && first_bad >= 0)
				$display("       -> %0d phan tu vuot nguong, vi tri dau tien idx=%0d: in=%0d(0x%04h) dut=%0d ref=%0.2f ideal=%0.2f",
					bad_cnt, first_bad, int'(vec[first_bad]), vec[first_bad],
					int'(out_vec[first_bad]),
					(wrap_ref ? p_wrap[first_bad] : p_ideal[first_bad]) * 32768.0,
					p_ideal[first_bad] * 32768.0);
		end
	endtask

	//--------------------------------------------------------------------------
	// Kiểm thử kiểm tra phát hiện lỗi (Error Detection Test)
	//--------------------------------------------------------------------------
	task automatic test_error_handling();
		$display("\n>>> [KIEM THU PHAT HIEN LOI (Error Handling Test)] <<<");
		do_reset();

		// Test 1: N = 0 (Không hợp lệ)
		@(negedge clk);
		i_valid = 1'b1;
		i_n     = '0;
		i_data  = '0;
		@(negedge clk);
		i_valid = 1'b0;
		repeat (3) @(negedge clk);
		if (o_err === 1'b1) begin
			$display("   [PASS] Phat hien N=0 hop le: o_err da bat thanh cong.");
			total_tests++;
		end else begin
			$display("   [FAIL] N=0 nhung o_err khong bat!");
			total_tests++; failed_tests++;
		end

		do_reset();
		// Test 2: N > N_MAX (Không hợp lệ)
		@(negedge clk);
		i_valid = 1'b1;
		i_n     = N_W'(N_MAX + 1);
		i_data  = '0;
		@(negedge clk);
		i_valid = 1'b0;
		repeat (3) @(negedge clk);
		if (o_err === 1'b1) begin
			$display("   [PASS] Phat hien N > N_MAX hop le: o_err da bat thanh cong.");
			total_tests++;
		end else begin
			$display("   [FAIL] N > N_MAX nhung o_err khong bat!");
			total_tests++; failed_tests++;
		end
	endtask

	//--------------------------------------------------------------------------
	// Kiểm thử truyền nhiều vector liên tiếp không reset (Back-to-back testing)
	//--------------------------------------------------------------------------
	task automatic test_back_to_back();
		int n_b2b = 1024;
		int nblk = n_b2b / K_DIM;
		int total_recv = 0;
		int tmo = 1000;
		$display("\n>>> [KIEM THU BACK-TO-BACK (Khong reset giua 2 vector)] <<<");
		do_reset();
		capture_en = 1'b1;
		out_cnt = 0;

		// Nạp Vector 1
		gen_vector(P_MIX, n_b2b);
		drive_vector(n_b2b);

		// Cho phep nhan het vector 1
		for (int t = 0; t < tmo && out_cnt < nblk; t++) @(negedge clk);

		if (out_cnt == nblk) begin
			$display("   -> Vector 1 da xuat du %0d beat. Tiep tuc bom Vector 2...", out_cnt);
		end else begin
			$display("   -> [FAIL] Vector 1 chua xong da timeout!");
			total_tests++; failed_tests++;
			return;
		end

		// Ngay lap tuc bom Vector 2
		out_cnt = 0;
		gen_vector(P_POS, n_b2b);
		drive_vector(n_b2b);

		for (int t = 0; t < tmo && out_cnt < nblk; t++) @(negedge clk);

		if (out_cnt == nblk) begin
			$display("   [PASS] Vector 2 da xuat du %0d beat back-to-back thanh cong!", out_cnt);
			total_tests++;
		end else begin
			$display("   [FAIL] Vector 2 khong xuat du beat: nhan %0d/%0d", out_cnt, nblk);
			total_tests++; failed_tests++;
		end
		capture_en = 1'b0;
	endtask

	//--------------------------------------------------------------------------
	// Luồng chạy chính (Main Initial Block)
	//--------------------------------------------------------------------------
	int default_sizes [4] = '{4096, 8192, 16384, 32768};
	int active_sizes  [$];
	int seed;
	int current_n;

	initial begin
		total_tests  = 0;
		failed_tests = 0;
		capture_en   = 1'b0;
		rst_n = 1'b0; i_valid = 1'b0; i_stall = 1'b0; i_n = '0; i_data = '0;

		// Đọc cấu hình từ dòng lệnh
		if (!$value$plusargs("SEED=%d", seed))         seed = 1;
		if (!$value$plusargs("VEC_DIR=%s", vec_dir))   vec_dir = "D:/pyprojects/test_vectors";
		if (!$value$plusargs("RES_DIR=%s", res_dir))   res_dir = "D:/pyprojects/test_results";
		if (!$value$plusargs("N=%d", test_n))          test_n = 0;
		if (!$value$plusargs("PAT=%s", test_pat))      test_pat = "ALL";
		if (!$value$plusargs("STALL=%d", stall_pct))   stall_pct = 0;
		if (!$value$plusargs("GAP=%d", gap_pct))       gap_pct = 0;
		if (!$value$plusargs("SAVE=%d", save_en))      save_en = 1;
		if (!$value$plusargs("VERBOSE=%d", verbose))   verbose = 0;

		void'($urandom(seed));

		$display("==========================================================================================");
		$display("=== TESTBENCH SOFTMAX_TOP | K_DIM=%0d N_MAX=%0d SEED=%0d", K_DIM, N_MAX, seed);
		$display("=== Config: STALL=%0d%% | GAP=%0d%% | PAT=%s | N=%0d | SAVE=%0d",
			stall_pct, gap_pct, test_pat, test_n, save_en);
		$display("=== Path: VEC_DIR=%s", vec_dir);
		$display("===       RES_DIR=%s", res_dir);
		$display("==========================================================================================");

		// Xác định danh sách kích thước N cần chạy
		if (test_n > 0) begin
			active_sizes.push_back(test_n);
		end else begin
			foreach (default_sizes[s]) active_sizes.push_back(default_sizes[s]);
		end

		// Chạy các bài test ma trận kích thước x pattern
		foreach (active_sizes[s]) begin
			current_n = active_sizes[s];
			$display("\n>>> Kiem tra kich thuoc N = %0d (%0d beats) <<<", current_n, current_n / K_DIM);
			for (int p = int'(P_NEG); p <= int'(B_FIRST_LAST); p++) begin
				if (match_pattern(pat_e'(p), test_pat)) begin
					run_test(pat_e'(p), current_n);
				end
			end
		end

		// Kiểm thử phát hiện lỗi (Error handling)
		test_error_handling();

		// Kiểm thử chạy back-to-back
		test_back_to_back();

		// Báo cáo tổng kết
		$display("\n==========================================================================================");
		$display("=== TONG KET: %0d test hoan tat | %0d FAIL | %0d PASS",
			total_tests, failed_tests, total_tests - failed_tests);
		if (failed_tests == 0)
			$display(">>> KET LUAN: TAT CA CAC BAI TEST DA DAT (ALL TESTS PASSED) <<<");
		else
			$display(">>> KET LUAN: CO %0d BAI TEST BI LOI (SOME TESTS FAILED) <<<", failed_tests);
		$display("==========================================================================================\n");

		$finish;
	end

	// Watchdog timeout đề phòng treo vĩnh viễn
	initial begin
		#(1_000_000_000); // 1 giây mô phỏng
		$display("\n[FATAL] WATCHDOG TIMEOUT: Testbench bi treo qua lau!");
		$finish;
	end

endmodule
