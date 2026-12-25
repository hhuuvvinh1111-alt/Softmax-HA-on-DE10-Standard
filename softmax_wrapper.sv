module softmax_wrapper #(
    parameter int K_DIM    = 32,
    parameter int DATA_W   = 16,
    parameter int BEAT_W   = 512//K_DIM * DATA_W 512 bit
)(
    input  logic                   clk,
    input  logic                   rst_n,

    // =========================================================
    // 1. Avalon-MM Slave: Control & Status Registers (CSR)
    // =========================================================
    input  logic [3:0]             csr_address,
    input  logic                   csr_read,
    output logic [31:0]            csr_readdata,
    input  logic                   csr_write,
    input  logic [31:0]            csr_writedata,
    output logic                   irq,

    // =========================================================
    // 2. Avalon-ST Sink: Nhận dữ liệu từ DMA 1 (Đọc từ RAM)
    // =========================================================
    input  logic [BEAT_W - 1:0]    asi_data,
    input  logic                   asi_valid,
    output logic                   asi_ready,
    input  logic                   asi_startofpacket,
    input  logic                   asi_endofpacket,
    input  logic [5:0]             asi_empty,

    // =========================================================
    // 3. Avalon-ST Source: Gửi kết quả tới DMA 2 (Ghi vào RAM)
    // =========================================================
    output logic [BEAT_W - 1:0]    aso_data,
    output logic                   aso_valid,
    input  logic                   aso_ready,
    output logic                   aso_startofpacket,
    output logic                   aso_endofpacket,
    output logic [5:0]             aso_empty
);
	localparam int N_MAX = 32768;
	localparam int N_W = $clog2(N_MAX + 1);
	

    // ---------------------------------------------------------
    // Khai báo thanh ghi CSR & Kiểm tra gói tin
    // ---------------------------------------------------------
    logic [N_W - 1:0] reg_n;
    logic             reg_start;
    logic             reg_soft_rst;
    logic             reg_irq_en;
    logic             reg_done;
    logic             reg_err;
    logic             pkt_len_err;
    logic             core_err;
    logic             ip_busy;
    logic [31:0]      cycle_cnt;
    logic             ip_rst_n;

    logic [$clog2(N_MAX/K_DIM):0] total_beats;
    assign total_beats = (reg_n + K_DIM - 1) / K_DIM;
    assign reg_err     = core_err | pkt_len_err;
    assign ip_rst_n    = rst_n & ~reg_soft_rst;

    // Đọc/Ghi CSR
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_n        <= N_W'(4096);
            reg_start    <= 1'b0;
            reg_soft_rst <= 1'b0;
            reg_irq_en   <= 1'b0;
            reg_done     <= 1'b0;
        end else begin
            reg_start    <= 1'b0; // Tự xóa sau 1 chu kỳ pulse
            reg_soft_rst <= 1'b0; // Tự xóa sau 1 chu kỳ pulse

            if (csr_write) begin
                case (csr_address)
                    4'h0: begin // REG_CTRL: bit[0]=Start, bit[1]=Soft_Reset, bit[2]=IRQ_EN
                        reg_start    <= csr_writedata[0];
                        reg_soft_rst <= csr_writedata[1];
                        reg_irq_en   <= csr_writedata[2];
                    end
                    4'h1: begin // REG_STATUS: Ghi 1 vào bit[1] để xóa Done
                        if (csr_writedata[1]) reg_done <= 1'b0;
                    end
                    4'h2: begin // REG_N: Độ dài sequence (số phần tử)
                        reg_n <= csr_writedata[N_W - 1:0];
                    end
                    default: ;
                endcase
            end

            if (reg_soft_rst) begin
                reg_done <= 1'b0;
            end else if (aso_valid && aso_ready && aso_endofpacket) begin
                // Tự bật cờ Done khi beat cuối cùng được mSGDMA 2 nhận xong
                reg_done <= 1'b1;
            end
        end
    end

    // Đọc trạng thái CSR (readLatency = 0 trong Qsys)
    always_comb begin
        csr_readdata = 32'd0;
        case (csr_address)
            4'h0: csr_readdata = {29'd0, reg_irq_en, reg_soft_rst, reg_start};
            4'h1: csr_readdata = {29'd0, reg_err, reg_done, ip_busy};
            4'h2: csr_readdata = 32'(reg_n);
            4'h3: csr_readdata = cycle_cnt;
            default: csr_readdata = 32'd0;
        endcase
    end

    assign irq = reg_irq_en & reg_done;

    // ---------------------------------------------------------
    // Đo hiệu năng (Performance Counter) & Trạng thái Busy
    // ---------------------------------------------------------
    always_ff @(posedge clk or negedge ip_rst_n) begin
        if (!ip_rst_n) begin
            cycle_cnt <= '0;
            ip_busy   <= 1'b0;
        end else begin
            if (reg_start) begin
                cycle_cnt <= '0;
                ip_busy   <= 1'b1;
            end else if (ip_busy) begin
                if (aso_valid && aso_ready && aso_endofpacket) begin
                    ip_busy <= 1'b0;
                end else begin
                    cycle_cnt <= cycle_cnt + 1'b1;
                end
            end
        end
    end

    // ---------------------------------------------------------
    // Kiểm tra chéo gói tin đầu vào (Avalon-ST Sink Sanity Check)
    // ---------------------------------------------------------
    logic [$clog2(N_MAX/K_DIM):0] in_beat_cnt;
    logic in_transfer;
    assign in_transfer = asi_valid && asi_ready;

    always_ff @(posedge clk or negedge ip_rst_n) begin
        if (!ip_rst_n) begin
            in_beat_cnt <= '0;
            pkt_len_err <= 1'b0;
        end else if (reg_start) begin
            in_beat_cnt <= '0;
            pkt_len_err <= 1'b0;
        end else if (in_transfer) begin
            // Kiểm tra SOP ở beat đầu và EOP ở beat cuối
            if ((in_beat_cnt == 0 && !asi_startofpacket) ||
                (asi_endofpacket && (in_beat_cnt != total_beats - 1)) ||
                (!asi_endofpacket && (in_beat_cnt == total_beats - 1))) begin
                pkt_len_err <= 1'b1;
            end

            if (asi_endofpacket) begin
                in_beat_cnt <= '0;
            end else begin
                in_beat_cnt <= in_beat_cnt + 1'b1;
            end
        end
    end

    // ---------------------------------------------------------
    // Kết nối với lõi softmax_top (Chuyển đổi Endianness Avalon-ST <-> Little-Endian 16-bit)
    // ---------------------------------------------------------
    logic                              core_stall;
    logic                              core_valid_out;
    logic [K_DIM - 1:0][DATA_W - 1:0]  core_data_in;
    logic [K_DIM - 1:0][DATA_W - 1:0]  core_data_out;

    genvar gi;
    generate
        for (gi = 0; gi < K_DIM; gi = gi + 1) begin : gen_endian_map
            // Với firstSymbolInHighOrderBits=true (symbol 8-bit):
            // Phần tử gi nằm tại lát [511 - 16*gi -: 16], trong đó byte thấp ở nửa trên, byte cao ở nửa dưới.
            localparam int MSB_BASE = (K_DIM - 1 - gi) * DATA_W;
            assign core_data_in[gi] = {asi_data[MSB_BASE + 7 : MSB_BASE],
                                       asi_data[MSB_BASE + 15 : MSB_BASE + 8]};
        end
    endgenerate

    // Chỉ mở cổng nhận dữ liệu khi IP đã được Start và Output FIFO chưa gần đầy
    assign asi_ready = ip_busy && !core_stall;

    softmax_top #(
        .K_DIM(K_DIM),
        .DATA_W(DATA_W),
        .N_MAX(N_MAX)
    ) u_softmax_core (
        .clk     (clk),
        .rst_n   (ip_rst_n),
        .i_valid (in_transfer), // Chỉ nạp khi handshake Avalon-ST Sink thành công
        .i_stall (core_stall),
        .i_n     (reg_n),
        .i_data  (core_data_in),
        .o_valid (core_valid_out),
        .o_data  (core_data_out),
        .o_err   (core_err)
    );

    // ---------------------------------------------------------
    // Output FIFO (RTL đồng bộ 1-clk) + Bộ đếm mức đầy (Almost Full)
    // ---------------------------------------------------------
    localparam int FIFO_DEPTH = 32;
    localparam int ALMOST_FULL_TH = FIFO_DEPTH - 4; // Chừa 4 ô làm vùng đệm phanh

    logic fifo_full, fifo_empty;
    logic fifo_wr_en, fifo_rd_en;
    logic [BEAT_W - 1:0] fifo_dout;
    logic [$clog2(FIFO_DEPTH + 1) - 1:0] fifo_count;

    assign fifo_wr_en = core_valid_out && !core_stall && !fifo_full;

    // Bộ đếm số phần tử hiện có trong u_out_fifo để tạo ngưỡng almost_full chính xác
    always_ff @(posedge clk or negedge ip_rst_n) begin
        if (!ip_rst_n) begin
            fifo_count <= '0;
        end else begin
            case ({fifo_wr_en, fifo_rd_en})
                2'b10:   fifo_count <= fifo_count + 1'b1;
                2'b01:   fifo_count <= fifo_count - 1'b1;
                default: fifo_count <= fifo_count;
            endcase
        end
    end

    assign core_stall = (fifo_count >= ALMOST_FULL_TH);

    fifo #(
        .WIDTH(BEAT_W),
        .DEPTH(FIFO_DEPTH)
    ) u_out_fifo (
        .clk     (clk),
        .rst_n   (ip_rst_n),
        .i_stall (1'b0), // Việc điều khiển đọc được quản lý trực tiếp bởi fifo_rd_en
        .i_wr_en (fifo_wr_en),
        .i_data  (core_data_out),
        .i_rd_en (fifo_rd_en),
        .o_data  (fifo_dout),
        .o_empty (fifo_empty),
        .o_full  (fifo_full)
    );

    // ---------------------------------------------------------
    // Tầng chuyển đổi Show-Ahead (1-clk Sync FIFO -> Avalon-ST Source)
    // ---------------------------------------------------------
    logic out_reg_valid; // Dữ liệu trên aso_data đang hợp lệ
    logic rd_pending;    // Đã phát lệnh đọc ở clk trước, dữ liệu đang từ BRAM ra ở clk này

    // Phát lệnh đọc khi FIFO còn dữ liệu, không có lệnh đọc đang chờ,
    // và thanh ghi ngõ ra đang trống HOẶC đang được mSGDMA tiêu thụ ngay nhịp này
    assign fifo_rd_en = !fifo_empty && !rd_pending && (!out_reg_valid || aso_ready);

    always_ff @(posedge clk or negedge ip_rst_n) begin
        if (!ip_rst_n) begin
            rd_pending    <= 1'b0;
            out_reg_valid <= 1'b0;
        end else begin
            rd_pending <= fifo_rd_en;

            if (rd_pending) begin
                // Dữ liệu từ BRAM đã xuất hiện trên fifo_dout -> chốt valid ngõ ra
                out_reg_valid <= 1'b1;
            end else if (aso_ready) begin
                // mSGDMA đã đọc xong beat hiện tại và chưa có beat mới nạp vào
                out_reg_valid <= 1'b0;
            end
        end
    end

    generate
        for (gi = 0; gi < K_DIM; gi = gi + 1) begin : gen_out_endian_map
            localparam int MSB_BASE = (K_DIM - 1 - gi) * DATA_W;
            localparam int LSB_BASE = gi * DATA_W;
            assign aso_data[MSB_BASE + 15 : MSB_BASE] = {fifo_dout[LSB_BASE + 7 : LSB_BASE],
                                                         fifo_dout[LSB_BASE + 15 : LSB_BASE + 8]};
        end
    endgenerate
    assign aso_valid = out_reg_valid;
    assign aso_empty = 6'd0;

    // ---------------------------------------------------------
    // Bộ đếm tạo SOP và EOP cho DMA 2
    // ---------------------------------------------------------
    logic [$clog2(N_MAX/K_DIM):0] out_beat_cnt;

    assign aso_startofpacket = (out_beat_cnt == 0);
    assign aso_endofpacket   = (out_beat_cnt == total_beats - 1);

    always_ff @(posedge clk or negedge ip_rst_n) begin
        if (!ip_rst_n) begin
            out_beat_cnt <= '0;
        end else if (reg_start) begin
            out_beat_cnt <= '0;
        end else if (aso_valid && aso_ready) begin
            if (aso_endofpacket) begin
                out_beat_cnt <= '0;
            end else begin
                out_beat_cnt <= out_beat_cnt + 1'b1;
            end
        end
    end

endmodule