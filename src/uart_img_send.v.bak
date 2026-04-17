`timescale 1ns / 1ps
// =============================================================================
// 模块：uart_img_send
// 功能：将 5 片 RAM 中冻结的 640×480 帧图像经 UART 顺序发送至 PC
//
// 发送协议（PC 端对应 recv_image.py）：
//   ① 2 字节同步头：0xFF  0xFF
//   ② 307200 像素 × 2 字节/像素 = 614400 字节原始像素数据
//      每像素 10-bit（R3G4B3）拆为：
//        高字节 = {6'b0, pixel[9:8]}   (值域 0x00..0x03)
//        低字节 =  pixel[7:0]
//
// RAM 存储结构（与顶层一致）：
//   seg0 = RAM1, rows 0-95   (61440 像素/段)
//   seg1 = RAM2, rows 96-191
//   seg2 = RAM3, rows 192-287
//   seg3 = RAM4, rows 288-383
//   seg4 = RAM5, rows 384-479
//
// 时序注意：
//   · 本模块运行于 clk_vga（25 MHz），以便直接使用 RAM 读时钟域
//   · RAM1 outdata_reg_b = CLOCK1 → 呈现 2 拍延迟，需等 2 个时钟后才读数据
//   · uart_tx 在 tx_start 被采样的下一个时钟上置 tx_busy，
//     故在 BUSY 等待态中无需额外 1 拍（已通过中间态隔离）
//
// 接口：
//   send_start  — 1 clk 脉冲，在 HOLD 状态下由顶层触发（clk_vga 域）
//   q1..q5      — 各 RAM 读数据端口
//   scan_addr   — 驱动 5 片 RAM rdaddress（由顶层 MUX 选路）
//   scan_seg    — 当前扫描段（0-4）
//   scan_active — 高：UART 扫描占用 RAM 读端口；低：VGA 正常使用
//   uart_tx     — 串行输出引脚
//   send_done   — 高脉冲（持续 4 拍）表示传输完成
// =============================================================================
module uart_img_send #(
    parameter integer CLK_FREQ    = 25_000_000,
    parameter integer BAUD        = 115_200,
    parameter integer PIX_PER_SEG = 61440,     // 96 × 640
    parameter integer NUM_SEGS    = 5
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        send_start,

    // RAM 读数据
    input  wire [9:0]  q1, q2, q3, q4, q5,

    // RAM 读端口驱动（接入顶层 MUX）
    output reg  [15:0] scan_addr,
    output reg  [2:0]  scan_seg,
    output reg         scan_active,

    // 串行输出
    output wire        uart_tx,

    // 传输完成脉冲（持续 4 clk_vga 拍）
    output reg         send_done
);

    // =========================================================================
    // 内部 UART TX
    // =========================================================================
    reg        tx_start_r;
    reg  [7:0] tx_data_r;
    wire       tx_busy_w;

    uart_tx #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD    (BAUD)
    ) u_uart_tx (
        .clk     (clk),
        .rst_n   (rst_n),
        .tx_start(tx_start_r),
        .tx_data (tx_data_r),
        .tx      (uart_tx),
        .tx_busy (tx_busy_w)
    );

    // =========================================================================
    // 状态机编码
    // =========================================================================
    localparam [4:0]
        S_IDLE     = 5'd0,

        // ── 同步头：0xFF 0xFF ──────────────────────────────────────────────
        S_SY0_SND  = 5'd1,   // 发送同步字节 0
        S_SY0_BUSY = 5'd2,   // 等 1 拍让 tx_busy 上升
        S_SY0_WAIT = 5'd3,   // 等 !tx_busy

        S_SY1_SND  = 5'd4,   // 发送同步字节 1
        S_SY1_BUSY = 5'd5,
        S_SY1_WAIT = 5'd6,

        // ── RAM 读取（含 2 拍流水线延迟）──────────────────────────────────
        S_RD_ISSUE = 5'd7,   // 输出 scan_addr / scan_seg
        S_RD_WAIT  = 5'd8,   // 等待 RAM 输出稳定（2 拍）
        S_RD_LATCH = 5'd9,   // 锁存 q_mux → pix_data

        // ── 像素高字节 ────────────────────────────────────────────────────
        S_HI_SND   = 5'd10,
        S_HI_BUSY  = 5'd11,
        S_HI_WAIT  = 5'd12,

        // ── 像素低字节 ────────────────────────────────────────────────────
        S_LO_SND   = 5'd13,
        S_LO_BUSY  = 5'd14,
        S_LO_WAIT  = 5'd15,

        // ── 地址推进 & 结束 ───────────────────────────────────────────────
        S_NEXT     = 5'd16,
        S_DONE     = 5'd17;

    // =========================================================================
    // 内部寄存器
    // =========================================================================
    reg  [4:0]  state;
    reg  [15:0] pix_addr;     // 当前段内像素地址 (0 .. PIX_PER_SEG-1)
    reg  [2:0]  pix_seg;      // 当前段号 (0..4)
    reg  [9:0]  pix_data;     // 锁存的 10-bit 像素
    reg  [1:0]  rd_cnt;       // RAM 读等待计数
    reg  [2:0]  done_cnt;     // send_done 脉宽计数（≥4 拍以跨域捕获）

    // =========================================================================
    // RAM 读数据选择（组合逻辑）
    // =========================================================================
    reg  [9:0]  q_mux;
    always @(*) begin
        case (pix_seg)
            3'd0:    q_mux = q1;
            3'd1:    q_mux = q2;
            3'd2:    q_mux = q3;
            3'd3:    q_mux = q4;
            default: q_mux = q5;
        endcase
    end

    // =========================================================================
    // 主状态机
    // =========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            scan_active <= 1'b0;
            scan_addr   <= 16'd0;
            scan_seg    <= 3'd0;
            pix_addr    <= 16'd0;
            pix_seg     <= 3'd0;
            pix_data    <= 10'd0;
            tx_start_r  <= 1'b0;
            tx_data_r   <= 8'h00;
            send_done   <= 1'b0;
            rd_cnt      <= 2'd0;
            done_cnt    <= 3'd0;
        end
        else begin
            // ── 每拍默认值 ─────────────────────────────────────────────────
            tx_start_r <= 1'b0;
            send_done  <= 1'b0;

            case (state)

                // ──────────────────────────────────────────────────────────
                S_IDLE: begin
                    scan_active <= 1'b0;
                    pix_addr    <= 16'd0;
                    pix_seg     <= 3'd0;
                    if (send_start)
                        state <= S_SY0_SND;
                end

                // ── 同步头 0xFF（第1字节）──────────────────────────────────
                S_SY0_SND: begin
                    // 进入时 tx_busy 必为 0（刚从 IDLE 来）
                    tx_data_r  <= 8'hFF;
                    tx_start_r <= 1'b1;
                    state      <= S_SY0_BUSY;
                end
                S_SY0_BUSY:
                    // 等 1 拍让 uart_tx 拉高 tx_busy（由于寄存器延迟）
                    state <= S_SY0_WAIT;
                S_SY0_WAIT:
                    if (!tx_busy_w) state <= S_SY1_SND;

                // ── 同步头 0xFF（第2字节）──────────────────────────────────
                S_SY1_SND: begin
                    tx_data_r  <= 8'hFF;
                    tx_start_r <= 1'b1;
                    state      <= S_SY1_BUSY;
                end
                S_SY1_BUSY:
                    state <= S_SY1_WAIT;
                S_SY1_WAIT: begin
                    if (!tx_busy_w) begin
                        scan_active <= 1'b1;   // 正式占用 RAM 读端口
                        state       <= S_RD_ISSUE;
                    end
                end

                // ── RAM 读取 ────────────────────────────────────────────────
                // 1. 输出地址到 scan_addr（RAM 地址寄存器在下一拍锁存）
                S_RD_ISSUE: begin
                    scan_addr <= pix_addr;
                    scan_seg  <= pix_seg;
                    rd_cnt    <= 2'd0;
                    state     <= S_RD_WAIT;
                end

                // 2. 等待 2 拍（addr_reg_b + outdata_reg_b 各 1 拍）
                S_RD_WAIT: begin
                    rd_cnt <= rd_cnt + 1;
                    if (rd_cnt == 2'd1)       // 已等待 2 个时钟
                        state <= S_RD_LATCH;
                end

                // 3. 锁存稳定的 q_mux
                S_RD_LATCH: begin
                    pix_data <= q_mux;
                    state    <= S_HI_SND;
                end

                // ── 高字节：{6'b0, pix[9:8]} ──────────────────────────────
                S_HI_SND: begin
                    tx_data_r  <= {6'b000000, pix_data[9:8]};
                    tx_start_r <= 1'b1;
                    state      <= S_HI_BUSY;
                end
                S_HI_BUSY: state <= S_HI_WAIT;
                S_HI_WAIT: if (!tx_busy_w) state <= S_LO_SND;

                // ── 低字节：pix[7:0] ───────────────────────────────────────
                S_LO_SND: begin
                    tx_data_r  <= pix_data[7:0];
                    tx_start_r <= 1'b1;
                    state      <= S_LO_BUSY;
                end
                S_LO_BUSY: state <= S_LO_WAIT;
                S_LO_WAIT: if (!tx_busy_w) state <= S_NEXT;

                // ── 地址推进 ────────────────────────────────────────────────
                S_NEXT: begin
                    if (pix_addr == PIX_PER_SEG - 1) begin
                        pix_addr <= 16'd0;
                        if (pix_seg == NUM_SEGS - 1) begin
                            done_cnt <= 3'd0;
                            state    <= S_DONE;    // 全部发完
                        end else begin
                            pix_seg <= pix_seg + 1;
                            state   <= S_RD_ISSUE;
                        end
                    end else begin
                        pix_addr <= pix_addr + 1;
                        state    <= S_RD_ISSUE;
                    end
                end

                // ── 发送完成：send_done 保持 ≥4 拍以供 50MHz 域捕获 ─────────
                S_DONE: begin
                    scan_active <= 1'b0;
                    send_done   <= 1'b1;
                    done_cnt    <= done_cnt + 1;
                    if (done_cnt == 3'd6)
                        state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule