`timescale 1ns / 1ps
// =============================================================================
// 模块：uart_tx
// 功能：标准 UART 8N1 串行发送器
//
// 时序：起始位(0) + D0..D7 (LSB first) + 停止位(1)，共 10 个位周期
//
// 接口：
//   tx_start  — 1 个时钟宽度的发送触发脉冲（高有效）
//   tx_data   — 待发送 8-bit 数据（在 tx_start 被采样时锁存）
//   tx        — 串行输出（空闲时高电平）
//   tx_busy   — 高电平 = 正在发送（包括停止位期间）
//
// 参数：
//   CLK_FREQ  — 输入时钟频率，Hz（默认 25 MHz）
//   BAUD      — 波特率，bps（默认 115200）
// =============================================================================
module uart_tx #(
    parameter integer CLK_FREQ = 25_000_000,
    parameter integer BAUD     = 115_200
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tx_start,
    input  wire [7:0] tx_data,
    output reg        tx,
    output reg        tx_busy
);

    // 每个位持续的时钟周期数
    localparam integer BIT_CNT = CLK_FREQ / BAUD;

    reg [$clog2(BIT_CNT)-1:0] baud_cnt;
    reg [3:0]  bit_idx;     // 0-7: D0-D7；8: 停止位计时；9: 清 busy
    reg [7:0]  tx_shift;    // 移位寄存器（bit 0 = 下一个要发的位）

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx       <= 1'b1;
            tx_busy  <= 1'b0;
            baud_cnt <= 0;
            bit_idx  <= 0;
            tx_shift <= 8'h00;
        end
        else if (!tx_busy) begin
            tx <= 1'b1;                 // 总线空闲保持高
            if (tx_start) begin
                tx_shift <= tx_data;    // 锁存数据
                tx       <= 1'b0;       // 立即输出起始位（低）
                tx_busy  <= 1'b1;
                baud_cnt <= 0;
                bit_idx  <= 0;
            end
        end
        else begin
            // ── 波特率分频计数 ──────────────────────────────────────────────
            if (baud_cnt < BIT_CNT - 1) begin
                baud_cnt <= baud_cnt + 1;
            end
            else begin
                baud_cnt <= 0;

                // ── 位序列状态机 ──────────────────────────────────────────
                if (bit_idx < 8) begin
                    // 数据位 D0(LSB first) .. D7
                    tx      <= tx_shift[bit_idx];
                    bit_idx <= bit_idx + 1;
                end
                else if (bit_idx == 4'd8) begin
                    // 停止位：拉高，继续等一个位周期
                    tx      <= 1'b1;
                    bit_idx <= 4'd9;
                end
                else begin
                    // 停止位结束：清除 busy，bit_idx 复位
                    tx_busy <= 1'b0;
                    bit_idx <= 0;
                end
            end
        end
    end

endmodule