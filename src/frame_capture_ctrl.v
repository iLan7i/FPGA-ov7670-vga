// =============================================================================
// 模块名：frame_capture_ctrl
// 功能：  图像帧冻结控制器（支持冻结彩色 + 冻结 Sobel 双模式）
//
// display_mode 编码：
//   2'd0 = 实时彩色
//   2'd1 = 冻结彩色   （从实时彩色拍照后进入）
//   2'd2 = 实时 Sobel
//   2'd3 = 冻结 Sobel  （从实时 Sobel 拍照后进入）
//
// 核心改动（相对上一版本）：
//   1. 增加 frozen_mode 寄存器：在 FREEZE→HOLD 跳转时，
//      根据当前 live_mode 决定冻结后使用哪个显示模式，
//      而不再硬编码为 2'd1。
//   2. HOLD 状态统一使用 frozen_mode，与 live_mode 无关。
//   3. 恢复时（RESUME→LIVE）仍回到原 live_mode。
// =============================================================================

module frame_capture_ctrl (
    input  wire       clk_50m,
    input  wire       rst_n,

    // 按键输入（已消抖，单脉冲，高有效）
    input  wire       capture_req,      // KEY1：拍照 / 恢复
    input  wire       mode_req,         // KEY0：切换实时 Sobel/彩色

    // 来自摄像头域的帧边界信号（已同步到 50MHz）
    input  wire       vsync_end_50m,    // 帧结束脉冲

    // 输出
    output reg  [1:0] display_mode,     // 见顶部编码说明
    output reg        freeze_wren       // 1=允许写 RAM  0=冻结（停写）
);

    // -------------------------------------------------------------------------
    // 状态定义
    // -------------------------------------------------------------------------
    localparam LIVE   = 2'd0;   // 正常采集 + 实时显示
    localparam FREEZE = 2'd1;   // 收到拍照请求，等待当前帧写完
    localparam HOLD   = 2'd2;   // 帧已冻结，显示静止画面
    localparam RESUME = 2'd3;   // 恢复请求，等待帧边界再开写

    reg [1:0] state;

    // live_mode：记录当前实时模式
    //   2'd0 = 实时彩色
    //   2'd2 = 实时 Sobel
    reg [1:0] live_mode;

    // ★ 新增：frozen_mode —— 进入 HOLD 时锁存，决定冻结显示用哪条路径
    //   live_mode = 2'd0  →  frozen_mode = 2'd1  (冻结彩色)
    //   live_mode = 2'd2  →  frozen_mode = 2'd3  (冻结 Sobel)
    //   规律：frozen_mode = live_mode | 2'd1
    reg [1:0] frozen_mode;

    // -------------------------------------------------------------------------
    // 主状态机
    // -------------------------------------------------------------------------
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            state        <= LIVE;
            freeze_wren  <= 1'b1;
            live_mode    <= 2'd0;
            frozen_mode  <= 2'd1;
            display_mode <= 2'd0;
        end
        else begin
            // 默认保持写使能（各状态可覆盖）
            freeze_wren <= 1'b1;

            case (state)

                // --------------------------------------------------------------
                // LIVE：正常采集，实时显示
                //   · mode_req  → 切换实时显示模式（彩色 ↔ Sobel）
                //   · capture_req → 进入 FREEZE，等待帧尾
                // --------------------------------------------------------------
                LIVE: begin
                    display_mode <= live_mode;

                    if (mode_req)
                        live_mode <= (live_mode == 2'd0) ? 2'd2 : 2'd0;

                    if (capture_req)
                        state <= FREEZE;
                end

                // --------------------------------------------------------------
                // FREEZE：继续写当前帧（保持实时显示），等帧尾后冻结
                // --------------------------------------------------------------
                FREEZE: begin
                    display_mode <= live_mode;  // 等待期间维持实时画面

                    if (vsync_end_50m) begin
                        // ★ 关键修改：根据 live_mode 决定冻结后的显示模式
                        //   live_mode=2'd0 → frozen_mode=2'd1（冻结彩色）
                        //   live_mode=2'd2 → frozen_mode=2'd3（冻结 Sobel）
                        frozen_mode  <= live_mode | 2'd1;
                        freeze_wren  <= 1'b0;               // 停写
                        display_mode <= live_mode | 2'd1;   // 即时切换冻结显示
                        state        <= HOLD;
                    end
                end

                // --------------------------------------------------------------
                // HOLD：完全冻结
                //   · freeze_wren = 0，RAM 数据不再更新
                //   · display_mode = frozen_mode（可能是冻结彩色或冻结 Sobel）
                //   · capture_req → 进入 RESUME，等帧边界再开写
                // --------------------------------------------------------------
                HOLD: begin
                    freeze_wren  <= 1'b0;
                    display_mode <= frozen_mode;    // ★ 使用锁存的冻结模式

                    if (capture_req)
                        state <= RESUME;
                end

                // --------------------------------------------------------------
                // RESUME：写使能仍关闭，等帧尾再开写（避免帧中间的地址错位）
                //   · 提前把 display_mode 切回 live_mode，使 VGA 实时画面过渡自然
                //   · mode_req 在此状态下同样有效
                // --------------------------------------------------------------
                RESUME: begin
                    freeze_wren  <= 1'b0;
                    display_mode <= live_mode;  // 提前恢复实时显示

                    if (mode_req)
                        live_mode <= (live_mode == 2'd0) ? 2'd2 : 2'd0;

                    if (vsync_end_50m) begin
                        freeze_wren <= 1'b1;    // 帧边界处恢复写入
                        state       <= LIVE;
                    end
                end

                default: begin
                    state        <= LIVE;
                    freeze_wren  <= 1'b1;
                    live_mode    <= 2'd0;
                    frozen_mode  <= 2'd1;
                    display_mode <= 2'd0;
                end

            endcase
        end
    end

endmodule