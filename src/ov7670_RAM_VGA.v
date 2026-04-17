`timescale 1ns / 1ps
// =============================================================================
// 文件：ov7670_RAM_VGA_uart.v
// 功能：OV7670 摄像头采集 + VGA 显示 + 帧冻结 + UART 图像传输
//
// 在原有帧冻结版本基础上新增：
//   · keyin2 (KEY2) — 在 HOLD 状态下按下，启动 UART 图像传输
//   · uart_tx_out   — 串行输出引脚（连接板载 USB-UART，波特率 115200）
//
// 传输完成后，VGA 显示自动恢复（未影响冻结状态，仍可继续查看静止画面）
//
// 时钟域说明：
//   clk       — 50 MHz 主时钟（按键消抖、帧冻结控制）
//   clk_cmos  — 24 MHz（摄像头驱动，PLL 输出）
//   clk_vga   — 25 MHz（VGA 时序、UART 发送，PLL 输出）
//
// 跨域处理：
//   send_req_clk (50 MHz level) → 2FF → clk_vga 域，检测上升沿触发发送
//   uart_send_done (clk_vga pulse) → 2FF → clk_vga 域，清 send_req_clk
//
// display_mode 编码（由 frame_capture_ctrl 产生）：
//   2'd0 = 实时彩色  2'd1 = 冻结彩色
//   2'd2 = 实时Sobel  2'd3 = 冻结Sobel
// =============================================================================

module ov7670_RAM_VGA
(
    input           clk,
    input           reset_n,

    output          cmos_sclk,
    inout           cmos_sdat,
    input           cmos_vsync,
    input           cmos_href,
    input           cmos_pclk,
    output          cmos_xclk,
    input   [7:0]   cmos_data,
    output          cmos_rst_n,
    output          cmos_pwdn,

    output          VGA_CLK,
    output  reg     VGA_BLANK_N,
    output  reg     VGA_HSYNC,
    output  reg     VGA_VSYNC,
    output  reg [7:0] VGA_RED,
    output  reg [7:0] VGA_GREEN,
    output  reg [7:0] VGA_BLUE,

    input           keyin,          // KEY0：切换实时 Sobel/彩色
    input           keyin1,         // KEY1：拍照 / 恢复
    input           keyin2,         // KEY2：UART 图像发送（新增）

    output          VGA_CLKEN,
    output          uart_tx_out     // UART 串行输出（新增，接 USB-UART TX 引脚）
);

    // =========================================================================
    // 常量 / 常量
    // =========================================================================
    wire    clk_vga;
    wire    clk_cmos;
    assign  cmos_pwdn  = 1'b0;
    assign  cmos_rst_n = 1'b1;

    // =========================================================================
    // PLL：50 MHz → 24 MHz (clk_cmos) + 25 MHz (clk_vga)
    // =========================================================================
    pll1 pll_inst (
        .refclk   (clk),
        .rst      (!reset_n),
        .outclk_0 (clk_cmos),
        .outclk_1 (clk_vga),
        .locked   ()
    );

    // =========================================================================
    // 摄像头初始化延迟计数器（约 1.2 ms @ 50 MHz）
    // =========================================================================
    reg [15:0] cnt;
    reg        Init_en;

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            cnt <= 16'd0;
        else if (cnt < 16'd60000)
            cnt <= cnt + 8'd1;
    end

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            Init_en <= 1'b0;
        else if (cnt == 16'd59999)
            Init_en <= 1'b1;
        else
            Init_en <= 1'b0;
    end

    // =========================================================================
    // SCCB 摄像头寄存器初始化
    // =========================================================================
    wire Init_done;

    ov7xxx_init ov7xxx_init (
        .Clk      (clk),
        .Rst_n    (reset_n),
        .Go       (Init_en),
        .Init_Done(Init_done),
        .i2c_sclk (cmos_sclk),
        .i2c_sdat (cmos_sdat)
    );

    // =========================================================================
    // 摄像头图像采集（RGB565 → 16-bit）
    // =========================================================================
    wire            cmos_frame_vsync;
    wire            cmos_frame_href;
    wire    [15:0]  cmos_frame_data;
    wire            cmos_frame_clken;
    wire            cmos_vsync_begin;
    wire            cmos_vsync_end;
    wire    [7:0]   cmos_fps_rate;
    wire            href;

    CMOS_Capture_RGB5651
    #(
        .CMOS_FRAME_WAITCNT (4'd10)
    )
    u_CMOS_Capture_RGB565 (
        .clk_cmos        (clk_cmos),
        .rst_n           (reset_n),
        .cmos_pclk       (cmos_pclk),
        .cmos_xclk       (cmos_xclk),
        .cmos_din        (cmos_data),
        .cmos_vsync      (cmos_vsync),
        .cmos_href       (cmos_href),
        .cmos_frame_vsync(cmos_frame_vsync),
        .cmos_frame_href (href),
        .cmos_frame_data (cmos_frame_data),
        .cmos_frame_clken(cmos_frame_clken),
        .cmos_vsync_begin(cmos_vsync_begin),
        .cmos_vsync_end  (cmos_vsync_end),
        .cmos_fps_rate   (cmos_fps_rate)
    );

    assign cmos_frame_href = href && cmos_frame_clken;

    // =========================================================================
    // cmos_pclk 域 vsync_end → 50 MHz 域同步（2FF + 边沿检测）
    // =========================================================================
    reg [1:0] vsync_r_pclk;
    always @(posedge cmos_pclk or negedge reset_n) begin
        if (!reset_n)
            vsync_r_pclk <= 2'b0;
        else
            vsync_r_pclk <= {vsync_r_pclk[0], cmos_vsync};
    end
    wire vsync_end_pclk = vsync_r_pclk[1] & (~vsync_r_pclk[0]);

    reg [2:0] vsync_end_sync;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            vsync_end_sync <= 3'b0;
        else
            vsync_end_sync <= {vsync_end_sync[1:0], vsync_end_pclk};
    end
    wire vsync_end_50m = vsync_end_sync[1] & (~vsync_end_sync[2]);

    // =========================================================================
    // 按键消抖：KEY0 / KEY1 / KEY2（新增 KEY2）
    // =========================================================================
    wire keyflag0, keystate0;
    wire keyflag1, keystate1;
    wire keyflag2, keystate2;

    dulianjian dulianjian0 (
        .clk    (clk), .rst (reset_n),
        .keyin  (keyin),  .keyflag(keyflag0), .keystate(keystate0)
    );
    dulianjian dulianjian1 (
        .clk    (clk), .rst (reset_n),
        .keyin  (keyin1), .keyflag(keyflag1), .keystate(keystate1)
    );
    dulianjian dulianjian2 (
        .clk    (clk), .rst (reset_n),
        .keyin  (keyin2), .keyflag(keyflag2), .keystate(keystate2)
    );

    wire mode_req    = keyflag0 & (~keystate0);   // KEY0 按下脉冲
    wire capture_req = keyflag1 & (~keystate1);   // KEY1 按下脉冲
    wire send_key    = keyflag2 & (~keystate2);   // KEY2 按下脉冲

    // =========================================================================
    // 帧冻结控制器
    // =========================================================================
    wire [1:0] display_mode;
    wire       freeze_wren;

    frame_capture_ctrl u_capture_ctrl (
        .clk_50m      (clk),
        .rst_n        (reset_n),
        .capture_req  (capture_req),
        .mode_req     (mode_req),
        .vsync_end_50m(vsync_end_50m),
        .display_mode (display_mode),
        .freeze_wren  (freeze_wren)
    );

    // HOLD 状态检测（display_mode[0] = 1 表示已冻结）
    wire in_hold = display_mode[0];

    // =========================================================================
    // UART 发送请求跨域同步
    //   send_req_clk (50 MHz level) ──2FF──> clk_vga 域上升沿检测 → send_start
    //   uart_send_done (clk_vga pulse) ─2FF─> 50 MHz 域清 send_req_clk
    // =========================================================================

    // 50 MHz 域：电平锁存，KEY2 按下且处于 HOLD 时置 1，发送完成后清 0
    wire   send_done_50m;        // 见后面 send_done 同步段
    reg    send_req_clk;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            send_req_clk <= 1'b0;
        else if (send_key && in_hold)
            send_req_clk <= 1'b1;   // 触发
        else if (send_done_50m)
            send_req_clk <= 1'b0;   // 完成后清
    end

    // 同步到 clk_vga（2FF + 上升沿检测 → 1-cycle start 脉冲）
    reg [2:0] send_req_vga_sync;
    always @(posedge clk_vga or negedge reset_n) begin
        if (!reset_n)
            send_req_vga_sync <= 3'b0;
        else
            send_req_vga_sync <= {send_req_vga_sync[1:0], send_req_clk};
    end
    wire send_start_vga = send_req_vga_sync[1] & (~send_req_vga_sync[2]);

    // =========================================================================
    // 像素地址计数器（cmos_pclk 域）
    // =========================================================================
    reg  [1:0]  state;
    reg  [10:0] cnt1_v;
    reg  [10:0] cnt1_h;
    reg  [15:0] address;

    // 水平像素计数
    always @(posedge cmos_frame_href or negedge reset_n) begin
        if (!reset_n)          cnt1_h <= 11'b0;
        else if (cnt1_h == 639) cnt1_h <= 0;
        else if (state == 1)   cnt1_h <= cnt1_h + 1;
    end

    // 垂直行计数
    always @(posedge cmos_frame_href or negedge reset_n) begin
        if (!reset_n)
            cnt1_v <= 11'b0;
        else if (cnt1_v == 479 && cnt1_h == 639)
            cnt1_v <= 0;
        else if (cnt1_h == 639 && state == 1)
            cnt1_v <= cnt1_v + 1;
    end

    // 帧采集状态机（0 = 等帧头，1 = 采集中）
    always @(posedge cmos_pclk or negedge reset_n) begin
        if (!reset_n)
            state <= 2'd0;
        else begin
            case (state)
                2'd0: if (cmos_vsync_begin) state <= 2'd1;
                2'd1: if (cnt1_h == 639 && cnt1_v == 479) state <= 2'd0;
                default: state <= 2'd0;
            endcase
        end
    end

    // 线性像素地址（0..307199）
    always @(posedge cmos_pclk or negedge reset_n) begin
        if (!reset_n)
            address <= 16'd0;
        else if (state == 1 && cmos_frame_href)
            address <= cnt1_v * 640 + cnt1_h;
    end

    // =========================================================================
    // RAM 写使能（freeze_wren 门控 → HOLD 时停止写入）
    // =========================================================================
    wire wren1 = freeze_wren && (state==1) && (cnt1_v<=95)                        && cmos_frame_href;
    wire wren2 = freeze_wren && (state==1) && (cnt1_v>=96)  && (cnt1_v<=191)      && cmos_frame_href;
    wire wren3 = freeze_wren && (state==1) && (cnt1_v>=192) && (cnt1_v<=287)      && cmos_frame_href;
    wire wren4 = freeze_wren && (state==1) && (cnt1_v>=288) && (cnt1_v<=383)      && cmos_frame_href;
    wire wren5 = freeze_wren && (state==1) && (cnt1_v>=384) && (cnt1_v<=479)      && cmos_frame_href;

    // 写地址（段内偏移）
    wire [15:0] wraddress1 = wren1 ? address                : 16'd0;
    wire [15:0] wraddress2 = wren2 ? (address - 640*96)     : 16'd0;
    wire [15:0] wraddress3 = wren3 ? (address - 640*192)    : 16'd0;
    wire [15:0] wraddress4 = wren4 ? (address - 640*288)    : 16'd0;
    wire [15:0] wraddress5 = wren5 ? (address - 640*384)    : 16'd0;

    // =========================================================================
    // VGA 扫描坐标 & RAM 读地址（VGA 路径）
    // =========================================================================
    wire  [9:0] hcount;
    wire  [9:0] vcount;

    // 根据 VGA 行号选择当前读取哪一段 RAM
    wire [2:0] cnt_h;
    assign cnt_h = (vcount <= 95)  ? 3'd0 :
                   (vcount <= 191) ? 3'd1 :
                   (vcount <= 287) ? 3'd2 :
                   (vcount <= 383) ? 3'd3 :
                   (vcount <= 479) ? 3'd4 : 3'd5;

    // VGA 路径读地址（段内行列偏移）
    wire [15:0] vga_rdaddr1 = (cnt_h==3'd0) ? (vcount        * 640 + hcount) : 16'd0;
    wire [15:0] vga_rdaddr2 = (cnt_h==3'd1) ? ((vcount-96)   * 640 + hcount) : 16'd0;
    wire [15:0] vga_rdaddr3 = (cnt_h==3'd2) ? ((vcount-192)  * 640 + hcount) : 16'd0;
    wire [15:0] vga_rdaddr4 = (cnt_h==3'd3) ? ((vcount-288)  * 640 + hcount) : 16'd0;
    wire [15:0] vga_rdaddr5 = (cnt_h==3'd4) ? ((vcount-384)  * 640 + hcount) : 16'd0;

    // =========================================================================
    // UART 扫描信号（来自 uart_img_send）
    // =========================================================================
    wire [15:0] uart_scan_addr;
    wire [2:0]  uart_scan_seg;
    wire        uart_scan_active;
    wire        uart_send_done_vga;  // clk_vga 域 send_done 脉冲

    // =========================================================================
    // MUX：UART 扫描期间接管 RAM 读端口（VGA 显示暂时受影响，属正常现象）
    // =========================================================================
    // 当 uart_scan_active = 1：将 uart_scan_addr 路由至当前扫描段的 RAM，
    //                          其余段 rdaddress=0，rden=0
    // 当 uart_scan_active = 0：各 RAM 按 VGA cnt_h 正常读取

    wire [15:0] eff_rdaddr1 = uart_scan_active ?
                              (uart_scan_seg==3'd0 ? uart_scan_addr : 16'd0) : vga_rdaddr1;
    wire        eff_rden1   = uart_scan_active ?
                              (uart_scan_seg==3'd0)                          : (cnt_h==3'd0);

    wire [15:0] eff_rdaddr2 = uart_scan_active ?
                              (uart_scan_seg==3'd1 ? uart_scan_addr : 16'd0) : vga_rdaddr2;
    wire        eff_rden2   = uart_scan_active ?
                              (uart_scan_seg==3'd1)                          : (cnt_h==3'd1);

    wire [15:0] eff_rdaddr3 = uart_scan_active ?
                              (uart_scan_seg==3'd2 ? uart_scan_addr : 16'd0) : vga_rdaddr3;
    wire        eff_rden3   = uart_scan_active ?
                              (uart_scan_seg==3'd2)                          : (cnt_h==3'd2);

    wire [15:0] eff_rdaddr4 = uart_scan_active ?
                              (uart_scan_seg==3'd3 ? uart_scan_addr : 16'd0) : vga_rdaddr4;
    wire        eff_rden4   = uart_scan_active ?
                              (uart_scan_seg==3'd3)                          : (cnt_h==3'd3);

    wire [15:0] eff_rdaddr5 = uart_scan_active ?
                              (uart_scan_seg==3'd4 ? uart_scan_addr : 16'd0) : vga_rdaddr5;
    wire        eff_rden5   = uart_scan_active ?
                              (uart_scan_seg==3'd4)                          : (cnt_h==3'd4);

    // =========================================================================
    // 10-bit 像素输入数据（R3G4B3 格式）
    // =========================================================================
    wire [9:0] ram_in_data = {cmos_frame_data[15:13],    // R[4:2]
                               cmos_frame_data[10:7],    // G[5:2]
                               cmos_frame_data[4:2]};    // B[4:2]

    // =========================================================================
    // 5 段双端口 RAM（写时钟 cmos_pclk，读时钟 clk_vga）
    // =========================================================================
    wire [9:0] q1, q2, q3, q4, q5;

    RAM1 u_RAM1 (
        .data      (ram_in_data),  .rdaddress(eff_rdaddr1), .rdclock(clk_vga),
        .wraddress (wraddress1),   .wrclock  (cmos_pclk),   .wren   (wren1),
        .rden      (eff_rden1),    .q        (q1)
    );
    RAM1 u_RAM2 (
        .data      (ram_in_data),  .rdaddress(eff_rdaddr2), .rdclock(clk_vga),
        .wraddress (wraddress2),   .wrclock  (cmos_pclk),   .wren   (wren2),
        .rden      (eff_rden2),    .q        (q2)
    );
    RAM1 u_RAM3 (
        .data      (ram_in_data),  .rdaddress(eff_rdaddr3), .rdclock(clk_vga),
        .wraddress (wraddress3),   .wrclock  (cmos_pclk),   .wren   (wren3),
        .rden      (eff_rden3),    .q        (q3)
    );
    RAM1 u_RAM4 (
        .data      (ram_in_data),  .rdaddress(eff_rdaddr4), .rdclock(clk_vga),
        .wraddress (wraddress4),   .wrclock  (cmos_pclk),   .wren   (wren4),
        .rden      (eff_rden4),    .q        (q4)
    );
    RAM1 u_RAM5 (
        .data      (ram_in_data),  .rdaddress(eff_rdaddr5), .rdclock(clk_vga),
        .wraddress (wraddress5),   .wrclock  (cmos_pclk),   .wren   (wren5),
        .rden      (eff_rden5),    .q        (q5)
    );

    // =========================================================================
    // UART 图像发送模块（运行于 clk_vga 域）
    // =========================================================================
    uart_img_send #(
        .CLK_FREQ   (25_000_000),
        .BAUD       (115_200),
        .PIX_PER_SEG(61440),
        .NUM_SEGS   (5)
    ) u_uart_img_send (
        .clk        (clk_vga),
        .rst_n      (reset_n),
        .send_start (send_start_vga),   // 来自跨域同步
        .q1(q1), .q2(q2), .q3(q3), .q4(q4), .q5(q5),
        .scan_addr  (uart_scan_addr),
        .scan_seg   (uart_scan_seg),
        .scan_active(uart_scan_active),
        .uart_tx    (uart_tx_out),
        .send_done  (uart_send_done_vga)
    );

    // ── send_done (clk_vga) 同步回 50 MHz 域，用于清 send_req_clk ────────────
    reg [2:0] send_done_clk_sync;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            send_done_clk_sync <= 3'b0;
        else
            send_done_clk_sync <= {send_done_clk_sync[1:0], uart_send_done_vga};
    end
    assign send_done_50m = send_done_clk_sync[1] & (~send_done_clk_sync[2]);

    // =========================================================================
    // VGA 显示 MUX（根据 cnt_h 选择段数据）
    // =========================================================================
    reg [11:0] vga_data_in;
    always @(*) begin
        case (cnt_h)
            3'd0:    vga_data_in = {2'b0, q1};
            3'd1:    vga_data_in = {2'b0, q2};
            3'd2:    vga_data_in = {2'b0, q3};
            3'd3:    vga_data_in = {2'b0, q4};
            3'd4:    vga_data_in = {2'b0, q5};
            default: vga_data_in = 12'd0;
        endcase
    end

    // =========================================================================
    // VGA 时序控制器
    // =========================================================================
    wire        lcd_pre_hs;
    wire        lcd_pre_vs;
    wire        VGA_BLANK;
    wire        vga_data_req;
    wire [23:0] VGA_RGB;

    assign VGA_CLK = clk_vga;

    VGA_CTRL_640_480_24bit VGA_CTRL (
        .Clk25M  (clk_vga),
        .Rst_n   (reset_n),
        .data_in ({vga_data_in[9:7], 5'd0,
                   vga_data_in[6:3], 4'd0,
                   vga_data_in[2:0], 5'd0}),
        .hcount  (hcount),
        .vcount  (vcount),
        .VGA_RGB (VGA_RGB),
        .VGA_HS  (lcd_pre_hs),
        .VGA_VS  (lcd_pre_vs),
        .VGA_BLANK(VGA_BLANK),
        .VGA_DCLK(),
        .dat_act (vga_data_req),
        .VGA_CLKEN(VGA_CLKEN)
    );

    // =========================================================================
    // Sobel 边缘检测
    // =========================================================================
    wire        lcd_post_hs;
    wire        lcd_post_vs;
    wire        lcd_post_en;
    wire [23:0] lcd_post_rgb;

    VIP_Sobel_Edge_Detector VIP_Sobel_Edge_Detector1 (
        .clk             (clk_vga),
        .rst_n           (reset_n),
        .per_frame_vsync (lcd_pre_vs),
        .per_frame_href  (lcd_pre_hs),
        .per_frame_clken (VGA_CLKEN),
        .per_img_Y       (VGA_RGB[7:0]),
        .post_frame_vsync(lcd_post_vs),
        .post_frame_href (lcd_post_hs),
        .post_frame_clken(lcd_post_en),
        .post_img_Bit    (lcd_post_rgb)
    );

    // =========================================================================
    // 输出选择（display_mode 驱动）
    //   bit[1]: 0=彩色路径，1=Sobel 路径
    //   bit[0]: 0=实时，1=冻结（RAM 已冻结，路径不变）
    // =========================================================================
    always @(posedge clk_vga or negedge reset_n) begin
        if (!reset_n) begin
            VGA_BLANK_N <= 1'b0;
            VGA_HSYNC   <= 1'b0;
            VGA_VSYNC   <= 1'b0;
            VGA_RED     <= 8'd0;
            VGA_GREEN   <= 8'd0;
            VGA_BLUE    <= 8'd0;
        end
        else begin
            case (display_mode)
                // 实时 / 冻结 彩色（路径相同，冻结由 RAM wren=0 保证）
                2'd0, 2'd1: begin
                    VGA_BLANK_N <= VGA_BLANK;
                    VGA_HSYNC   <= lcd_pre_hs;
                    VGA_VSYNC   <= lcd_pre_vs;
                    VGA_RED     <= VGA_RGB[23:16];
                    VGA_GREEN   <= VGA_RGB[15:8];
                    VGA_BLUE    <= VGA_RGB[7:0];
                end
                // 实时 / 冻结 Sobel
                2'd2, 2'd3: begin
                    VGA_BLANK_N <= 1'b1;
                    VGA_HSYNC   <= lcd_post_hs;
                    VGA_VSYNC   <= lcd_post_vs;
                    VGA_RED     <= lcd_post_rgb[7:0];
                    VGA_GREEN   <= lcd_post_rgb[7:0];
                    VGA_BLUE    <= lcd_post_rgb[7:0];
                end
                default: begin
                    VGA_BLANK_N <= 1'b0;
                    VGA_HSYNC   <= 1'b0;
                    VGA_VSYNC   <= 1'b0;
                    VGA_RED     <= 8'd0;
                    VGA_GREEN   <= 8'd0;
                    VGA_BLUE    <= 8'd0;
                end
            endcase
        end
    end

endmodule