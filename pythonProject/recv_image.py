#!/usr/bin/env python3
# =============================================================================
# 文件：recv_image.py
# 功能：通过串口接收 FPGA 发送的 640×480 帧图像，并保存为 PNG 文件
#
# 协议（与 uart_img_send.v 完全对应）：
#   ① 2 字节同步头：0xFF  0xFF
#   ② 307200 像素 × 2 字节 = 614400 字节
#      每像素：
#        高字节 = {6'b0, pixel[9:8]}  →  0x00 ~ 0x03
#        低字节 =  pixel[7:0]         →  0x00 ~ 0xFF
#        合并：pixel_10bit = (hi << 8) | lo
#
# 像素格式（R3G4B3，10-bit）：
#   bit[9:7] = R[2:0]   (3 bit，最大值 7，映射到 0-255)
#   bit[6:3] = G[3:0]   (4 bit，最大值 15，映射到 0-255)
#   bit[2:0] = B[2:0]   (3 bit，最大值 7，映射到 0-255)
#
# 用法：
#   python recv_image.py                    # 使用默认参数
#   python recv_image.py COM3 115200        # Windows 指定端口
#   python recv_image.py /dev/ttyUSB0 115200  # Linux/Mac
#
# 依赖：pip install pyserial Pillow numpy
# =============================================================================

import sys
import time
import struct
import serial
import numpy as np
from PIL import Image
from datetime import datetime
import os
import cv2  # 新增：用于软件图像处理

# ─────────────────────────────────────────────────────────────────────────────
# 参数配置
# ─────────────────────────────────────────────────────────────────────────────
DEFAULT_PORT  = "COM4"          # Windows 改为 "COM3"，Linux 改为 "/dev/ttyUSB0"
DEFAULT_BAUD  = 115200
IMG_WIDTH     = 640
IMG_HEIGHT    = 480
TOTAL_PIXELS  = IMG_WIDTH * IMG_HEIGHT   # 307200
SYNC_HEADER   = bytes([0xFF, 0xFF])
BYTES_PER_PIX = 2
TOTAL_BYTES   = TOTAL_PIXELS * BYTES_PER_PIX   # 614400

# UART 传输估算时长（115200 bps，8N1 → 每字节约 86.8 µs）
# 614400 字节 × 86.8 µs ≈ 53.3 秒
RECV_TIMEOUT_S = 120    # 接收超时（秒），留有余量

# ─────────────────────────────────────────────────────────────────────────────
# 工具函数
# ─────────────────────────────────────────────────────────────────────────────
def decode_pixel(hi: int, lo: int) -> tuple:
    """
    将 FPGA 发送的两字节解码为 (R, G, B) 各 0-255。

    10-bit 像素 = (hi[1:0] << 8) | lo
    格式：R3G4B3
      R = pixel[9:7]  (3 bit → 扩展到 8 bit：R8 = R3 << 5 | R3 << 2 | R3 >> 1)
      G = pixel[6:3]  (4 bit → 扩展到 8 bit：G8 = G4 << 4 | G4)
      B = pixel[2:0]  (3 bit → 扩展到 8 bit：B8 = B3 << 5 | B3 << 2 | B3 >> 1)

    使用乘法近似映射保证 0→0，最大值→255：
      3-bit max = 7,  255/7 ≈ 36.43 → 乘以 255 再整除 7
      4-bit max = 15, 255/15 = 17   → 乘以 17
    """
    pixel = ((hi & 0x03) << 8) | lo
    r3 = (pixel >> 7) & 0x07
    g4 = (pixel >> 3) & 0x0F
    b3 = (pixel >> 0) & 0x07

    r8 = (r3 * 255) // 7
    g8 = g4 * 17
    b8 = (b3 * 255) // 7

    return (r8, g8, b8)


def find_sync(port_obj, timeout_s=30) -> bool:
    """
    在串口数据流中寻找同步头 0xFF 0xFF。
    找到后返回 True，超时返回 False。
    """
    print("等待同步头 0xFF 0xFF ... (最长等待 {:.0f} 秒)".format(timeout_s))
    deadline = time.time() + timeout_s
    buf = b""
    while time.time() < deadline:
        byte = port_obj.read(1)
        if not byte:
            continue
        buf += byte
        # 只保留末尾 2 字节以节省内存
        if len(buf) > 2:
            buf = buf[-2:]
        if buf == SYNC_HEADER:
            print("✓ 同步头已找到！")
            return True
    return False


def progress_bar(done: int, total: int, bar_len: int = 40) -> str:
    """生成文本进度条字符串。"""
    frac  = done / total
    filled = int(frac * bar_len)
    bar   = "█" * filled + "░" * (bar_len - filled)
    pct   = frac * 100
    kb_done  = done / 1024
    kb_total = total / 1024
    return f"[{bar}] {pct:5.1f}%  {kb_done:.1f}/{kb_total:.1f} KB"


# ─────────────────────────────────────────────────────────────────────────────
# 主流程
# ─────────────────────────────────────────────────────────────────────────────
def main():
    # ── 命令行参数 ────────────────────────────────────────────────────────────
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_BAUD

    print("=" * 60)
    print(" FPGA → PC 图像接收工具")
    print(f" 串口：{port}   波特率：{baud}")
    print(f" 图像尺寸：{IMG_WIDTH}×{IMG_HEIGHT}  像素格式：R3G4B3 (10-bit)")
    print(f" 预计传输时间：~{TOTAL_BYTES / (baud / 10):.0f} 秒")
    print("=" * 60)

    # ── 打开串口 ──────────────────────────────────────────────────────────────
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=1.0          # 每次 read() 超时 1 秒
        )
        print(f"串口 {port} 打开成功。")
    except serial.SerialException as e:
        print(f"[错误] 无法打开串口：{e}")
        print("请检查：")
        print("  1. COM 端口号是否正确（设备管理器确认）")
        print("  2. 是否已有其他程序（如串口助手）占用该端口")
        sys.exit(1)

    # ── 等待同步头 ────────────────────────────────────────────────────────────
    print("\n请现在按下 DE1-SoC 的 KEY2 键触发 FPGA 发送...")
    if not find_sync(ser, timeout_s=RECV_TIMEOUT_S):
        print("[超时] 未能找到同步头，请检查：")
        print("  1. FPGA 已综合并下载到板卡")
        print("  2. 图像已通过 KEY1 冻结（display_mode == 1 或 3）")
        print("  3. KEY2 已按下")
        ser.close()
        sys.exit(1)

    # ── 接收像素数据 ──────────────────────────────────────────────────────────
    print(f"\n开始接收像素数据（共 {TOTAL_BYTES} 字节）...\n")
    raw_data = bytearray()
    t_start  = time.time()
    deadline = t_start + RECV_TIMEOUT_S

    while len(raw_data) < TOTAL_BYTES and time.time() < deadline:
        needed = TOTAL_BYTES - len(raw_data)
        # 每次最多读 4096 字节以便实时显示进度
        chunk = ser.read(min(needed, 4096))
        if chunk:
            raw_data.extend(chunk)
            # 进度显示（每 8 KB 刷新一次）
            if len(raw_data) % (8192) < 4096:
                elapsed = time.time() - t_start
                rate_bps = len(raw_data) / elapsed if elapsed > 0 else 0
                eta = (TOTAL_BYTES - len(raw_data)) / rate_bps if rate_bps > 0 else 0
                bar = progress_bar(len(raw_data), TOTAL_BYTES)
                print(f"\r{bar}  速率:{rate_bps/1024:.1f} KB/s  剩余:{eta:.0f}s  ",
                      end="", flush=True)

    print()  # 换行

    ser.close()
    elapsed = time.time() - t_start
    print(f"\n接收完成：{len(raw_data)}/{TOTAL_BYTES} 字节，耗时 {elapsed:.1f} 秒")

    if len(raw_data) < TOTAL_BYTES:
        print(f"[警告] 数据不完整，仅接收到 {len(raw_data)} 字节，"
              f"缺少 {TOTAL_BYTES - len(raw_data)} 字节。")
        print("图像将以已接收部分生成（缺失区域显示为黑色）。")

    # ── 解码像素数据 ──────────────────────────────────────────────────────────
    print("\n正在解码像素数据...")

    # 预填充黑色，防止数据不完整时越界
    raw_data = raw_data.ljust(TOTAL_BYTES, b'\x00')

    img_array = np.zeros((IMG_HEIGHT, IMG_WIDTH, 3), dtype=np.uint8)

    for pix_idx in range(TOTAL_PIXELS):
        byte_idx = pix_idx * 2
        hi = raw_data[byte_idx]
        lo = raw_data[byte_idx + 1]
        r, g, b = decode_pixel(hi, lo)

        row = pix_idx // IMG_WIDTH
        col = pix_idx  % IMG_WIDTH
        img_array[row, col] = [r, g, b]

        # 解码进度（每 30720 像素 = 10% 刷新）
        if pix_idx % 30720 == 0:
            pct = pix_idx / TOTAL_PIXELS * 100
            print(f"\r  解码进度: {pct:.0f}%", end="", flush=True)

    print("\r  解码进度: 100%")

    # ── 保存图像 ──────────────────────────────────────────────────────────────
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path  = f"capture_{timestamp}.png"

    img = Image.fromarray(img_array, mode="RGB")
    img.save(out_path)

    # 同时保存 BMP 版本（方便用画图打开）
    bmp_path = out_path.replace(".png", ".bmp")
    img.save(bmp_path)

    print(f"\n✓ 图像已保存：")
    print(f"    PNG → {os.path.abspath(out_path)}")
    print(f"    BMP → {os.path.abspath(bmp_path)}")

    # ── 简单统计（辅助确认画面是否正常）────────────────────────────────────
    mean_r = img_array[:,:,0].mean()
    mean_g = img_array[:,:,1].mean()
    mean_b = img_array[:,:,2].mean()
    print(f"\n图像统计（平均亮度）：R={mean_r:.1f}  G={mean_g:.1f}  B={mean_b:.1f}")
    if mean_r < 5 and mean_g < 5 and mean_b < 5:
        print("[提示] 图像偏黑，可能原因：")
        print("  · 摄像头未初始化完成（等待 Init_done 有效）")
        print("  · UART 同步头误判，实际数据偏移")
        print("  · RAM 写使能逻辑未正确触发（检查 freeze_wren）")
    else:
        print("[提示] 图像亮度正常，请用图像查看器打开确认内容。")

    # ── 新增：软件 Sobel 处理逻辑 ─────────────────────────────────────────────
    print("正在执行软件 Sobel 边缘检测...")

    # 1. 转换为灰度图 (模拟 FPGA 处理的第一步)
    gray = cv2.cvtColor(img_array, cv2.COLOR_RGB2GRAY)

    # 2. 计算 Sobel 梯度 (使用 3x3 算子)
    # CV_16S 避免计算过程溢出
    sobel_x = cv2.Sobel(gray, cv2.CV_16S, 1, 0, ksize=3)
    sobel_y = cv2.Sobel(gray, cv2.CV_16S, 0, 1, ksize=3)

    # 3. 转回 8 位绝对值格式
    abs_x = cv2.convertScaleAbs(sobel_x)
    abs_y = cv2.convertScaleAbs(sobel_y)

    # 4. 合并梯度 (近似近似 |Gx| + |Gy|)
    sobel_combined = cv2.addWeighted(abs_x, 0.5, abs_y, 0.5, 0)

    # 5. 二值化处理 (阈值设为 50，模拟 FPGA 里的 Threshold 设置)
    _, sobel_bin = cv2.threshold(sobel_combined, 50, 255, cv2.THRESH_BINARY)

    # 6. 保存 Sobel 结果
    sobel_path = f"capture_sobel_sw_{timestamp}.png"
    cv2.imwrite(sobel_path, sobel_bin)
    print(f"✓ Sobel 边缘图已保存：{sobel_path}")

    print("\n[处理完成]")
# ─────────────────────────────────────────────────────────────────────────────
# 入口
# ─────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    main()