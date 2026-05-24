import sensor, image, time, lcd, gc
from fpioa_manager import fm
from machine import UART
from board import board_info

# ============================================================
# UART 配置
# ============================================================
fm.register(board_info.EX_TXD, fm.fpioa.UART1_TX)
fm.register(board_info.EX_RXD, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, 8, 0, 0, timeout=1000, read_buf_len=1024)

# ============================================================
# 红色阈值 (LAB色彩空间)
# LAB中红色在A通道很高，但红色在色环上跨0度，需要两段阈值拼接
# ============================================================
RED_THRESHOLDS = [
    (0, 100, 20, 127, 10, 127),   # 正红/橙红
]

SEND_INTERVAL_MS = 200   # 发送间隔(ms)，防抖

# ============================================================
# 初始化
# ============================================================
lcd.init()
lcd.clear(lcd.BLACK)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)       # 320x240
sensor.set_auto_whitebal(False)         # 关闭自动白平衡（颜色阈值必须）
sensor.skip_frames(time=2000)
clock = time.clock()

last_send_ticks = time.ticks_ms()

print("Red square detection ready.")

while True:
    gc.collect()
    clock.tick()
    img = sensor.snapshot()

    # 红色色块检测
    blobs = img.find_blobs(
        RED_THRESHOLDS,
        pixels_threshold=200,          # 至少200个像素才算有效
        area_threshold=200,
        merge=True,                    # 合并相邻色块
        margin=10
    )

    now = time.ticks_ms()
    fps = clock.fps()

    if blobs:
        # 取面积最大的色块
        best = max(blobs, key=lambda b: b.pixels())

        # 中心坐标
        cx = best.cx()
        cy = best.cy()

        # 画框 + 十字线
        img.draw_rectangle(best.rect(), color=(0, 255, 0), thickness=2)
        img.draw_cross(cx, cy, color=(0, 255, 0), size=10, thickness=2)
        img.draw_string(cx + 12, cy - 8, "(%d,%d)" % (cx, cy),
                        color=(255, 255, 255), scale=1.5, mono_space=True)

        # 串口定时发送
        if time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
            msg = "$RED,%d,%d\r\n" % (cx, cy)
            uart.write(msg)
            print(msg)
            last_send_ticks = now
    else:
        img.draw_string(10, 200, "No red detected",
                        color=(255, 0, 0), scale=1.5, mono_space=True)

    img.draw_string(0, 0, "%2.1ffps" % fps, color=(0, 60, 255), scale=2.0)
    lcd.display(img)
