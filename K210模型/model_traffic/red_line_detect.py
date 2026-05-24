import sensor, image, time, lcd, gc
from fpioa_manager import fm
from machine import UART
from board import board_info

# ============================================================
# UART 配置 — 连接车端 STM32 的 UART3 (PB10/PB11)
# ============================================================
fm.register(board_info.EX_TXD, fm.fpioa.UART1_TX)
fm.register(board_info.EX_RXD, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, 8, 0, 0, timeout=1000, read_buf_len=1024)

# ============================================================
# 颜色阈值 (LAB)
# ============================================================
RED_THRESHOLDS = [
    (0, 100, 20, 127, 10, 127),     # 红色
]
BLACK_THRESHOLDS = [
    (0, 50, -20, 20, -20, 20),      # 黑色线
]

# ============================================================
# 像素 → 机械臂物理坐标 转换 (你的标定系数)
# ============================================================
def px_to_xy(px, py):
    X = 0.49 * px + 0.14 * py - 118.3   # X 偏差已修正
    Y = 0.12 * px - 0.51 * py + 191.3
    return int(round(X)), int(round(Y))

Z_GRASP  = 20    # 抓取高度 mm
Z_LIFTED = 100   # 抬臂观察高度 mm

SEND_INTERVAL_MS = 300   # 发送间隔

# ============================================================
# 模式: 0=找红块  1=找黑线
# ============================================================
mode = 0   # 默认找红块

# ============================================================
# 初始化
# ============================================================
lcd.init()
lcd.clear(lcd.BLACK)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)        # 320x240
sensor.set_auto_whitebal(False)
sensor.skip_frames(time=2000)
clock = time.clock()

last_send_ticks = time.ticks_ms()

print("K210 dual-mode ready: RED + LINE")

while True:
    gc.collect()
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()
    fps = clock.fps()

    # ----- 检查串口指令切换模式 -----
    if uart.any():
        cmd = uart.readline()
        if cmd:
            s = cmd.decode().strip()
            if s == "MODE_RED":
                mode = 0
            elif s == "MODE_LINE":
                mode = 1

    if mode == 0:
        # ============== 模式0: 红块检测 ==============
        blobs = img.find_blobs(RED_THRESHOLDS, pixels_threshold=200,
                               area_threshold=200, merge=True, margin=10)

        if blobs:
            best = max(blobs, key=lambda b: b.pixels())
            cx, cy = best.cx(), best.cy()
            x_mm, y_mm = px_to_xy(cx, cy)

            img.draw_rectangle(best.rect(), color=(0, 255, 0), thickness=2)
            img.draw_cross(cx, cy, color=(0, 255, 0), size=10, thickness=2)
            img.draw_string(cx + 12, cy - 8, "R(%d,%d)" % (x_mm, y_mm),
                            color=(255, 255, 255), scale=1.5, mono_space=True)

            if time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
                msg = "$KMS:%d,%d,%d,1000!\r\n" % (x_mm, y_mm, Z_GRASP)
                uart.write(msg)
                print(msg)
                last_send_ticks = now
        else:
            img.draw_string(10, 200, "RED: ---", color=(255, 0, 0),
                            scale=1.5, mono_space=True)

    else:
        # ============== 模式1: 黑线检测 ==============
        blobs = img.find_blobs(BLACK_THRESHOLDS, pixels_threshold=100,
                               area_threshold=100, merge=True, margin=5)

        if blobs:
            best = max(blobs, key=lambda b: b.area())
            cx, cy = best.cx(), best.cy()

            # 计算线中心偏离画面中心的偏移量 (正=偏右, 负=偏左)
            offset = cx - 160   # 320/2 = 160

            img.draw_rectangle(best.rect(), color=(0, 0, 255), thickness=2)
            img.draw_cross(cx, cy, color=(0, 0, 255), size=10, thickness=2)
            img.draw_string(0, 200, "LINE off:%d" % offset,
                            color=(0, 0, 255), scale=1.5, mono_space=True)

            if time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
                msg = "$LINE:%d,%d\r\n" % (cx, offset)
                uart.write(msg)
                print(msg)
                last_send_ticks = now
        else:
            img.draw_string(10, 200, "LINE: ---", color=(0, 0, 255),
                            scale=1.5, mono_space=True)

    img.draw_string(0, 0, "%s %2.1ffps" %
                    ("RED" if mode == 0 else "LINE", fps),
                    color=(0, 60, 255), scale=2.0)
    lcd.display(img)
