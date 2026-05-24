import sensor, image, time, lcd, gc
from fpioa_manager import fm
from machine import UART
from board import board_info

# ============================================================
# UART 配置 — K210 TX/RX 连接
# ============================================================
fm.register(board_info.EX_TXD, fm.fpioa.UART1_TX)
fm.register(board_info.EX_RXD, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, 8, 0, 0, timeout=1000, read_buf_len=1024)

# ============================================================
# 像素 → 机械臂物理坐标 仿射变换系数（最小二乘法拟合）
# ============================================================
def px_to_xy(px, py):
    X = 0.49 * px + 0.14 * py - 118.3
    Y =  0.12 * px - 0.51 * py + 191.3
    return int(round(X)), int(round(Y))

# 抓取高度（固定值，单位mm）
Z_FIXED = 25

# ============================================================
# 红色阈值 (LAB色彩空间)
# ============================================================
RED_THRESHOLDS = [
    (0, 100, 20, 127, 10, 127),   # 正红/橙红
]

SEND_INTERVAL_MS = 500   # 发送间隔(ms)，防抖
# ============================================================
# 抓取参数
# ============================================================
Z_ABOVE   = -60
Z_GRASP   = -90
Z_LIFT    = 100
CLAW_OPEN  = 1100
CLAW_CLOSE = 1500
MOVE_TIME  = 1500
CLAW_TIME  = 500
PLACE_TIME = 3000

STATE = 0
state_ticks = 0
target_x = 0
target_y = 0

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
    now = time.ticks_ms()
    fps = clock.fps()
    if STATE==0:
        blobs = img.find_blobs(
        RED_THRESHOLDS,
        pixels_threshold=200,
        area_threshold=200,
        merge=True,
        margin=10
         )
        if blobs:
            best = max(blobs, key=lambda b: b.pixels())
            cx = best.cx()
            cy = best.cy()

            # 像素 → 物理坐标
            target_x, target_y = px_to_xy(cx, cy)

            # 绘制信息
            img.draw_rectangle(best.rect(), color=(0, 255, 0), thickness=2)
            img.draw_cross(cx, cy, color=(0, 255, 0), size=10, thickness=2)
            img.draw_string(cx + 12, cy - 8,
                            "(%d,%dmm)" % (target_x, target_y),
                            color=(255, 255, 255), scale=1.5, mono_space=True)
            STATE = 1
            state_ticks = now
        else:
            img.draw_string(10, 200, "No red detected",
                            color=(255, 0, 0), scale=1.5, mono_space=True)
    elif STATE == 1:
    # 移到方块上方
        msg="$KMS:%d,%d,%d,%d!\r\n" % (target_x, target_y, Z_ABOVE, MOVE_TIME)
        uart.write(msg)
        STATE = 2
        state_ticks = now
    elif STATE == 2:
        # 等待到达 + 张开夹爪
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg="#005P%dT%d!\r\n"%(CLAW_OPEN, CLAW_TIME);
            uart.write(msg)
            STATE = 3
            state_ticks = now

    elif STATE == 3:
        # 等待张开 + 下降
        if time.ticks_diff(now, state_ticks) > CLAW_TIME + 200:
            msg="$KMS:%d,%d,%d,%d!\r\n"%(target_x, target_y, Z_GRASP, MOVE_TIME)
            uart.write(msg)
            STATE = 4
            state_ticks = now

    elif STATE == 4:
        # 等待到达 + 闭合
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg="#005P%dT%d!\r\n"%(CLAW_CLOSE, CLAW_TIME)
            uart.write(msg)
            STATE = 5
            state_ticks = now

    elif STATE == 5:
        # 等待闭合 + 抬起
        if time.ticks_diff(now, state_ticks) > CLAW_TIME + 200:
            msg="$KMS:%d,%d,%d,%d!\r\n"%(target_x, target_y, Z_LIFT, MOVE_TIME)
            uart.write(msg)
            STATE = 6
            state_ticks = now

    elif STATE == 6:
        # 等待抬起 + 放置动作组
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg="$DGS:100!\r\n"
            uart.write(msg)
            STATE = 7
            state_ticks = now
    elif STATE == 7:
        # 等待抬起 + 放置动作组
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg="$DGS:101!\r\n"
            uart.write(msg)
            STATE = 8
            state_ticks = now
    elif STATE == 8:
        # 等待抬起 + 放置动作组
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg="$DGS:102!\r\n"
            uart.write(msg)
            STATE = 9
            state_ticks = now
    elif STATE == 9:
        # 等待放置 + 回初始位姿
        if time.ticks_diff(now, state_ticks) > PLACE_TIME:
            msg="$DGS:99!\r\n"
            uart.write(msg)
            STATE = 10
            state_ticks = now

    elif STATE == 10:
        # 等待回零 + 重新找红块
        if time.ticks_diff(now, state_ticks) > 3000:
            lcd.clear(lcd.BLACK)
            STATE = 0

    img.draw_string(0, 0, "%2.1ffps" % fps, color=(0, 60, 255), scale=2.0)
    lcd.display(img)
