import sensor, image, time, lcd, gc
from fpioa_manager import fm
from machine import UART
from board import board_info

# ============================================================
# UART
# ============================================================
fm.register(board_info.EX_TXD, fm.fpioa.UART1_TX)
fm.register(board_info.EX_RXD, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, 8, 0, 0, timeout=1000, read_buf_len=1024)

# ============================================================
# 像素 -> 物理坐标
# ============================================================
def px_to_xy(px, py):
    X = 0.49 * px + 0.14 * py - 118.3
    Y = 0.12 * px - 0.51 * py + 191.3
    return int(round(X)), int(round(Y))

# ============================================================
# 参数
# ============================================================
Z_ABOVE   = -60
Z_GRASP   = -90
Z_LIFT    = 100
CLAW_OPEN  = 2400
CLAW_CLOSE = 600
MOVE_TIME  = 1500
CLAW_TIME  = 500
PLACE_TIME = 3000

STATE = 0
state_ticks = 0
target_x = 0
target_y = 0

RED_TH = [(0, 80, 15, 127, -10, 127)]   # 放宽后先用，能框住再用阈值编辑器精调

# ============================================================
# 初始化
# ============================================================
lcd.init()
lcd.clear(lcd.BLACK)
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_whitebal(False)
sensor.skip_frames(time=2000)
clock = time.clock()
print("ready")

# ============================================================
# 主循环
# ============================================================
while True:
    gc.collect()
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()
    fps = clock.fps()

    if STATE == 0:
        # find_blobs(thresholds, invert, roi, x_stride, y_stride,
        #            area_thr, pixel_thr, merge, margin)
        blobs = img.find_blobs(RED_TH, False, (0,0,320,240), 2, 1,
                               50, 50, True, 10)
        if blobs:
            best = blobs[0]
            for b in blobs:
                if b[4] > best[4]:
                    best = b
            cx = best[5]
            cy = best[6]
            target_x, target_y = px_to_xy(cx, cy)
            r = best[0], best[1], best[2], best[3]
            img.draw_rectangle(r[0], r[1], r[2], r[3], (0,255,0), 2)
            img.draw_cross(cx, cy, (0,255,0), 10, 2)
            img.draw_string(cx+12, cy-8,
                            "(%d,%d)" % (target_x, target_y),
                            (255,255,255), 1)
            STATE = 1
            state_ticks = now
        else:
            img.draw_string(10, 200, "No red", (255,0,0), 1)
        img.draw_string(0, 0, "FIND", (0,255,0), 2)

    elif STATE == 1:
        msg = "$KMS:%d,%d,%d,%d!\r\n" % (target_x, target_y, Z_ABOVE, MOVE_TIME)
        uart.write(msg)
        STATE = 2
        state_ticks = now

    elif STATE == 2:
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg = "#005P%dT%d!\r\n" % (CLAW_OPEN, CLAW_TIME)
            uart.write(msg)
            STATE = 3
            state_ticks = now

    elif STATE == 3:
        if time.ticks_diff(now, state_ticks) > CLAW_TIME + 200:
            msg = "$KMS:%d,%d,%d,%d!\r\n" % (target_x, target_y, Z_GRASP, MOVE_TIME)
            uart.write(msg)
            STATE = 4
            state_ticks = now

    elif STATE == 4:
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            msg = "#005P%dT%d!\r\n" % (CLAW_CLOSE, CLAW_TIME)
            uart.write(msg)
            STATE = 5
            state_ticks = now

    elif STATE == 5:
        if time.ticks_diff(now, state_ticks) > CLAW_TIME + 200:
            msg = "$KMS:%d,%d,%d,%d!\r\n" % (target_x, target_y, Z_LIFT, MOVE_TIME)
            uart.write(msg)
            STATE = 6
            state_ticks = now

    elif STATE == 6:
        if time.ticks_diff(now, state_ticks) > MOVE_TIME + 200:
            uart.write("$DGS:3!\r\n")
            STATE = 7
            state_ticks = now

    elif STATE == 7:
        if time.ticks_diff(now, state_ticks) > PLACE_TIME:
            uart.write("$DGS:99!\r\n")
            STATE = 8
            state_ticks = now

    elif STATE == 8:
        if time.ticks_diff(now, state_ticks) > 3000:
            lcd.clear(lcd.BLACK)
            STATE = 0

    lcd.display(img)
