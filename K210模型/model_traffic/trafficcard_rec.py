import sensor, image, time, lcd, gc
from maix import KPU
from fpioa_manager import fm
from machine import UART
from board import board_info
# ============================================================
# UART 配置 - 根据你的接线修改 TX/RX 引脚号
# ============================================================


fm.register(board_info.EX_TXD, fm.fpioa.UART1_TX)
fm.register(board_info.EX_RXD, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, 8, 0, 0, timeout=1000, read_buf_len=1024)

# ============================================================
# 协议说明:
# 发送格式: "S,<id>,<置信度>\r\n"
# id: 0=行人通道, 1=停车, 2=直行, 3=左转, 4=右转, 5=掉头
# 无检测时发送: "N\r\n"
# ============================================================

SEND_INTERVAL_MS = 200   # 同一标志重复发送的最小间隔(ms)，防抖
NO_DETECT_INTERVAL_MS = 500  # 无检测时发送 "N" 的间隔(ms)

lcd.init()
lcd.clear(lcd.RED)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)       # 320x240
sensor.skip_frames(time=1000)
clock = time.clock()

print("ready load model")

labels = ["humanoidChannel", "park", "straightOn", "turnLeft", "turnRight", "U-Turn"]
anchor = (2.56, 2.38, 3.16, 3.00, 4.00, 3.81, 4.91, 4.75, 6.47, 6.03)

kpu = KPU()
kpu.load_kmodel('/sd/KPU/traffic_sign_plate/traffic_sign_plate.kmodel')
kpu.init_yolo2(
    anchor, anchor_num=len(anchor) // 2,
    img_w=320, img_h=240, net_w=320, net_h=240,
    layer_w=10, layer_h=8, threshold=0.6, nms_value=0.3,
    classes=len(labels)
)

last_send_id = -1
last_send_ticks = time.ticks_ms()
last_no_detect_ticks = time.ticks_ms()

while True:
    gc.collect()
    clock.tick()
    img = sensor.snapshot()

    kpu.run_with_output(img)
    dect = kpu.regionlayer_yolo2()
    fps = clock.fps()

    now = time.ticks_ms()

    if len(dect) > 0:
        # 取置信度最高的那个检测结果
        best = max(dect, key=lambda x: x[5])
        label_id = best[4]
        confidence = best[5]

        # 画框和标签
        for l in dect:
            img.draw_rectangle(l[0], l[1], l[2], l[3], color=(0, 255, 0))
            info_str = "%s %.3f" % (labels[l[4]], l[5])
            img.draw_string(l[0], l[1], info_str, color=(255, 0, 0), scale=2.0)
            print(info_str)

        # 防抖发送：标志变化 或 距上次发送超时
        if label_id != last_send_id or \
           time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
            msg = "S,%d,%d\r\n" % (label_id, int(confidence * 100))
            uart.write(msg)
            last_send_id = label_id
            last_send_ticks = now
    else:
        # 无检测时，定时发送 "N" 通知 STM32 当前无标志
        if time.ticks_diff(now, last_no_detect_ticks) > NO_DETECT_INTERVAL_MS:
            uart.write("N\r\n")
            last_no_detect_ticks = now
            last_send_id = -1

    img.draw_string(0, 0, "%2.1ffps" % fps, color=(0, 60, 255), scale=2.0)
    lcd.display(img)
