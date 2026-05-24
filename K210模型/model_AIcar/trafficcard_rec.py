import sensor, image, time, lcd, gc
from maix import KPU
from fpioa_manager import fm
from machine import UART
from board import board_info

# ============================================================
# 配置常量
# ============================================================

# 模型文件路径（SD卡上的路径，根据实际存放位置修改）
MODEL_PATH = '/sd/KPU/traffic_sign_plate/traffic_sign_plate.kmodel'

# UART 引脚（可根据接线修改 TX/RX 引脚号）
UART_TX_PIN = board_info.EX_TXD
UART_RX_PIN = board_info.EX_RXD
UART_BAUD = 115200

# 发送防抖间隔（ms）
SEND_INTERVAL_MS = 200        # 同一指令重复发送的最小间隔
NO_DETECT_INTERVAL_MS = 500   # 无检测时发送 "N" 的间隔

# 红绿灯检测 ROI（全画面检测，方块可能出现在画面任意位置）
LIGHT_ROI_X = 0
LIGHT_ROI_Y = 0
LIGHT_ROI_W = 320
LIGHT_ROI_H = 240

# 红绿灯 blob 最小面积（过滤噪点）
MIN_LIGHT_AREA = 100

# ============================================================
# 颜色阈值（LAB 色彩空间：L[0-100], A[-128~127], B[-128~127]）
# 针对实物色块（如红/黄/绿方块卡片），非 LED 发光体
# TODO: 需要在实际场景中校准
# ============================================================
# 红色方块阈值
RED_THRESHOLD = (25, 90, 30, 127, -20, 60)

# 绿色方块阈值
GREEN_THRESHOLD = (25, 90, -80, -10, -30, 50)

# 黄色方块阈值 —— 高亮度 + A/B 均偏正
YELLOW_THRESHOLD = (40, 100, -20, 40, 30, 100)

# ============================================================
# 串口协议说明（与 STM32 协商一致）
#   "S,<id>,<conf>\r\n"  标志检测 id: 0=行人, 1=停车, 2=直行, 3=左转, 4=右转, 5=掉头, conf=置信度(0~100)
#   "L,0\r\n"            红灯方块
#   "L,1\r\n"            黄灯方块
#   "L,2\r\n"            绿灯方块
#   "N\r\n"              无检测
# 优先级: 红灯 > 黄灯 > 交通标志 > 绿灯 > 无检测
# ============================================================

# ============================================================
# UART 初始化
# ============================================================
fm.register(UART_TX_PIN, fm.fpioa.UART1_TX)
fm.register(UART_RX_PIN, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, UART_BAUD, 8, 0, 0, timeout=1000, read_buf_len=1024)

# ============================================================
# 摄像头 & LCD 初始化
# ============================================================
lcd.init()
lcd.clear(lcd.RED)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)       # 320x240
sensor.skip_frames(time=1000)
clock = time.clock()

# ============================================================
# 加载 YOLOv2 模型
# ============================================================
print("ready load model")

labels = ["pedestrian", "park", "straight", "turnLeft", "turnRight", "uTurn"]
anchor = (2.56, 2.38, 3.16, 3.00, 4.00, 3.81, 4.91, 4.75, 6.47, 6.03)

kpu = KPU()
kpu.load_kmodel(MODEL_PATH)
kpu.init_yolo2(
    anchor, anchor_num=len(anchor) // 2,
    img_w=320, img_h=240, net_w=320, net_h=240,
    layer_w=10, layer_h=8, threshold=0.6, nms_value=0.3,
    classes=len(labels)
)

print("model loaded, starting detection...")


def detect_traffic_light(img):
    """
    检测图像中的红/黄/绿方块。
    返回: 0=红灯, 1=黄灯, 2=绿灯, -1=未检测到
    """
    roi = (LIGHT_ROI_X, LIGHT_ROI_Y, LIGHT_ROI_W, LIGHT_ROI_H)

    # 检测三种颜色区域
    red_blobs = img.find_blobs(
        [RED_THRESHOLD], roi=roi,
        pixels_threshold=MIN_LIGHT_AREA,
        area_threshold=MIN_LIGHT_AREA,
        merge=True, margin=5
    )

    yellow_blobs = img.find_blobs(
        [YELLOW_THRESHOLD], roi=roi,
        pixels_threshold=MIN_LIGHT_AREA,
        area_threshold=MIN_LIGHT_AREA,
        merge=True, margin=5
    )

    green_blobs = img.find_blobs(
        [GREEN_THRESHOLD], roi=roi,
        pixels_threshold=MIN_LIGHT_AREA,
        area_threshold=MIN_LIGHT_AREA,
        merge=True, margin=5
    )

    # 取各颜色最大面积 blob
    best_red = max(red_blobs, key=lambda b: b.pixels()) if red_blobs else None
    best_yellow = max(yellow_blobs, key=lambda b: b.pixels()) if yellow_blobs else None
    best_green = max(green_blobs, key=lambda b: b.pixels()) if green_blobs else None

    # 绘制检测框
    if best_red is not None:
        img.draw_rectangle(best_red.rect(), color=(255, 0, 0), thickness=2)
        img.draw_string(best_red.x(), best_red.y() - 14,
                        "RED", color=(255, 0, 0), scale=2)

    if best_yellow is not None:
        img.draw_rectangle(best_yellow.rect(), color=(255, 255, 0), thickness=2)
        img.draw_string(best_yellow.x(), best_yellow.y() - 14,
                        "YELLOW", color=(255, 255, 0), scale=2)

    if best_green is not None:
        img.draw_rectangle(best_green.rect(), color=(0, 255, 0), thickness=2)
        img.draw_string(best_green.x(), best_green.y() - 14,
                        "GREEN", color=(0, 255, 0), scale=2)

    # 按面积比较，面积最大者胜出
    candidates = []
    if best_red is not None:
        candidates.append((0, best_red.pixels()))
    if best_yellow is not None:
        candidates.append((1, best_yellow.pixels()))
    if best_green is not None:
        candidates.append((2, best_green.pixels()))

    if not candidates:
        return -1

    candidates.sort(key=lambda x: x[1], reverse=True)
    return candidates[0][0]


def send_uart(msg):
    """发送串口消息并打印"""
    uart.write(msg)
    print("UART send:", repr(msg))


# ============================================================
# 状态变量
# ============================================================
last_send_id = -1          # 上次发送的标志 ID（用于防抖）
last_light_state = -1      # 上次发送的红绿灯状态（用于防抖）
last_send_ticks = time.ticks_ms()
last_no_detect_ticks = time.ticks_ms()

# ============================================================
# 主循环
# ============================================================
while True:
    gc.collect()
    clock.tick()
    img = sensor.snapshot()

    # ---- 1. YOLOv2 交通标志检测 ----
    kpu.run_with_output(img)
    dect = kpu.regionlayer_yolo2()
    fps = clock.fps()

    now = time.ticks_ms()

    # ---- 2. 红绿灯检测 ----
    light_state = detect_traffic_light(img)

    # ---- 3. 提取最佳标志检测结果 ----
    best_sign = None
    if len(dect) > 0:
        best_sign = max(dect, key=lambda x: x[5])

        # 绘制所有检测框
        for l in dect:
            img.draw_rectangle(l[0], l[1], l[2], l[3], color=(0, 255, 0), thickness=2)
            info_str = "%s %.2f" % (labels[l[4]], l[5])
            img.draw_string(l[0], l[1], info_str, color=(255, 0, 0), scale=2.0)
            print(info_str)

    # ---- 4. 优先级仲裁 & UART 发送 ----
    # 优先级: 红灯 > 黄灯 > 交通标志 > 绿灯 > 无检测
    sent = False

    # 优先级 1: 红灯（最高 —— 安全第一）
    if light_state == 0:
        if light_state != last_light_state or \
           time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
            send_uart("L,0\r\n")
            last_light_state = light_state
            last_send_id = -1
            last_send_ticks = now
        sent = True

    # 优先级 2: 黄灯
    elif light_state == 1:
        if light_state != last_light_state or \
           time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
            send_uart("L,1\r\n")
            last_light_state = light_state
            last_send_id = -1
            last_send_ticks = now
        sent = True

    # 优先级 3: 交通标志
    elif best_sign is not None:
        label_id = best_sign[4]
        confidence = best_sign[5]

        if label_id != last_send_id or \
           time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
            send_uart("S,%d,%d\r\n" % (label_id, int(confidence * 100)))
            last_send_id = label_id
            last_light_state = -1
            last_send_ticks = now
        sent = True

    # 优先级 4: 绿灯
    elif light_state == 2:
        if light_state != last_light_state or \
           time.ticks_diff(now, last_send_ticks) > SEND_INTERVAL_MS:
            send_uart("L,2\r\n")
            last_light_state = light_state
            last_send_id = -1
            last_send_ticks = now
        sent = True

    # 优先级 5: 无检测
    if not sent:
        if time.ticks_diff(now, last_no_detect_ticks) > NO_DETECT_INTERVAL_MS:
            send_uart("N\r\n")
            last_no_detect_ticks = now
            last_send_id = -1
            last_light_state = -1

    # ---- 5. LCD 显示 ----
    # 上半行：FPS
    img.draw_string(0, 0, "%2.1ffps" % fps, color=(0, 60, 255), scale=2.0)

    # 下半行：当前状态摘要
    light_names = ["RED", "YELLOW", "GREEN"]
    if light_state >= 0:
        status = "LIGHT: " + light_names[light_state]
    elif best_sign is not None:
        status = "SIGN: " + labels[best_sign[4]]
    else:
        status = "STATUS: NONE"

    img.draw_string(0, 220, status, color=(255, 255, 255), scale=1.5)

    lcd.display(img)
