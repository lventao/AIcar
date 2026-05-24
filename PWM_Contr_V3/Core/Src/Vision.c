#include "Vision.h"
#include "IIC.h"
#include "usart.h"
#include "SG90.h"

/* ============================================================
   K210 串口协议
     "S,<id>,<conf>\r\n"  交通标志  id:0=行人 1=停车 2=直行 3=左转 4=右转 5=掉头
     "L,0\r\n"            红灯方块
     "L,1\r\n"            黄灯方块
     "L,2\r\n"            绿灯方块
     "N\r\n"              无检测
   优先级（K210已仲裁）：红灯 > 黄灯 > 标志 > 绿灯 > N
   ============================================================ */

/* ---- 全局状态 ---- */
uint8_t  vision_detect_type = 0;
uint8_t  vision_sign_id     = 0;
uint8_t  vision_sign_conf   = 0;
uint8_t  vision_light_color = 0;
uint32_t vision_last_tick   = 0;

/* ---- 接收缓冲 ---- */
static uint8_t  rx_buf[32];
static uint8_t  rx_idx = 0;
static uint8_t  frame_ready = 0;

/* ---- 电机控制参数 ---- */
#define VISION_SPEED        30    // 直行速度
#define VISION_TURN_SPEED   25    // 转向速度
#define VISION_SLOW_SPEED   15    // 黄灯减速

/* ---- 超时保护: 超过此时间未收到K210数据则停车 ---- */
#define VISION_TIMEOUT_MS   1500

/* ============================================================
   底层电机驱动（麦克纳姆轮 I2C）
   数组: {左前, 右前, 左后, 右后}
   + = 正转(前进方向)   - = 反转
   已验证方向:
     p1={-,+,+,-} 前进    p2={+,-,-,+} 后退
     p3={+,+,+,+} 右移    p4={-,-,-,-} 左移
     p5={+,-,+,-} 左转    p6={-,+,-,+} 右转
   ============================================================ */
static void Motor_I2C(int8_t vLf, int8_t vRf, int8_t vLr, int8_t vRr)
{
    int8_t speeds[4] = {vLf, vRf, vLr, vRr};
    I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR, speeds, 4);
}

static void Motor_Stop(void)         { Motor_I2C( 0,  0,  0,  0); }
static void Motor_Forward(void)      { Motor_I2C(-VISION_SPEED,  VISION_SPEED,
                                                  VISION_SPEED, -VISION_SPEED); }
static void Motor_Backward(void)     { Motor_I2C( VISION_SPEED, -VISION_SPEED,
                                                 -VISION_SPEED,  VISION_SPEED); }
static void Motor_TurnLeft(void)     { Motor_I2C( VISION_TURN_SPEED, -VISION_TURN_SPEED,
                                                  VISION_TURN_SPEED, -VISION_TURN_SPEED); }
static void Motor_TurnRight(void)    { Motor_I2C(-VISION_TURN_SPEED,  VISION_TURN_SPEED,
                                                 -VISION_TURN_SPEED,  VISION_TURN_SPEED); }
static void Motor_SlowForward(void)  { Motor_I2C(-VISION_SLOW_SPEED,  VISION_SLOW_SPEED,
                                                  VISION_SLOW_SPEED, -VISION_SLOW_SPEED); }

/* ============================================================
   协议解析
   ============================================================ */
static int8_t simple_atoi(const char *p, uint8_t len)
{
    int8_t val = 0;
    while (len-- && *p >= '0' && *p <= '9') {
        val = val * 10 + (*p++ - '0');
    }
    return val;
}

static void Parse_Frame(void)
{
    /* 最小长度校验 */
    if (rx_idx < 1) return;

    /* ---- "N" 无检测 ---- */
    if (rx_buf[0] == 'N') {
        vision_detect_type = 0;
        vision_last_tick = HAL_GetTick();
        frame_ready = 1;
        return;
    }

    /* ---- "L,<color>" 红绿灯方块 ---- */
    if (rx_buf[0] == 'L' && rx_idx >= 3 && rx_buf[1] == ',') {
        vision_light_color = rx_buf[2] - '0';
        if (vision_light_color <= 2) {
            vision_detect_type = 2;
            vision_last_tick = HAL_GetTick();
            frame_ready = 1;
        }
        return;
    }

    /* ---- "S,<id>,<conf>" 交通标志 ---- */
    if (rx_buf[0] == 'S' && rx_idx >= 3 && rx_buf[1] == ',') {
        const char *p = (const char *)&rx_buf[2];

        vision_sign_id = simple_atoi(p, 1);
        if (vision_sign_id > 5) return;

        /* 跳过 id 字段找到逗号 */
        while (*p && *p != ',') p++;
        if (*p != ',') return;
        p++;

        vision_sign_conf = (uint8_t)simple_atoi(p, 3);

        vision_detect_type = 1;
        vision_last_tick = HAL_GetTick();
        frame_ready = 1;
    }
}

/* ============================================================
   执行小车动作
   ============================================================ */
static void Execute_Action(void)
{
    if (!frame_ready) return;
    frame_ready = 0;

    switch (vision_detect_type) {

    case 0: /* 无检测 —— 维持当前，不做改变 */
        break;

    case 1: /* 交通标志 */
        AICar_StopFlag = 0;
        switch (vision_sign_id) {
        case 0: /* 行人通道 —— 停车避让 */
        case 1: /* 停车 */
            Motor_Stop();
            AICar_StopFlag = 1;
            break;
        case 2: /* 直行 */
            Motor_Forward();
            break;
        case 3: /* 左转 */
            Motor_TurnLeft();
            break;
        case 4: /* 右转 */
            Motor_TurnRight();
            break;
        case 5: /* 掉头 */
            Motor_TurnLeft();    /* 持续左转完成掉头 */
            break;
        default:
            break;
        }
        break;

    case 2: /* 红绿灯方块 */
        switch (vision_light_color) {
        case 0: /* 红灯 —— 停车 */
            Motor_Stop();
            AICar_StopFlag = 1;
            break;
        case 1: /* 黄灯 —— 减速 */
            AICar_StopFlag = 0;
            Motor_SlowForward();
            break;
        case 2: /* 绿灯 —— 通行 */
            AICar_StopFlag = 0;
            Motor_Forward();
            break;
        default:
            break;
        }
        break;

    default:
        break;
    }
}

/* ============================================================
   接收字节处理（逐字节喂入）
   ============================================================ */
static void Vision_FeedByte(uint8_t ch)
{
    if (ch == '\n') {
        /* 帧结束，去掉末尾 \r */
        if (rx_idx > 0 && rx_buf[rx_idx - 1] == '\r') {
            rx_buf[rx_idx - 1] = '\0';
        } else {
            rx_buf[rx_idx] = '\0';
        }
        Parse_Frame();
        rx_idx = 0;
        return;
    }

    /* 跳过 \r 单独出现的情况 */
    if (ch == '\r') return;

    if (rx_idx < sizeof(rx_buf) - 1) {
        rx_buf[rx_idx++] = ch;
    } else {
        rx_idx = 0;  /* 缓冲区溢出，丢弃 */
    }
}

/* ============================================================
   USART3 初始化（PB10=TX, PB11=RX, 115200-8-N-1）
   ============================================================ */
void Vision_Init(void)
{
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB10 - USART3_TX */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin   = GPIO_PIN_10;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PB11 - USART3_RX */
    GPIO_InitStruct.Pin  = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USART3 外设配置 */
    USART3->BRR = (uint16_t)(SystemCoreClock / 115200);   /* 波特率 115200 */
    USART3->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;  /* 使能 + RX + TX */
    USART3->CR2 = 0;
    USART3->CR3 = 0;

    /* 清空标志位 */
    __HAL_UART_CLEAR_PEFLAG(USART3);
    (void)USART3->DR;

    rx_idx = 0;
    frame_ready = 0;
}

/* ============================================================
   主处理函数 —— 在主循环中调用
   ============================================================ */
void Vision_Process(void)
{
    /* 仅在 K210 视觉模式下生效 */
    if (Car_StatusFlag != 3) return;

    /* ---- 读取 USART3 数据（直接寄存器轮询，不依赖 HAL 中断） ---- */
    while ((USART3->SR & USART_SR_RXNE) != 0) {
        uint8_t ch = (uint8_t)(USART3->DR & 0xFF);
        Vision_FeedByte(ch);
    }

    /* ---- 超时保护：超过阈值未收到数据则停车 ---- */
    if (vision_last_tick != 0 &&
        (HAL_GetTick() - vision_last_tick) > VISION_TIMEOUT_MS) {
        Motor_Stop();
        vision_last_tick = 0;
        vision_detect_type = 0;
    }

    /* ---- 执行已解析的指令 ---- */
    Execute_Action();
}
