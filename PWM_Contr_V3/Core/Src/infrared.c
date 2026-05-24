#include "infrared.h"
#include "IIC.h"
#include "Delay.h"

/*  全局变量  */
uint8_t Track_flag   = TRACK_CENTER;
int8_t  track_speeds[4] = {0, 0, 0, 0};

/*  内部状态  */
static uint8_t  last_status = TRACK_CENTER;   // 上一拍状态
static uint32_t lost_ticks  = 0;              // 脱线计时
static uint32_t cross_ticks = 0;              // 十字路口计时
static uint8_t  cross_flag  = 0;              // 检测到十字路口

/* ----- 电机驱动 (麦克纳姆轮 I2C) ----- */
static void Motor_I2C(int8_t vLf, int8_t vRf, int8_t vLr, int8_t vRr)
{
    track_speeds[0] = vLf;
    track_speeds[1] = vRf;
    track_speeds[2] = vLr;
    track_speeds[3] = vRr;
    I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR, track_speeds, 4);
}

static void Motor_Stop(void)     { Motor_I2C(0, 0, 0, 0); }

/*
   麦克纳姆轮 I2C 速度数组: {左前, 右前, 左后, 右后}
   + = 正转(前进)  - = 反转(后退)
   严格对照 HC05.c 已验证的方向模式:
     p1={-,+,+,-} 前进    p2={+,-,-,+} 后退
     p3={+,+,+,+} 右移    p4={-,-,-,-} 左移
     p5={+,-,+,-} 左转    p6={-,+,-,+} 右转
*/
static void Motor_Forward(void)  { Motor_I2C(TRACK_BASE_SPEED, -TRACK_BASE_SPEED,
                                              -TRACK_BASE_SPEED, TRACK_BASE_SPEED); }
// 左平移
static void Motor_Left(void)     { Motor_I2C(-TRACK_TURN_SPEED, -TRACK_TURN_SPEED,
                                             -TRACK_TURN_SPEED, -TRACK_TURN_SPEED); }
// 右平移
static void Motor_Right(void)    { Motor_I2C(TRACK_TURN_SPEED, TRACK_TURN_SPEED,
                                             TRACK_TURN_SPEED, TRACK_TURN_SPEED); }
// 原地左旋
static void Motor_SpinLeft(void) { Motor_I2C(TRACK_SHARP_SPEED, -TRACK_SHARP_SPEED,
                                             TRACK_SHARP_SPEED, -TRACK_SHARP_SPEED); }
// 原地右旋
static void Motor_SpinRight(void){ Motor_I2C(-TRACK_SHARP_SPEED, TRACK_SHARP_SPEED,
                                             -TRACK_SHARP_SPEED, TRACK_SHARP_SPEED); }

/* ----- 初始化 ----- */
void Infrared_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOG_CLK_ENABLE();

    GPIO_InitStruct.Pin  = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;     // 上拉: 黑线=0  白地=1
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

    cross_flag  = 0;
}

/* ----- 读取四路传感器原始值 -----
   布局 (左→右): L1(PG4)  L2(PG5) |车头|  R1(PG3)  R2(PG2)
   0=踩线(黑)  1=离线(白)
*/
typedef struct {
    uint8_t L1, L2, R1, R2;
} IR_State;

static void IR_ReadRaw(IR_State *ir)
{
    ir->L1 = IR_LEFT();   // PG4  最左
    ir->L2 = IR_MIDL();  // PG5  左中
    ir->R1 = IR_MIDR();  // PG3  右中
    ir->R2 = IR_RIGHT(); // PG2  最右
}

/* ----- 输出调试信息(需要时取消注释) ----- */
//#define TRACK_DEBUG
#ifdef TRACK_DEBUG
#include <stdio.h>
extern char Buff[30];
#endif

/* ============================================================
   主循迹算法 — 参考亚博智能官方例程 + 扩展路径处理
   ============================================================ */
void Infrared_Track_Control(void)
{
    IR_State ir;
    IR_ReadRaw(&ir);

    uint8_t L1 = ir.L1, L2 = ir.L2, R1 = ir.R1, R2 = ir.R2;

#ifdef TRACK_DEBUG
    printf("IR:%d%d%d%d\r\n", L1, L2, R1, R2);
#endif

    /* ===============================================
       ▼ 十字路口/丁字路口检测 (四路全踩或三路踩)
       =============================================== */
    if (L1 == LOW && L2 == LOW && R1 == LOW && R2 == LOW)
    {
        // 十字路口 — 默认直行通过
        cross_flag = 1;
        cross_ticks = HAL_GetTick();
        Motor_Forward();
        Track_flag = TRACK_CROSS;
        return;
    }

    // 十字路口通过后恢复
    if (cross_flag && (HAL_GetTick() - cross_ticks > 400))
        cross_flag = 0;

    /* ===============================================
       ▼ 大角度纠偏 (最外侧传感器踩线 = 即将脱离)
       =============================================== */
    if (L1 == LOW)      // 最左侧踩线 → 车偏右太远 → 原地大左转
    {
        Motor_SpinLeft();
        Track_flag = TRACK_SHARP_LEFT;
        last_status = TRACK_SHARP_LEFT;
        return;
    }

    if (R2 == LOW)      // 最右侧踩线 → 车偏左太远 → 原地大右转
    {
        Motor_SpinRight();
        Track_flag = TRACK_SHARP_RIGHT;
        last_status = TRACK_SHARP_RIGHT;
        return;
    }

    /* ===============================================
       ▼ 直角弯检测 — L1+L2同时踩线 或 R1+R2同时踩线
       =============================================== */
    if (L1 == LOW && L2 == LOW)     // 左直角弯 → 大左转
    {
        Motor_SpinLeft();
        Track_flag = TRACK_TURN_LEFT90;
        return;
    }

    if (R1 == LOW && R2 == LOW)     // 右直角弯 → 大右转
    {
        Motor_SpinRight();
        Track_flag = TRACK_TURN_RIGHT90;
        return;
    }

    /* ===============================================
       ▼ 微调纠偏 (中间传感器 — L2/R1 方向已对调)
       =============================================== */
    // L2踩线 → 偏右 → 右平移纠偏
    if (L2 == LOW && R1 == HIGH)
    {
        Motor_Right();
        Track_flag = TRACK_RIGHT;
        last_status = TRACK_RIGHT;
        return;
    }

    // R1踩线 → 偏左 → 左平移纠偏
    if (L2 == HIGH && R1 == LOW)
    {
        Motor_Left();
        Track_flag = TRACK_LEFT;
        last_status = TRACK_LEFT;
        return;
    }

    /* ===============================================
       ▼ 居中直行 (L2+R1都踩线)
       =============================================== */
    if (L2 == LOW && R1 == LOW)
    {
        Motor_Forward();
        Track_flag = TRACK_CENTER;
        last_status = TRACK_CENTER;
        return;
    }

    /* ===============================================
       ▼ 脱线处理 — 按最后方向找回, 2秒后停车
       =============================================== */
    if (L1 == HIGH && L2 == HIGH && R1 == HIGH && R2 == HIGH)
    {
        if (lost_ticks == 0)
            lost_ticks = HAL_GetTick();

        // 2秒内按最后方向继续找回
        if ((HAL_GetTick() - lost_ticks) < 2000)
        {
            switch (last_status)
            {
            case TRACK_LEFT:       Motor_Left();       break;
            case TRACK_RIGHT:      Motor_Right();      break;
            case TRACK_SHARP_LEFT: Motor_SpinLeft();   break;
            case TRACK_SHARP_RIGHT:Motor_SpinRight();  break;
            case TRACK_CENTER:     Motor_Forward();    break;
            default:               Motor_Forward();    break;
            }
        }
        else
        {
            Motor_Stop();   // 超时，真正停车
        }
        Track_flag = TRACK_LOST;
        return;
    }

    lost_ticks = 0;   // 有信号, 清零

}
