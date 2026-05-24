#ifndef _INFRARED_H_
#define _INFRARED_H_

#include "main.h"

/*  四路红外传感器引脚
    布局 (左→右): L1(最左) L2(左中) |车头| R1(右中) R2(最右)  */
#define IR_LEFT_PORT    GPIOG
#define IR_LEFT_PIN     GPIO_PIN_4     // L1
#define IR_MIDL_PORT    GPIOG
#define IR_MIDL_PIN     GPIO_PIN_5     // L2
#define IR_MIDR_PORT    GPIOG
#define IR_MIDR_PIN     GPIO_PIN_3     // R1
#define IR_RIGHT_PORT   GPIOG
#define IR_RIGHT_PIN    GPIO_PIN_2     // R2

#define IR_LEFT()       HAL_GPIO_ReadPin(IR_LEFT_PORT, IR_LEFT_PIN)
#define IR_MIDL()       HAL_GPIO_ReadPin(IR_MIDL_PORT, IR_MIDL_PIN)
#define IR_MIDR()       HAL_GPIO_ReadPin(IR_MIDR_PORT, IR_MIDR_PIN)
#define IR_RIGHT()      HAL_GPIO_ReadPin(IR_RIGHT_PORT, IR_RIGHT_PIN)

/*  循迹状态  */
#define TRACK_CENTER        0    // 居中直行
#define TRACK_LEFT          1    // 偏左, 需右转
#define TRACK_RIGHT         2    // 偏右, 需左转
#define TRACK_LOST          3    // 脱线
#define TRACK_SHARP_LEFT    4    // 大左转 (最外层传感器触发)
#define TRACK_SHARP_RIGHT   5    // 大右转
#define TRACK_TURN_LEFT90   6    // 左直角弯
#define TRACK_TURN_RIGHT90  7    // 右直角弯
#define TRACK_CROSS         8    // 十字路口

#define HIGH  1
#define LOW   0

/*  速度参数  */
#define TRACK_BASE_SPEED    20
#define TRACK_TURN_SPEED    20
#define TRACK_SHARP_SPEED   25

void Infrared_Init(void);
void Infrared_Track_Control(void);

extern uint8_t Track_flag;
extern int8_t track_speeds[4];

#endif
