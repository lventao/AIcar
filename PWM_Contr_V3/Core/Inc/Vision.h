#ifndef _VISION_H_
#define _VISION_H_

#include "main.h"

/* K210 视觉模块：接收串口协议帧，控制小车动作 */

void Vision_Init(void);
void Vision_Process(void);

/* 当前检测状态（供 LCD 显示等外部模块读取） */
extern uint8_t  vision_detect_type;   // 0=无检测  1=交通标志  2=红绿灯方块
extern uint8_t  vision_sign_id;       // 0~5 交通标志类型
extern uint8_t  vision_sign_conf;     // 置信度 0~100
extern uint8_t  vision_light_color;   // 0=红  1=黄  2=绿
extern uint32_t vision_last_tick;     // 最后一次收到有效帧的时间

#endif
