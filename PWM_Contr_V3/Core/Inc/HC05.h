#ifndef _HC05_H_
#define _HC05_H_

#include"main.h"

#define LED1 PBout(5)
#define LED2 PEout(5)
#define KEY PEin(4)		//按键
#define KEY1 PCin(13)
#define LED_blue PFout(4)
#define LED_yellow PFout(5)
extern uint8_t key_num,Speed_Num;
extern uint8_t ucTemp;//串口接收
void MotorSel_Speed(void);//蓝牙速度控制
void MotorSel_Direct(void);//蓝牙方向控制
#endif
