#ifndef _SG_H_
#define _SG_H_

#include"main.h"
void HC_Process1(void);
void HC_Process(void);

extern __IO uint32_t HCTick;
extern uint8_t Reset_timSG90;//复位时间标志
extern __IO uint32_t Reset_TimSG90_Count;
extern uint8_t UNReset_SG90;
extern uint8_t AICar_StopFlag;
extern float HC_advert_cm;
extern uint8_t LOne_AI_flag;//仅播报一次语音
extern uint8_t ROne_AI_flag;//仅播报一次语音
#endif
