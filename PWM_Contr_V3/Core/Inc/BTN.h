#ifndef _BTN_H_
#define _BTN_H_

#include"main.h"

#define KB1 HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_4)
#define KB2 HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_3)
#define KB3 HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_2)
#define KB4 HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)
#define KEYPORT (KB1|(KB2<<1)|(KB3<<2)|(KB4<<3)|0xf0)
void BTN_Read(void);
extern uint8_t TRG,CONT;
#endif
