#include"SG90.h"

float HC_advert_cm=0;
__IO uint32_t HCTick=0;
uint8_t advert_flag=0;//转向标志，转向时 不可复位HCSR
__IO uint32_t Reset_TimSG90_Count=0;
uint8_t UNReset_SG90=0;//舵机复位标志
uint8_t Reset_timSG90=0;//复位时间标志
uint8_t AICar_StopFlag=0;//无法避让 停机标志

// 舵机角度控制函数 angle: 0~180
void SG90_SetAngle(uint8_t angle)
{
    uint16_t ccr_val;
    
    // 限制角度范围 0~180
    if(angle > 180) angle = 180;
    
    // 角度 → CCR值 计算公式
    ccr_val = 500 + (angle * 2000 / 180);
    
    // 设置PWM比较值，转动角度
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_val);
}

void HC_Process(void)
{
	if(uwTick-HCTick<=600) return;
	// 1. 先看正前方 90°
	HCTick=uwTick;
	SG90_SetAngle(90);
	HAL_Delay(400);          // 等待舵机转到位置
	HC_advert_cm = HCSR04_GetDistance();
	if(HC_advert_cm > 30)
	{
		// 前方无障碍物，正常前进
		return;
	}
	Write_ATDat(0x3D);
	SG90_SetAngle(45);
	HAL_Delay(400);
	HC_advert_cm = HCSR04_GetDistance();
	if(HC_advert_cm > 30)
	{
		// 左边安全，可以左转
		return;
	}
	Write_ATDat(0x3E);
	// 3. 左边也有 → 看右边 120°（顺时针30°）
	SG90_SetAngle(145);
	HAL_Delay(400);
	HC_advert_cm = HCSR04_GetDistance();
	if(HC_advert_cm > 30)
	{
		// 右边安全，可以右转
		return;
	}
	Write_ATDat(0x43);
	// 4. 三个方向全堵死 → 停车报警
	// 这里写停车代码
}
uint8_t LOne_AI_flag=0;//仅播报一次语音
uint8_t ROne_AI_flag=0;//仅播报一次语音
void HC_Process1(void)
{
	if(uwTick-HCTick<=1000) return;
	HCTick=uwTick;
	if(UNReset_SG90==0)
	{
		SG90_SetAngle(90);
		HAL_Delay(300);
		HC_advert_cm = HCSR04_GetDistance();//前方是否存在障碍物
		if(AICar_StopFlag==0)
		{
			if(HC_advert_cm < 30)
			{
				//小车减速，执行避让程序
				Write_ATDat(0x3D);//前方存在障碍物
				
				UNReset_SG90=1;//调动舵机 检测左前方
				return;
			}	
			else
			{
				//无障碍物 小车无需避让
			}
		}
		else
		{
			//语音播报 小车停机
			//红灯亮
		}
	}
	else if(UNReset_SG90==1&&Reset_timSG90==0)
	{
		SG90_SetAngle(45);
		HAL_Delay(300);
		HC_advert_cm = HCSR04_GetDistance();//左前方是否存在障碍物
		if(HC_advert_cm < 30)
		{
			Write_ATDat(0x3E);//左前方存在障碍物
			//LOne_AI_flag=1;
			UNReset_SG90=2;//调动舵机 检测右前方
			return;
		}
		else 
		{
			Write_ATDat(0x42);//语音播报 执行避让程序
			//LOne_AI_flag=1;
			//执行左转程序
			//倒计时结束后，舵机归位
			Reset_timSG90=1;
		}
		
	}
	else if(UNReset_SG90==2&&Reset_timSG90==0)
	{
		SG90_SetAngle(135);
		HAL_Delay(300);
		HC_advert_cm = HCSR04_GetDistance();//右前方是否存在障碍物
		if(HC_advert_cm < 30)
		{
			Write_ATDat(0x43);//无法避让，需要人工接管
			//ROne_AI_flag=1;
			AICar_StopFlag=1;
			Reset_timSG90=1;
			return;
		}		
		else
		{
			Write_ATDat(0x42);//语音播报 执行避让程序
			//ROne_AI_flag=1;
			Reset_timSG90=1;
			//执行右转程序
			//倒计时结束后，舵机归位			
		}
	}
	
	
}

