#include"HCSR04.h"
#include"delay_us.h"
// 返回：距离 cm
__IO uint32_t DisTick=0;
uint8_t HC_advert_flag=0;// 10次测距计数
uint32_t HC_advert_tick=0;// 10次测距平均值
uint32_t HC_advert_sum=0;// 10次测距总和
float test_data;

float HCSR04_GetDistance(void)//超声波测量函数
{
    uint32_t time = 0;
    float distance = 0;

    // 1. 发10us触发信号
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
    HAL_Delay_us(10);  // 注意：HAL默认只有Delay
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);

    // 2. 等待ECHO变高
    while(HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == 0);

    // 3. 开启计时
    __HAL_TIM_SET_COUNTER(&htim6, 0);
    HAL_TIM_Base_Start(&htim6);

    // 4. 等待ECHO变低
    while(HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == 1);
    HAL_TIM_Base_Stop(&htim6);

    // 5. 计算时间 & 距离
    time = __HAL_TIM_GET_COUNTER(&htim6);
    distance = (float)time * 0.017;  // 340m/s / 2 = 0.017 cm/us

    if(distance > 400) distance = 400;  // 最大400cm
    if(distance < 2) distance = 0;

    return distance;
}//注意  需要在while里加一个超时函数 否则造成死循环


void Ditance_Process(void)//超声波 滤波函数
{
	if(uwTick-DisTick<=200) return;
	test_data=HCSR04_GetDistance();
    HC_advert_sum=HC_advert_sum+test_data;
    HC_advert_flag++;
    if(HC_advert_flag>=10)
    {
      HC_advert_tick=HC_advert_sum/10;
      HC_advert_flag=0;
      HC_advert_sum=0;
   }
}
