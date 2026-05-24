/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
void BTN_Process(void);
void SG90_SetAngle(uint8_t angle);
void HC_Process(void);
void Ditance_Process(void);
void HC_Process1(void);
void LCD_Process(void);
void simple_delay(uint32_t ms);
void AT_Process(void);
void AImodel_Process(void);
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
__IO uint32_t btntick=0;
uint8_t PWM_flag=0;//舵机角度

__IO uint32_t LCDTick=0,time_count=0;
char Buff[30];
uint8_t Car_StatusFlag=0;//0 小车状态标志 1 超声波 2 红外循迹 3 K210目标检测
//uint8_t Track_flag=0;//0 等线 1 偏左 2 偏右 3 丢线
uint8_t Speed=0;

uint8_t uart_Buff[10];
uint8_t Rx_cnt=0;
uint8_t Rx_Buff[20];

int8_t MotorType = MOTOR_TYPE_JGB; 
int8_t MotorEncoderPolarity = 0; 							  //电机极性控制变量
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
	
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
	
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	IIC_init();
	Infrared_Init();
	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_5,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_RESET);
	simple_delay(500);
	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_5,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);	
	
	HAL_UART_Receive_IT(&huart2,uart_Buff,1);
	HAL_UART_Receive_IT(&huart1,uart_Buff,1);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	TFT_Init();         //初始化TFT,默认黑屏
	
	HAL_Delay(500);
	I2C_Write_Len(MOTOR_TYPE_ADDR,&MotorType,4);											//在电机类型地址中写入电机类型编号
	HAL_Delay(5);
	I2C_Write_Len(MOTOR_ENCODER_POLARITY_ADDR,&MotorEncoderPolarity,1);						//设置电机极性设置
	HAL_Delay(5);
	printf("uart1就绪\r\n");
	//Write_ATDat(0x3D);
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
	  
	BTN_Process();  
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	LCD_Process();
	MotorSel_Speed();
	MotorSel_Direct();
//	AT_Process();
//	AImodel_Process();
	Infrared_Track_Control();	  
	HC_Process1();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void simple_delay(uint32_t ms)
{
    for(uint32_t i = 0; i < ms * 8000; i++) {
        __NOP();  // 空操作，防止被优化
    }
}

void BTN_Process(void)
{
	if(uwTick-btntick<=10) return;
	btntick =uwTick;
	BTN_Read();
	
	if(TRG&0x01)
	{
		Car_StatusFlag=(Car_StatusFlag+1)%4;
		TFT_Clear(BLACK); 
		HAL_GPIO_WritePin(GPIOE,GPIO_PIN_5,GPIO_PIN_RESET);
	}
	if(TRG&0x02)//点亮LED灯
	{
		Track_flag=(Track_flag+1)%4;
		AICar_StopFlag=0;
		HAL_GPIO_WritePin(GPIOE,GPIO_PIN_5,GPIO_PIN_SET);
	}
	if(TRG&0x04)
	{
		HAL_GPIO_WritePin(GPIOE,GPIO_PIN_5,GPIO_PIN_RESET);
	}
	if(TRG&0x08)
	{
		HAL_GPIO_WritePin(GPIOE,GPIO_PIN_5,GPIO_PIN_RESET);
	}	
}


void LCD_Process(void)
{
	if(uwTick-LCDTick<=200) return;
	LCDTick=uwTick;
	if(Car_StatusFlag==0)
	{
		sprintf(Buff,"   Car Mode     ");
		TFT_ShowChinese(0,0,PURPLE3,BLACK,Buff);
		sprintf(Buff,"   AVOID:ON     ");
		TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);		
		sprintf(Buff,"   TRACK:ON    ");
		TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);	
		sprintf(Buff,"   VOICE:ON    ");
		TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);
		sprintf(Buff,"   REMOTE :ON    ");
		TFT_ShowChinese(0,128,PURPLE3,BLACK,Buff);				
	}
	else if(Car_StatusFlag==1)
	{
		sprintf(Buff,"   Car AVOID     ");
		TFT_ShowChinese(0,0,PURPLE3,BLACK,Buff);	
		sprintf(Buff,"   ==========     ");
		TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);		
		sprintf(Buff,"   DIST:%0.2f    ",HC_advert_cm);	
		TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);	
		if(HC_advert_cm>=30)
		{
			sprintf(Buff,"   STATE:safe   ");	
			TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);		
		}
		else
		{
			sprintf(Buff,"   STATE:Warn   ");	
			TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);					
		}
		sprintf(Buff,"   ==========     ");
		TFT_ShowChinese(0,128,PURPLE3,BLACK,Buff);	
	}
	else if(Car_StatusFlag==2)
	{
		sprintf(Buff,"   Car TRACK     ");
		TFT_ShowChinese(0,0,PURPLE3,BLACK,Buff);	
		sprintf(Buff,"   ==========     ");
		TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);	
		if(Track_flag==0)
		{
			sprintf(Buff,"   LINE: >>--   ");	//偏左 需要右偏
			TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);
			sprintf(Buff,"   STATE:warn   ");	
			TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);				
		}	
		else if(Track_flag==1)
		{
			sprintf(Buff,"   LINE: --<<   ");	//偏右 需要左偏
			TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);
			sprintf(Buff,"   STATE:warn   ");	
			TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);	
		}
		else if(Track_flag==2)
		{
			sprintf(Buff,"   LINE: ===   ");	//等线 安全
			TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);		
			sprintf(Buff,"   STATE:safe   ");	
			TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);				
		}
		else 
		{
			sprintf(Buff,"   LINE: LOST!   ");	
			TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);	
			sprintf(Buff,"   STATE:warn   ");	
			TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);				
		}
		sprintf(Buff,"   ==========     ");
		TFT_ShowChinese(0,128,PURPLE3,BLACK,Buff);			
	}
	else
	{
		sprintf(Buff,"   Car Contr     ");
		TFT_ShowChinese(0,0,PURPLE3,BLACK,Buff);
		switch(key_num)
		{
		case 0:
			sprintf(Buff,"   Status: ST    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);	
		break;
		case 1:
			sprintf(Buff,"   Status: ST    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);	
		break;
		
		case 2:           //前进
			sprintf(Buff,"   Status: BW    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);						
			//DelayMs(1800);
		break;
		case 3:	//后退
			sprintf(Buff,"   Status: FW    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);						
			//DelayMs(1800);			
		break;
		case 4: //右移
			sprintf(Buff,"   Status: RM    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);							
		    // DelayMs(1800);					
		break;
		
		case 5:     //左移
			sprintf(Buff,"   Status: LM    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);						
			// DelayMs(1800);				
		break;
		
		case 6:   //左 转向
			sprintf(Buff,"   Status: SP    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);							
			//DelayMs(1800);			
		break;
		
		case 7:	//右 转向 //无控制
			sprintf(Buff,"   Status: SP    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);					
			//DelayMs(1800);					
		break;	
		case 8:	//左前
			sprintf(Buff,"   Status: LF    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);							
			//DelayMs(1800);					
		break;			
		case 9:	//右前
			sprintf(Buff,"   Status: RF    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);						
			//DelayMs(1800);					
		break;			
		case 10:	//右后
			sprintf(Buff,"   Status: RR    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);							
			//DelayMs(1800);					
		break;			
		case 11:	//左后
			sprintf(Buff,"   Status: LR    ");
			TFT_ShowChinese(0,32,PURPLE3,BLACK,Buff);							
			//DelayMs(1800);					
		break;					
		}
		if(key_num!=1)
		{
			switch(Speed_Num)
			{
				case 1:
					sprintf(Buff,"   Speed:30    ");
					TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);				
				break;
				case 2:
					sprintf(Buff,"   Speed:40      ");
					TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);					
				break;
				case 3:
					sprintf(Buff,"   Speed:50      ");
					TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);					
				break;
				case 4:
					sprintf(Buff,"   Speed:60      ");
					TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);					
				break;
				case 5:
					sprintf(Buff,"   Speed:70      ");
					TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);					
				break;			
			}
		}
		else
		{
			sprintf(Buff,"   Speed:0     ");
			TFT_ShowChinese(0,64,PURPLE3,BLACK,Buff);			
		}
		sprintf(Buff,"   Time:%d s     ",time_count/1000);
		TFT_ShowChinese(0,96,PURPLE3,BLACK,Buff);	
		sprintf(Buff,"   Det:ON     ");
		TFT_ShowChinese(0,128,PURPLE3,BLACK,Buff);			
	}
}
void  AT_Process(void )
{

}
void  AImodel_Process(void)
{
	
}
__IO uint32_t uartTick=0;
void UART_Process(void)
{
	if(uwTick-uartTick<=50) return;
	uartTick=uwTick ;
	
	Rx_cnt=0;
	memset(Rx_Buff,'\0',sizeof(Rx_Buff));
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	uartTick=uwTick ;
	if(huart==&huart2)
	{
		//Rx_Buff[Rx_cnt++]=uart_Buff[0];
		ucTemp = uart_Buff[0];
		LED1=~LED1;
		if(uart_Buff[0]=='\r')
		{
			//解析命令 执行命令
		}
		HAL_UART_Receive_IT(&huart2,uart_Buff,1);
	}
	else if(huart==&huart1)
	{
		ucTemp = uart_Buff[0];
		LED2=~LED2;
		HAL_UART_Receive_IT(&huart1,uart_Buff,1);
	}
	
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
