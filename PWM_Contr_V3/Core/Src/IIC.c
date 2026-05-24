#include"IIC.h"

// SDA 输出模式配置
void I2C_SDA_OUT(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    
    GPIO_InitStructure.Pin = IIC_IO_SDA;
    GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;  // 推挽输出
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;  // 50MHz速度
    HAL_GPIO_Init(GPIOX, &GPIO_InitStructure);
}

// SDA 输入模式配置
void I2C_SDA_IN(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    
    GPIO_InitStructure.Pin = IIC_IO_SDA;
    GPIO_InitStructure.Mode = GPIO_MODE_INPUT;      // 输入模式
    GPIO_InitStructure.Pull = GPIO_PULLUP;          // 上拉输入
    HAL_GPIO_Init(GPIOX, &GPIO_InitStructure);
}

// I2C 初始化（SCL 和 SDA 都设为输出高电平）
void IIC_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    
    // 使能 GPIO 时钟（HAL 库方式）
    __HAL_RCC_GPIOB_CLK_ENABLE();  // 根据实际端口修改，如 GPIOA、GPIOC 等
    
    // 配置 SCL 和 SDA 为推挽输出，初始高电平
    GPIO_InitStructure.Pin = IIC_IO_SCL | IIC_IO_SDA;
    GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOX, &GPIO_InitStructure);
    
    // 设置 SCL 和 SDA 为高电平（空闲状态）
    HAL_GPIO_WritePin(GPIOX, IIC_IO_SCL, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOX, IIC_IO_SDA, GPIO_PIN_SET);
}

void IIC_start()	//起始信号
{
	I2C_SDA_OUT();
	IIC_SDA=1;	  	  
	IIC_SCL=1;
	HAL_Delay_us(5);
	IIC_SDA=0;
	HAL_Delay_us(5);
	IIC_SCL=0;
}

void IIC_stop()		//终止信号
{
	I2C_SDA_OUT();
	IIC_SCL=0;
	IIC_SDA=0;
	HAL_Delay_us(5);
	IIC_SCL=1; 
	IIC_SDA=1;
	HAL_Delay_us(5);
}

//主机产生一个应答信号
void IIC_ack()
{
	IIC_SCL=0;
	I2C_SDA_OUT();
  IIC_SDA=0;	
  HAL_Delay_us(2);
  IIC_SCL=1;
  HAL_Delay_us(2);
  IIC_SCL=0;	
}

//主机不产生应答信号
void IIC_noack()
{
	IIC_SCL=0;
	I2C_SDA_OUT();
  IIC_SDA=1;
  HAL_Delay_us(2);
  IIC_SCL=1;
  HAL_Delay_us(2);
  IIC_SCL=0;
}

//等待从机应答信号
//返回值：1 接收应答失败
//		  0 接收应答成功
u8 IIC_wait_ack()
{
	u8 tempTime=0;
	I2C_SDA_IN();
	IIC_SDA=1;
	HAL_Delay_us(1);
	//HAL_Delay_us(1);
	IIC_SCL=1;
	HAL_Delay_us(1);

	while(READ_SDA)
	{
		tempTime++;
		if(tempTime>250)
		{
			LED2 = ~LED2;
			IIC_stop();
			return 1;
		}	 
	}

	IIC_SCL=0;
	return 0;
}

void IIC_send_byte(u8 txd)
{
	u8 i=0;
	I2C_SDA_OUT();
	IIC_SCL=0;;//拉低时钟开始数据传输
	for(i=0;i<8;i++)
	{
		IIC_SDA=(txd&0x80)>>7;//读取字节
		txd<<=1;
		HAL_Delay_us(2);
		IIC_SCL=1;
		HAL_Delay_us(2); //发送数据
		IIC_SCL=0;
		HAL_Delay_us(2);
	}
}



//读取一个字节
u8 IIC_read_byte(u8 ack)
{
	u8 i=0,receive=0;
	I2C_SDA_IN();
  for(i=0;i<8;i++)
  {
   	IIC_SCL=0;
		HAL_Delay_us(2);
		IIC_SCL=1;
		receive<<=1;//左移
		if(READ_SDA)
		   receive++;//连续读取八位
		HAL_Delay_us(1);	
  }

  if(!ack)
	  IIC_noack();
	else
		IIC_ack();

	return receive;//返回读取到的字节
}
//读取多个字节的数据（Reg：地址  Buf：数据内容 Len：数据长度）
uint8_t I2C_Read_Len(uint8_t Reg,uint8_t *Buf,uint8_t Len)
{
	uint8_t i;
	IIC_start();																				//发送起始信号
	IIC_send_byte((CAM_DEFAULT_I2C_ADDRESS << 1) | 0);	//发送元器件地址+写指令
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();					
		return 1;					
	}
	IIC_send_byte(Reg);																	//发送寄存器地址
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();
		return 1;
	}
	IIC_start();																				//发送起始信号
	IIC_send_byte((CAM_DEFAULT_I2C_ADDRESS << 1) | 1);	//发送元器件地址+读指令
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();
		return 1;
	}
	for(i=0;i<Len;i++)																	//for循环Len次读取
	{	
		if(i != Len-1)																		//如果不是最后一次
		{
			Buf[i] = IIC_read_byte(1);											//保存第I次的数据到数组的第I位，并发送答应信号
		}
		else
			Buf[i] = IIC_read_byte(0);											//保存第I次的数据到数组的第I位，并发送非答应信号
	}
	IIC_stop();																					//发送停止信号
	return 0;																						//读取成功，返回0
}

//循环发送一个数组的数据（addr：地址  buf：数据内容  leng：数据长度）
int8_t I2C_Write_Len(int8_t Reg,int8_t *Buf,int8_t Len)//I2C的写数据
{
	uint8_t i;
	IIC_start();																				//在起始信号后必须发送一个7位从机地址+1位方向位，用“0”表示主机发送数据，“1”表示主机接收数据。
	IIC_send_byte((CAM_DEFAULT_I2C_ADDRESS << 1) | 0);	//发送 器件地址+写的命令
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();					
		return 1;					
	}
	IIC_send_byte(Reg);																	//发送 寄存器地址
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();
		return 1;
	}
	for(i =0;i<Len;i++)																	//循环 len 次写数据
	{
		IIC_send_byte(Buf[i]);														//发送第i位的8位数据
		if(IIC_wait_ack() == 1)														//等待响应，如果失败，发送停止信号，返回1
		{
			IIC_stop();
			return 1;
		}
	}
	IIC_stop();																					//发送结束，发送停止信号
	return 0;																						//返回 0，确定发送成功
}
int8_t I2C_Write_Byte(int8_t Reg,int8_t data)//I2C的写数据
{
	IIC_start();																				//在起始信号后必须发送一个7位从机地址+1位方向位，用“0”表示主机发送数据，“1”表示主机接收数据。
	IIC_send_byte((CAM_DEFAULT_I2C_ADDRESS << 1) | 0);	//发送 器件地址+写的命令	
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();					
		return 1;					
	}
	IIC_send_byte(Reg);																	//发送 寄存器地址
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();
		return 1;
	}	
	IIC_send_byte(data);														//发送第i位的8位数据
	if(IIC_wait_ack() == 1)														//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();
		return 1;
	}
	IIC_stop();																					//发送结束，发送停止信号
	return 0;	
}
int32 I2C_Read_Byte(int Reg)
{
	int32 Buf;
	IIC_start();																				//在起始信号后必须发送一个7位从机地址+1位方向位，用“0”表示主机发送数据，“1”表示主机接收数据。
	IIC_send_byte((CAM_DEFAULT_I2C_ADDRESS << 1) | 0);	//发送 器件地址+写的命令
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();					
		return 1;					
	}
	IIC_send_byte(Reg);																	//发送 寄存器地址
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();
		return 1;
	}	
	IIC_start();																				//在起始信号后必须发送一个7位从机地址+1位方向位，用“0”表示主机发送数据，“1”表示主机接收数据。
	IIC_send_byte((CAM_DEFAULT_I2C_ADDRESS << 1) | 1);	//发送 器件地址+写的命令	
	if(IIC_wait_ack() == 1)															//等待响应，如果失败，发送停止信号，返回1
	{
		IIC_stop();					
		return 1;					
	}	
	Buf = IIC_read_byte(0);	
	IIC_stop();																					//发送停止信号
	return Buf;	
}
void IIC_Scan(void)
{
    for(uint8_t addr = 1; addr < 127; addr++)
    {
        IIC_start();
        IIC_send_byte(addr << 1);
        if(IIC_wait_ack() == 0)
        {
            // 找到设备
            LED1 = ~LED1;  // LED 闪烁表示找到设备
        }
        IIC_stop();
    }
}
