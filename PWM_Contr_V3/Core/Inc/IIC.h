#ifndef _HUAN_H_
#define _HUAN_H_

#include"main.h"

#define    IIC_IO_SDA      GPIO_PIN_7  //SDA的IO口
#define    IIC_IO_SCL      GPIO_PIN_6  //SCL的IO口
#define    GPIOX           GPIOB       //GPIOx选择
#define    CLOCK		   RCC_APB2Periph_GPIOB //时钟信号

#define    IIC_SCL         PBout(6) //SCL
#define    IIC_SDA         PBout(7) //输出SDA
#define    READ_SDA        PBin(7)  //输入SDA

typedef unsigned char	bool, BOOL;

typedef unsigned char	u8, U8, uint8, UINT8, BYTE;
typedef signed char		s8, S8, int8, INT8;
typedef unsigned short	u16, U16, uint16, UINT16, WORD;
typedef signed short	s16, S16, int16, INT16;

typedef unsigned long	 U32, uint32, UINT32, DWORD;
typedef signed long		 S32, int32, INT32;


typedef unsigned short	string;

void IIC_init(void);
int8_t I2C_Write_Byte(int8_t Reg,int8_t data);//I2C的写数据
int8_t I2C_Write_Len(int8_t Reg,int8_t *Buf,int8_t Len);//I2C的写数据
uint8_t I2C_Read_Len(uint8_t Reg,uint8_t *Buf,uint8_t Len);
void Control(void);
void MotorSel_Direct(void);//蓝牙方向控制
int32 I2C_Read_Byte(int Reg);
void IIC_Scan(void);
#endif
