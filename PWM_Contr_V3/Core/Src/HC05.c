#include"HC05.h"

int64_t delta_count;
int8_t p0[4]={0,0,0,0};      										 //停止
int8_t p1[4]={-30,30,30,-30};      						  //前进
int8_t p2[4]={30,-30,-30,30};      							//后退
int8_t p3[4]={30,30,30,30};      						    //左移
int8_t p4[4]={-30,-30,-30,-30};      					  //右移
int8_t p5[4]={30,-30,30,-30};      							//右转	                      
int8_t p6[4]={-30,30,-30,30};    								//左转
int8_t p7[4]={0,30,0,30};      									//左漂移
int8_t p8[4]={0,30,30,0};      									//左前         
int8_t p9[4]={-30,0,0,-30};    								  //右前 
int8_t p10[4]={0,-30,-30,0};      							//右后                       
int8_t p11[4]={30,0,0,30};    									//左后

u8 Speed_flag_30=1;
u8 Speed_flag_40=1;
u8 Speed_flag_50=1;
u8 Speed_flag_60=1;
u8 Speed_flag_70=1;

u8 flag_stop=0;//小车停止位 防止在小车停止后 车轮抱死
uint8_t ucTemp;//串口接收
u8 Key_flag=0;//按动标志
u8 key_num;
u8 Speed_Num=1;
void MotorSel_Speed(void)//蓝牙速度控制
{
	int i;
	if(ucTemp=='j'&&Speed_flag_30==1)
	{
		  Speed_Num=1;
		  LED1=~LED1;
		  Speed_flag_30=0;
		  Speed_flag_40=1;
		  Speed_flag_50=1;
		  Speed_flag_60=1;
		  Speed_flag_70=1;
		for( i=0;i<3;i++)
		{
		//	Key_flag=1;
			p3[i]=30;
			p4[i]=-30;
		}	
	p1[0]=-30;	p2[0]=30;
	p1[3]=-30;	p2[3]=30;
	p1[1]=30;	p2[1]=-30;
	p1[2]=30;	p2[2]=-30;		
	}
	if(ucTemp=='k'&&Speed_flag_40==1)
	{
		  Speed_Num=2;
		  Speed_flag_30=1;
		  Speed_flag_40=0;
		  Speed_flag_50=1;
		  Speed_flag_60=1;
		  Speed_flag_70=1;		
		LED1=~LED1;
		for( i=0;i<3;i++)
		{
			
			p3[i]=40;
			p4[i]=-40;
		}
		
	p1[0]=-40;	p2[0]=40;
	p1[3]=-40;	p2[3]=40;
	p1[1]=40;	p2[1]=-40;
	p1[2]=40;	p2[2]=-40;		
	}	
	if(ucTemp=='i'&&Speed_flag_50==1)
	{
		  Speed_Num=3;
		  Speed_flag_30=1;
		  Speed_flag_40=1;
		  Speed_flag_50=0;
		  Speed_flag_60=1;
		  Speed_flag_70=1;		
		LED1=~LED1;
		for( i=0;i<3;i++)
		{
			
			p3[i]=50;
			p4[i]=-50;
		}
		
	p1[0]=-50;	p2[0]=50;
	p1[3]=-50;	p2[3]=50;
	p1[1]=50;	p2[1]=-50;
	p1[2]=50;	p2[2]=-50;		
	}		
	if(ucTemp=='n'&&Speed_flag_60==1)
	{
	      Speed_Num=4;
		  Speed_flag_30=1;
		  Speed_flag_40=1;
		  Speed_flag_50=1;
		  Speed_flag_60=0;
		  Speed_flag_70=1;			
		  LED1=~LED1;
		for( i=0;i<3;i++)
		{
			
			p3[i]=60;
			p4[i]=-60;
		}
		
	p1[0]=-60;	p2[0]=60;
	p1[3]=-60;	p2[3]=60;
	p1[1]=60;	p2[1]=-60;
	p1[2]=60;	p2[2]=-60;		
	}	
	if(ucTemp=='m'&&Speed_flag_70==1)
	{
		LED1=~LED1;
		  Speed_Num=5;
		  Speed_flag_30=1;
		  Speed_flag_40=1;
		  Speed_flag_50=1;
		  Speed_flag_60=1;
		  Speed_flag_70=0;	
		for( i=0;i<3;i++)
		{
			
			p3[i]=70;
			p4[i]=-70;
		}
		
	p1[0]=-70;	p2[0]=70;
	p1[3]=-70;	p2[3]=70;
	p1[1]=70;	p2[1]=-70;
	p1[2]=70;	p2[2]=-70;		
	}		
	
}

void MotorSel_Direct(void)//蓝牙方向控制
{
	if(ucTemp=='h')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=1;		
	}
	else if(ucTemp==98)
	{
		Key_flag=1;
		ucTemp=0;
		key_num=3;		
	}
	else if(ucTemp==100)
	{
		Key_flag=1;
		ucTemp=0;
		key_num=2;		
	}
	else if(ucTemp=='g')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=4;		
	}	
	else if(ucTemp=='f')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=5;			
	}	
	else if(ucTemp=='e')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=6;				
	}	
	else if(ucTemp=='a')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=11;			
	}	
	else if(ucTemp=='c')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=10;		
	}	
	else if(ucTemp=='r')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=9;		
	}	
	else if(ucTemp=='l')
	{
		Key_flag=1;
		ucTemp=0;
		key_num=8;		
	}		
	if(Key_flag==1)
	{
		Key_flag=0;	
		LED2=~LED2;
		HAL_Delay(100);
		flag_stop=0;//停止位 在定时中断中  ???
		switch(key_num)
		{
		case 1:
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p0,4);	
			flag_stop=1;
		break;
		
		case 2:           //前进
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p1,4);						
			//DelayMs(1800);
		break;
		case 3:	//后退
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p2,4);						
			//DelayMs(1800);			
		break;
		case 4: //右移
			 I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p4,4);						
		    // DelayMs(1800);					
		break;
		
		case 5:     //左移
			 I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p3,4);						
			// DelayMs(1800);				
		break;
		
		case 6:   //左 转向
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p6,4);						
			//DelayMs(1800);			
		break;
		
		case 7:	//右 转向 //无控制
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p5,4);						
			//DelayMs(1800);					
		break;	
		case 8:	//左前
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p8,4);						
			//DelayMs(1800);					
		break;			
		case 9:	//右前
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p9,4);						
			//DelayMs(1800);					
		break;			
		case 10:	//右后
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p10,4);						
			//DelayMs(1800);					
		break;			
		case 11:	//左后
			I2C_Write_Len(MOTOR_FIXED_SPEED_ADDR,p11,4);						
			//DelayMs(1800);					
		break;					
		}
		
		
		}
}



