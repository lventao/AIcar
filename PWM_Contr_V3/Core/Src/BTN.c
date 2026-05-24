#include"BTN.h"

uint8_t TRG,CONT;
void BTN_Read(void)
{
	uint8_t Read_io=(KEYPORT)^0xff;
	TRG=Read_io&(Read_io^CONT);
	CONT=Read_io;
}
