#ifndef __JY61P_H
#define __JY61P_H

#include "stm32f10x.h" 

void jy61p_ReceiveData(uint8_t RxData);
void JY61P_ResetYawContinuous(void);

extern volatile float Roll,Pitch,Yaw;
extern volatile float last_Yaw;

#endif
