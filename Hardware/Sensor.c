#include "stm32f10x.h"                  // Device header
#include "Sensor.h"
#include "Motor.h"
#include "Delay.h"

#define L3 GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_12)
#define L2 GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_12)
#define L1 GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_3)
#define M0 GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_4)
#define M1 GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_5)
#define R1 GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_13)
#define R2 GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_14)
#define R3 GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_15)

float a;
extern int white;
extern int flag_hui;
int black;

void Sensor_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);			
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);			
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);			

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;		
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);							
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_12;		
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE); 
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); 
	GPIO_Init(GPIOB, &GPIO_InitStructure);							
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;		
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);							
}

void Sensor_Read(void)
{
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 1)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 0 0 1 0 0 0 0 
	{
			Motor_SetSpeed(220, 240);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 1)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 0 0 0 1 0 0 0 
	{
			Motor_SetSpeed(220, 240);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 1)&&(M1 == 1)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 0 0 1 1 0 0 0 
	{
			Motor_SetSpeed(220, 240);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 1)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 0 1 0 0 0 0 0 
	{
			Motor_SetSpeed(200, 260);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 1)&&(M0 == 1)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 0 1 1 0 0 0 0 
	{
			Motor_SetSpeed(200, 260);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 1)&&(R2 == 0)&&(R3 == 0))// 0 0 0 0 0 1 0 0 
	{
			Motor_SetSpeed(240, 220);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 1)&&(R1 == 1)&&(R2 == 0)&&(R3 == 0))// 0 0 0 0 1 1 0 0 
	{
			Motor_SetSpeed(240, 220);
	}
	if((L3 == 0)&&(L2 == 1)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 1 0 0 0 0 0 0 
	{
			Motor_SetSpeed(180, 280);
	}
	if((L3 == 0)&&(L2 == 1)&&(L1 == 1)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 0 1 1 0 0 0 0 0 
	{
			Motor_SetSpeed(180, 280);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 1)&&(R3 == 0))// 0 0 0 0 0 0 1 0 
	{
			Motor_SetSpeed(260, 200);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 1)&&(R2 == 1)&&(R3 == 0))// 0 0 0 0 0 1 1 0 
	{
			Motor_SetSpeed(260, 200);
	}
	if((L3 == 1)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 1 0 0 0 0 0 0 0 
	{
			Motor_SetSpeed(130, 330);
	}
	if((L3 == 1)&&(L2 == 1)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 0))// 1 1 0 0 0 0 0 0 
	{
			Motor_SetSpeed(130, 330);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 0)&&(R3 == 1))// 0 0 0 0 0 0 0 1 
	{
			Motor_SetSpeed(310, 150);
	}
	if((L3 == 0)&&(L2 == 0)&&(L1 == 0)&&(M0 == 0)&&(M1 == 0)&&(R1 == 0)&&(R2 == 1)&&(R3 == 1))// 0 0 0 0 0 0 1 1 
	{
			Motor_SetSpeed(310, 150);
	}
}
    
