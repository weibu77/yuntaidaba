#include "stm32f10x.h"                  // Device header

void PWM_Init(void)
{
	//开启时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	//电机PWM输出 PA6  GPIO口配置
	GPIO_InitTypeDef GPIO_InitStruct;
	GPIO_InitStruct.GPIO_Mode=GPIO_Mode_AF_PP;//	复用推挽输出
	GPIO_InitStruct.GPIO_Pin= GPIO_Pin_8 | GPIO_Pin_11;//
	GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStruct);//初始化
	
	TIM_InternalClockConfig(TIM1);//内部时钟配置
	
	//配置时基单元
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;//配置结构体
	TIM_TimeBaseInitStruct.TIM_ClockDivision=TIM_CKD_DIV1;//1分频
	TIM_TimeBaseInitStruct.TIM_CounterMode=TIM_CounterMode_Up;//向上计数
	TIM_TimeBaseInitStruct.TIM_Period=1000 - 1;//ARR
	TIM_TimeBaseInitStruct.TIM_Prescaler=72 - 1;//PSC
	TIM_TimeBaseInitStruct.TIM_RepetitionCounter=0;//重复计数器值
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStruct);//配置时基单元
	
	TIM_OCInitTypeDef TIM_OCInitStruct;
	TIM_OCStructInit(&TIM_OCInitStruct);//结构体初始化，赋默认值
	TIM_OCInitStruct.TIM_OCMode=TIM_OCMode_PWM1;//输出比较模式 PWM1
	TIM_OCInitStruct.TIM_OCPolarity=TIM_OCPolarity_High;//极性
	TIM_OCInitStruct.TIM_OutputState=TIM_OutputState_Enable;//输出状态使能
	TIM_OCInitStruct.TIM_Pulse=0;//脉冲
	
	TIM_OC1Init(TIM1, &TIM_OCInitStruct);
	TIM_OC4Init(TIM1, &TIM_OCInitStruct);
	
	TIM_OC1PreloadConfig(TIM1,TIM_OCPreload_Enable);//OC1预装载寄存器使能
	TIM_OC4PreloadConfig(TIM1,TIM_OCPreload_Enable);//OC2预装载寄存器使能
	TIM_ARRPreloadConfig(TIM1,ENABLE);//TIM3在ARR上预装载寄存器使能
	
	TIM_Cmd(TIM1, ENABLE);//使能
	TIM_CtrlPWMOutputs(TIM1,ENABLE);	//高级定时器专属--MOE主输出使能
}

//电机1输出比较
void PWM_SetCompare1(uint16_t Compare1)
{
	TIM_SetCompare1(TIM1, Compare1);//设置比较值
}

//电机2输出比较
void PWM_SetCompare4(uint16_t Compare4)
{
	TIM_SetCompare4(TIM1, Compare4);//设置比较值
}

