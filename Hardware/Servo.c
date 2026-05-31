#include "stm32f10x.h"                  // Device header
#include <stdint.h>
#include "Serial.h"

uint8_t high_angle, low_angle , high_interval, low_interval;
uint16_t	checksum;
uint8_t pos_byte1, pos_byte2, pos_byte3, pos_byte4;
uint8_t time_byte1, time_byte2, time_byte3, time_byte4;

/**
  * 函    数：舵机初始化
  * 参    数：无
  * 返 回 值：无
  */
void Servo_Init(void)
{
	/*开启时钟*/
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);			//开启TIM2的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);			//开启GPIOA的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);			//开启GPIOA的时钟
	
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;		
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);							//将PA0引脚初始化为复用推挽输出	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;		
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);							//将PA0引脚初始化为复用推挽输出	
																	//受外设控制的引脚，均需要配置为复用模式		
	
	/*配置时钟源*/
	TIM_InternalClockConfig(TIM3);		//选择TIM2为内部时钟，若不调用此函数，TIM默认也为内部时钟
	
	/*时基单元初始化*/
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;				//定义结构体变量
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;     //时钟分频，选择不分频，此参数用于配置滤波器时钟，不影响时基单元功能
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; //计数器模式，选择向上计数
	TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;					//计数周期，即ARR的值
	TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;				//预分频器，即PSC的值
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;            //重复计数器，高级定时器才会用到
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);             //将结构体变量交给TIM_TimeBaseInit，配置TIM2的时基单元
	
	/*输出比较初始化*/
	TIM_OCInitTypeDef TIM_OCInitStructure;							//定义结构体变量
	TIM_OCStructInit(&TIM_OCInitStructure);							//结构体初始化，若结构体没有完整赋值
																	//则最好执行此函数，给结构体所有成员都赋一个默认值
																	//避免结构体初值不确定的问题
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;				//输出比较模式，选择PWM模式1
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;		//输出极性，选择为高，若选择极性为低，则输出高低电平取反
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;	//输出使能
	TIM_OCInitStructure.TIM_Pulse = 0;								//初始的CCR值
	TIM_OC1Init(TIM3, &TIM_OCInitStructure);						//将结构体变量交给TIM_OC1Init，配置TIM2的输出比较通道1
	TIM_OC2Init(TIM3, &TIM_OCInitStructure);						//将结构体变量交给TIM_OC1Init，配置TIM2的输出比较通道1
	TIM_OC3Init(TIM3, &TIM_OCInitStructure);						//将结构体变量交给TIM_OC1Init，配置TIM2的输出比较通道1
	
	/*TIM使能*/
	TIM_Cmd(TIM3, ENABLE);			//使能TIM2，定时器开始运行
}
void PWM_SetCompare1(uint16_t Compare)
{
	TIM_SetCompare1(TIM3, Compare);		//设置CCR1的值
}
void PWM_SetCompare2(uint16_t Compare)
{
	TIM_SetCompare2(TIM3, Compare);		//设置CCR1的值
}
void PWM_SetCompare3(uint16_t Compare)
{
	TIM_SetCompare3(TIM3, Compare);		//设置CCR1的值
}

/**
  * 函    数：舵机设置角度
  * 参    数：Angle 要设置的舵机角度，范围：0~180
  * 返 回 值：无
  */
void S1_Servo_SetAngle(float Angle)
{
	PWM_SetCompare1(Angle / 180 * 2000 + 500);	//设置占空比
												//将角度线性变换，对应到舵机要求的占空比范围上
}
void S2_Servo_SetAngle(float Angle)
{
	PWM_SetCompare2(Angle / 180 * 2000 + 500);	//设置占空比
												//将角度线性变换，对应到舵机要求的占空比范围上
}
void S3_Servo_SetAngle(float Angle)
{
	PWM_SetCompare3(Angle / 180 * 2000 + 500);	//设置占空比
												//将角度线性变换，对应到舵机要求的占空比范围上
}

void Num_to_Hex_360(uint16_t angle_value, uint16_t interval_value)
{
		high_angle = (angle_value >> 8) & 0xFF;
		low_angle  = angle_value & 0xFF;
	
		high_interval = (interval_value >> 8) & 0xFF;
		low_interval  = interval_value & 0xFF;
}


void Num_to_Hex_more(int32_t position, uint32_t time)
{
    // 转换 position (int32_t)
    pos_byte1 = (position >> 24) & 0xFF;  // 最高字节
    pos_byte2 = (position >> 16) & 0xFF;
    pos_byte3 = (position >> 8) & 0xFF;
    pos_byte4 = position & 0xFF;          // 最低字节
    
    // 转换 time (uint32_t)
    time_byte1 = (time >> 24) & 0xFF;     // 最高字节
    time_byte2 = (time >> 16) & 0xFF;
    time_byte3 = (time >> 8) & 0xFF;
    time_byte4 = time & 0xFF;             // 最低字节
}
void FSUS_SetServoAngle_360(uint8_t servo_id, float angle, uint16_t interval)
{
	
		if(angle > 180.0f){
			angle = 180.0f;
		}else if(angle < -180.0f){
			angle = -180.0f;
		}
		
		U5_Serial_SendByte(0x12);
		U5_Serial_SendByte(0x4c);
		U5_Serial_SendByte(0x08);
		U5_Serial_SendByte(0x07);

		U5_Serial_SendByte(servo_id);
		
		Num_to_Hex_360((int16_t)(10*angle), interval);
		
		U5_Serial_SendByte(low_angle);
		U5_Serial_SendByte(high_angle);
		
		U5_Serial_SendByte(low_interval);
		U5_Serial_SendByte(high_interval);
		
		U5_Serial_SendByte(0x00);
		U5_Serial_SendByte(0x00);
		
		checksum = (0x12 + 0x4c + 0x08 + 0x07 + servo_id + low_angle + high_angle + low_interval + high_interval + 0x00 + 0x00) % 256;
		U5_Serial_SendByte(checksum);
}

void FSUS_SetServoAngle_more(uint8_t servo_id, float angle, uint32_t interval)
{
	
	if(angle > 368640.0f){
		angle = 368640.0f;
	}else if(angle < -368640.0f){
		angle = -368640.0f;
	}
	if(interval > 4096000){
		interval = 4096000;
	}
		
		U5_Serial_SendByte(0x12);
		U5_Serial_SendByte(0x4c);
		U5_Serial_SendByte(0x0d);
		U5_Serial_SendByte(0x0b);

		U5_Serial_SendByte(servo_id);
		
		Num_to_Hex_more((int32_t)(10*angle), interval);
		
		U5_Serial_SendByte(pos_byte4);
		U5_Serial_SendByte(pos_byte3);
		U5_Serial_SendByte(pos_byte2);
		U5_Serial_SendByte(pos_byte1);
		
		U5_Serial_SendByte(time_byte4);
		U5_Serial_SendByte(time_byte3);
		U5_Serial_SendByte(time_byte2);
		U5_Serial_SendByte(time_byte1);
		
		U5_Serial_SendByte(0x00);
		U5_Serial_SendByte(0x00);
		
		checksum = (0x12 + 0x4c + 0x0d + 0x0b + servo_id + pos_byte4 + pos_byte3 + pos_byte2 + pos_byte1  + time_byte4 + time_byte3 + time_byte2 + time_byte1 + 0x00 + 0x00) % 256;
		U5_Serial_SendByte(checksum);
}





