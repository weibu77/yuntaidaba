#include "stm32f10x.h"                  // Device header
#include <stdio.h>
#include <stdarg.h>
#include "jy61p.h"
#include "Motor.h"
#include "Delay.h"

int8_t U1_Serial_TxPacket[4];
int8_t U1_Serial_RxPacket[7];
volatile int8_t U1_Serial_RxFlag;
int8_t U2_Serial_TxPacket[4];
int8_t U2_Serial_RxPacket[3];
volatile int8_t U2_Serial_RxFlag;
volatile uint16_t U2_Serial_RxByteCount;
int8_t U3_Serial_TxPacket[4];
int8_t U3_Serial_RxPacket[3];
volatile int8_t U3_Serial_RxFlag;
int8_t U4_Serial_TxPacket[4];
int8_t U4_Serial_RxPacket[2];
volatile int8_t U4_Serial_RxFlag;
int8_t U5_Serial_TxPacket[4];
int8_t U5_Serial_RxPacket[2];
volatile int8_t U5_Serial_RxFlag;

static void Serial_SendByte(USART_TypeDef *USARTx, uint8_t Byte)
{
	USART_SendData(USARTx, Byte);
	while (USART_GetFlagStatus(USARTx, USART_FLAG_TXE) == RESET);
}

static void Serial_SendArray(USART_TypeDef *USARTx, int8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i++)
	{
		Serial_SendByte(USARTx, (uint8_t)Array[i]);
	}
}

static void Serial_SendString(USART_TypeDef *USARTx, char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		Serial_SendByte(USARTx, (uint8_t)String[i]);
	}
}

static uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}

static void Serial_SendNumber(USART_TypeDef *USARTx, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		Serial_SendByte(USARTx, (uint8_t)(Number / Serial_Pow(10, Length - i - 1) % 10 + '0'));
	}
}

static void Serial_Printf(USART_TypeDef *USARTx, char *format, va_list arg)
{
	char String[100];
	vsprintf(String, format, arg);
	Serial_SendString(USARTx, String);
}

static void Serial_RxPacketHandler(uint8_t RxData,
								  uint8_t PayloadLength,
								  int8_t *RxPacket,
								  volatile int8_t *RxFlag,
								  uint8_t *RxState,
								  uint8_t *pRxPacket)
{
	if (*RxState == 0)
	{
		if (RxData == 0xFF)
		{
			*RxState = 1;
			*pRxPacket = 0;
		}
	}
	else if (*RxState == 1)
	{
		RxPacket[*pRxPacket] = (int8_t)RxData;
		(*pRxPacket)++;
		if (*pRxPacket >= PayloadLength)
		{
			*RxState = 2;
		}
	}
	else if (*RxState == 2)
	{
		if (RxData == 0xFE)
		{
			*RxFlag = 1;
		}
		*RxState = 0;
	}
}

void U1_Serial_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART1, &USART_InitStructure);

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_3);
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(USART1, ENABLE);
}

void U2_Serial_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART2, &USART_InitStructure);

	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_3);
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(USART2, ENABLE);
}

void U3_Serial_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 115000;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART3, &USART_InitStructure);

	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_3);
	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(USART3, ENABLE);
}

void U4_Serial_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 230400;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(UART4, &USART_InitStructure);

	USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_3);
	NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(UART4, ENABLE);
}

void U5_Serial_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOD, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 57600;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(UART5, &USART_InitStructure);

	USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_3);
	NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 4;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(UART5, ENABLE);
}

void U1_Serial_SendByte(uint8_t Byte) { Serial_SendByte(USART1, Byte); }
void U2_Serial_SendByte(uint8_t Byte) { Serial_SendByte(USART2, Byte); }
void U3_Serial_SendByte(uint8_t Byte) { Serial_SendByte(USART3, Byte); }
void U4_Serial_SendByte(uint8_t Byte) { Serial_SendByte(UART4, Byte); }
void U5_Serial_SendByte(uint8_t Byte) { Serial_SendByte(UART5, Byte); }

void Serial_JY61P_Zero_Yaw(void)
{
	U4_Serial_SendByte(0xFF);
	U4_Serial_SendByte(0xAA);
	U4_Serial_SendByte(0x69);
	U4_Serial_SendByte(0x88);
	U4_Serial_SendByte(0xB5);
	Delay_ms(100);
	U4_Serial_SendByte(0xFF);
	U4_Serial_SendByte(0xAA);
	U4_Serial_SendByte(0x01);
	U4_Serial_SendByte(0x04);
	U4_Serial_SendByte(0x00);
	Delay_ms(100);
	U4_Serial_SendByte(0xFF);
	U4_Serial_SendByte(0xAA);
	U4_Serial_SendByte(0x00);
	U4_Serial_SendByte(0x00);
	U4_Serial_SendByte(0x00);
	JY61P_ResetYawContinuous();
}

void U1_Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	Serial_SendArray(USART1, (int8_t *)Array, Length);
}
void U2_Serial_SendArray(int8_t *Array, uint16_t Length) { Serial_SendArray(USART2, Array, Length); }
void U3_Serial_SendArray(int8_t *Array, uint16_t Length) { Serial_SendArray(USART3, Array, Length); }
void U4_Serial_SendArray(int8_t *Array, uint16_t Length) { Serial_SendArray(UART4, Array, Length); }
void U5_Serial_SendArray(int8_t *Array, uint16_t Length) { Serial_SendArray(UART5, Array, Length); }

void U1_Serial_SendString(char *String) { Serial_SendString(USART1, String); }
void U2_Serial_SendString(char *String) { Serial_SendString(USART2, String); }
void U3_Serial_SendString(char *String) { Serial_SendString(USART3, String); }
void U4_Serial_SendString(char *String) { Serial_SendString(UART4, String); }
void U5_Serial_SendString(char *String) { Serial_SendString(UART5, String); }

void U1_Serial_SendNumber(uint32_t Number, uint8_t Length) { Serial_SendNumber(USART1, Number, Length); }
void U2_Serial_SendNumber(uint32_t Number, uint8_t Length) { Serial_SendNumber(USART2, Number, Length); }
void U3_Serial_SendNumber(uint32_t Number, uint8_t Length) { Serial_SendNumber(USART3, Number, Length); }
void U4_Serial_SendNumber(uint32_t Number, uint8_t Length) { Serial_SendNumber(UART4, Number, Length); }
void U5_Serial_SendNumber(uint32_t Number, uint8_t Length) { Serial_SendNumber(UART5, Number, Length); }

int U1_fputc(int ch, FILE *f)
{
	(void)f;
	U1_Serial_SendByte((uint8_t)ch);
	return ch;
}

int U2_fputc(int ch, FILE *f)
{
	(void)f;
	U2_Serial_SendByte((uint8_t)ch);
	return ch;
}

int U3_fputc(int ch, FILE *f)
{
	(void)f;
	U3_Serial_SendByte((uint8_t)ch);
	return ch;
}

int U4_fputc(int ch, FILE *f)
{
	(void)f;
	U4_Serial_SendByte((uint8_t)ch);
	return ch;
}

int U5_fputc(int ch, FILE *f)
{
	(void)f;
	U5_Serial_SendByte((uint8_t)ch);
	return ch;
}

void U1_Serial_Printf(char *format, ...)
{
	va_list arg;
	va_start(arg, format);
	Serial_Printf(USART1, format, arg);
	va_end(arg);
}

void U2_Serial_Printf(char *format, ...)
{
	va_list arg;
	va_start(arg, format);
	Serial_Printf(USART2, format, arg);
	va_end(arg);
}

void U3_Serial_Printf(char *format, ...)
{
	va_list arg;
	va_start(arg, format);
	Serial_Printf(USART3, format, arg);
	va_end(arg);
}

void U4_Serial_Printf(char *format, ...)
{
	va_list arg;
	va_start(arg, format);
	Serial_Printf(UART4, format, arg);
	va_end(arg);
}

void U5_Serial_Printf(char *format, ...)
{
	va_list arg;
	va_start(arg, format);
	Serial_Printf(UART5, format, arg);
	va_end(arg);
}

void U1_Serial_SendPacket(void)
{
	U1_Serial_SendByte(0xFF);
	U1_Serial_SendArray((uint8_t *)U1_Serial_TxPacket, 4);
	U1_Serial_SendByte(0xFE);
}

void U2_Serial_SendPacket(void)
{
	U2_Serial_SendByte(0xFF);
	U2_Serial_SendArray(U2_Serial_TxPacket, 4);
	U2_Serial_SendByte(0xFE);
}

void U3_Serial_SendPacket(void)
{
	U3_Serial_SendByte(0xFF);
	U3_Serial_SendArray(U3_Serial_TxPacket, 4);
	U3_Serial_SendByte(0xFE);
}

void U4_Serial_SendPacket(void)
{
	U4_Serial_SendByte(0xFF);
	U4_Serial_SendArray(U4_Serial_TxPacket, 4);
	U4_Serial_SendByte(0xFE);
}

void U5_Serial_SendPacket(void)
{
	U5_Serial_SendByte(0xFF);
	U5_Serial_SendArray(U5_Serial_TxPacket, 4);
	U5_Serial_SendByte(0xFE);
}

uint8_t U1_Serial_GetRxFlag(void)
{
	if (U1_Serial_RxFlag == 1)
	{
		U1_Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

uint8_t U2_Serial_GetRxFlag(void)
{
	if (U2_Serial_RxFlag == 1)
	{
		U2_Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

uint8_t U3_Serial_GetRxFlag(void)
{
	if (U3_Serial_RxFlag == 1)
	{
		U3_Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

uint8_t Serial_Camera_GetData(int16_t *x, int16_t *y, uint8_t *updated)
{
	if(U2_Serial_GetRxFlag() == 0)
	{
		return 0;
	}

	if(x != 0)
	{
		*x = (int16_t)U2_Serial_RxPacket[0];
	}
	if(y != 0)
	{
		*y = (int16_t)U2_Serial_RxPacket[1];
	}
	if(updated != 0)
	{
		*updated = (uint8_t)U2_Serial_RxPacket[2];
	}
	return 1;
}

uint16_t Serial_Camera_GetRxByteCount(void)
{
	return U2_Serial_RxByteCount;
}

uint8_t U4_Serial_GetRxFlag(void)
{
	if (U4_Serial_RxFlag == 1)
	{
		U4_Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

uint8_t U5_Serial_GetRxFlag(void)
{
	if (U5_Serial_RxFlag == 1)
	{
		U5_Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

void USART1_IRQHandler(void)
{
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
	{
		uint8_t RxData = (uint8_t)USART_ReceiveData(USART1);
		Emm_V5_ReceiveByte(RxData);
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);
	}
}

void USART2_IRQHandler(void)
{
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;

	if (USART_GetITStatus(USART2, USART_IT_RXNE) == SET)
	{
		uint8_t RxData = (uint8_t)USART_ReceiveData(USART2);
		U2_Serial_RxByteCount++;
		Serial_RxPacketHandler(RxData, 3, U2_Serial_RxPacket, &U2_Serial_RxFlag, &RxState, &pRxPacket);
		USART_ClearITPendingBit(USART2, USART_IT_RXNE);
	}
}

void USART3_IRQHandler(void)
{
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;

	if (USART_GetITStatus(USART3, USART_IT_RXNE) == SET)
	{
		uint8_t RxData = (uint8_t)USART_ReceiveData(USART3);
		Serial_RxPacketHandler(RxData, 3, U3_Serial_RxPacket, &U3_Serial_RxFlag, &RxState, &pRxPacket);
		USART_ClearITPendingBit(USART3, USART_IT_RXNE);
	}
}

void UART4_IRQHandler(void)
{
	if (USART_GetITStatus(UART4, USART_IT_RXNE) == SET)
	{
		uint8_t RxData = (uint8_t)USART_ReceiveData(UART4);
		jy61p_ReceiveData(RxData);
		USART_ClearITPendingBit(UART4, USART_IT_RXNE);
	}
}

void UART5_IRQHandler(void)
{
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;

	if (USART_GetITStatus(UART5, USART_IT_RXNE) == SET)
	{
		uint8_t RxData = (uint8_t)USART_ReceiveData(UART5);
		Serial_RxPacketHandler(RxData, 2, U5_Serial_RxPacket, &U5_Serial_RxFlag, &RxState, &pRxPacket);
		USART_ClearITPendingBit(UART5, USART_IT_RXNE);
	}
}
