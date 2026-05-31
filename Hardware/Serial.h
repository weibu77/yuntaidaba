#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>

extern int8_t U1_Serial_TxPacket[];
extern int8_t U1_Serial_RxPacket[];
extern int8_t U2_Serial_TxPacket[];
extern int8_t U2_Serial_RxPacket[];
extern int8_t U3_Serial_TxPacket[];
extern int8_t U3_Serial_RxPacket[];
extern int8_t U4_Serial_TxPacket[];
extern int8_t U4_Serial_RxPacket[];
extern int8_t U5_Serial_TxPacket[];
extern int8_t U5_Serial_RxPacket[];

void U1_Serial_Init(void);
void U2_Serial_Init(void);
void U3_Serial_Init(void);
void U4_Serial_Init(void);
void U5_Serial_Init(void);
void Serial_JY61P_Zero_Yaw(void);

void U1_Serial_SendByte(uint8_t Byte);
void U1_Serial_SendArray(uint8_t *Array, uint16_t Length);
void U1_Serial_SendString(char *String);
void U1_Serial_SendNumber(uint32_t Number, uint8_t Length);
void U1_Serial_Printf(char *format, ...);
void U1_Serial_SendPacket(void);
uint8_t U1_Serial_GetRxFlag(void);

void U2_Serial_SendByte(uint8_t Byte);
void U2_Serial_SendArray(int8_t *Array, uint16_t Length);
void U2_Serial_SendString(char *String);
void U2_Serial_SendNumber(uint32_t Number, uint8_t Length);
void U2_Serial_Printf(char *format, ...);
void U2_Serial_SendPacket(void);
uint8_t U2_Serial_GetRxFlag(void);

void U3_Serial_SendByte(uint8_t Byte);
void U3_Serial_SendArray(int8_t *Array, uint16_t Length);
void U3_Serial_SendString(char *String);
void U3_Serial_SendNumber(uint32_t Number, uint8_t Length);
void U3_Serial_Printf(char *format, ...);
void U3_Serial_SendPacket(void);
uint8_t U3_Serial_GetRxFlag(void);
uint8_t Serial_Camera_GetData(int16_t *x, int16_t *y, uint8_t *updated);
uint16_t Serial_Camera_GetRxByteCount(void);

void U4_Serial_SendByte(uint8_t Byte);
void U4_Serial_SendArray(int8_t *Array, uint16_t Length);
void U4_Serial_SendString(char *String);
void U4_Serial_SendNumber(uint32_t Number, uint8_t Length);
void U4_Serial_Printf(char *format, ...);
void U4_Serial_SendPacket(void);
uint8_t U4_Serial_GetRxFlag(void);

void U5_Serial_SendByte(uint8_t Byte);
void U5_Serial_SendArray(int8_t *Array, uint16_t Length);
void U5_Serial_SendString(char *String);
void U5_Serial_SendNumber(uint32_t Number, uint8_t Length);
void U5_Serial_Printf(char *format, ...);
void U5_Serial_SendPacket(void);
uint8_t U5_Serial_GetRxFlag(void);


#endif
