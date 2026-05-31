#include "jy61p.h"

static uint8_t RxBuffer[11];
static volatile uint8_t RxState = 0;
static uint8_t RxIndex = 0;
static float s_yaw_raw_last = 0.0f;
static uint8_t s_yaw_inited = 0;
static float s_yaw_continuous = 0.0f;
extern volatile float Roll,Pitch,Yaw;
extern volatile float last_Yaw;

static float JY61P_AngleDiff(float now, float ref)
{
	float diff = now - ref;

	while(diff > 180.0f)
	{
		diff -= 360.0f;
	}
	while(diff < -180.0f)
	{
		diff += 360.0f;
	}

	return diff;
}

void JY61P_ResetYawContinuous(void)
{
	s_yaw_raw_last = 0.0f;
	s_yaw_inited = 0;
	s_yaw_continuous = 0.0f;
	Yaw = 0.0f;
	last_Yaw = 0.0f;
}

void jy61p_ReceiveData(uint8_t RxData)
{
	uint8_t i;
	uint8_t sum = 0;

	if(RxState == 0)
	{
		if(RxData == 0x55)
		{
			RxBuffer[RxIndex] = RxData;
			RxState = 1;
			RxIndex = 1;
		}
	}
	else if(RxState == 1)
	{
		if(RxData == 0x53)
		{
			RxBuffer[RxIndex] = RxData;
			RxState = 2;
			RxIndex = 2;
		}
		else
		{
			RxState = 0;
			RxIndex = 0;
		}
	}
	else if(RxState == 2)
	{
		RxBuffer[RxIndex++] = RxData;
		if(RxIndex == 11)
		{
			for(i = 0; i < 10; i++)
			{
				sum = (uint8_t)(sum + RxBuffer[i]);
			}
			if(sum == RxBuffer[10])
			{
				float yawRaw;

				Roll = ((int16_t)((int16_t)RxBuffer[3] << 8 | (int16_t)RxBuffer[2])) / 32768.0f * 180.0f;
				Pitch = ((int16_t)((int16_t)RxBuffer[5] << 8 | (int16_t)RxBuffer[4])) / 32768.0f * 180.0f;
				yawRaw = ((int16_t)((int16_t)RxBuffer[7] << 8 | (int16_t)RxBuffer[6])) / 32768.0f * 180.0f;

				if(s_yaw_inited == 0)
				{
					s_yaw_raw_last = yawRaw;
					s_yaw_inited = 1;
				}
				else
				{
					s_yaw_continuous += JY61P_AngleDiff(yawRaw, s_yaw_raw_last);
					s_yaw_raw_last = yawRaw;
				}
				Yaw = s_yaw_continuous;
				last_Yaw = yawRaw;
			}
			RxState = 0;
			RxIndex = 0;
		}
	}
	else
	{
		RxState = 0;
		RxIndex = 0;
	}
}
