#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Key.h"
#include "Serial.h"
#include "LED.h"
#include "Servo.h"
#include "Motor.h"
#include "jy61p.h"
#include "Timer.h"
#include "PID.h"

typedef struct {
    int16_t moveA;
    int16_t moveB;
    uint16_t speed;
    uint8_t arc;
} MotorCommand;

typedef struct {
	int16_t xDeg10;
	int16_t yDeg10;
	uint16_t speed;
	uint8_t arc;
	uint16_t delayMs;
} EcgMoveCommand;

#define YAW_DISPLAY_PERIOD_MS       (100U)
#define MAIN_LOOP_PERIOD_MS         (5U)
#define YAW_SPEED_ACC               (0)
#define YAW_HOLD_SAFE_MAX_SPEED     (20)
#define YAW_TRACK_SAFE_MAX_SPEED    (50)
#define YAW_HARD_LIMIT_DEG10        (6000L)

#define VISION_X_DEADBAND_PX        (5)
#define VISION_YAW_UPDATE_PERIOD_MS (10U)
#define VISION_YAW_KP_NUM           (5L)
#define VISION_YAW_KP_DEN           (15L)
#define VISION_YAW_MAX_STEP_DEG10   (30L)
#define VISION_X_LIMIT_DEG10        (6400L)
#define VISION_TIMEOUT_MS           (200U)
#define VISION_X_TARGET_PX          (-9L)
#define VISION_X_SIGN               (-1)
#define VISION_X_FF_DEADBAND_PX     (5)
#define VISION_X_FF_KP_NUM          (1L)
#define VISION_X_FF_KP_DEN          (13L)
#define VISION_X_FF_MAX_SPEED       (10)
#define VISION_X_BOOST_ENABLED      (0)
#define VISION_X_BOOST_START_MS     (80U)
#define VISION_X_BOOST_STEP_MS      (40U)
#define VISION_X_BOOST_MAX_SPEED    (15)
#define VISION_X_BOOST_TICK_MS      (10U)
#define VISION_X_BOOST_ENABLE_PX    (12)

#define VISION_Y_POS_SPEED          (1U)
#define VISION_Y_POS_ACC            (1U)
#define VISION_Y_POS_STEP_PULSE     (1L)
#define VISION_Y_POS_MIN_STEP_PULSE (1L)
#define VISION_Y_PIXEL_PER_STEP     (1L)
#define VISION_Y_DEADBAND_PX        (3)
#define VISION_Y_UPDATE_PERIOD_MS   (50U)
#define VISION_Y_LIMIT_PULSE        (300L)
#define VISION_Y_TARGET_PX          (-70L)

#define ECG_X_MOTOR                 MotorA
#define ECG_Y_MOTOR                 MotorB
#define TASK1_ECG_PULSE_PER_REV     (3200L)
#define TASK1_ECG_SPEED             (80U)
#define TASK1_ECG_ARC               (80U)
#define TASK1_ECG_SEGMENT_DELAY_MS  (300U)
#define TASK1_ECG_X_HALF_DEG10      (50)
#define TASK1_ECG_SMALL_WAVE_DEG10  (10)
#define TASK1_ECG_BIG_WAVE_DEG10    (50)
#define TASK1_ECG_MID_WAVE_DEG10    (20)
#define TASK1_ECG_REPEAT_COUNT      (3U)
#define TASK1_ECG_Y_SIGN            (-1L)
#define TASK1_ECG_DEG10_TO_PULSE(x) ((int32_t)((int32_t)(x) * TASK1_ECG_PULSE_PER_REV / 3600L))

void Motor_Move(int MoveA, int MoveB, int Speed, int Arc);
void Motor_MoveRelative(int32_t MoveX, int32_t MoveY, uint16_t Speed, uint8_t Arc);
void Motor_MoveAbsolute(int32_t PosX, int32_t PosY, uint16_t Speed, uint8_t Arc);
void Motor_Speed(int SpeedA, int SpeedB, int Arc);
void MotorControl(uint8_t flag_index);

static void Yaw_SpeedControl(int16_t speed);
static int16_t Yaw_LimitSpeed(int16_t speed, int16_t maxSpeed);
static uint8_t Yaw_IsOutsideLimit(int32_t yawAngle10, int32_t yawCenterDeg10);
static void Task1_DrawEcg(void);
static void Task1_MoveAbsDeg10(int16_t xDeg10, int16_t yDeg10, uint16_t speed, uint8_t arc);
static void Vision_AimControl(int16_t x, int16_t y, uint8_t updated,
                              int32_t *yawTargetDeg10, int32_t yawCenterDeg10,
                              int32_t *yTargetPulse, uint16_t *yawUpdateMs, uint16_t *yUpdateMs);
static int16_t Vision_XFeedforwardSpeed(int16_t x);
static int16_t Vision_XPersistentBoostSpeed(int16_t x);
static void Vision_XPersistentBoostReset(void);
static uint8_t Vision_YawTargetStep(int16_t x, int32_t *yawTargetDeg10, int32_t yawCenterDeg10);
static int32_t Vision_LimitYawTargetDeg10(int32_t targetDeg10, int32_t yawCenterDeg10);
static uint8_t Vision_YAbsoluteTargetStep(int16_t y, int32_t *targetPulse);
static void Vision_YPositionGoto(int32_t targetPulse);
static void OLED_ShowDebugStatus(uint8_t runMode, uint8_t cameraUpdated, int16_t cameraX, int16_t cameraY,
                                 int16_t visionSpeedX, uint16_t cameraRxBytes,
                                 int32_t yawTargetDeg10, int32_t currentYawAngle10);

volatile uint8_t Control_Flag = 0;
int flag;
int Key;
volatile float Roll,Pitch,Yaw;
volatile float last_Yaw;
#if (VISION_X_BOOST_ENABLED != 0)
static uint16_t visionXBoostMs = 0;
static int8_t visionXBoostSign = 0;
#endif

int main(void)
{
	uint16_t displayMs = YAW_DISPLAY_PERIOD_MS;
	uint16_t visionYUpdateMs = VISION_Y_UPDATE_PERIOD_MS;
	uint16_t visionYawUpdateMs = VISION_YAW_UPDATE_PERIOD_MS;
	uint16_t visionNoFrameMs = VISION_TIMEOUT_MS;
	int16_t yawSpeed = 0;
	int32_t currentYawAngle10 = 0;
	int32_t yawTargetDeg10 = 0;
	int32_t yawCenterDeg10 = 0;
	int16_t cameraX = 0;
	int16_t cameraY = 0;
	uint8_t cameraUpdated = 0;
	uint16_t cameraRxBytes = 0;
	int16_t visionSpeedX = 0;
	int32_t visionYTargetPulse = 0;
	uint8_t visionAimMode = 0;
	uint8_t runMode = 0;
	uint8_t task1Mode = 0;
	uint8_t yawControlEnabled = 0;

	U1_Serial_Init();
	U2_Serial_Init();
	U4_Serial_Init();
	Timer4_Init();
	DIR_Init();
	OLED_Init();
	Key_Init();
	pid_init();
	Yaw_PID_Init();
	
	Delay_ms(1000);
	
	flag = 1;
	Serial_JY61P_Zero_Yaw();
	yawTargetDeg10 = Yaw_DegToAngle10(Yaw);
	yawCenterDeg10 = yawTargetDeg10;

	while(1)
	{
		Key = Key_GetNum();
		if(Key == 1)
		{
			Control_Flag = 0;
			yawSpeed = 0;
			Yaw_SpeedControl(0);
			Vision_XPersistentBoostReset();
			visionAimMode = 0;
			yawControlEnabled = 0;
			runMode = 1;
			task1Mode = 1;
			Task1_DrawEcg();
			continue;
		}
		else if(Key == 2)
		{
			visionAimMode = 0;
			task1Mode = 0;
			runMode = 2;
			Yaw_PID_Init();
			yawTargetDeg10 = Yaw_DegToAngle10(Yaw);
			yawCenterDeg10 = yawTargetDeg10;
			yawControlEnabled = 1;
			visionSpeedX = 0;
			Vision_XPersistentBoostReset();
		}
		else if(Key == 4)
		{
			task1Mode = 0;
			runMode = 4;
			visionAimMode = 1;
			visionNoFrameMs = VISION_TIMEOUT_MS;
			visionSpeedX = 0;
			visionYTargetPulse = 0;
			visionYUpdateMs = VISION_Y_UPDATE_PERIOD_MS;
			visionYawUpdateMs = VISION_YAW_UPDATE_PERIOD_MS;
			Yaw_PID_Init();
			yawTargetDeg10 = Yaw_DegToAngle10(Yaw);
			yawCenterDeg10 = yawTargetDeg10;
			yawControlEnabled = 1;
			Yaw_SpeedControl(0);
			Vision_XPersistentBoostReset();
			Emm_V5_Reset_CurPos_To_Zero(ECG_Y_MOTOR);
			Delay_ms(20);
		}

		if((visionAimMode == 0) || (yawControlEnabled == 0))
		{
			Vision_XPersistentBoostReset();
		}

		if(Serial_Camera_GetData(&cameraX, &cameraY, &cameraUpdated))
		{
			visionNoFrameMs = 0;
			if(visionAimMode != 0)
			{
				Vision_AimControl(cameraX, cameraY, cameraUpdated, &yawTargetDeg10, yawCenterDeg10,
				                  &visionYTargetPulse, &visionYawUpdateMs, &visionYUpdateMs);
			}
		}
		else if(visionAimMode != 0)
		{
			if(visionNoFrameMs < VISION_TIMEOUT_MS)
			{
				visionNoFrameMs += MAIN_LOOP_PERIOD_MS;
				if(visionNoFrameMs >= VISION_TIMEOUT_MS)
				{
					visionNoFrameMs = VISION_TIMEOUT_MS;
					Vision_XPersistentBoostReset();
				}
			}
			else
			{
				Vision_XPersistentBoostReset();
			}
		}

		if(Control_Flag)
		{
			Control_Flag = 0;
			if((yawControlEnabled != 0) && (task1Mode == 0))
			{
				currentYawAngle10 = Yaw_DegToAngle10(Yaw);
				if(Yaw_IsOutsideLimit(currentYawAngle10, yawCenterDeg10) != 0)
				{
					yawControlEnabled = 0;
					visionAimMode = 0;
					yawSpeed = 0;
					Yaw_SpeedControl(0);
					Vision_XPersistentBoostReset();
				}
				else
				{
					if(visionAimMode != 0)
					{
						yawSpeed = Yaw_TrackSpeedPID(yawTargetDeg10, Yaw);
						if((cameraUpdated != 0) && (visionNoFrameMs < VISION_TIMEOUT_MS))
						{
							yawSpeed += Vision_XFeedforwardSpeed(cameraX);
							yawSpeed += Vision_XPersistentBoostSpeed(cameraX);
						}
						yawSpeed = Yaw_LimitSpeed(yawSpeed, YAW_TRACK_SAFE_MAX_SPEED);
					}
					else
					{
						yawSpeed = Yaw_HoldSpeedPID(yawTargetDeg10, Yaw);
						yawSpeed = Yaw_LimitSpeed(yawSpeed, YAW_HOLD_SAFE_MAX_SPEED);
					}
					Yaw_SpeedControl(yawSpeed);
				}
				visionSpeedX = yawSpeed;
			}
		}

		if(displayMs >= YAW_DISPLAY_PERIOD_MS)
		{
			displayMs = 0;
			currentYawAngle10 = Yaw_DegToAngle10(Yaw);
			cameraRxBytes = Serial_Camera_GetRxByteCount();
			OLED_ShowDebugStatus(runMode, cameraUpdated, cameraX, cameraY,
			                     visionSpeedX, cameraRxBytes,
			                     yawTargetDeg10, currentYawAngle10);
		}

		Delay_ms(MAIN_LOOP_PERIOD_MS);
		displayMs += MAIN_LOOP_PERIOD_MS;
		if(visionYawUpdateMs < VISION_YAW_UPDATE_PERIOD_MS)
		{
			visionYawUpdateMs += MAIN_LOOP_PERIOD_MS;
			if(visionYawUpdateMs > VISION_YAW_UPDATE_PERIOD_MS)
			{
				visionYawUpdateMs = VISION_YAW_UPDATE_PERIOD_MS;
			}
		}
		if(visionYUpdateMs < VISION_Y_UPDATE_PERIOD_MS)
		{
			visionYUpdateMs += MAIN_LOOP_PERIOD_MS;
			if(visionYUpdateMs > VISION_Y_UPDATE_PERIOD_MS)
			{
				visionYUpdateMs = VISION_Y_UPDATE_PERIOD_MS;
			}
		}
	}
}

void TIM4_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM4,TIM_IT_Update)==SET)
	{
		Control_Flag = 1;
		TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
	}
}

static void Yaw_SpeedControl(int16_t speed)
{
	uint16_t vel;
	uint8_t dir;

	if(speed >= 0)
	{
		dir = 0;
		vel = (uint16_t)speed;
	}
	else
	{
		dir = 1;
		vel = (uint16_t)(-speed);
	}

	Emm_V5_Vel_Control(MotorA, dir, vel, YAW_SPEED_ACC, 0);
}

static int16_t Yaw_LimitSpeed(int16_t speed, int16_t maxSpeed)
{
	if(speed > maxSpeed)
	{
		return maxSpeed;
	}
	if(speed < (0 - maxSpeed))
	{
		return 0 - maxSpeed;
	}
	return speed;
}

static uint8_t Yaw_IsOutsideLimit(int32_t yawAngle10, int32_t yawCenterDeg10)
{
	int32_t offset = yawAngle10 - yawCenterDeg10;

	if(offset >= YAW_HARD_LIMIT_DEG10)
	{
		return 1;
	}
	if(offset <= (0 - YAW_HARD_LIMIT_DEG10))
	{
		return 1;
	}
	return 0;
}

static void Task1_DrawEcg(void)
{
	uint8_t repeat;
	uint8_t i;
	static const EcgMoveCommand waveGroup[] = {
		{  47, TASK1_ECG_SMALL_WAVE_DEG10, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
		{  44, 0, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
		{  39, TASK1_ECG_BIG_WAVE_DEG10, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
		{  34, 0, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
		{  31, TASK1_ECG_MID_WAVE_DEG10, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
		{  28, 0, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
		{  17, 0, TASK1_ECG_SPEED, TASK1_ECG_ARC, TASK1_ECG_SEGMENT_DELAY_MS },
	};

	Emm_V5_Stop_Now(ALL, 0);
	Delay_ms(100);
	Emm_V5_Reset_CurPos_To_Zero(ECG_X_MOTOR);
	Delay_ms(20);
	Emm_V5_Reset_CurPos_To_Zero(ECG_Y_MOTOR);
	Delay_ms(100);

	Task1_MoveAbsDeg10(TASK1_ECG_X_HALF_DEG10, 0, TASK1_ECG_SPEED, TASK1_ECG_ARC);
	Delay_ms(500);

	for(repeat = 0; repeat < TASK1_ECG_REPEAT_COUNT; repeat++)
	{
		for(i = 0; i < (sizeof(waveGroup) / sizeof(waveGroup[0])); i++)
		{
			int16_t xOffsetDeg10 = (int16_t)(repeat * -33);
			Task1_MoveAbsDeg10((int16_t)(waveGroup[i].xDeg10 + xOffsetDeg10),
			                  waveGroup[i].yDeg10,
			                  waveGroup[i].speed, waveGroup[i].arc);
			Delay_ms(waveGroup[i].delayMs);
		}
	}

	Task1_MoveAbsDeg10(-TASK1_ECG_X_HALF_DEG10, 0, TASK1_ECG_SPEED, TASK1_ECG_ARC);
	Emm_V5_Stop_Now(ALL, 0);
}

static void Task1_MoveAbsDeg10(int16_t xDeg10, int16_t yDeg10, uint16_t speed, uint8_t arc)
{
	Motor_MoveAbsolute(TASK1_ECG_DEG10_TO_PULSE(xDeg10),
	                   TASK1_ECG_DEG10_TO_PULSE(TASK1_ECG_Y_SIGN * yDeg10),
	                   speed, arc);
}

static void Vision_AimControl(int16_t x, int16_t y, uint8_t updated,
                              int32_t *yawTargetDeg10, int32_t yawCenterDeg10,
                              int32_t *yTargetPulse, uint16_t *yawUpdateMs, uint16_t *yUpdateMs)
{
	if(updated == 0)
	{
		Vision_XPersistentBoostReset();
		return;
	}

	if((yawUpdateMs != 0) && (*yawUpdateMs >= VISION_YAW_UPDATE_PERIOD_MS))
	{
		if(Vision_YawTargetStep(x, yawTargetDeg10, yawCenterDeg10) != 0)
		{
			*yawUpdateMs = 0;
		}
	}

	if((yUpdateMs != 0) && (*yUpdateMs >= VISION_Y_UPDATE_PERIOD_MS))
	{
		if(Vision_YAbsoluteTargetStep(y, yTargetPulse) != 0)
		{
			*yUpdateMs = 0;
		}
	}
}

static uint8_t Vision_YawTargetStep(int16_t x, int32_t *yawTargetDeg10, int32_t yawCenterDeg10)
{
	int32_t xError;
	int32_t signedPixel;
	int32_t pixelAbs;
	int32_t stepDeg10;
	int32_t targetDeg10;

	if(yawTargetDeg10 == 0)
	{
		return 0;
	}

	xError = (int32_t)x - VISION_X_TARGET_PX;
	signedPixel = xError * VISION_X_SIGN;
	pixelAbs = (signedPixel >= 0) ? signedPixel : (0 - signedPixel);
	if(pixelAbs <= VISION_X_DEADBAND_PX)
	{
		Vision_XPersistentBoostReset();
		return 0;
	}

	stepDeg10 = signedPixel * VISION_YAW_KP_NUM / VISION_YAW_KP_DEN;
	if(stepDeg10 == 0)
	{
		stepDeg10 = (signedPixel > 0) ? 1 : -1;
	}
	if(stepDeg10 > VISION_YAW_MAX_STEP_DEG10)
	{
		stepDeg10 = VISION_YAW_MAX_STEP_DEG10;
	}
	else if(stepDeg10 < (0 - VISION_YAW_MAX_STEP_DEG10))
	{
		stepDeg10 = 0 - VISION_YAW_MAX_STEP_DEG10;
	}

	targetDeg10 = Vision_LimitYawTargetDeg10((*yawTargetDeg10 + stepDeg10), yawCenterDeg10);
	if(targetDeg10 == *yawTargetDeg10)
	{
		return 0;
	}

	*yawTargetDeg10 = targetDeg10;
	return 1;
}

static int16_t Vision_XFeedforwardSpeed(int16_t x)
{
	int32_t xError;
	int32_t signedPixel;
	int32_t pixelAbs;
	int32_t speed;

	xError = (int32_t)x - VISION_X_TARGET_PX;
	signedPixel = xError * VISION_X_SIGN;
	pixelAbs = (signedPixel >= 0) ? signedPixel : (0 - signedPixel);
	if(pixelAbs <= VISION_X_FF_DEADBAND_PX)
	{
		return 0;
	}

	speed = signedPixel * VISION_X_FF_KP_NUM / VISION_X_FF_KP_DEN;
	if(speed == 0)
	{
		speed = (signedPixel > 0) ? 1 : -1;
	}
	if(speed > VISION_X_FF_MAX_SPEED)
	{
		speed = VISION_X_FF_MAX_SPEED;
	}
	else if(speed < (0 - VISION_X_FF_MAX_SPEED))
	{
		speed = 0 - VISION_X_FF_MAX_SPEED;
	}

	return (int16_t)speed;
}

static int16_t Vision_XPersistentBoostSpeed(int16_t x)
{
#if (VISION_X_BOOST_ENABLED == 0)
	(void)x;
	Vision_XPersistentBoostReset();
	return 0;
#else
	int32_t xError;
	int32_t signedPixel;
	int32_t pixelAbs;
	int8_t sign;
	int32_t speed;

	xError = (int32_t)x - VISION_X_TARGET_PX;
	signedPixel = xError * VISION_X_SIGN;
	pixelAbs = (signedPixel >= 0) ? signedPixel : (0 - signedPixel);
	if(pixelAbs <= VISION_X_BOOST_ENABLE_PX)
	{
		Vision_XPersistentBoostReset();
		return 0;
	}

	sign = (signedPixel > 0) ? 1 : -1;
	if(sign != visionXBoostSign)
	{
		visionXBoostSign = sign;
		visionXBoostMs = 0;
	}

	if(visionXBoostMs <= (uint16_t)(0xFFFFU - VISION_X_BOOST_TICK_MS))
	{
		visionXBoostMs += VISION_X_BOOST_TICK_MS;
	}
	else
	{
		visionXBoostMs = 0xFFFFU;
	}

	if(visionXBoostMs < VISION_X_BOOST_START_MS)
	{
		return 0;
	}

	speed = 1 + ((visionXBoostMs - VISION_X_BOOST_START_MS) / VISION_X_BOOST_STEP_MS);
	if(speed > VISION_X_BOOST_MAX_SPEED)
	{
		speed = VISION_X_BOOST_MAX_SPEED;
	}

	return (int16_t)(sign * speed);
#endif
}

static void Vision_XPersistentBoostReset(void)
{
#if (VISION_X_BOOST_ENABLED != 0)
	visionXBoostMs = 0;
	visionXBoostSign = 0;
#endif
}

static int32_t Vision_LimitYawTargetDeg10(int32_t targetDeg10, int32_t yawCenterDeg10)
{
	int32_t minDeg10 = yawCenterDeg10 - VISION_X_LIMIT_DEG10;
	int32_t maxDeg10 = yawCenterDeg10 + VISION_X_LIMIT_DEG10;

	if(targetDeg10 > maxDeg10)
	{
		return maxDeg10;
	}
	if(targetDeg10 < minDeg10)
	{
		return minDeg10;
	}
	return targetDeg10;
}

static uint8_t Vision_YAbsoluteTargetStep(int16_t y, int32_t *targetPulse)
{
	int32_t target;
	int32_t yError;
	int32_t pixelAbs;
	int32_t stepPulse;

	if(targetPulse == 0)
	{
		return 0;
	}

	yError = (int32_t)y - VISION_Y_TARGET_PX;
	if((yError >= -VISION_Y_DEADBAND_PX) && (yError <= VISION_Y_DEADBAND_PX))
	{
		return 0;
	}

	pixelAbs = (yError >= 0) ? yError : (0 - yError);
	stepPulse = pixelAbs / VISION_Y_PIXEL_PER_STEP;
	if(stepPulse < VISION_Y_POS_MIN_STEP_PULSE)
	{
		stepPulse = VISION_Y_POS_MIN_STEP_PULSE;
	}
	else if(stepPulse > VISION_Y_POS_STEP_PULSE)
	{
		stepPulse = VISION_Y_POS_STEP_PULSE;
	}

	target = *targetPulse;
	if(yError < 0)
	{
		target -= stepPulse;
	}
	else
	{
		target += stepPulse;
	}

	if(target > VISION_Y_LIMIT_PULSE)
	{
		target = VISION_Y_LIMIT_PULSE;
	}
	else if(target < (0 - VISION_Y_LIMIT_PULSE))
	{
		target = 0 - VISION_Y_LIMIT_PULSE;
	}

	if(target == *targetPulse)
	{
		return 0;
	}

	*targetPulse = target;
	Vision_YPositionGoto(target);
	return 1;
}

static void Vision_YPositionGoto(int32_t targetPulse)
{
	uint32_t pulse;
	uint8_t direction;

	if(targetPulse >= 0)
	{
		direction = 0;
		pulse = (uint32_t)targetPulse;
	}
	else
	{
		direction = 1;
		pulse = (uint32_t)(-targetPulse);
	}

	Emm_V5_Pos_Control(ECG_Y_MOTOR, direction, VISION_Y_POS_SPEED,
	                   VISION_Y_POS_ACC, pulse, 1, 0);
}

static void OLED_ShowDebugStatus(uint8_t runMode, uint8_t cameraUpdated, int16_t cameraX, int16_t cameraY,
                                 int16_t visionSpeedX, uint16_t cameraRxBytes,
                                 int32_t yawTargetDeg10, int32_t currentYawAngle10)
{
	static uint8_t layoutReady = 0;
	uint16_t rxBytes;
	int32_t yawErrorDeg10;

	rxBytes = cameraRxBytes % 1000U;

	yawErrorDeg10 = yawTargetDeg10 - currentYawAngle10;
	if(yawErrorDeg10 > 999)
	{
		yawErrorDeg10 = 999;
	}
	else if(yawErrorDeg10 < -999)
	{
		yawErrorDeg10 = -999;
	}

	if(layoutReady == 0)
	{
		OLED_ShowString(1, 1, "M:  U:  B:   ");
		OLED_ShowString(2, 1, "X:      Y:     ");
		OLED_ShowString(3, 1, "G:       E:    ");
		OLED_ShowString(4, 1, "T:       V:    ");
		layoutReady = 1;
	}

	OLED_ShowNum(1, 3, runMode, 1);
	OLED_ShowNum(1, 7, cameraUpdated, 1);
	OLED_ShowNum(1, 11, rxBytes, 3);

	OLED_ShowSignedNum(2, 3, cameraX, 4);
	OLED_ShowSignedNum(2, 11, cameraY, 4);

	OLED_ShowAngle10(3, 3, currentYawAngle10);
	OLED_ShowSignedNum(3, 13, yawErrorDeg10, 3);

	OLED_ShowAngle10(4, 3, yawTargetDeg10);
	OLED_ShowSignedNum(4, 13, visionSpeedX, 3);
}

void Motor_Move(int MoveA, int MoveB, int Speed, int Arc)
{
    int moves[] = {MoveA, MoveB};
    int motorIds[] = {MotorA, MotorB};
    int numMotors = sizeof(motorIds) / sizeof(motorIds[0]);

    int i;

    for (i = 0; i < numMotors; i++)
    {
        int moveVal = moves[i];
        int direction = (moveVal >= 0) ? 0 : 1;
        if (moveVal < 0) {
            moveVal = -moveVal;
        }
        Emm_V5_Pos_Control(motorIds[i], direction, Speed, Arc, moveVal, 1, 1);
        Delay_ms(10);
    }

    Emm_V5_Synchronous_motion(ALL);
    Delay_ms(10);
}
 
void Motor_MoveAbsolute(int32_t PosX, int32_t PosY, uint16_t Speed, uint8_t Arc)
{
	int32_t positions[] = {PosX, PosY};
	uint8_t motorIds[] = {ECG_X_MOTOR, ECG_Y_MOTOR};
	uint8_t i;

	for(i = 0; i < (sizeof(motorIds) / sizeof(motorIds[0])); i++)
	{
		uint32_t moveVal;
		uint8_t direction;

		if(positions[i] >= 0)
		{
			direction = 0;
			moveVal = (uint32_t)positions[i];
		}
		else
		{
			direction = 1;
			moveVal = (uint32_t)(-positions[i]);
		}

		Emm_V5_Pos_Control(motorIds[i], direction, Speed, Arc, moveVal, 1, 1);
		Delay_ms(10);
	}

	Emm_V5_Synchronous_motion(ALL);
	Delay_ms(10);
}

void Motor_MoveRelative(int32_t MoveX, int32_t MoveY, uint16_t Speed, uint8_t Arc)
{
	int32_t moves[] = {MoveX, MoveY};
	uint8_t motorIds[] = {ECG_X_MOTOR, ECG_Y_MOTOR};
	uint8_t i;

	for(i = 0; i < (sizeof(motorIds) / sizeof(motorIds[0])); i++)
	{
		uint32_t moveVal;
		uint8_t direction;

		if(moves[i] >= 0)
		{
			direction = 0;
			moveVal = (uint32_t)moves[i];
		}
		else
		{
			direction = 1;
			moveVal = (uint32_t)(-moves[i]);
		}

		Emm_V5_Pos_Control(motorIds[i], direction, Speed, Arc, moveVal, 0, 1);
		Delay_ms(10);
	}

	Emm_V5_Synchronous_motion(ALL);
	Delay_ms(10);
}

void Motor_Speed(int SpeedA, int SpeedB, int Arc)
{
    int speeds[] = {SpeedA, SpeedB};
    int motorIds[] = {MotorA, MotorB};
    int numMotors = sizeof(motorIds) / sizeof(motorIds[0]);

    int i;

    for (i = 0; i < numMotors; i++)
    {
        int moveVal = speeds[i];
        int direction = (moveVal >= 0) ? 0 : 1;
        if (moveVal < 0) {
            moveVal = -moveVal;
        }
        Emm_V5_Vel_Control(motorIds[i], direction, moveVal, Arc, 1);
        Delay_ms(10);
    }

    Emm_V5_Synchronous_motion(ALL);
    Delay_ms(10);
}
