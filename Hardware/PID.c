#include "stm32f10x.h"                  // Device header
#include "PID.h"
#include "Encoder.h"
#include "Timer.h"

PID_TypeDef motorA;
PID_TypeDef motorB;
PID_TypeDef angle;
PID_TypeDef jy61p;

float last_ref = 0;

#define YAW_TARGET_SIGN            (1.0f)
#define YAW_PID_STOP_DEADBAND_DEG  (0.8f)
#define YAW_PID_START_DEADBAND_DEG (1.5f)
#define YAW_TRACK_DEADBAND_DEG     (0.3f)
#define YAW_SPEED_MIN_RPM          (0)
#define YAW_SPEED_MAX_RPM          (10)
#define YAW_TRACK_SPEED_MIN_RPM    (0)
#define YAW_TRACK_SPEED_MAX_RPM    (50)
static uint8_t s_yaw_pid_active = 0;

static int32_t Yaw_FloatToAngle10(float angle)
{
	if(angle >= 0.0f)
	{
		return (int32_t)(angle * 10.0f + 0.5f);
	}
	return (int32_t)(angle * 10.0f - 0.5f);
}

static int16_t Yaw_FloatToSpeed(float pidOut, int16_t maxSpeed, int16_t minSpeed)
{
	int16_t speed;

	if(pidOut > maxSpeed)
	{
		pidOut = maxSpeed;
	}
	else if(pidOut < (0 - maxSpeed))
	{
		pidOut = 0 - maxSpeed;
	}

	if((pidOut > 0.0f) && (pidOut < minSpeed))
	{
		speed = minSpeed;
	}
	else if((pidOut < 0.0f) && (pidOut > (0 - minSpeed)))
	{
		speed = 0 - minSpeed;
	}
	else if(pidOut >= 0.0f)
	{
		speed = (int16_t)(pidOut + 0.5f);
	}
	else
	{
		speed = (int16_t)(pidOut - 0.5f);
	}

	return speed;
}

void pid_init(void)
{
	motorA.ref = 50;				motorB.ref = 50;				angle.ref = 0;			jy61p.ref = 90;				
	motorA.p = 8;						motorB.p = 8.5;					angle.p = 8.8;      jy61p.p = 0.32;					
	motorA.i = 1;						motorB.i = 1.2;					angle.i = 0;        jy61p.i = 0.0001;				
	motorA.d = 0;						motorB.d = 0;						angle.d = 1;        jy61p.d = 0.01;				
	motorA.max_out = 1000;	motorB.max_out = 1000;	angle.max_out = 32; jy61p.max_out = 60;	
	motorA.max_iout = 200;	motorB.max_iout = 200;	angle.max_iout = 0; jy61p.max_iout = 60;
}

void Yaw_PID_Init(void)
{
	jy61p.p = 3.00f;
	jy61p.i = 0.0f;
	jy61p.d = 0.4f;
	jy61p.max_out = YAW_TRACK_SPEED_MAX_RPM;
	jy61p.max_iout = 1;
	jy61p.iout = 0;
	jy61p.lasterror = 0;
	s_yaw_pid_active = 0;
}

int32_t Yaw_DegToAngle10(float angle)
{
	return Yaw_FloatToAngle10(angle);
}

int32_t Yaw_PID_GetTargetAngle10(float yawDeg)
{
	return Yaw_FloatToAngle10(YAW_TARGET_SIGN * yawDeg);
}

static int16_t Yaw_CalcHoldSpeed(float currentAngle, float targetAngle)
{
	float error = targetAngle - currentAngle;
	float pidOut;

	if((error > -YAW_PID_STOP_DEADBAND_DEG) && (error < YAW_PID_STOP_DEADBAND_DEG))
	{
		jy61p.iout = 0;
		jy61p.lasterror = 0;
		s_yaw_pid_active = 0;
		return 0;
	}
	if((s_yaw_pid_active == 0) && (error > -YAW_PID_START_DEADBAND_DEG) && (error < YAW_PID_START_DEADBAND_DEG))
	{
		jy61p.iout = 0;
		jy61p.lasterror = 0;
		return 0;
	}
	s_yaw_pid_active = 1;

	pidOut = PID_ctrl(&jy61p, currentAngle, targetAngle);
	return Yaw_FloatToSpeed(pidOut, YAW_SPEED_MAX_RPM, YAW_SPEED_MIN_RPM);
}

static int16_t Yaw_CalcTrackSpeed(float currentAngle, float targetAngle)
{
	float error = targetAngle - currentAngle;
	float pidOut;

	if((error > -YAW_TRACK_DEADBAND_DEG) && (error < YAW_TRACK_DEADBAND_DEG))
	{
		jy61p.iout = 0;
		jy61p.lasterror = 0;
		return 0;
	}

	pidOut = PID_ctrl(&jy61p, currentAngle, targetAngle);
	return Yaw_FloatToSpeed(pidOut, YAW_TRACK_SPEED_MAX_RPM, YAW_TRACK_SPEED_MIN_RPM);
}

int16_t Yaw_SpeedPID(float yawDeg, int32_t motorAngle10)
{
	float targetAngle = YAW_TARGET_SIGN * yawDeg;
	float currentAngle = motorAngle10 / 10.0f;

	return Yaw_CalcHoldSpeed(currentAngle, targetAngle);
}

int16_t Yaw_HoldSpeedPID(int32_t targetYawDeg10, float yawDeg)
{
	float targetAngle = YAW_TARGET_SIGN * (targetYawDeg10 / 10.0f);
	float currentAngle = YAW_TARGET_SIGN * yawDeg;

	return Yaw_CalcHoldSpeed(currentAngle, targetAngle);
}

int16_t Yaw_TrackSpeedPID(int32_t targetYawDeg10, float yawDeg)
{
	float targetAngle = YAW_TARGET_SIGN * (targetYawDeg10 / 10.0f);
	float currentAngle = YAW_TARGET_SIGN * yawDeg;

	return Yaw_CalcTrackSpeed(currentAngle, targetAngle);
}

float PID_ctrl(PID_TypeDef *pid, float realspeed, float ref)
{	
	pid->error=ref-realspeed;
	
	pid->pout=pid->p*pid->error;
	pid->iout+=pid->i * pid->error;
	pid->dout=pid->d*(pid->error-pid->lasterror);
	pid->lasterror = pid->error;
	abs_limit(&pid->iout,pid->max_iout);
	
	if((ref - last_ref)>40)
	{
		pid->iout = 0;
	}
	last_ref = ref;
	
	pid->pos_out=pid->pout+pid->iout+pid->dout;
	abs_limit(&pid->pos_out,pid->max_out);
	return pid->pos_out;
}
float PID_move(PID_TypeDef *pid, float realspeed, float ref)
{	
	pid->error=ref-realspeed;
	
	pid->pout=pid->p*pid->error;
	if(pid->error <= 100)
	{
		pid->iout+=pid->i * pid->error;	
	}
	else
	{
		pid->iout = 0;
	}
	pid->dout=pid->d*(pid->error-pid->lasterror);
	pid->lasterror = pid->error;
	abs_limit(&pid->iout,pid->max_iout);
	
	pid->pos_out=pid->pout+pid->iout+pid->dout;
	abs_limit(&pid->pos_out,pid->max_out);
	return(int32_t)pid->pos_out;
}
float PID_angle(PID_TypeDef *pid, float realspeed, float ref)
{	
	pid->error=ref-realspeed;
	
	if((pid->error <= 3) && (pid->error >= -3))
	{
		pid->error = 0;
		pid->iout = 0;
	}
	
	pid->pout=pid->p*pid->error;
	if((pid->error <= 10) && (pid->error >= -10))
	{
		pid->iout+=pid->i * pid->error;	
	}
	else
	{
		pid->iout = 0;
	}
	pid->dout=pid->d*(pid->error-pid->lasterror);
	pid->lasterror = pid->error;
	abs_limit(&pid->iout,pid->max_iout);
	
	pid->pos_out=pid->pout+pid->iout+pid->dout;
	abs_limit(&pid->pos_out,pid->max_out);
	return(int32_t)pid->pos_out;
}

void abs_limit(float *out, float maxout)
{
	if(*out > maxout)
	{
		*out = maxout;
	}
	else if(*out < -maxout)
	{
		*out = -maxout;
	}
}


