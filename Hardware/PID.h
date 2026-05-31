#ifndef __PID_H__
#define __PID_H__

typedef struct
{
	float pos_out;		 //总输出
	float error;		//误差
	float lasterror;	//上次的误差
	float preverror;	//上上次的误差
	float ref;			//目标值
	
	float p;
	float i;
	float d;
	float pout;
	float iout;
	float dout;
	
	float max_out;
	float max_iout;
	
}PID_TypeDef;
void pid_init(void);
void Yaw_PID_Init(void);
int32_t Yaw_DegToAngle10(float angle);
int32_t Yaw_PID_GetTargetAngle10(float yawDeg);
int16_t Yaw_SpeedPID(float yawDeg, int32_t motorAngle10);
int16_t Yaw_HoldSpeedPID(int32_t targetYawDeg10, float yawDeg);
int16_t Yaw_TrackSpeedPID(int32_t targetYawDeg10, float yawDeg);
float PID_ctrl(PID_TypeDef *pid, float realspeed, float ref);
float PID_angle(PID_TypeDef *pid, float realspeed, float ref);
void abs_limit(float *out, float maxout);
extern PID_TypeDef motorA;
extern PID_TypeDef motorB;
extern PID_TypeDef angle;
extern PID_TypeDef jy61p;

#endif
