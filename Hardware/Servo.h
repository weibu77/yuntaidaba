#ifndef __SERVO_H__
#define __SERVO_H__

#define ServoA  0
#define ServoB  1
#define ServoC  2

void Servo_Init(void);
void Servo_SetAngle(float Angle);
void PWM_SetCompare1(uint16_t Compare);
void PWM_SetCompare2(uint16_t Compare);
void PWM_SetCompare3(uint16_t Compare);
void S1_Servo_SetAngle(float Angle);
void S2_Servo_SetAngle(float Angle);
void S3_Servo_SetAngle(float Angle);

void FSUS_SetServoAngle_360(uint8_t servo_id, float angle, uint16_t interval);
void Num_to_Hex_360(uint16_t angle_value, uint16_t interval_value);
void FSUS_SetServoAngle_more(uint8_t servo_id, float angle, uint32_t interval);

#endif
