// [Robot.h]
// 모터 제어 및 타이머 관련 선언

#ifndef ROBOT_H
#define ROBOT_H

#include <Arduino.h>
#include "Config.h"
#include "Types.h"

// ---------------------------------------------------------
// 전역 변수 (extern)
// ---------------------------------------------------------
extern MotorState motorM1;
extern MotorState motorM2;
extern MotorState motorM3;

// 하위 호환성을 위한 개별 변수 참조
extern volatile int16_t position_M1;
extern volatile int16_t position_M2;
extern volatile int32_t position_M3;

extern int16_t target_position_M1, target_position_M2;
extern int32_t target_position_M3;
extern int16_t speed_M1, speed_M2, speed_M3;
extern int16_t config_speed_M1, config_speed_M2, config_speed_M3;
extern int16_t target_speed_M1, target_speed_M2, target_speed_M3;
extern int16_t acceleration_M1, acceleration_M2, acceleration_M3;
extern int16_t config_acceleration_M1, config_acceleration_M2, config_acceleration_M3;
extern float target_acceleration_M1, target_acceleration_M2, target_acceleration_M3;
extern int16_t overshoot_compensation;
extern int8_t dir_M1, dir_M2, dir_M3;
extern bool M1stopping, M2stopping, M3stopping;
extern bool working;
extern float target_angleA1, target_angleA2;
extern long timer_old;

// ---------------------------------------------------------
// 함수 선언
// ---------------------------------------------------------
// 타이머 설정
void timersConfigure();
void timersStart();

// 모터 속도 제어
void setMotorM1Speed(int16_t tspeed, int16_t dt, int16_t overshoot_comp);
void setMotorM2Speed(int16_t tspeed, int16_t dt, int16_t overshoot_comp);
void setMotorM3Speed(int16_t tspeed, int16_t dt, int16_t overshoot_comp);

// 위치 제어
void positionControl(int dt);
void motorsCalibration();

// 축 설정
void setAxis_1_2(float a1, float a2);
void setAxis3(float h);
void setSpeedAcc();
void configSpeed(int a, int b, int c);
void configAcceleration(int a, int b, int c);

//호밍
void runHomingSequence();
void homeAxis(int axisID);
void safetyZLift();

// 유틸리티
int sign(int val);
int16_t myAbs(int16_t param);

#endif // ROBOT_H
