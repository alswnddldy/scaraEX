// [Driver.h]
// TMC2209 스테퍼 드라이버 설정 및 제어

#ifndef DRIVER_H
#define DRIVER_H

#include <Arduino.h>
#include <TMCStepper.h>
#include "Config.h"

// ---------------------------------------------------------
// TMC2209 드라이버 객체 (extern)
// ---------------------------------------------------------
extern TMC2209Stepper driverM1;
extern TMC2209Stepper driverM2;
extern TMC2209Stepper driverM3;

// ---------------------------------------------------------
// 드라이버 초기화
// ---------------------------------------------------------
// 모든 드라이버 초기화
void driversInit();

// 개별 드라이버 초기화
void initDriverM1();
void initDriverM2();
void initDriverM3();

// ---------------------------------------------------------
// 드라이버 설정 함수
// ---------------------------------------------------------
// 전류 설정 (mA RMS)
void setDriverCurrent(TMC2209Stepper &driver, uint16_t current_mA);

// 마이크로스텝 설정
void setDriverMicrosteps(TMC2209Stepper &driver, uint16_t microsteps);

// StealthChop 모드 설정 (조용한 동작)
void setStealthChop(TMC2209Stepper &driver, bool enable);

// SpreadCycle 모드 설정 (고속/고토크)
void setSpreadCycle(TMC2209Stepper &driver, bool enable);

// ---------------------------------------------------------
// 드라이버 상태 조회
// ---------------------------------------------------------
// 드라이버 연결 확인
bool isDriverConnected(TMC2209Stepper &driver);

// 드라이버 상태 출력 (디버그)
void printDriverStatus(TMC2209Stepper &driver, const char* name);

// 모든 드라이버 상태 출력
void printAllDriverStatus();

// ---------------------------------------------------------
// StallGuard (센서리스 호밍)
// ---------------------------------------------------------
// StallGuard 임계값 설정
void setStallGuard(TMC2209Stepper &driver, uint8_t threshold);

// StallGuard 값 읽기
uint16_t getStallGuardResult(TMC2209Stepper &driver);

// 스톨 감지 여부
bool isStalled(TMC2209Stepper &driver);

// ---------------------------------------------------------
// 유틸리티
// ---------------------------------------------------------
// 드라이버 비활성화 (모터 전원 차단)
void disableDriver(TMC2209Stepper &driver);

// 드라이버 활성화
void enableDriver(TMC2209Stepper &driver);

#endif // DRIVER_H
