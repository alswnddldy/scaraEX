// [Config.h]
// 핀 정의 및 상수 설정

#ifndef CONFIG_H
#define CONFIG_H

// ---------------------------------------------------------
// 모터 핀 정의
// ---------------------------------------------------------
#define M1_STEP_PIN     PC_14
#define M1_DIR_PIN      PC_13
#define M1_EN_PIN       PC_15
#define M2_STEP_PIN     PE_5
#define M2_DIR_PIN      PE_4
#define M2_EN_PIN       PC_15
#define M3_STEP_PIN     PE_1
#define M3_DIR_PIN      PE_0
#define M3_EN_PIN       PE_2

// ---------------------------------------------------------
// TMC2209 UART 핀 (MKS Monster8 V2)
// 각 드라이버는 개별 UART 핀 사용 (Single Wire)
// ---------------------------------------------------------
#define M1_UART_PIN     PE_6    // Driver 0 (X)  ← Marlin pins_MKS_MONSTER8_common.h 기준
#define M2_UART_PIN     PE_3    // Driver 1 (Y)
#define M3_UART_PIN     PB_7    // Driver 2 (Z)

// TMC2209 드라이버 주소 (MS1/MS2 점퍼 설정에 따라)
#define M1_DRIVER_ADDR  0
#define M2_DRIVER_ADDR  0
#define M3_DRIVER_ADDR  0

// ---------------------------------------------------------
// TMC2209 모터 전류 설정 (mA RMS)
// ---------------------------------------------------------
#define M1_RMS_CURRENT  800     // M1 모터 전류 (mA)
#define M2_RMS_CURRENT  800     // M2 모터 전류 (mA)
#define M3_RMS_CURRENT  800     // M3 모터 전류 (mA)

// ---------------------------------------------------------
// TMC2209 마이크로스텝 설정
// ---------------------------------------------------------
#define M1_MICROSTEPS   16
#define M2_MICROSTEPS   16
#define M3_MICROSTEPS   16

// ---------------------------------------------------------
// TMC2209 StallGuard 설정 (센서리스 호밍용)
// ---------------------------------------------------------
#define M1_STALL_VALUE  50
#define M2_STALL_VALUE  50
#define M3_STALL_VALUE  50

// ---------------------------------------------------------
// 리미트 스위치 핀 정의
// ---------------------------------------------------------
#define LIMIT_M1_PIN    PA_14
#define LIMIT_M2_PIN    PA_15
#define LIMIT_M3_PIN    PB_13

//스위치 논리 설정
#define M1_LIMIT_ACTIVE_STATE   LOW
#define M2_LIMIT_ACTIVE_STATE   HIGH
#define M3_LIMIT_ACTIVE_STATE   HIGH

// ---------------------------------------------------------
// 호밍(Homing) 속도 설정
// ---------------------------------------------------------
#define HOMING_FAST_SPEED   1000    // 스위치 찾으러 갈 때 속도
#define HOMING_SLOW_SPEED   300     // 정밀 보정 속도
#define HOMING_BACKOFF      200     // 스위치 찍고 물러날 스텝 수
#define HOMING_DIR_M1       1       // 호밍 방향 (-1: 감소 방향, 1: 증가 방향)
#define HOMING_DIR_M2       1
#define HOMING_DIR_M3       -1      // Z축은 기구 구조에 따라 위(1) 또는 아래(-1) 결정

// ---------------------------------------------------------
// 서보 및 LED 핀
// ---------------------------------------------------------
#define SERVO1_PIN      PA1
#define SERVO2_PIN      PA2
#define GREEN_LED       PC13
#define RED_LED         PE11

// ---------------------------------------------------------
// 로봇 물리적 파라미터
// ---------------------------------------------------------
#define ROBOT_ARM1_LENGTH   200.0f  // mm
#define ROBOT_ARM2_LENGTH   150.0f  // mm

// ---------------------------------------------------------
// 모터 설정
// ---------------------------------------------------------
#define M1_AXIS_STEPS_PER_UNIT  177.78f
#define M2_AXIS_STEPS_PER_UNIT  106.67f
#define M3_AXIS_STEPS_PER_UNIT  314.96f
#define AXIS2_AXIS1_CORRECTION  (0.0f)

// 각도 제한
#define ROBOT_MIN_A1    -120.0f
#define ROBOT_MAX_A1     120.0f
#define ROBOT_MAX_A2     135.0f
#define ROBOT_ABSOLUTE_MAX_M1  121
#define ROBOT_ABSOLUTE_MAX_M2  146

// ---------------------------------------------------------
// 모터 속도/가속도 제한
// ---------------------------------------------------------
#define MAX_SPEED_M1    2000    // 16000 → 2000 (탈조 방지)
#define MAX_SPEED_M2    2000    // 10000 → 2000
#define MAX_SPEED_M3    3000    // 10000 → 3000
#define MAX_ACCEL_M1    10      // 40 → 10 (부드러운 가감속)
#define MAX_ACCEL_M2    10      // 40 → 10
#define MAX_ACCEL_M3    15      // 30 → 15
#define MIN_ACCEL_M1    3
#define MIN_ACCEL_M2    5
#define MIN_ACCEL_M3    4

// ---------------------------------------------------------
// 서보 설정
// ---------------------------------------------------------
#define SERVO1_NEUTRAL          1500
#define SERVO1_MIN_PULSEWIDTH   800
#define SERVO1_MAX_PULSEWIDTH   2200
#define SERVO1_RANGE            (SERVO1_MAX_PULSEWIDTH - SERVO1_MIN_PULSEWIDTH)

#define SERVO2_NEUTRAL          1500
#define SERVO2_MIN_PULSEWIDTH   1100
#define SERVO2_MAX_PULSEWIDTH   1900
#define SERVO2_RANGE            (SERVO2_MAX_PULSEWIDTH - SERVO2_MIN_PULSEWIDTH)

// ---------------------------------------------------------
// 통신 설정
// ---------------------------------------------------------
#define MSGMAXLEN               20
#define MAX_TRAJECTORY_POINTS   101

// ---------------------------------------------------------
// 수학 상수
// ---------------------------------------------------------
#define RAD2DEG     57.2957795f
#define DEG2RAD     0.01745329251994329576923690768489f
#define NODATA      -20000

// 하위 호환성 (기존 코드용)
#define RAD2GRAD    RAD2DEG
#define GRAD2RAD    DEG2RAD
#define M1_M2_STEP_FACTOR   (M1_AXIS_STEPS_PER_UNIT / M2_AXIS_STEPS_PER_UNIT)
#define ROBOT_AXIS_DEFINITION   (-90.0f * DEG2RAD)

#endif // CONFIG_H
