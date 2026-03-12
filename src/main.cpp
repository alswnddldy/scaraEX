// [main.cpp]
// 메인 로직: setup(), loop(), 전역 변수 정의

#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>

#include "Config.h"
#include "Types.h"
#include "Robot.h"
#include "Network.h"
#include "Kinematics.h"
#include "Driver.h"

#ifndef SerialUSB
    #define SerialUSB Serial
#endif

// ---------------------------------------------------------
// 하드웨어 객체
// ---------------------------------------------------------
HardwareSerial Serial1(PA10, PA9);
static Servo servo1;
static Servo servo2;

// ---------------------------------------------------------
// 전역 변수 정의
// ---------------------------------------------------------
// 모터 위치 (인터럽트 공유)
volatile int16_t position_M1 = 0;
volatile int16_t position_M2 = 0;
volatile int32_t position_M3 = 0;

// 모터 제어 변수
int16_t target_position_M1 = 0, target_position_M2 = 0;
int32_t target_position_M3 = 0;
int16_t speed_M1 = 0, speed_M2 = 0, speed_M3 = 0;
int16_t config_speed_M1 = MAX_SPEED_M1;
int16_t config_speed_M2 = MAX_SPEED_M2;
int16_t config_speed_M3 = MAX_SPEED_M3;
int16_t target_speed_M1 = 0, target_speed_M2 = 0, target_speed_M3 = 0;
int16_t acceleration_M1 = 0, acceleration_M2 = 0, acceleration_M3 = 0;
int16_t config_acceleration_M1 = MAX_ACCEL_M1;
int16_t config_acceleration_M2 = MAX_ACCEL_M2;
int16_t config_acceleration_M3 = MAX_ACCEL_M3;
float target_acceleration_M1 = 0, target_acceleration_M2 = 0, target_acceleration_M3 = 0;
int16_t overshoot_compensation = 20;

int8_t dir_M1 = 0, dir_M2 = 0, dir_M3 = 0;
bool M1stopping = false, M2stopping = false, M3stopping = false;
bool working = false;
float target_angleA1 = 0, target_angleA2 = 0;

// 통신 변수
int16_t iCH1 = 0, iCH2 = 0, iCH3 = 0, iCH4 = 0;
int16_t iCH5 = 0, iCH6 = 0, iCH7 = 0, iCH8 = 0;
uint8_t mode = 0;
uint8_t newMessage = 0;
uint8_t MsgBuffer[MSGMAXLEN] = {0};
bool enable_udp_output = false;

// 궤적 변수
float trajectory_vector[MAX_TRAJECTORY_POINTS][5] = {0};
uint8_t trajectory_num_points = 0;
uint8_t trajectory_point = 0;
bool trajectory_mode = false;

// 타이밍 변수
long timer_old = 0;
static long timer_value = 0;
static int dt = 0;
static long loop_counter = 0;

// ---------------------------------------------------------
// 서보 함수
// ---------------------------------------------------------
void initServo() {
    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);
}

void moveServo1(int pwm) {
    servo1.writeMicroseconds(constrain(pwm, SERVO1_MIN_PULSEWIDTH, SERVO1_MAX_PULSEWIDTH));
}

void moveServo2(int pwm) {
    servo2.writeMicroseconds(constrain(pwm, SERVO2_MIN_PULSEWIDTH, SERVO2_MAX_PULSEWIDTH));
}

// ---------------------------------------------------------
// 축 설정 함수
// ---------------------------------------------------------
void setAxis_1_2(float a1, float a2) {
    a1 = constrain(a1, ROBOT_MIN_A1, ROBOT_MAX_A1);
    target_angleA1 = a1;
    target_angleA2 = a2 + a1 * AXIS2_AXIS1_CORRECTION;
    target_position_M1 = target_angleA1 * M1_AXIS_STEPS_PER_UNIT;
    target_position_M2 = target_angleA2 * M2_AXIS_STEPS_PER_UNIT;
}

void setAxis3(float h) {
    target_position_M3 = h * M3_AXIS_STEPS_PER_UNIT;
}

void setSpeedAcc() {
    int32_t delta_M1 = abs((int32_t)target_position_M1 - position_M1);
    int32_t delta_M2 = abs((int32_t)target_position_M2 - position_M2);
    int32_t max_delta = max(delta_M1, delta_M2);

    if (max_delta > 0) {
        // 두 축이 동시에 도착하도록 비례 속도 적용
        // dominant 축(더 긴 경로)이 max speed, 나머지는 비율로 축소
        long t_M1 = (long)delta_M1 * config_speed_M2;  // delta_M1/config_speed_M1 비교용
        long t_M2 = (long)delta_M2 * config_speed_M1;

        if (t_M1 >= t_M2) {
            // M1이 bottleneck
            target_speed_M1 = config_speed_M1;
            target_speed_M2 = (delta_M1 > 0)
                ? (int16_t)max(10L, (long)config_speed_M1 * delta_M2 / delta_M1)
                : 0;
            target_acceleration_M1 = config_acceleration_M1;
            target_acceleration_M2 = (delta_M1 > 0)
                ? max(1.0f, (float)config_acceleration_M1 * delta_M2 / delta_M1)
                : config_acceleration_M2;
        } else {
            // M2가 bottleneck
            target_speed_M2 = config_speed_M2;
            target_speed_M1 = (delta_M2 > 0)
                ? (int16_t)max(10L, (long)config_speed_M2 * delta_M1 / delta_M2)
                : 0;
            target_acceleration_M2 = config_acceleration_M2;
            target_acceleration_M1 = (delta_M2 > 0)
                ? max(1.0f, (float)config_acceleration_M2 * delta_M1 / delta_M2)
                : config_acceleration_M1;
        }
    } else {
        target_speed_M1 = config_speed_M1;
        target_speed_M2 = config_speed_M2;
        target_acceleration_M1 = config_acceleration_M1;
        target_acceleration_M2 = config_acceleration_M2;
    }

    target_speed_M3 = config_speed_M3;
    target_acceleration_M3 = config_acceleration_M3;
}

void configSpeed(int a, int b, int c) {
    config_speed_M1 = a;
    config_speed_M2 = b;
    config_speed_M3 = c;
}

void configAcceleration(int a, int b, int c) {
    config_acceleration_M1 = a;
    config_acceleration_M2 = b;
    config_acceleration_M3 = c;
}

// ---------------------------------------------------------
// Setup
// ---------------------------------------------------------
void setup() {
    // 핀 설정
    pinMode(M1_EN_PIN, OUTPUT);
    digitalWrite(M1_EN_PIN, HIGH);  // 비활성화 (HIGH = disable)
    pinMode(M2_EN_PIN, OUTPUT);
    digitalWrite(M2_EN_PIN, HIGH);
    pinMode(M3_EN_PIN, OUTPUT);
    digitalWrite(M3_EN_PIN, HIGH);  // 비활성화 (HIGH = disable)

    pinMode(M1_STEP_PIN, OUTPUT);
    pinMode(M1_DIR_PIN, OUTPUT);
    pinMode(M2_STEP_PIN, OUTPUT);
    pinMode(M2_DIR_PIN, OUTPUT);
    pinMode(M3_STEP_PIN, OUTPUT);
    pinMode(M3_DIR_PIN, OUTPUT);
    pinMode(RED_LED, OUTPUT);
    pinMode(LIMIT_M1_PIN, INPUT_PULLUP);
    pinMode(LIMIT_M2_PIN, INPUT_PULLUP);
    pinMode(LIMIT_M3_PIN, INPUT_PULLUP);

    // 시리얼 초기화
    SerialUSB.begin(115200);
    Serial1.begin(115200);

    // USB 연결 대기
    unsigned long t0 = millis();
    while (!SerialUSB && (millis() - t0 < 4000)) {
        digitalWrite(RED_LED, !digitalRead(RED_LED));
        delay(100);
    }

    SerialUSB.println("=== SCARA Robot Controller ===");
    SerialUSB.println("Modular Structure v2.0");
    SerialUSB.println("TMC2209 Driver Mode");

    // TMC2209 드라이버 초기화
    driversInit();

    // 기타 초기화
    initServo();
    timersConfigure();
    timersStart();

    // 모터 활성화 (LOW = enable)
    digitalWrite(M1_EN_PIN, LOW);
    digitalWrite(M2_EN_PIN, LOW);
    digitalWrite(M3_EN_PIN, LOW);
    timer_old = micros();

    SerialUSB.println("System Ready!");

}

// ---------------------------------------------------------
// Loop
// ---------------------------------------------------------
void loop() {
    // 메시지 수신
    MsgRead();
    USBMsgRead();

    // 새 메시지 처리
    if (newMessage) {
        newMessage = 0;

        if (mode == 1) {
            // Manual 모드: 관절 각도 직접 제어
            if (iCH1 != NODATA && iCH2 != NODATA) {
                setAxis_1_2(iCH1 / 100.0f, iCH2 / 100.0f);
            }
            if (iCH3 != NODATA) {
                setAxis3(iCH3 / 100.0f);
            }
            if (iCH4 != NODATA) {
                moveServo1(iCH4 * SERVO1_RANGE / 1000.0f + SERVO1_MIN_PULSEWIDTH);
            }
            if (iCH5 != NODATA) {
                moveServo2(iCH5 * SERVO2_RANGE / 1000.0f + SERVO2_MIN_PULSEWIDTH);
            }
            setSpeedAcc();
        }
        // mode == 2 (JJAP)는 Network.cpp에서 직접 처리
    }

    // 1kHz 위치 제어 루프
    timer_value = micros();
    dt = timer_value - timer_old;
    if (dt >= 1000) {
        timer_old = timer_value;
        positionControl(1000);
        loop_counter++;
    }

    // 상태 출력 (1초마다)
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 1000) {
        lastPrint = millis();

        // 스텝 → 각도/높이 변환
        float angle_M1 = position_M1 / M1_AXIS_STEPS_PER_UNIT;
        float angle_M2 = position_M2 / M2_AXIS_STEPS_PER_UNIT;
        float height_M3 = position_M3 / M3_AXIS_STEPS_PER_UNIT;

        SerialUSB.print("[Pos] A1:");
        SerialUSB.print(angle_M1, 1);
        SerialUSB.print("° A2:");
        SerialUSB.print(angle_M2, 1);
        SerialUSB.print("° Z:");
        SerialUSB.print(height_M3, 1);
        SerialUSB.println("mm");

        digitalWrite(RED_LED, !digitalRead(RED_LED));
    }
}
