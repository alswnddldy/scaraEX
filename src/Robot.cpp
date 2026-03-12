// [Robot.cpp]
// 모터 제어 및 타이머 인터럽트 구현

#include <Arduino.h>
#include "Robot.h"
#include "Kinematics.h"

// ---------------------------------------------------------
// 타이머 객체
// ---------------------------------------------------------
static HardwareTimer *timerM1 = NULL;
static HardwareTimer *timerM2 = NULL;
static HardwareTimer *timerM3 = NULL;

// ---------------------------------------------------------
// 인터럽트 핸들러
// ---------------------------------------------------------
void M1_Handler() {
    if (dir_M1 == 0) return;
    digitalWrite(M1_DIR_PIN, (dir_M1 > 0) ? LOW : HIGH);
    delayMicroseconds(1);
    digitalWrite(M1_STEP_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(M1_STEP_PIN, LOW);
    position_M1 += dir_M1;
}

void M2_Handler() {
    if (dir_M2 == 0) return;
    digitalWrite(M2_DIR_PIN, (dir_M2 > 0) ? HIGH : LOW);
    delayMicroseconds(1);
    digitalWrite(M2_STEP_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(M2_STEP_PIN, LOW);
    position_M2 += dir_M2;
}

void M3_Handler() {
    if (dir_M3 == 0) return;
    digitalWrite(M3_DIR_PIN, (dir_M3 > 0) ? LOW : HIGH);
    delayMicroseconds(1);
    digitalWrite(M3_STEP_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(M3_STEP_PIN, LOW);
    position_M3 += dir_M3;
}

// ---------------------------------------------------------
// 타이머 설정
// ---------------------------------------------------------
void timersConfigure() {
    timerM1 = new HardwareTimer(TIM2);
    timerM2 = new HardwareTimer(TIM3);
    timerM3 = new HardwareTimer(TIM4);

    timerM1->pause();
    timerM2->pause();
    timerM3->pause();

    timerM1->attachInterrupt(M1_Handler);
    timerM2->attachInterrupt(M2_Handler);
    timerM3->attachInterrupt(M3_Handler);
}

void timersStart() {
    // 필요 시 구현
}

// ---------------------------------------------------------
// 유틸리티 함수
// ---------------------------------------------------------
int sign(int val) {
    return (val < 0) ? -1 : 1;
}

int16_t myAbs(int16_t param) {
    return (param < 0) ? -param : param;
}

// ---------------------------------------------------------
// 모터 속도 제어
// ---------------------------------------------------------
void setMotorM1Speed(int16_t tspeed, int16_t dt, int16_t overshoot_comp) {
    tspeed = constrain(tspeed, -MAX_SPEED_M1, MAX_SPEED_M1);
    int16_t accel = (((long)acceleration_M1 * dt) / 1000);

    if (((long)tspeed - speed_M1) > accel)
        speed_M1 += accel;
    else if (((long)speed_M1 - tspeed) > accel)
        speed_M1 -= accel;
    else
        speed_M1 = tspeed;

    if (speed_M1 == 0) {
        dir_M1 = 0;
        timerM1->pause();
    } else {
        dir_M1 = (speed_M1 > 0) ? 1 : -1;
        uint32_t freq = abs(speed_M1);
        if (freq < 10) freq = 10;
        timerM1->setOverflow(freq, HERTZ_FORMAT);
        timerM1->resume();
    }
}

void setMotorM2Speed(int16_t tspeed, int16_t dt, int16_t overshoot_comp) {
    tspeed = constrain(tspeed, -MAX_SPEED_M2, MAX_SPEED_M2);
    int16_t accel = (((long)acceleration_M2 * dt) / 1000);

    if (((long)tspeed - speed_M2) > accel)
        speed_M2 += accel;
    else if (((long)speed_M2 - tspeed) > accel)
        speed_M2 -= accel;
    else
        speed_M2 = tspeed;

    if (speed_M2 == 0) {
        dir_M2 = 0;
        timerM2->pause();
    } else {
        dir_M2 = (speed_M2 > 0) ? 1 : -1;
        uint32_t freq = abs(speed_M2);
        if (freq < 10) freq = 10;
        timerM2->setOverflow(freq, HERTZ_FORMAT);
        timerM2->resume();
    }
}

void setMotorM3Speed(int16_t tspeed, int16_t dt, int16_t overshoot_comp) {
    tspeed = constrain(tspeed, -MAX_SPEED_M3, MAX_SPEED_M3);
    int16_t accel = (((long)acceleration_M3 * dt) / 1000);

    if (((long)tspeed - speed_M3) > accel)
        speed_M3 += accel;
    else if (((long)speed_M3 - tspeed) > accel)
        speed_M3 -= accel;
    else
        speed_M3 = tspeed;

    if (speed_M3 == 0) {
        dir_M3 = 0;
        timerM3->pause();
    } else {
        dir_M3 = (speed_M3 > 0) ? 1 : -1;
        uint32_t freq = abs(speed_M3);
        if (freq < 10) freq = 10;
        timerM3->setOverflow(freq, HERTZ_FORMAT);
        timerM3->resume();
    }
}

// ---------------------------------------------------------
// 위치 제어 루프
// ---------------------------------------------------------
void positionControl(int dt) {
    int32_t temp;

    acceleration_M1 = target_acceleration_M1;
    acceleration_M2 = target_acceleration_M2;
    acceleration_M3 = target_acceleration_M3;

    // M1 제어
    temp = (long)speed_M1 * speed_M1;
    temp = temp / (2000 * (long)acceleration_M1);
    int16_t pos_stop_M1 = position_M1 + sign(speed_M1) * temp;

    if (target_position_M1 > position_M1) {
        if (pos_stop_M1 >= target_position_M1) {
            M1stopping = true;
            setMotorM1Speed(0, dt, 0);
        } else {
            M1stopping = false;
            setMotorM1Speed(target_speed_M1, dt, 0);
        }
    } else {
        if (pos_stop_M1 <= target_position_M1) {
            M1stopping = true;
            setMotorM1Speed(0, dt, 0);
        } else {
            M1stopping = false;
            setMotorM1Speed(-target_speed_M1, dt, 0);
        }
    }

    // M2 제어
    temp = (long)speed_M2 * speed_M2;
    temp = temp / (2000 * (long)acceleration_M2);
    int16_t pos_stop_M2 = position_M2 + sign(speed_M2) * temp;

    if (target_position_M2 > position_M2) {
        if (pos_stop_M2 >= target_position_M2) {
            M2stopping = true;
            setMotorM2Speed(0, dt, 0);
        } else {
            M2stopping = false;
            setMotorM2Speed(target_speed_M2, dt, 0);
        }
    } else {
        if (pos_stop_M2 <= target_position_M2) {
            M2stopping = true;
            setMotorM2Speed(0, dt, 0);
        } else {
            M2stopping = false;
            setMotorM2Speed(-target_speed_M2, dt, 0);
        }
    }

    // M3 제어
    temp = (long)speed_M3 * speed_M3;
    temp = temp / (2000 * (long)acceleration_M3);
    int32_t pos_stop_M3 = position_M3 + sign(speed_M3) * temp;

    if (target_position_M3 > position_M3) {
        if (pos_stop_M3 >= target_position_M3) {
            M3stopping = true;
            setMotorM3Speed(0, dt, 0);
        } else {
            M3stopping = false;
            setMotorM3Speed(target_speed_M3, dt, 0);
        }
    } else {
        if (pos_stop_M3 <= target_position_M3) {
            M3stopping = true;
            setMotorM3Speed(0, dt, 0);
        } else {
            M3stopping = false;
            setMotorM3Speed(-target_speed_M3, dt, 0);
        }
    }

    // 동작 상태 업데이트
    working = !((dir_M1 == 0) && (dir_M2 == 0) && (dir_M3 == 0));
}

void motorsCalibration() {
    position_M1 = 0;
    position_M2 = 0;
    position_M3 = 0;
}

// ---------------------------------------------------------
// 물리 스위치 호밍(Homing) 구현
// ---------------------------------------------------------
void homeAxis(int axisID) {
    int pin = 0;
    int dir = 0;
    int activeState = HIGH;
    bool alreadyPressed = false; // 이미 눌려있었는지 체크하는 플래그

    // 호밍 시작 전 위치 저장 (이동한 스텝 수 계산용)
    long startPos_M1 = position_M1;
    long startPos_M2 = position_M2;
    long startPos_M3 = position_M3;

    // 가속도 및 핀 설정 (기존과 동일)
    acceleration_M1 = config_acceleration_M1;
    acceleration_M2 = config_acceleration_M2;
    acceleration_M3 = config_acceleration_M3;

    switch(axisID) {
        case 1: pin = LIMIT_M1_PIN; dir = HOMING_DIR_M1; activeState = M1_LIMIT_ACTIVE_STATE; break;
        case 2: pin = LIMIT_M2_PIN; dir = HOMING_DIR_M2; activeState = M2_LIMIT_ACTIVE_STATE; break;
        case 3: pin = LIMIT_M3_PIN; dir = HOMING_DIR_M3; activeState = M3_LIMIT_ACTIVE_STATE; break;
    }

    // 0. 초기 상태 확인
    if (digitalRead(pin) == activeState) {
        alreadyPressed = true;
        SerialUSB.println("Switch already pressed. Clearing for precision homing...");
        
        // 스위치가 해제될 때까지만 천천히 후퇴 (최대 5초)
        unsigned long backoff_start = millis();
        while (digitalRead(pin) == activeState && millis() - backoff_start < 5000) {
            switch(axisID) {
                case 1: setMotorM1Speed(-dir * HOMING_SLOW_SPEED, 200, 0); break;
                case 2: setMotorM2Speed(-dir * HOMING_SLOW_SPEED, 200, 0); break;
                case 3: setMotorM3Speed(-dir * HOMING_SLOW_SPEED, 200, 0); break;
            }
            delay(1);
        }
        speed_M1 = 0; speed_M2 = 0; speed_M3 = 0;
        setMotorM1Speed(0, 200, 0); setMotorM2Speed(0, 200, 0); setMotorM3Speed(0, 200, 0);
        if (digitalRead(pin) == activeState) {
            SerialUSB.print("ERROR: Axis "); SerialUSB.print(axisID);
            SerialUSB.println(" cannot release switch.");
            return;
        }
        delay(300);
    }

    // 1 & 2단계를 조건부로 실행 (이미 눌려있지 않았을 때만 고속 접근 실행)
    if (!alreadyPressed) {
        // Phase 1: 고속 접근
        SerialUSB.println("Phase 1: Fast approach");
        while (digitalRead(pin) != activeState) {
            switch(axisID) {
                case 1: setMotorM1Speed(dir * HOMING_FAST_SPEED, 200, 0); break;
                case 2: setMotorM2Speed(dir * HOMING_FAST_SPEED, 200, 0); break;
                case 3: setMotorM3Speed(dir * HOMING_FAST_SPEED, 200, 0); break;
            }
            delay(1); 
        }
        
        // Phase 2: 정밀 검출을 위한 표준 후퇴
        SerialUSB.println("Phase 2: Standard Back off");
        long startTime = millis();
        long backoffTime = (axisID == 3) ? 2000 : 800; 
        while (millis() - startTime < backoffTime) { 
            switch(axisID) {
                case 1: setMotorM1Speed(-dir * HOMING_SLOW_SPEED, 200, 0); break;
                case 2: setMotorM2Speed(-dir * HOMING_SLOW_SPEED, 200, 0); break;
                case 3: setMotorM3Speed(-dir * HOMING_SLOW_SPEED, 200, 0); break;
            }
            delay(1);
        }
        // 정지 후 대기
        speed_M1 = 0; speed_M2 = 0; speed_M3 = 0;
        setMotorM1Speed(0, 200, 0); setMotorM2Speed(0, 200, 0); setMotorM3Speed(0, 200, 0);
        delay(500);
    }

    // 3. 최종 정밀 접근 (공통 실행)
    SerialUSB.println("Phase 3: Final Slow approach");
    while (digitalRead(pin) != activeState) {
        switch(axisID) {
            case 1: setMotorM1Speed(dir * HOMING_SLOW_SPEED, 200, 0); break;
            case 2: setMotorM2Speed(dir * HOMING_SLOW_SPEED, 200, 0); break;
            case 3: setMotorM3Speed(dir * HOMING_SLOW_SPEED, 200, 0); break;
        }
        delay(1);
    }

    // 4. 즉시 정지 및 이동 스텝 수 출력
    speed_M1 = 0; speed_M2 = 0; speed_M3 = 0;
    setMotorM1Speed(0, 200, 0); setMotorM2Speed(0, 200, 0); setMotorM3Speed(0, 200, 0);

    // 이동한 스텝 수 계산 및 출력 (좌표 초기화 없음)
    long movedSteps = 0;
    switch(axisID) {
        case 1:
            movedSteps = position_M1 - startPos_M1;
            SerialUSB.print("Axis 1 (X) homing moved: ");
            SerialUSB.print(movedSteps);
            SerialUSB.print(" steps (current pos: ");
            SerialUSB.print(position_M1);
            SerialUSB.println(")");
            target_position_M1 = position_M1;
            break;
        case 2:
            movedSteps = position_M2 - startPos_M2;
            SerialUSB.print("Axis 2 (Y) homing moved: ");
            SerialUSB.print(movedSteps);
            SerialUSB.print(" steps (current pos: ");
            SerialUSB.print(position_M2);
            SerialUSB.println(")");
            target_position_M2 = position_M2;
            break;
        case 3:
            movedSteps = position_M3 - startPos_M3;
            SerialUSB.print("Axis 3 (Z) homing moved: ");
            SerialUSB.print(movedSteps);
            SerialUSB.print(" steps (current pos: ");
            SerialUSB.print(position_M3);
            SerialUSB.println(")");
            target_position_M3 = position_M3;
            break;
    }
    SerialUSB.println("Homing Complete.");
}
    
// ---------------------------------------------------------
// 안전 상승 (Safety Z Lift)
// ---------------------------------------------------------
void safetyZLift() {
    SerialUSB.println("--- Safety Z Lift Start (Going UP) ---");

    float lift_mm = 25.0; 
    long target_steps = lift_mm * M3_AXIS_STEPS_PER_UNIT;
    long start_pos = position_M3;

    acceleration_M3 = config_acceleration_M3;

    SerialUSB.print("Lifting Z UP by "); 
    SerialUSB.print(lift_mm);
    SerialUSB.println("mm...");

    while (abs(position_M3 - start_pos) < target_steps) {
        setMotorM3Speed(-HOMING_DIR_M3 * 400, 1000, 0);
        delay(1);
    }

    speed_M3 = 0;
    setMotorM3Speed(0, 200, 0);
    delay(200);

    SerialUSB.println("--- Safety Z Lift Done ---");
}

// ---------------------------------------------------------
// 전체 호밍 시퀀스
// ---------------------------------------------------------
void runHomingSequence() {
    SerialUSB.println("=== Starting Limit Switch Homing ===");
    
    homeAxis(1); // x
    homeAxis(2); // y
    homeAxis(3); // z
    
    SerialUSB.println("=== Homing Complete ===");

    motorsCalibration(); // 리미트 스위치 위치를 step 0 기준점으로 설정

// 호밍 후 팔을 완전히 펴서 정면 방향으로 정렬 (좌표: 0, 350)
    setAxis_1_2(0.0f, -141.7f); // End:(0, 350)
    setSpeedAcc();           // 이동 속도 설정
    
    // 이동이 완료될 때까지 대기
    working = true;
    long dbg_last = millis();
    while (working) {
        long t = micros();
        if (t - timer_old >= 1000) {
            timer_old = t;
            positionControl(1000);
        }
        if (millis() - dbg_last > 500) {
            dbg_last = millis();
            SerialUSB.print("[DEBUG] pos M1:"); SerialUSB.print(position_M1);
            SerialUSB.print(" M2:"); SerialUSB.print(position_M2);
            SerialUSB.print(" dir M1:"); SerialUSB.print(dir_M1);
            SerialUSB.print(" M2:"); SerialUSB.println(dir_M2);
        }
    }

    // 이 위치를 좌표 원점으로 설정 후 (0, 350, 0)을 타겟으로 고정
    motorsCalibration();
    setXYZ(0.0f, 350.0f, 0.0f);
    SerialUSB.println("=== Origin set at (0, 350, 0) ===");
}