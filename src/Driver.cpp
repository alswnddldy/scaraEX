// [Driver.cpp]
// TMC2209 스테퍼 드라이버 설정 및 제어 구현

#include "Driver.h"

#ifndef SerialUSB
    #define SerialUSB Serial
#endif

// ---------------------------------------------------------
// TMC2209 UART 설정
// TMC2209는 Half-duplex UART 사용 (TX/RX 동일 핀)
// 핀 번호 생성자 → 내부 SoftwareSerial 사용 (listen/end 자동 관리)
// 라이브러리 begin() 내 baud rate = 19200으로 수정됨
// ---------------------------------------------------------
#define R_SENSE 0.11f  // 센스 저항 값 (Monster8 V2 기본값)

// TMC2209 드라이버 객체 생성
TMC2209Stepper driverM1((uint16_t)M1_UART_PIN, (uint16_t)M1_UART_PIN, R_SENSE, M1_DRIVER_ADDR);
TMC2209Stepper driverM2((uint16_t)M2_UART_PIN, (uint16_t)M2_UART_PIN, R_SENSE, M2_DRIVER_ADDR);
TMC2209Stepper driverM3((uint16_t)M3_UART_PIN, (uint16_t)M3_UART_PIN, R_SENSE, M3_DRIVER_ADDR);

// ---------------------------------------------------------
// 드라이버 초기화
// ---------------------------------------------------------
void driversInit() {
    SerialUSB.println("Initializing TMC2209 drivers...");

    initDriverM1();
    initDriverM2();
    initDriverM3();

    SerialUSB.println("TMC2209 initialization complete.");
    printAllDriverStatus();
}

void initDriverM1() {
    driverM1.begin();
    driverM1.toff(5);                   // 드라이버 활성화 (0=비활성)
    driverM1.rms_current(M1_RMS_CURRENT);
    driverM1.microsteps(M1_MICROSTEPS);
    driverM1.en_spreadCycle(true);     // StealthChop 모드
    driverM1.pwm_autoscale(true);       // 자동 전류 스케일링
    driverM1.pwm_autograd(true);        // 자동 기울기 조정 (StealthChop 튜닝)
    driverM1.SGTHRS(M1_STALL_VALUE);    // StallGuard 임계값

    SerialUSB.print("M1 Driver: ");
    SerialUSB.println(isDriverConnected(driverM1) ? "OK" : "NOT FOUND");
}

void initDriverM2() {
    driverM2.begin();
    driverM2.toff(5);
    driverM2.rms_current(M2_RMS_CURRENT);
    driverM2.microsteps(M2_MICROSTEPS);
    driverM2.en_spreadCycle(true);     // StealthChop 모드
    driverM2.pwm_autoscale(true);
    driverM2.pwm_autograd(true);        // StealthChop 튜닝
    driverM2.SGTHRS(M2_STALL_VALUE);

    SerialUSB.print("M2 Driver: ");
    SerialUSB.println(isDriverConnected(driverM2) ? "OK" : "NOT FOUND");
}

void initDriverM3() {
    driverM3.begin();
    driverM3.toff(5);
    driverM3.rms_current(M3_RMS_CURRENT);
    driverM3.microsteps(M3_MICROSTEPS);
    driverM3.en_spreadCycle(false);    // StealthChop 유지 (Z축은 저속·저부하)
    driverM3.pwm_autoscale(true);
    driverM3.pwm_autograd(true);
    driverM3.SGTHRS(M3_STALL_VALUE);

    SerialUSB.print("M3 Driver: ");
    SerialUSB.println(isDriverConnected(driverM3) ? "OK" : "NOT FOUND");
}

// ---------------------------------------------------------
// 드라이버 설정 함수
// ---------------------------------------------------------
void setDriverCurrent(TMC2209Stepper &driver, uint16_t current_mA) {
    driver.rms_current(current_mA);
}

void setDriverMicrosteps(TMC2209Stepper &driver, uint16_t microsteps) {
    driver.microsteps(microsteps);
}

void setStealthChop(TMC2209Stepper &driver, bool enable) {
    driver.en_spreadCycle(!enable);  // StealthChop = NOT SpreadCycle
}

void setSpreadCycle(TMC2209Stepper &driver, bool enable) {
    driver.en_spreadCycle(enable);
}

// ---------------------------------------------------------
// 드라이버 상태 조회
// ---------------------------------------------------------
bool isDriverConnected(TMC2209Stepper &driver) {
    // 드라이버 버전 읽기 (0x21 = TMC2209)
    uint8_t version = driver.version();
    return (version == 0x21);
}

void printDriverStatus(TMC2209Stepper &driver, const char* name) {
    SerialUSB.print(name);
    SerialUSB.print(": ");

    if (!isDriverConnected(driver)) {
        SerialUSB.println("NOT CONNECTED");
        return;
    }

    SerialUSB.print("Ver=0x");
    SerialUSB.print(driver.version(), HEX);
    SerialUSB.print(" RMS=");
    SerialUSB.print(driver.rms_current());
    SerialUSB.print("mA uStep=");
    SerialUSB.print(driver.microsteps());
    SerialUSB.print(" SG=");
    SerialUSB.print(driver.SG_RESULT());

    // 에러 상태
    if (driver.ot())  SerialUSB.print(" [OVERTEMP]");
    if (driver.otpw()) SerialUSB.print(" [OTPW]");
    if (driver.s2ga()) SerialUSB.print(" [SHORT_A]");
    if (driver.s2gb()) SerialUSB.print(" [SHORT_B]");

    SerialUSB.println();
}

void printAllDriverStatus() {
    SerialUSB.println("=== TMC2209 Driver Status ===");
    printDriverStatus(driverM1, "M1");
    printDriverStatus(driverM2, "M2");
    printDriverStatus(driverM3, "M3");
    SerialUSB.println("=============================");
}

// ---------------------------------------------------------
// StallGuard (센서리스 호밍)
// ---------------------------------------------------------
void setStallGuard(TMC2209Stepper &driver, uint8_t threshold) {
    driver.SGTHRS(threshold);
}

uint16_t getStallGuardResult(TMC2209Stepper &driver) {
    return driver.SG_RESULT();
}

bool isStalled(TMC2209Stepper &driver) {
    // StallGuard 결과가 임계값 이하면 스톨 감지
    return (driver.SG_RESULT() < driver.SGTHRS() * 2);
}

// ---------------------------------------------------------
// 유틸리티
// ---------------------------------------------------------
void disableDriver(TMC2209Stepper &driver) {
    driver.toff(0);  // toff=0은 드라이버 비활성화
}

void enableDriver(TMC2209Stepper &driver) {
    driver.toff(5);  // toff>0은 드라이버 활성화
}
