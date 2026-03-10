// [Types.h]
// 구조체 및 타입 정의

#ifndef TYPES_H
#define TYPES_H

#include <stdint.h>

// ---------------------------------------------------------
// 모터 상태 구조체
// ---------------------------------------------------------
struct MotorState {
    volatile int32_t position;      // 현재 위치 (스텝)
    int32_t targetPosition;         // 목표 위치
    int16_t speed;                  // 현재 속도
    int16_t targetSpeed;            // 목표 속도
    int16_t configSpeed;            // 설정 최대 속도
    int16_t acceleration;           // 현재 가속도
    int16_t configAcceleration;     // 설정 가속도
    float targetAcceleration;       // 목표 가속도
    int8_t direction;               // 방향 (-1, 0, 1)
    bool stopping;                  // 정지 중 플래그
};

// ---------------------------------------------------------
// 로봇 상태 구조체
// ---------------------------------------------------------
struct RobotState {
    float targetAngleA1;            // 목표 각도 A1 (도)
    float targetAngleA2;            // 목표 각도 A2 (도)
    float currentX;                 // 현재 X 좌표 (mm)
    float currentY;                 // 현재 Y 좌표 (mm)
    float currentZ;                 // 현재 Z 좌표 (mm)
    bool working;                   // 동작 중 플래그
    uint8_t mode;                   // 현재 모드
};

// ---------------------------------------------------------
// 통신 상태 구조체
// ---------------------------------------------------------
struct CommState {
    uint8_t msgBuffer[20];          // 메시지 버퍼
    int16_t channels[8];            // 채널 값 (iCH1~iCH8)
    uint8_t newMessage;             // 새 메시지 플래그
    bool enableUdpOutput;           // UDP 출력 활성화
};

// ---------------------------------------------------------
// 궤적 구조체
// ---------------------------------------------------------
struct Trajectory {
    float points[101][5];           // 궤적 포인트 [x, y, z, servo1, servo2]
    uint8_t numPoints;              // 총 포인트 수
    uint8_t currentPoint;           // 현재 포인트
    bool active;                    // 궤적 모드 활성화
};

// ---------------------------------------------------------
// 좌표 구조체
// ---------------------------------------------------------
struct Point2D {
    float x;
    float y;
};

struct Point3D {
    float x;
    float y;
    float z;
};

struct JointAngles {
    float a1;   // 첫 번째 관절 각도 (도)
    float a2;   // 두 번째 관절 각도 (도)
};

#endif // TYPES_H
