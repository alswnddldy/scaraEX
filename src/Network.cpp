// [Network.cpp]
// 시리얼 통신 및 메시지 파싱 구현

#include <Arduino.h>
#include "Network.h"
#include "Robot.h"
#include "Kinematics.h"

#ifndef SerialUSB
    #define SerialUSB Serial
#endif

// ---------------------------------------------------------
// 파라미터 추출 (Big Endian)
// ---------------------------------------------------------
int16_t ExtractParamInt2b(uint8_t pos) {
    union {
        unsigned char Buff[2];
        int16_t d;
    } u;
    u.Buff[0] = MsgBuffer[pos + 1];
    u.Buff[1] = MsgBuffer[pos];
    return u.d;
}

// ---------------------------------------------------------
// 메시지 파싱
// ---------------------------------------------------------
void ParseMsg(uint8_t interface) {
    // 헤더 확인 (JJ)
    if (MsgBuffer[0] != 'J' || MsgBuffer[1] != 'J') return;

    // 1. JJAH: Hello (연결 확인)
    if (MsgBuffer[2] == 'A' && MsgBuffer[3] == 'H') {
        SerialUSB.println("->MSG: JJAH: HELLO!");
        if (interface == 1) enable_udp_output = true;
    }

    // 2. JJAM: Manual (관절 각도 제어)
    else if (MsgBuffer[2] == 'A' && MsgBuffer[3] == 'M') {
        iCH1 = ExtractParamInt2b(4);
        iCH2 = ExtractParamInt2b(6);
        iCH3 = ExtractParamInt2b(8);
        iCH4 = ExtractParamInt2b(10);
        iCH5 = ExtractParamInt2b(12);

        mode = 1;
        newMessage = 1;
        working = true;

        SerialUSB.print("->MSG: JJAM: A1=");
        SerialUSB.println(iCH1);
    }

    // 3. JJAP: Position (XYZ 좌표 제어)
    else if (MsgBuffer[2] == 'A' && MsgBuffer[3] == 'P') {
        int16_t posX = ExtractParamInt2b(4);
        int16_t posY = ExtractParamInt2b(6);
        int16_t posZ = ExtractParamInt2b(8);
        iCH4 = ExtractParamInt2b(10);
        iCH5 = ExtractParamInt2b(12);

        mode = 2;
        newMessage = 1;
        working = true;

        float x_mm = posX / 100.0f;
        float y_mm = posY / 100.0f;
        float z_mm = posZ / 100.0f;

        if (setXYZ(x_mm, y_mm, z_mm)) {
            SerialUSB.print("->MSG: JJAP: X=");
            SerialUSB.print(x_mm);
            SerialUSB.print(" Y=");
            SerialUSB.print(y_mm);
            SerialUSB.print(" Z=");
            SerialUSB.println(z_mm);
        } else {
            SerialUSB.println("->MSG: JJAP: Position unreachable!");
        }
        setSpeedAcc();
    }

    // 4. JJHO: Homing (조건부 안전 상승 적용)
    else if (MsgBuffer[2] == 'H' && MsgBuffer[3] == 'O') {
        
        // 어떤 축을 호밍하려는지 확인 (4번째 바이트)
        int16_t targetAxis = ExtractParamInt2b(4); 

        // [조건부 안전 상승]
        // 전체 호밍(0)이거나, X축(1) 호밍일 때만 Z축을 먼저 듭니다.
        // Y축(2)이나 Z축(3)일 때는 건너뜁니다.
        if (targetAxis == 0 || targetAxis == 1) {
            safetyZLift(); 
        }

        if (targetAxis == 1 || targetAxis == 2 || targetAxis == 3) {
            // 개별 축 호밍
            SerialUSB.print("->MSG: JJHO: Homing Single Axis "); 
            SerialUSB.println(targetAxis);
            homeAxis(targetAxis);
        } else {
            // 0이거나 값이 없으면 전체 시퀀스 실행
            SerialUSB.println("->MSG: JJHO: Starting Full Sequence...");
            runHomingSequence();
        }
        SerialUSB.println("->MSG: JJHO: Command Finished!");
    }
}

// ---------------------------------------------------------
// 시리얼 메시지 읽기
// ---------------------------------------------------------
void USBMsgRead() {
    while (SerialUSB.available() > 0) {
        for (int i = 0; i < (MSGMAXLEN - 1); i++) {
            MsgBuffer[i] = MsgBuffer[i + 1];
        }
        MsgBuffer[MSGMAXLEN - 1] = SerialUSB.read();
        ParseMsg(0);
    }
}

void MsgRead() {
    while (Serial1.available() > 0) {
        for (int i = 0; i < (MSGMAXLEN - 1); i++) {
            MsgBuffer[i] = MsgBuffer[i + 1];
        }
        MsgBuffer[MSGMAXLEN - 1] = Serial1.read();
        ParseMsg(1);
    }
}