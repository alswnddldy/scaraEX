// [Network.h]
// 시리얼 통신 및 메시지 파싱 관련 선언

#ifndef NETWORK_H
#define NETWORK_H

#include <Arduino.h>
#include "Config.h"
#include "Types.h"

// ---------------------------------------------------------
// 전역 변수 (extern)
// ---------------------------------------------------------
extern HardwareSerial Serial1;

extern int16_t iCH1, iCH2, iCH3, iCH4, iCH5, iCH6, iCH7, iCH8;
extern uint8_t mode;
extern uint8_t newMessage;
extern uint8_t MsgBuffer[];
extern bool enable_udp_output;

extern float trajectory_vector[][5];
extern uint8_t trajectory_num_points;
extern uint8_t trajectory_point;
extern bool trajectory_mode;

// ---------------------------------------------------------
// 함수 선언
// ---------------------------------------------------------
// 메시지 읽기
void MsgRead();
void USBMsgRead();

// 파라미터 추출
int16_t ExtractParamInt2b(uint8_t pos);

// 메시지 파싱
void ParseMsg(uint8_t interface);

#endif // NETWORK_H
