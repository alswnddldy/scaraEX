// [Kinematics.h]
// SCARA 로봇 기구학 관련 선언

#ifndef KINEMATICS_H
#define KINEMATICS_H

#include "Config.h"
#include "Types.h"

// ---------------------------------------------------------
// 정기구학 (Forward Kinematics)
// ---------------------------------------------------------
// 관절 각도 -> 엔드이펙터 위치
void forwardKinematics(float a1_deg, float a2_deg, float &x_out, float &y_out);

// 구조체 버전
Point2D forwardKinematics(const JointAngles &angles);

// ---------------------------------------------------------
// 역기구학 (Inverse Kinematics)
// ---------------------------------------------------------
// 엔드이펙터 위치 -> 관절 각도
// 반환값: true=성공, false=도달 불가능
bool inverseKinematics(float x, float y, float &a1_out, float &a2_out, bool elbow_up);
bool inverseKinematics(float x, float y, float &a1_out, float &a2_out);

// 구조체 버전
bool inverseKinematics(const Point2D &target, JointAngles &angles_out, bool elbow_up = true);

// ---------------------------------------------------------
// 로봇 이동 명령
// ---------------------------------------------------------
// X, Y 좌표로 이동 (역기구학 적용)
bool setXY(float x, float y);

// X, Y, Z 좌표로 이동
bool setXYZ(float x, float y, float z);

// ---------------------------------------------------------
// 현재 위치 조회
// ---------------------------------------------------------
void getCurrentXY(float &x_out, float &y_out);
Point2D getCurrentPosition();

// ---------------------------------------------------------
// 유틸리티
// ---------------------------------------------------------
// 도달 가능 여부 확인
bool isReachable(float x, float y);

// 작업 영역 범위
float getMaxReach();
float getMinReach();

#endif // KINEMATICS_H
