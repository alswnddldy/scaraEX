// [Kinematics.cpp]
// SCARA 로봇 기구학 (Forward/Inverse Kinematics) 구현

#include <Arduino.h>
#include <math.h>
#include "Kinematics.h"
#include "Robot.h"

// ---------------------------------------------------------
// 정기구학 (Forward Kinematics)
// ---------------------------------------------------------
void forwardKinematics(float a1_deg, float a2_deg, float &x_out, float &y_out) {
    float a1 = a1_deg * DEG2RAD;
    float a2 = a2_deg * DEG2RAD;

    x_out = -(ROBOT_ARM1_LENGTH * sin(a1) + ROBOT_ARM2_LENGTH * sin(a1 + a2));
    y_out = ROBOT_ARM1_LENGTH * cos(a1) + ROBOT_ARM2_LENGTH * cos(a1 + a2);
}

Point2D forwardKinematics(const JointAngles &angles) {
    Point2D result;
    forwardKinematics(angles.a1, angles.a2, result.x, result.y);
    return result;
}

// ---------------------------------------------------------
// 역기구학 (Inverse Kinematics)
// ---------------------------------------------------------
bool inverseKinematics(float x, float y, float &a1_out, float &a2_out, bool elbow_up) {
    float L1 = ROBOT_ARM1_LENGTH;
    float L2 = ROBOT_ARM2_LENGTH;

    // 거리 계산
    float dist_sq = x * x + y * y;
    float dist = sqrt(dist_sq);

    // 도달 가능 범위 체크
    float max_reach = L1 + L2;
    float min_reach = fabs(L1 - L2);

    if (dist > max_reach || dist < min_reach) {
        if (dist > max_reach) {
            // 최대 거리로 스케일링
            float scale = (max_reach - 0.1f) / dist;
            x *= scale;
            y *= scale;
            dist_sq = x * x + y * y;
        } else if (dist < min_reach) {
            return false; // 너무 가까움
        }
    }

    // 코사인 법칙으로 a2 계산
    float cos_a2 = (dist_sq - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    cos_a2 = constrain(cos_a2, -1.0f, 1.0f);

    float sin_a2 = sqrt(1.0f - cos_a2 * cos_a2);
    if (!elbow_up) sin_a2 = -sin_a2;

    float a2 = atan2(sin_a2, cos_a2);

    // a1 계산
    float k1 = L1 + L2 * cos_a2;
    float k2 = L2 * sin_a2;
    float a1 = atan2(-x, y) - atan2(k2, k1);

    // 라디안 -> 도 변환
    a1_out = a1 * RAD2DEG;
    a2_out = a2 * RAD2DEG;

    // 각도 제한 체크
    if (a1_out < ROBOT_MIN_A1 || a1_out > ROBOT_MAX_A1) {
        return false;
    }

    return true;
}

bool inverseKinematics(float x, float y, float &a1_out, float &a2_out) {
    return inverseKinematics(x, y, a1_out, a2_out, true);
}

bool inverseKinematics(const Point2D &target, JointAngles &angles_out, bool elbow_up) {
    return inverseKinematics(target.x, target.y, angles_out.a1, angles_out.a2, elbow_up);
}

// ---------------------------------------------------------
// 로봇 이동 명령
// ---------------------------------------------------------
bool setXY(float x, float y) {
    float a1, a2;
    if (inverseKinematics(x, y, a1, a2)) {
        setAxis_1_2(a1, a2);
        return true;
    }
    return false;
}

bool setXYZ(float x, float y, float z) {
    if (setXY(x, y)) {
        setAxis3(z);
        return true;
    }
    return false;
}

// ---------------------------------------------------------
// 현재 위치 조회
// ---------------------------------------------------------
void getCurrentXY(float &x_out, float &y_out) {
    float a1 = position_M1 / M1_AXIS_STEPS_PER_UNIT;
    float a2 = position_M2 / M2_AXIS_STEPS_PER_UNIT - a1 * AXIS2_AXIS1_CORRECTION;
    forwardKinematics(a1, a2, x_out, y_out);
}

Point2D getCurrentPosition() {
    Point2D pos;
    getCurrentXY(pos.x, pos.y);
    return pos;
}

// ---------------------------------------------------------
// 유틸리티
// ---------------------------------------------------------
bool isReachable(float x, float y) {
    float dist = sqrt(x * x + y * y);
    return (dist >= getMinReach() && dist <= getMaxReach());
}

float getMaxReach() {
    return ROBOT_ARM1_LENGTH + ROBOT_ARM2_LENGTH;
}

float getMinReach() {
    return fabs(ROBOT_ARM1_LENGTH - ROBOT_ARM2_LENGTH);
}
