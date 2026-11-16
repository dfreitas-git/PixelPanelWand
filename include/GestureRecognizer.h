#pragma once

#include <Arduino.h>
#include "Globals.h"
#include "WandProtocol.h"
#include "WandIMU.h"
#include "PoseEstimator.h"
#include "MotionEstimator.h"

class GestureRecognizer {
public:
    void update(const IMUData& imu, const WandPose& pose,
                const WandMotion& motion, float dt);
    bool eventAvailable() const;
    const GestureEvent& getEvent() const { return event; }

private:
    // All thresholds are initial tuning values, not calibrated constants.
    const float REARM_ACCEL = 0.5f;
    //dlf const float THRUST_START_ACCEL = 3.0f;
    const float THRUST_START_ACCEL = 1.5f;
    const float THRUST_MIN_PEAK_VELOCITY = 0.15f;
    const uint32_t THRUST_MAX_THRUST_MS = 500;

    const float SWIPE_START_ACCEL = 1.5f;
    const float SWIPE_MIN_DELTA_V = 0.4f;
    const float ACCEL_DIRECTION_MIN_DV = 0.25f;
    const uint32_t SWIPE_ACCUMULATE_MS = 120;

    const float GYRO_START_RATE = 1.5f;      // rad/s, YZ vector
    const float GYRO_MIN_PEAK_RATE = 3.5f;   // rad/s
    const float GYRO_MIN_ANGLE = 0.35f;      // rad (~20 degrees)
    const float GYRO_SETTLE_RATE = 0.5f;     // rad/s
    const uint32_t GYRO_MAX_TIME_MS = 250;
    const uint32_t GYRO_SETTLE_MS = 100;

    // Rotation can invalidate a thrust even before a swipe qualifies.
    const float THRUST_MAX_LATERAL_GYRO = 2.0f; // rad/s
    const uint32_t GESTURE_COOLDOWN_MS = 300;

    GestureEvent event{};

    bool thrustTracking = false;
    int8_t thrustDirection = 0;
    float thrustPeakVelocity = 0.0f;
    uint32_t thrustStartMs = 0;

    bool accelTracking = false;
    uint32_t accelStartMs = 0;
    float accelRightDV = 0.0f;
    float accelUpDV = 0.0f;

    bool gyroTracking = false;
    uint32_t gyroStartMs = 0;
    float gyroRightAngle = 0.0f;
    float gyroUpAngle = 0.0f;
    float gyroPeakRate = 0.0f;
    float gyroInitialRight = 0.0f;
    float gyroInitialUp = 0.0f;

    bool lockedOut = false;
    uint32_t lockoutStartMs = 0;
    uint32_t gyroSettledSinceMs = 0;

    void resetCandidates();
    void lockout(uint32_t now);
    void emitGesture(WandGesture gesture, float direction = 0.0f);
};
