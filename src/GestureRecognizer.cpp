#include "GestureRecognizer.h"

// 0 = quiet, 1 = accepted events, 2 = candidate/rejection detail.
#ifndef GESTURE_DIAGNOSTICS
#define GESTURE_DIAGNOSTICS 2
#endif

void GestureRecognizer::resetCandidates()
{
    thrustTracking = false;
    thrustPeakVelocity = 0.0f;
    accelTracking = false;
    accelRightDV = accelUpDV = 0.0f;
    gyroTracking = false;
    gyroRightAngle = gyroUpAngle = 0.0f;
    gyroPeakRate = 0.0f;
}

void GestureRecognizer::lockout(uint32_t now)
{
    resetCandidates();
    lockedOut = true;
    lockoutStartMs = now;
    gyroSettledSinceMs = 0;
}

void GestureRecognizer::update(const IMUData& imu, const WandPose& pose,
                               const WandMotion& motion, float dt)
{
    (void)pose;
    const uint32_t now = millis();
    if (dt <= 0.0f || dt > 0.1f) return; // skip invalid/stalled samples

    const float lateralAccel = hypotf(motion.aRight, motion.aUp);
    const float gyroRate = hypotf(imu.gz, imu.gy);
    const bool gyroQuiet = gyroRate < GYRO_SETTLE_RATE;

    // Shared lockout: a return stroke must settle before another gesture.
    if (lockedOut) {
        if (gyroQuiet) {
            if (gyroSettledSinceMs == 0) gyroSettledSinceMs = now;
        } else {
            gyroSettledSinceMs = 0;
        }
        if (now - lockoutStartMs >= GESTURE_COOLDOWN_MS &&
            gyroSettledSinceMs != 0 &&
            now - gyroSettledSinceMs >= GYRO_SETTLE_MS &&
            lateralAccel < REARM_ACCEL &&
            fabsf(motion.ax) < REARM_ACCEL) {
            lockedOut = false;
        }
        return;
    }

    // 1. Acceleration candidate: capture translation continuously so its
    // direction is available if the gyro qualifies first.
    if (!accelTracking) {
        if (lateralAccel >= SWIPE_START_ACCEL) {
            accelTracking = true;
            accelStartMs = now;
            accelRightDV = motion.aRight * dt;
            accelUpDV = motion.aUp * dt;
        }
    } else {
        accelRightDV += motion.aRight * dt;
        accelUpDV += motion.aUp * dt;
    }

    // 2. Gyro candidate: integrate BOTH axes for arbitrary swipe direction.
    // Keep the initial direction so a strong reversal cannot accumulate into
    // a spurious second gesture or produce a misleading final heading.
    if (!gyroTracking) {
        if (gyroRate >= GYRO_START_RATE) {
            gyroTracking = true;
            gyroStartMs = now;
            gyroPeakRate = gyroRate;
            gyroInitialRight = imu.gz / gyroRate;
            gyroInitialUp = imu.gy / gyroRate;
            gyroRightAngle = imu.gz * dt;
            gyroUpAngle = imu.gy * dt;
#if GESTURE_DIAGNOSTICS >= 2
            Serial.printf("GYRO START rate=%.2f heading=%.1f\n",
                          gyroRate, atan2f(imu.gy, imu.gz) * 180.0f / PI);
#endif
        }
    } else {
        if (gyroRate > gyroPeakRate) gyroPeakRate = gyroRate;
        const float alongInitial = imu.gz * gyroInitialRight +
                                   imu.gy * gyroInitialUp;
        if (alongInitial < -GYRO_SETTLE_RATE) {
#if GESTURE_DIAGNOSTICS >= 2
            Serial.println("GYRO REJECT reversal");
#endif
            gyroTracking = false;
        } else {
            gyroRightAngle += imu.gz * dt;
            gyroUpAngle += imu.gy * dt;
            if (now - gyroStartMs >= GYRO_MAX_TIME_MS) {
#if GESTURE_DIAGNOSTICS >= 2
                Serial.printf("GYRO REJECT timeout peak=%.2f angle=%.1f\n",
                              gyroPeakRate,
                              hypotf(gyroRightAngle, gyroUpAngle) * 180.0f / PI);
#endif
                gyroTracking = false;
            }
        }
    }

    const float accelDV = hypotf(accelRightDV, accelUpDV);
    const float gyroAngle = hypotf(gyroRightAngle, gyroUpAngle);
    const bool gyroQualified = gyroTracking &&
        gyroPeakRate >= GYRO_MIN_PEAK_RATE && gyroAngle >= GYRO_MIN_ANGLE;
    const bool accelComplete = accelTracking &&
        now - accelStartMs >= SWIPE_ACCUMULATE_MS;
    const bool accelQualified = accelComplete && accelDV >= SWIPE_MIN_DELTA_V;

    // 3. Swipe has precedence. Prefer a strong accel direction; otherwise
    // use the two-axis gyro direction. Emit only one shared swipe event.
    if (gyroQualified || accelQualified) {
        // If both gyro and accelerometer see the gesture, give priority to the gyro as it more correctly
        // comprehends "wrist-flick" movement direction (which is rotational)
        const bool useAccel = !gyroQualified;
        const float direction = useAccel
            ? atan2f(accelUpDV, accelRightDV)
            : atan2f(gyroUpAngle, gyroRightAngle);
#if GESTURE_DIAGNOSTICS >= 1
        Serial.printf("SWIPE trigger=%s direction=%s heading=%.1f accelDV=%.3f gyroAngle=%.1f gyroPeak=%.2f\n",
                      gyroQualified ? "GYRO" : "ACCEL",
                      useAccel ? "ACCEL" : "GYRO",
                      direction * 180.0f / PI, accelDV,
                      gyroAngle * 180.0f / PI, gyroPeakRate);
#endif
        emitGesture(WandGesture::Swipe, direction);
        lockout(now);
        return;
    }

    // Expired accel candidates must not hold the recognizer hostage.
    if (accelComplete) {
#if GESTURE_DIAGNOSTICS >= 2
        Serial.printf("ACCEL REJECT dV=%.3f\n", accelDV);
#endif
        accelTracking = false;
        accelRightDV = accelUpDV = 0.0f;
    }

    // 4. Thrust is allowed only when rotation is modest. Cancel a pending
    // thrust if rotation becomes strong, including after thrust onset.
    if (gyroRate >= THRUST_MAX_LATERAL_GYRO) {
        if (thrustTracking) {
#if GESTURE_DIAGNOSTICS >= 2
            Serial.println("THRUST CANCEL rotation");
#endif
            thrustTracking = false;
        }
        return;
    }

    if (!thrustTracking) {
        if (fabsf(motion.ax) >= THRUST_START_ACCEL &&
            lateralAccel < SWIPE_START_ACCEL && !accelTracking) {
            thrustTracking = true;
            thrustDirection = (motion.ax >= 0.0f) ? 1 : -1;
            thrustStartMs = now;
            thrustPeakVelocity = 0.0f;
        }
        return;
    }

    const float directedVelocity = motion.vx * thrustDirection;
    const float directedAccel = motion.ax * thrustDirection;
    if (directedVelocity > thrustPeakVelocity)
        thrustPeakVelocity = directedVelocity;

    if (directedAccel < 0.0f) {
        if (thrustPeakVelocity >= THRUST_MIN_PEAK_VELOCITY) {
            const WandGesture gesture = (thrustDirection > 0)
                ? WandGesture::ThrustIn : WandGesture::ThrustOut;
#if GESTURE_DIAGNOSTICS >= 1
            Serial.printf("THRUST %s peakV=%.3f gyroRate=%.2f\n",
                          thrustDirection > 0 ? "IN" : "OUT",
                          thrustPeakVelocity, gyroRate);
#endif
            emitGesture(gesture);
            lockout(now);
        } else {
            thrustTracking = false;
        }
    } else if (now - thrustStartMs >= THRUST_MAX_THRUST_MS) {
        thrustTracking = false;
    }
}

bool GestureRecognizer::eventAvailable() const
{
    return event.gesture != WandGesture::None;
}

void GestureRecognizer::emitGesture(WandGesture gesture, float direction)
{
    static uint32_t eventSequence = 0;
    event.gesture = gesture;
    event.eventSequence = ++eventSequence;
    event.eventTimestampMs = millis();
    event.swipeDirection = direction;
}
