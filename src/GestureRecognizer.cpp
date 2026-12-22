#include "GestureRecognizer.h"

// 0 = quiet, 1 = accepted events, 2 = candidate/arbitration details.
#ifndef GESTURE_DIAGNOSTICS
#define GESTURE_DIAGNOSTICS 0
#endif

void GestureRecognizer::resetCandidates()
{
    thrustTracking = false;
    thrustPeakVelocity = 0.0f;
    accelTracking = false;
    accelRightDV = accelUpDV = 0.0f;
    accelSwipePending = false;
    pendingSwipeDirection = 0.0f;
    pendingSwipeDV = 0.0f;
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

void GestureRecognizer::update(const IMUData& imu,  const WandMotion& motion, float dt) {

    const uint32_t now = millis();
    if (dt <= 0.0f || dt > 0.1f) return;

    const float axialAccel = fabsf(motion.ax);
    const float lateralAccel = hypotf(motion.aRight, motion.aUp);
    const float gyroRate = hypotf(imu.gz, imu.gy);

    // Keep the original shared cooldown and settle-to-rearm behavior.
    if (lockedOut) {
        if (gyroRate < GYRO_SETTLE_RATE) {
            if (gyroSettledSinceMs == 0) gyroSettledSinceMs = now;
        } else {
            gyroSettledSinceMs = 0;
        }
        if (now - lockoutStartMs >= GESTURE_COOLDOWN_MS &&
            gyroSettledSinceMs != 0 &&
            now - gyroSettledSinceMs >= GYRO_SETTLE_MS &&
            lateralAccel < REARM_ACCEL && axialAccel < REARM_ACCEL) {
            lockedOut = false;
        }
        return;
    }

    // 1. Track all three candidates concurrently. A lateral acceleration
    // candidate must not prevent the start of a legitimate axial thrust.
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
        const float alongInitial = imu.gz * gyroInitialRight + imu.gy * gyroInitialUp;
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

    // Start thrust on the initial axial acceleration, not on braking.
    // The modest axial/lateral ratio rejects obviously sideways movements
    // but tolerates substantial lateral acceleration during hard thrusts.
    if (!thrustTracking && axialAccel >= THRUST_START_ACCEL && axialAccel >= THRUST_START_AXIAL_RATIO * lateralAccel) {
        thrustTracking = true;
        thrustDirection = (motion.ax >= 0.0f) ? 1 : -1;
        thrustStartMs = now;
        thrustPeakVelocity = 0.0f;
        #if GESTURE_DIAGNOSTICS >= 2
        Serial.printf("THRUST START dir=%s ax=%.2f lat=%.2f gyro=%.2f\n",
                      thrustDirection > 0 ? "IN" : "OUT",
                      motion.ax, lateralAccel, gyroRate);
        #endif
    }

    const float accelDV = hypotf(accelRightDV, accelUpDV);
    const float gyroAngle = hypotf(gyroRightAngle, gyroUpAngle);
    const bool gyroQualified = gyroTracking && gyroPeakRate >= GYRO_MIN_PEAK_RATE && gyroAngle >= GYRO_MIN_ANGLE;
    const bool accelComplete = accelTracking && now - accelStartMs >= SWIPE_ACCUMULATE_MS;
    const bool accelQualified = accelComplete && accelDV >= SWIPE_MIN_DELTA_V;

    // 2. A fully qualified rotational swipe wins. This is what prevents a
    // wrist flick (which can create axial acceleration at the IMU) from
    // turning into a false thrust. Use gyro direction, never accel direction.
    if (gyroQualified) {
        const float direction = atan2f(gyroUpAngle, gyroRightAngle);
        #if GESTURE_DIAGNOSTICS >= 1
        Serial.printf("SWIPE trigger=GYRO direction=GYRO heading=%.1f accelDV=%.3f gyroAngle=%.1f gyroPeak=%.2f\n",
                      direction * 180.0f / PI, accelDV,
                      gyroAngle * 180.0f / PI, gyroPeakRate);
        #endif
        emitGesture(WandGesture::Swipe, direction);
        lockout(now);
        return;
    }

    // 3. A qualifying acceleration swipe is held if a thrust is in progress.
    // Without a thrust candidate, it can be emitted immediately as before.
    if (accelComplete) {
        if (accelQualified) {
            if (!thrustTracking) {
                const float direction = atan2f(accelUpDV, accelRightDV);
                #if GESTURE_DIAGNOSTICS >= 1
                Serial.printf("SWIPE trigger=ACCEL direction=ACCEL heading=%.1f accelDV=%.3f gyroAngle=%.1f gyroPeak=%.2f\n",
                              direction * 180.0f / PI, accelDV,
                              gyroAngle * 180.0f / PI, gyroPeakRate);
                #endif
                emitGesture(WandGesture::Swipe, direction);
                lockout(now);
                return;
            }
            if (!accelSwipePending) {
                accelSwipePending = true;
                pendingSwipeDirection = atan2f(accelUpDV, accelRightDV);
                pendingSwipeDV = accelDV;
                #if GESTURE_DIAGNOSTICS >= 2
                Serial.printf("ACCEL SWIPE DEFERRED dV=%.3f (thrust candidate active)\n",
                              accelDV);
                #endif
            }
        } else {
            #if GESTURE_DIAGNOSTICS >= 2
            Serial.printf("ACCEL REJECT dV=%.3f\n", accelDV);
            #endif
        }
        accelTracking = false;
        accelRightDV = accelUpDV = 0.0f;
    }

    // 4. Confirm thrust at the onset of braking. We no longer cancel merely
    // because instantaneous gyro rate exceeds 2 rad/s: the user's hard
    // thrusts demonstrated that brief rotation is normal.
    if (thrustTracking) {
        const float directedVelocity = motion.vx * thrustDirection;
        const float directedAccel = motion.ax * thrustDirection;
        if (directedVelocity > thrustPeakVelocity)
            thrustPeakVelocity = directedVelocity;

        if (directedAccel < 0.0f) {
            if (thrustPeakVelocity >= THRUST_MIN_PEAK_VELOCITY) {
                const WandGesture gesture = thrustDirection > 0
                    ? WandGesture::ThrustIn : WandGesture::ThrustOut;
                #if GESTURE_DIAGNOSTICS >= 1
                Serial.printf("THRUST %s peakV=%.3f gyroRate=%.2f gyroAngle=%.1f deferredSwipe=%d\n",
                              thrustDirection > 0 ? "IN" : "OUT",
                              thrustPeakVelocity, gyroRate,
                              gyroAngle * 180.0f / PI,
                              accelSwipePending ? 1 : 0);
                #endif
                emitGesture(gesture);
                lockout(now);
                return;
            }
            #if GESTURE_DIAGNOSTICS >= 2
            Serial.printf("THRUST REJECT peakV=%.3f\n", thrustPeakVelocity);
            #endif
            thrustTracking = false;
        } else if (now - thrustStartMs >= THRUST_MAX_THRUST_MS) {
            #if GESTURE_DIAGNOSTICS >= 2
            Serial.printf("THRUST TIMEOUT peakV=%.3f\n", thrustPeakVelocity);
            #endif
            thrustTracking = false;
        }
    }

    // A deferred accel swipe gets a chance if the competing thrust fails.
    // Do not silently discard a real translation swipe.
    if (!thrustTracking && accelSwipePending) {
        #if GESTURE_DIAGNOSTICS >= 1
        Serial.printf("SWIPE trigger=ACCEL direction=ACCEL heading=%.1f accelDV=%.3f (deferred)\n",
                      pendingSwipeDirection * 180.0f / PI, pendingSwipeDV);
        #endif
        emitGesture(WandGesture::Swipe, pendingSwipeDirection);
        lockout(now);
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
