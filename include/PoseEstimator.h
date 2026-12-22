
#pragma once
#include <Arduino.h>
#include "Globals.h"

struct WandPose {
    float roll;
    float pitch;
    float yaw;
};

class PoseEstimator {
public:
    void update(const IMUData &imu, float dt);
    const WandPose &getPose() const;
    void setYaw(float yaw);

private:
    WandPose pose{};
    bool initialized = false;

};