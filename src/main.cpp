
//  PixelPanelWand:  ESP32 code written in the Arduino PlatformIO IDE.


#include <Arduino.h>
#include <Wire.h>
#include "Globals.h"
#include <WiFi.h>
#include "WandIMU.h"
#include "PoseEstimator.h"
#include "MotionEstimator.h"
#include "WandRadio.h"
#include "GestureRecognizer.h"
#include "Wand.h"
#include "WandProtocol.h"
#include "ClickButton.h"
#include "OutgoingEvents.h"

// Class Instances 
Wand wand;
ClickButton clickButton(BUTTON_PIN);
OutgoingEvents outgoingEvents;
WandIMU wandIMU(Wire, 0x68);
PoseEstimator poseEstimator;
MotionEstimator motionEstimator;
GestureRecognizer gestureRecognizer;
WandRadio wandRadio;

// Prototypes
bool calibrationRequestedAtBoot();

// For ESP-NOW
uint32_t lastRadioUs = 0;
uint32_t packetSequence = 0;

uint32_t lastUpdateUs = 0;
uint32_t lastImuReadMs = 0;
uint32_t lastPrintMs = 0;
bool poseUpdated = false;

// Used for synchronization between Wand and Panel
uint32_t sessionId;

void setup()
{
    #if ENABLE_SERIAL_DEBUG
    Serial.begin(115200);

    // Wait for USB serial connection (min 2 seconds, max 5) so serial prints show up...
    while ((!Serial || millis() < 2000) && millis() < 5000) {
        delay(10);
    }

    Serial.println();
    Serial.println(F("PixelPanel Wand"));
    #else
    delay(100);  // Leave 100ms for power supplies to stabilize
    #endif

    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // Set up the wand tip RGB LED 
    ledcSetup(RED_CHANNEL, 4000, 8);       // Set channel to 4 kHz, 8-bit resolution
    ledcSetup(GREEN_CHANNEL, 4000, 8);     
    ledcSetup(BLUE_CHANNEL, 4000, 8);       
    ledcAttachPin(led_red, RED_CHANNEL); 
    ledcAttachPin(led_green, GREEN_CHANNEL); 
    ledcAttachPin(led_blue, BLUE_CHANNEL); 

    // Turn off LED to minimize boot up current
    wand.setLED(0,0,0);

    // Set up ESP-NOW
    if (!wandRadio.begin(PANEL_MAC)) {
        #if ENABLE_SERIAL_DEBUG
        Serial.println(F("Fatal ESP-NOW initialization error."));
        #endif
        while (true) {
            wand.setLED(0,0,0);
            delay(1000);
            wand.setLED(255,150,0);  // flash yellow
            delay(1000);
        }
    }

    bool doAccelCalibration = calibrationRequestedAtBoot();

    if (!wandIMU.begin()) {
        #if ENABLE_SERIAL_DEBUG
        Serial.println(F("Fatal IMU error."));
        #endif
        while (true) {
            wand.setLED(0,0,0);
            delay(1000);
            wand.setLED(128,0,0);  // flash red
            delay(1000);
        }
    }

    // Display constant RED during cal
    wand.setLED(128,0,0);

    if (doAccelCalibration) {
        wandIMU.runAccelCalibration(BUTTON_PIN);
    }

    // Always run the gyro calibration on boot-up
    wandIMU.gyroCalStart = millis();

    // Create a sessionID that will be monitored by the PixePanel to be sure both
    // are running from the same start (i.e. that one didn't get re-booted)
    sessionId = esp_random();
    // Start click detection after the boot calibration button handling.
    // Also initialized on the first normal loop below, after gyro calibration.

    Wire.beginTransmission(0x68);
    Wire.write(0x19);  // SMPLRT_DIV
    Wire.endTransmission(false);

    Wire.requestFrom((uint8_t)0x68, (uint8_t)1);
    if (Wire.available()) {
        uint8_t divider = Wire.read();
        #if ENABLE_SERIAL_DEBUG
        Serial.printf("MPU9250 SMPLRT_DIV = %u\n", divider);
        #endif
    }
}



void loop() {
    IMUData imu;

    // First calibrate the gyro before doing the regular loop operations
    if (!wandIMU.gyroCalDone) {
        wandIMU.runGyroCalibration();
        delay(10);
        return;
    }

    // Only initialize the click detector after calibration is finished.
    static bool clickDetectorReady = false;
    if (!clickDetectorReady) {
        clickButton.begin();
        clickDetectorReady = true;
    }

    const ButtonClick click = clickButton.update();

    if (click == ButtonClick::Single) {
        uint32_t now = millis();
        bool queued = outgoingEvents.enqueue(WandGesture::ButtonSingle, now);
        #if ENABLE_SERIAL_DEBUG
        if (DEBUG_PRINT == 4) {
            Serial.printf("%lu QUEUE: ButtonSingle %s\n", now, queued ? "OK" : "FULL");
        }
        #endif
    } else if (click == ButtonClick::Double) {
        uint32_t now = millis();
        bool queued = outgoingEvents.enqueue(WandGesture::ButtonDouble, now);
        #if ENABLE_SERIAL_DEBUG
        if (DEBUG_PRINT == 4) {
            Serial.printf("%lu QUEUE: ButtonDouble %s\n", now, queued ? "OK" : "FULL");
        }
        #endif
    }

    if (wand.getFlashingState()) {
        wand.updateLED();
    } else {
        // No wand-owned Panel/Scene mode in the new UI.
        wand.setLED(0, 0, 35);
    }

    // debug array to hold gyro results 
    #if MONITOR_GYRO
    static float gyroResX[200];
    static float gyroResY[200];
    static float gyroResZ[200];
    static float gyroResDt[200];
    static int gyroResIndex = 0;
    static bool logGyro = false;
    #endif

    if (millis() - lastImuReadMs >= IMU_READ_INTERVAL_MS) {
        WandPacket wandPacket{};
        if (wandIMU.read(imu)) {

            uint32_t nowUs = micros();
            if (lastUpdateUs != 0) {
                float dt = (nowUs - lastUpdateUs) * 1.0e-6f;

                // store gyro results
                #if MONITOR_GYRO
                if(logGyro && gyroResIndex < 200) {
                    gyroResX[gyroResIndex] = imu.gx;
                    gyroResY[gyroResIndex] = imu.gy;
                    gyroResZ[gyroResIndex] = imu.gz;
                    gyroResDt[gyroResIndex] = dt*1000;   //in mS
                    gyroResIndex++;
                }
                #endif

                poseEstimator.update(imu, dt);
                poseUpdated = true;

                const WandPose &pose = poseEstimator.getPose();
                motionEstimator.update(imu,pose,dt);

                const WandMotion &motion = motionEstimator.getMotion();
                gestureRecognizer.update(imu,motion,dt);

                static uint32_t lastRecognizedSequence = 0;
                const GestureEvent& event = gestureRecognizer.getEvent();
                if (event.eventSequence != 0 &&
                    event.eventSequence != lastRecognizedSequence) {
                    lastRecognizedSequence = event.eventSequence;
                    outgoingEvents.enqueue(event.gesture, event.eventTimestampMs,
                                           event.swipeDirection);

                    switch (event.gesture) {
                        case WandGesture::ThrustIn:
                            wand.setFlashingLED(1,250,0,128,0);

                            // start gyro logging
                            #if MONITOR_GYRO
                            logGyro = true;
                            #if ENABLE_SERIAL_DEBUG
                            Serial.println("Start Gyro Logging");
                            #endif
                            #endif
                            break;
                        case WandGesture::ThrustOut:
                            wand.setFlashingLED(2,250,0,128,0);
                            break;
                        default: break;
                    }
                }

            }
            lastUpdateUs = nowUs;
    
    
            // Send ESP-NOW packet at its own time interval
            if (nowUs - lastRadioUs >= RADIO_INTERVAL_US) {
            
                lastRadioUs += RADIO_INTERVAL_US;
            
                const WandPose &pose = poseEstimator.getPose();
                const WandMotion &motion = motionEstimator.getMotion();
            
                wandPacket.magic = WAND_PROTOCOL_MAGIC;
                wandPacket.version = WAND_PROTOCOL_VERSION;
                wandPacket.sessionId = sessionId;
                wandPacket.packetSequence = packetSequence++;
                wandPacket.packetTimestampMs = millis();
                wandPacket.mode = WandMode::Scene; // Legacy protocol field, ignored by panel

                // Get the pose parameters
                wandPacket.roll  = pose.roll;
                wandPacket.pitch = pose.pitch;
                wandPacket.yaw   = pose.yaw;
            
                wandPacket.gx = imu.gx;
                wandPacket.gy = imu.gy;
                wandPacket.gz = imu.gz;
            
                wandPacket.vx = motion.vx;
                wandPacket.vy = motion.vy;
                wandPacket.vz = motion.vz;

                // Publish motion and button events from one sequence stream.
                // All fields are initialized on each radio packet.
                outgoingEvents.fill(wandPacket);
                if (!wandRadio.send(wandPacket)) {
                    wand.setFlashingLED(1,250,200,0,128);  // Flash Purple if we lose a packet
                } else {
                    outgoingEvents.acceptedForTransmission();
                }
            }
    
            // Debug printing - once a second so we don't fill the serial monitor too quickly
            // or full 50hz if pushing the button (not debounced)
            #if ENABLE_SERIAL_DEBUG
            if ((digitalRead(BUTTON_PIN) == 0 && DEBUG_PRINT == 2) || (DEBUG_PRINT == 1 && poseUpdated && millis() - lastPrintMs >= 1000)) {
                lastPrintMs = millis();
    
                const WandPose &pose = poseEstimator.getPose();
                const WandMotion &motion = motionEstimator.getMotion();

                Serial.print(F("Roll: "));
                Serial.print(pose.roll * 180.0f / PI, 3);
    
                Serial.print(F("  Pitch: "));
                Serial.print(pose.pitch * 180.0f / PI, 3);
    
                Serial.print(F("  Yaw: "));
                Serial.println(pose.yaw * 180.0f / PI, 3);
    
                Serial.print(F("MotionY: "));
                Serial.print(motion.ay, 3);
    
                Serial.print(F("  MotionX: "));
                Serial.print(motion.ax, 3);
    
                Serial.print(F("  MotionZ: "));
                Serial.println(motion.az, 3);
    
                Serial.print(F("aRight: "));
                Serial.print(motion.aRight, 3);
    
                Serial.print(F(" aUp: "));
                Serial.println(motion.aUp, 3);
    
                Serial.print(F("VelocityY: "));
                Serial.print(motion.vy, 3);
    
                Serial.print(F("  VelocityX: "));
                Serial.print(motion.vx, 3);
    
                Serial.print(F("  VelocityZ: "));
                Serial.println(motion.vz, 3);
                
                Serial.print(F("GyroY: "));
                Serial.print(imu.gy, 3);
    
                Serial.print(F(" GyroX: "));
                Serial.print(imu.gx, 3);
    
                Serial.print(F(" GyroZ: "));
                Serial.println(imu.gz, 3);
    
                
                Serial.print(F("accelPitch: "));
                Serial.println(accelPitch);
                Serial.print(F("predictedPitch: "));
                Serial.println(predictedPitch);
                Serial.print(F("accelRollTrust: "));
                Serial.println(accelRollTrust);
                Serial.print(F("accelPitchTrust: "));
                Serial.println(accelPitchTrust);
                
                Serial.println();
                
            }
            #endif
        }
        lastImuReadMs=millis();
    }

    if (DEBUG_PRINT == 3) {
        static uint32_t lastStatsMs = millis();

        #if ENABLE_SERIAL_DEBUG
        if (millis() - lastStatsMs >= 5000) {
            lastStatsMs = millis();
            wandRadio.printStats();
        }
        #endif
    }

    // print once 
    #if MONITOR_GYRO
    if(logGyro && gyroResIndex == 200) {
        for (int i=0; i<200; i++) {
            Serial.print("Gx= "); Serial.print(gyroResX[i]); Serial.print("  ");
            Serial.print("Gy= "); Serial.print(gyroResY[i]); Serial.print("  ");
            Serial.print("Gz= "); Serial.print(gyroResZ[i]); Serial.print("  ");
            Serial.print("dt= "); Serial.print(gyroResDt[i]); Serial.println();
        }
        logGyro = false;
        gyroResIndex = 0;
    }
    #endif
}

bool calibrationRequestedAtBoot()
{
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // No button press at startup.
    if (digitalRead(BUTTON_PIN) == HIGH) {
        return false;
    }

    uint32_t start = millis();

    // If the button is held down for CALIBRATION_HOLD_MS during boot, then enter the calibration routine
    while (digitalRead(BUTTON_PIN) == LOW) {

        if (millis() - start >= CALIBRATION_HOLD_MS) {
            return true;
        }

        delay(10);
    }

    return false;
}

