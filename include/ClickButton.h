#pragma once
#include <Arduino.h>

// Nonblocking press/release debounce + single/double click classifier.
// Call update() on every normal wand loop iteration. A single click is
// intentionally deferred until the second-click window has expired.
enum class ButtonClick : uint8_t { None, Single, Double };

class ClickButton {
public:
    explicit ClickButton(uint8_t pin) : pin_(pin) {}

    void begin() {
        pinMode(pin_, INPUT_PULLUP);
        lastReading_ = digitalRead(pin_);
        stableState_ = lastReading_;
        lastChangeMs_ = millis();
        state_ = State::Idle;
        firstReleaseMs_ = 0;
    }

    ButtonClick update() {
        const uint32_t now = millis();
        const bool reading = digitalRead(pin_);
    
        // DIAG: Check polling interval.
        static uint32_t lastUpdateMs = now;
        const uint32_t pollGap = now - lastUpdateMs;
        lastUpdateMs = now;
    
        if (DEBUG_PRINT == 4 && pollGap >= 10) {
            Serial.printf("%lu POLL GAP: %lu ms\n",
                          now, pollGap);
        }
    
        // Detect raw electrical transitions.
        if (reading != lastReading_) {
            if (DEBUG_PRINT == 4) {
                Serial.printf("%lu RAW: %s (prev state %lu ms)\n",
                              now,
                              reading == LOW ? "DOWN" : "UP",
                              now - lastChangeMs_);
            }
    
            lastChangeMs_ = now;
            lastReading_ = reading;
        }
    
        // Debounce the raw input.
        if (now - lastChangeMs_ >= DEBOUNCE_MS &&
            reading != stableState_) {
    
            stableState_ = reading;
    
            if (DEBUG_PRINT == 4) {
                Serial.printf("%lu STABLE: %s (debounce %lu ms)\n",
                              now,
                              stableState_ == LOW ? "DOWN" : "UP",
                              now - lastChangeMs_);
            }
        }
    
        // Classify the click sequence.
        switch (state_) {
    
            case State::Idle:
                if (stableState_ == LOW) {
                    state_ = State::FirstPress;
                }
                break;
    
            case State::FirstPress:
                if (stableState_ == HIGH) {
                    firstReleaseMs_ = now;
                    state_ = State::WaitSecond;
    
                    if (DEBUG_PRINT == 4) {
                        Serial.printf("%lu CLICK: first release\n", now);
                    }
                }
                break;
    
            case State::WaitSecond:
                if (now - firstReleaseMs_ > DOUBLE_CLICK_MS) {
    
                    state_ = (stableState_ == LOW)
                             ? State::FirstPress
                             : State::Idle;
    
                    if (DEBUG_PRINT == 4) {
                        Serial.printf("%lu CLICK: SINGLE (timeout %lu ms)\n",
                                      now, now - firstReleaseMs_);
                    }
    
                    return ButtonClick::Single;
                }
    
                if (stableState_ == LOW) {
                    state_ = State::SecondPress;
    
                    if (DEBUG_PRINT == 4) {
                        Serial.printf("%lu CLICK: Double Pending (interval %lu ms)\n",
                                      now, now - firstReleaseMs_);
                    }
                }
                break;
    
            case State::SecondPress:
                if (stableState_ == HIGH) {
                    state_ = State::Idle;
    
                    if (DEBUG_PRINT == 4) {
                        Serial.printf("%lu CLICK: DOUBLE\n", now);
                    }
    
                    return ButtonClick::Double;
                }
                break;
        }
    
        return ButtonClick::None;
    }


private:

    enum class State : uint8_t {
        Idle,
        FirstPress,
        WaitSecond,
        SecondPress
    };
    
    State state_ = State::Idle;

    static constexpr uint32_t DEBOUNCE_MS = 20;
    static constexpr uint32_t DOUBLE_CLICK_MS = 300;
    uint8_t pin_;
    bool lastReading_ = HIGH;
    bool stableState_ = HIGH;
    uint32_t lastChangeMs_ = 0;
    uint32_t firstReleaseMs_ = 0;
};
