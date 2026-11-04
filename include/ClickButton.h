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
        firstReleaseMs_ = 0;
        clicks_ = 0;
    }

    ButtonClick update() {
        const uint32_t now = millis();
        const bool reading = digitalRead(pin_);
        if (reading != lastReading_) lastChangeMs_ = now;
        lastReading_ = reading;

        if ((uint32_t)(now - lastChangeMs_) >= DEBOUNCE_MS &&
            reading != stableState_) {
            stableState_ = reading;
            if (stableState_ == HIGH) { // click completes on release
                if (clicks_ == 0) {
                    clicks_ = 1;
                    firstReleaseMs_ = now;
                } else if ((uint32_t)(now - firstReleaseMs_) <= DOUBLE_CLICK_MS) {
                    clicks_ = 0;
                    return ButtonClick::Double;
                } else {
                    // A late second release counts toward the NEXT click.
                    // The first single will have been emitted on timeout.
                    clicks_ = 1;
                    firstReleaseMs_ = now;
                }
            }
        }

        // Never resolve a pending single while the button is held down;
        // this prevents a slow second press from generating a false single.
        if (clicks_ == 1 && stableState_ == HIGH &&
            (uint32_t)(now - firstReleaseMs_) > DOUBLE_CLICK_MS) {
            clicks_ = 0;
            return ButtonClick::Single;
        }
        return ButtonClick::None;
    }

private:
    static constexpr uint32_t DEBOUNCE_MS = 20;
    static constexpr uint32_t DOUBLE_CLICK_MS = 400;
    uint8_t pin_;
    bool lastReading_ = HIGH;
    bool stableState_ = HIGH;
    uint32_t lastChangeMs_ = 0;
    uint32_t firstReleaseMs_ = 0;
    uint8_t clicks_ = 0;
};
