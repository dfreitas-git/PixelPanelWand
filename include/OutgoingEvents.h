#pragma once
#include <Arduino.h>
#include "WandProtocol.h"

// All button clicks and motion gestures share a SINGLE outgoing sequence.
// Each event is included in four consecutive 50 Hz packets to tolerate
// occasional ESP-NOW loss. The panel deduplicates by eventSequence.
class OutgoingEvents {
public:
    bool enqueue(WandGesture gesture, uint32_t timeMs, float angle = 0.0f) {
        if (count_ == CAPACITY) { ++overflowCount_; return false; }
        GestureEvent& e = queue_[tail_];
        e.gesture = gesture;
        e.eventSequence = ++nextSequence_;
        e.eventTimestampMs = timeMs;
        e.swipeDirection = angle;
        e.mode = WandMode::Scene; // Legacy field ignored in protocol v4.
        tail_ = (tail_ + 1) % CAPACITY;
        ++count_;
        return true;
    }

    void fill(WandPacket& packet) const {
        const GestureEvent& e = count_ ? queue_[head_] : lastSent_;
        packet.gesture = e.gesture;
        packet.eventSequence = e.eventSequence;
        packet.eventTimestampMs = e.eventTimestampMs;
        packet.swipeDirection = e.swipeDirection;
    }

    void acceptedForTransmission() {
        if (!count_) return;
        if (++repeats_ < REPEAT_COUNT) return;
    
        lastSent_ = queue_[head_];
        head_ = (head_ + 1) % CAPACITY;
        --count_;
        repeats_ = 0;
    }

    uint32_t overflowCount() const { return overflowCount_; }

private:
    static constexpr uint8_t CAPACITY = 8;
    static constexpr uint8_t REPEAT_COUNT = 4;
    GestureEvent queue_[CAPACITY]{};
    GestureEvent lastSent_{};
    uint8_t head_ = 0, tail_ = 0, count_ = 0, repeats_ = 0;
    uint32_t nextSequence_ = 0;
    uint32_t overflowCount_ = 0;
};
