# OutgoingEvents Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/OutgoingEvents.h`

## Responsibility

The normal radio packet carries the latest pose and motion estimates. If one
packet is lost, another with fresh measurements follows shortly. Discrete events
like a button click or thrust are different: the event might happen only once,
yet it needs to arrive at the PixelPanel and be acted upon just once.

OutgoingEvents serializes both button clicks and motion gestures into one
ordered event stream. It decouples event production from the radio's 50 Hz
packet schedule. The queue is a fixed-capacity FIFO (eight entries), with one
record being published at a time.

## Event repetition

![Illustration of a single event in repeated packets and the next queued event](./images/OutgoingEventTimeline.svg)

1. `enqueue()` adds an event with the next shared event sequence number, its
   timestamp, gesture type, and swipe angle if applicable. If the queue is full,
   the new event is rejected and the overflow counter increments.
2. `fill()` copies the oldest pending event into the outgoing packet.
3. If the ESP-NOW API accepts the packet for transmission, the main loop calls
   `acceptedForTransmission()`. After four accepted submissions containing
   that event, it is removed from the queue.
4. If the API rejects a packet, the accepted-submission count does not advance;
   the event remains pending for future sends. When the queue becomes empty,
   the most recently retired event is still included in subsequent packets
   until a newer event is queued.

At 50 Hz, four accepted submissions typically cover four packet slots
(60 ms between the first and fourth). Each of the packets carries fresh
continuous pose/motion data and a new packet sequence number, even though they
carry the same event sequence, timestamp and type.

The intended receiving-side behavior is to deduplicate the event sequence so
it is acted upon only once. This is different from deduplicating or ordering
whole packets. A subsequent event receives a different event sequence number,
even if it is the same gesture type.

## Notable items

- Four accepted sends is redundancy against occasional loss, not a guarantee
  of delivery. The queue advances based on the immediate return value of the
  radio send API, not on an asynchronous delivery callback or an acknowledgment
  from the PixelPanel application.
- There is no immediate blocking retry loop in the main program; event
  repetitions occur over the regular transmit schedule. In the event of
  repeated submission failures, the FIFO can eventually fill.
- The overflow counter can help diagnose lost local events. The main loop
  currently logs button enqueue failures in debug mode, but does not display
  the counter in the periodic radio statistics.
- [WandRadio](./WandRadio.md) handles transport, while this class handles the
  event publication policy. [GestureRecognizer](./GestureRecognizer.md) has
  its own local recognition sequence, which is used by the main loop to
  determine whether to enqueue a new motion event.
