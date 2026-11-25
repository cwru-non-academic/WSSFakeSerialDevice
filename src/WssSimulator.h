#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

class WssSimulator
{
    static constexpr size_t MaxFrameBytes = 256;
    static constexpr size_t MaxReplyBytes = MaxFrameBytes * 2 + 1;
    using Frame = std::array<uint8_t, MaxFrameBytes>;

public:
    using ReplyCallback = void (*)(const uint8_t*, size_t);
    using LedCallback = void (*)(bool);
    using RandomByte = uint8_t (*)();

    WssSimulator(ReplyCallback reply, LedCallback led, RandomByte randomByte);
    void receive(const uint8_t* bytes, size_t size);
    void reset();

private:
    void processFrame();
    void updateStreamingLed(const uint8_t* payload, size_t payloadSize);
    void setLed(bool on);
    void reply(Frame& frame, size_t size) const;

    Frame request_{};
    size_t requestSize_ = 0;
    bool discardRequest_ = false;
    bool ledOn_ = false;
    ReplyCallback sendReply_;
    LedCallback writeLed_;
    RandomByte randomByte_;
};
