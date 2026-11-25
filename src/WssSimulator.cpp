// WSS protocol behavior adapted from WSSFakeSerialDevice. See LICENSE.

#include "WssSimulator.h"

#include <algorithm>

namespace
{
constexpr uint8_t End = 0xC0;
constexpr uint8_t Escape = 0xDB;
constexpr uint8_t EscapedEnd = 0xDC;
constexpr uint8_t EscapedEscape = 0xDD;

constexpr uint8_t ModuleQuery = 0x01;
constexpr uint8_t RequestAnalog = 0x02;
constexpr uint8_t StimulationSwitch = 0x0B;
constexpr uint8_t StreamChangeAll = 0x30;
constexpr uint8_t StreamChangeNoPA = 0x33;
constexpr uint8_t CreateContactConfig = 0x42;
constexpr uint8_t CreateEvent = 0x44;
constexpr uint8_t AddEventToSchedule = 0x46;
constexpr uint8_t EditEventConfig = 0x49;
constexpr uint8_t CreateSchedule = 0x4A;

uint8_t checksum(const uint8_t* bytes, size_t size)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < size; ++i)
        sum += bytes[i];
    return static_cast<uint8_t>(((sum & 0xFFu) + (sum >> 8)) ^ 0xFFu);
}
}

WssSimulator::WssSimulator(ReplyCallback reply, LedCallback led, RandomByte randomByte)
    : sendReply_(reply), writeLed_(led), randomByte_(randomByte)
{
}

void WssSimulator::receive(const uint8_t* bytes, size_t size)
{
    for (size_t i = 0; i < size; ++i)
    {
        if (bytes[i] == End)
        {
            if (!discardRequest_ && requestSize_ != 0)
                processFrame();
            requestSize_ = 0;
            discardRequest_ = false;
        }
        else if (requestSize_ == request_.size())
        {
            discardRequest_ = true;
        }
        else
        {
            request_[requestSize_++] = bytes[i];
        }
    }
}

void WssSimulator::reset()
{
    requestSize_ = 0;
    discardRequest_ = false;
    setLed(false);
}

void WssSimulator::processFrame()
{
    Frame frame;
    size_t size = 0;
    for (size_t i = 0; i < requestSize_; ++i)
    {
        uint8_t byte = request_[i];
        if (byte == Escape && i + 1 < requestSize_)
        {
            byte = request_[++i];
            if (byte == EscapedEnd)
                byte = End;
            else if (byte == EscapedEscape)
                byte = Escape;
        }
        frame[size++] = byte;
    }

    // The Uno requires two address bytes, at least two payload bytes, and a checksum.
    if (size < 5 || frame[size - 1] != checksum(frame.data(), size - 1))
        return;

    uint8_t* payload = frame.data() + 2;
    size_t payloadSize = size - 3;
    const uint8_t command = payload[0];
    if (command >= StreamChangeAll && command <= StreamChangeNoPA)
    {
        updateStreamingLed(payload, payloadSize);
        return;
    }

    switch (command)
    {
    case StimulationSwitch:
        if (payloadSize >= 3 && (payload[2] == 0x03 || payload[2] == 0x04))
            payload[2] = payload[2] == 0x03 ? 0x01 : 0x00;
        break;
    case CreateContactConfig:
    case CreateEvent:
    case AddEventToSchedule:
    case EditEventConfig:
    case CreateSchedule:
        if (payloadSize >= 3)
        {
            payload[1] = 1;
            payloadSize = 3;
        }
        break;
    case ModuleQuery:
    {
        const uint8_t flags = randomByte_() & 0x06;
        std::array<uint8_t, 16> settings{};
        settings[0] = 1;                     // Serial module type
        settings[10] = flags;                // 10 mA range and pulse guard bits
        settings[12] = 50;                   // Interphase delay
        settings[13] = 1;                    // Amplitude step
        settings[14] = (flags & 0x02) != 0 ? 10 : 72;
        settings[15] = 0xFF;                  // Pulse width limit
        payload[0] = RequestAnalog;
        payload[1] = settings.size();
        std::copy(settings.begin(), settings.end(), payload + 2);
        payloadSize = 2 + settings.size();
        break;
    }
    default:
        break;
    }

    std::swap(frame[0], frame[1]);
    reply(frame, 2 + payloadSize);
}

void WssSimulator::updateStreamingLed(const uint8_t* payload, size_t payloadSize)
{
    // Match the Uno's support for payloads with or without a length byte.
    const uint8_t* stream = payload + 1;
    size_t streamSize = payloadSize - 1;
    if (payload[1] >= 6 && payload[1] <= payloadSize - 2)
    {
        stream = payload + 2;
        streamSize = payload[1];
    }
    if (streamSize < 6)
        return;

    for (size_t channel = 0; channel < 3; ++channel)
    {
        if (stream[channel] != 0 && stream[channel + 3] != 0)
        {
            setLed(true);
            return;
        }
    }
    setLed(false);
}

void WssSimulator::setLed(bool on)
{
    if (ledOn_ != on)
    {
        ledOn_ = on;
        writeLed_(on);
    }
}

void WssSimulator::reply(Frame& frame, size_t size) const
{
    frame[size] = checksum(frame.data(), size);
    std::array<uint8_t, MaxReplyBytes> escaped;
    size_t escapedSize = 0;
    for (size_t i = 0; i <= size; ++i)
    {
        const uint8_t byte = frame[i];
        if (byte == End || byte == Escape)
        {
            escaped[escapedSize++] = Escape;
            escaped[escapedSize++] = byte == End ? EscapedEnd : EscapedEscape;
        }
        else
        {
            escaped[escapedSize++] = byte;
        }
    }
    escaped[escapedSize++] = End;
    sendReply_(escaped.data(), escapedSize);
}
