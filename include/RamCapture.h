#pragma once

#include <stddef.h>
#include <stdint.h>

namespace balance
{

struct CaptureSample
{
    uint32_t timeUs;
    uint32_t dtUs;
    float tiltDeg;
    float rateDps;
    float targetDeg;
    float pTerm;
    float iTerm;
    float dTerm;
    float rawAccelerationStepsS2;
    float appliedAccelerationStepsS2;
    int32_t commandStepsS;
    uint32_t flags;
};
static_assert(sizeof(CaptureSample) == 48, "Unexpected RAM capture sample size");

enum CaptureFlags : uint32_t
{
    CAPTURE_ARMED = 1,
    CAPTURE_SPEED_LIMITED = 2,
    CAPTURE_ACCEL_LIMITED = 4,
    CAPTURE_FALL_LATCHED = 8,
    CAPTURE_TERMINAL = 16
};

template <size_t Capacity>
class RamCapture
{
public:
    static_assert(Capacity > 0, "RAM capture needs storage");
    bool enabled = false;
    bool frozen = false;
    size_t count = 0;
    uint32_t overwritten = 0;

    void clear()
    {
        next = count = 0;
        overwritten = 0;
        frozen = false;
    }

    void push(const CaptureSample &sample)
    {
        if (!enabled || frozen) return;
        samples[next] = sample;
        next = (next + 1) % Capacity;
        if (count < Capacity) count++;
        else overwritten++;
    }

    const CaptureSample &at(size_t index) const
    {
        return samples[((count == Capacity ? next : 0) + index) % Capacity];
    }

private:
    CaptureSample samples[Capacity]{};
    size_t next = 0;
};

// Standard CRC-32/ISO-HDLC. Initialize with 0xffffffff and complement at the end.
inline uint32_t captureCrc32(uint32_t crc, const char *data, size_t length)
{
    for (size_t index = 0; index < length; index++)
    {
        crc ^= static_cast<uint8_t>(data[index]);
        for (int bit = 0; bit < 8; bit++)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320UL : 0);
    }
    return crc;
}

}
