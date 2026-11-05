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
    float baseTargetDeg;
    float velocityMps;
    float targetVelocityMps;
};
static_assert(sizeof(CaptureSample) == 60, "Unexpected RAM capture sample size");

enum CaptureFlags : uint32_t
{
    CAPTURE_ARMED = 1,
    CAPTURE_SPEED_LIMITED = 2,
    CAPTURE_ACCEL_LIMITED = 4,
    CAPTURE_FALL_LATCHED = 8,
    CAPTURE_TERMINAL = 16
};

// Storage is supplied by the caller; this class performs no allocations.
class CaptureRing
{
public:
    CaptureRing(CaptureSample *storage, size_t size) : samples(storage), capacity(storage ? size : 0) {}
    CaptureRing(const CaptureRing &) = delete;
    CaptureRing &operator=(const CaptureRing &) = delete;
    bool enabled = false;
    bool frozen = false;
    size_t count = 0;
    uint32_t overwritten = 0;

    size_t getCapacity() const { return capacity; }

    void clear()
    {
        next = count = 0;
        overwritten = 0;
        frozen = false;
    }

    void push(const CaptureSample &sample)
    {
        if (!enabled || frozen || capacity == 0) return;
        samples[next] = sample;
        next = (next + 1) % capacity;
        if (count < capacity) count++;
        else overwritten++;
    }

    const CaptureSample &at(size_t index) const
    {
        return samples[((count == capacity ? next : 0) + index) % capacity];
    }

private:
    CaptureSample *samples;
    size_t capacity;
    size_t next = 0;
};

template <size_t Capacity>
class RamCapture : public CaptureRing
{
public:
    static_assert(Capacity > 0, "RAM capture needs storage");
    RamCapture() : CaptureRing(storage, Capacity) {}

private:
    CaptureSample storage[Capacity]{};
};

// Keep room for control stacks, pairing/connection buffers and runtime radio
// allocations. The largest free block also limits a contiguous capture array.
inline size_t captureCapacityForHeap(size_t freeBytes, size_t largestBlockBytes,
                                     size_t reserveBytes, size_t maximumSamples)
{
    if (freeBytes <= reserveBytes) return 0;
    size_t availableBytes = freeBytes - reserveBytes;
    if (availableBytes > largestBlockBytes) availableBytes = largestBlockBytes;
    size_t capacity = availableBytes / sizeof(CaptureSample);
    return capacity < maximumSamples ? capacity : maximumSamples;
}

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
