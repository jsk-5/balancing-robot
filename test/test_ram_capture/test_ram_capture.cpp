#include <RamCapture.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main()
{
    balance::RamCapture<3> capture;
    balance::CaptureSample sample{};
    capture.push(sample);
    assert(capture.count == 0);
    capture.enabled = true;
    for (uint32_t index = 0; index < 5; index++)
    {
        sample.timeUs = index * 5000;
        sample.pTerm = index * 10;
        capture.push(sample);
    }
    assert(capture.count == 3 && capture.overwritten == 2);
    for (size_t index = 0; index < 3; index++)
    {
        assert(capture.at(index).timeUs == (index + 2) * 5000);
        assert(capture.at(index).pTerm == (index + 2) * 10);
    }
    sample.flags = balance::CAPTURE_TERMINAL | balance::CAPTURE_FALL_LATCHED;
    sample.commandStepsS = -150;
    capture.push(sample);
    capture.frozen = true;
    sample.commandStepsS = 0;
    capture.push(sample);
    assert(capture.at(2).commandStepsS == -150);
    assert(capture.at(2).flags & balance::CAPTURE_TERMINAL);
    capture.clear();
    assert(capture.count == 0 && capture.overwritten == 0 && !capture.frozen);
    assert(capture.enabled);
    capture.push(sample);
    assert(capture.count == 1 && capture.at(0).commandStepsS == 0);

    // Runtime-sized buffers obey the same chronological/freeze semantics.
    balance::CaptureSample storage[4]{};
    storage[3].timeUs = 0xfeedbeef; // Sentinel outside the selected capacity.
    balance::CaptureRing runtime(storage, 3);
    runtime.enabled = true;
    for (uint32_t index = 0; index < 5; index++)
    {
        sample.timeUs = index;
        runtime.push(sample);
    }
    assert(runtime.getCapacity() == 3 && runtime.count == 3 && runtime.overwritten == 2);
    assert(runtime.at(0).timeUs == 2 && runtime.at(2).timeUs == 4);
    assert(storage[3].timeUs == 0xfeedbeef);
    runtime.frozen = true;
    runtime.push(sample);
    assert(runtime.overwritten == 2);
    runtime.clear();
    assert(runtime.enabled && !runtime.frozen && runtime.count == 0);
    balance::CaptureRing absent(nullptr, 2000);
    absent.enabled = true;
    absent.push(sample);
    assert(absent.getCapacity() == 0 && absent.count == 0);

    // Never spend the reserved heap, and respect fragmented-block limits.
    constexpr size_t reserve = 65536;
    assert(balance::captureCapacityForHeap(reserve, reserve, reserve, 2000) == 0);
    assert(balance::captureCapacityForHeap(reserve - 1, reserve, reserve, 2000) == 0);
    assert(balance::captureCapacityForHeap(reserve + 100 * sizeof(balance::CaptureSample), 10000, reserve, 2000) == 100);
    assert(balance::captureCapacityForHeap(reserve + 100 * sizeof(balance::CaptureSample), 10 * sizeof(balance::CaptureSample), reserve, 2000) == 10);
    assert(balance::captureCapacityForHeap(300000, 200000, reserve, 2000) == 2000);
    assert(balance::captureCapacityForHeap(reserve + 100 * sizeof(balance::CaptureSample) - 1, 10000, reserve, 2000) == 99);

    const char *known = "123456789";
    uint32_t crc = balance::captureCrc32(0xffffffff, known, strlen(known));
    assert(~crc == 0xcbf43926);
    crc = balance::captureCrc32(0xffffffff, known, 4);
    crc = balance::captureCrc32(crc, known + 4, 5);
    assert(~crc == 0xcbf43926);
    puts("All RAM capture tests passed.");
}
