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

    const char *known = "123456789";
    uint32_t crc = balance::captureCrc32(0xffffffff, known, strlen(known));
    assert(~crc == 0xcbf43926);
    crc = balance::captureCrc32(0xffffffff, known, 4);
    crc = balance::captureCrc32(crc, known + 4, 5);
    assert(~crc == 0xcbf43926);
    puts("All RAM capture tests passed.");
}
