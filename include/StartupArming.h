#pragma once

#include <stdint.h>
#include <string.h>

namespace balance
{
// Calibration authorizes the initial upright start. A fall from active
// balancing or a range/freefall stop from active balancing authorizes another
// upright start. Range/freefall samples while already waiting preserve that
// authorization, but never create it from an unrelated disarmed state. Explicit
// stops, other faults and lost tuning sessions cancel it.
class StartupArming
{
    bool waiting = false;
    uint32_t session = 0;

public:
    void prepare(uint32_t calibrationSession)
    {
        waiting = true;
        session = calibrationSession;
    }
    void cancel() { waiting = false; session = 0; }
    bool pending() const { return waiting; }
    uint32_t owner() const { return session; }

    void onDisarm(bool wasArmed, const char *reason, uint32_t armedSession)
    {
        if (strcmp(reason, "fallen") == 0 || strcmp(reason, "imu_range_or_freefall") == 0)
        {
            if (wasArmed) prepare(armedSession);
            return;
        }
        cancel();
    }

    void observeLink(uint32_t currentSession, bool fresh)
    {
        if (!waiting) return;
        if (session != 0)
        {
            if (currentSession != session || !fresh) cancel();
        }
        else if (currentSession != 0)
        {
            if (fresh) session = currentSession;
            else cancel();
        }
    }

    bool consumeIfReady(bool healthyAndUpright, uint32_t uprightSinceUs,
                        uint32_t nowUs, uint32_t requiredHoldUs)
    {
        if (!waiting || !healthyAndUpright || uprightSinceUs == 0
            || uint32_t(nowUs - uprightSinceUs) < requiredHoldUs) return false;
        cancel();
        return true;
    }
};
}
