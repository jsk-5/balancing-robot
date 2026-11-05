#pragma once

#include <stdint.h>

namespace balance
{
// Calibration authorizes the initial upright start. A fall from active
// balancing authorizes another upright start; explicit stops, faults and lost
// tuning sessions cancel it.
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

    void onDisarm(bool wasArmed, bool fallen, uint32_t armedSession)
    {
        cancel();
        if (wasArmed && fallen) prepare(armedSession);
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
