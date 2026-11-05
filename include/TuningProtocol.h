#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

namespace tuning
{
constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 1500;
constexpr uint32_t COMMAND_TIMEOUT_MS = 1000;

inline bool commandFresh(uint32_t generation, uint32_t currentGeneration,
                         uint32_t receivedMs, uint32_t nowMs)
{
    return generation == currentGeneration && uint32_t(nowMs - receivedMs) < COMMAND_TIMEOUT_MS;
}

// Owned by the transport task; no truncated/overflowing command is executable.
struct LineParser
{
    char line[80]{};
    size_t length = 0;
    bool overflow = false;

    bool push(char character)
    {
        if (character == '\r' || character == '\n')
        {
            line[length] = '\0';
            bool ready = length > 0 && !overflow;
            length = 0;
            overflow = false;
            return ready;
        }
        if (static_cast<unsigned char>(character) < 32 || static_cast<unsigned char>(character) > 126)
        {
            if (character != '\t') overflow = true;
        }
        if (!overflow && length < sizeof(line) - 1) line[length++] = character;
        else overflow = true;
        return false;
    }
};

// Only the transport task writes the lease. Control reads it without waiting.
class WirelessLease
{
    std::atomic<uint32_t> session{0};
    std::atomic<uint32_t> lastHeartbeatMs{0};

public:
    void connect(uint32_t id, uint32_t nowMs)
    {
        lastHeartbeatMs.store(nowMs);
        session.store(id);
    }
    void heartbeat(uint32_t nowMs) { lastHeartbeatMs.store(nowMs); }
    void disconnect() { session.store(0); }
    uint32_t current() const { return session.load(); }
    bool fresh(uint32_t id, uint32_t nowMs) const
    {
        return id != 0 && current() == id
               && uint32_t(nowMs - lastHeartbeatMs.load()) < HEARTBEAT_TIMEOUT_MS;
    }
};
}
