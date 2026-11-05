#include <TuningProtocol.h>
#include <assert.h>
#include <string.h>
#include <string>

int main()
{
    tuning::LineParser parser;
    for (char c : std::string("kp 123\r\n"))
        if (parser.push(c)) assert(strcmp(parser.line, "kp 123") == 0);
    for (char c : std::string(80, 'x')) assert(!parser.push(c));
    assert(!parser.push('\n')); // Truncated commands must never execute.
    for (char c : std::string("arm\x01\n")) assert(!parser.push(c));
    for (char c : std::string("stop")) assert(!parser.push(c));
    assert(parser.push('\n'));
    assert(strcmp(parser.line, "stop") == 0);
    for (char c : std::string(79, 'a')) assert(!parser.push(c));
    assert(parser.push('\n'));

    assert(tuning::commandFresh(1, 1, 100, 1099));
    assert(!tuning::commandFresh(1, 1, 100, 1100));
    assert(!tuning::commandFresh(1, 2, 100, 101)); // A stop revokes old requests.
    assert(tuning::commandFresh(2, 2, UINT32_MAX - 100, 100));

    tuning::WirelessLease lease;
    assert(!lease.fresh(0, 0));
    lease.connect(1, 100);
    assert(lease.fresh(1, 1599));
    assert(!lease.fresh(1, 1600));
    lease.heartbeat(1200);
    assert(lease.fresh(1, 2000));
    lease.disconnect();
    assert(!lease.fresh(1, 2000));
    lease.connect(2, 2100);
    assert(!lease.fresh(1, 2100)); // Queued commands cannot cross reconnection.
    assert(lease.fresh(2, 2100));
    lease.connect(3, UINT32_MAX - 100);
    assert(lease.fresh(3, 100)); // Millisecond timer wrap must not stop early.
    assert(!lease.fresh(3, 1500));
}
