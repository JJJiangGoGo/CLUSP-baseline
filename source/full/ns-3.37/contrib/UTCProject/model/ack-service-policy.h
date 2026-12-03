#ifndef UTC_ACK_SERVICE_POLICY_H
#define UTC_ACK_SERVICE_POLICY_H

#include <algorithm>
#include <cstdint>

namespace utc {
enum class AckServiceMode { Original, SpdQueue, Bounded };

struct AckServiceInput {
    bool hasForeground;
    bool hasAck;
    bool protectedForeground;
    uint64_t reportWaitUs;
    uint64_t ackWaitUs;
    uint64_t ackAirtimeUs;
    bool reportOwed;
};

inline bool SelectBackgroundAck(AckServiceMode mode, const AckServiceInput& input)
{
    if (!input.hasAck) return false;
    if (!input.hasForeground) return true;
    if (input.protectedForeground || mode == AckServiceMode::Original) return false;
    if (mode == AckServiceMode::SpdQueue) {
        // SPD-TDMA's frame-step aging with local control-class budgets.
        const auto remaining = [](uint64_t budget, uint64_t waitUs) {
            return budget - std::min(budget, waitUs / 10000);
        };
        const auto report = remaining(2, input.reportWaitUs);
        const auto ack = remaining(4, input.ackWaitUs);
        return ack < report || (ack == report && input.ackWaitUs > input.reportWaitUs);
    }
    // At most one advance before serving an original foreground report.
    return !input.reportOwed && input.ackWaitUs >= 5000 &&
           input.reportWaitUs < 10000 && input.ackAirtimeUs <= 2000;
}
}
#endif
