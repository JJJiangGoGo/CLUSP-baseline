#ifndef UTC_BUSINESS_RELIABILITY_H
#define UTC_BUSINESS_RELIABILITY_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace utc {
struct UnifiedFrame;

// Domain port: endpoints report validated delivery and unique submission.
// Implementations own retention/retry policy; endpoints retain slot authority.
class IBusinessReliability {
public:
    virtual ~IBusinessReliability() = default;
    virtual bool CanSubmit(uint16_t source) const = 0;
    virtual void Submitted(const UnifiedFrame& frame, const std::vector<uint8_t>& bytes,
                           uint64_t generationUs, uint8_t task, uint64_t nowUs) = 0;
    virtual void Validated(const UnifiedFrame& frame, uint64_t nowUs) = 0;
    virtual bool RetryDue(uint16_t source, uint64_t nowUs) = 0;
    virtual uint64_t Pending(uint16_t source, int task = -1) const = 0;
    virtual uint64_t Demand(uint16_t source, uint64_t nowUs) const = 0;
    virtual uint64_t ProspectiveDemand(uint16_t source, uint8_t task, uint64_t generationUs, uint64_t nowUs) const = 0;
    virtual uint64_t OldestAge(uint16_t source, uint64_t nowUs) const = 0;
};
} // namespace utc
#endif
