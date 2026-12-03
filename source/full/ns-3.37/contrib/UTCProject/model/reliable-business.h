#ifndef UTC_RELIABLE_BUSINESS_H
#define UTC_RELIABLE_BUSINESS_H

#include "business-reliability.h"
#include "security-crypto.h"
#include "unified-frame.h"
#include <array>
#include <deque>
#include <functional>
#include <map>
#include <tuple>

namespace utc {

struct BusinessIdentity {
    uint16_t source = 0, destination = 0;
    uint64_t flow = 0;
    uint32_t epoch = 0, sequence = 0;
    uint64_t timestamp = 0;
    auto Tuple() const { return std::tie(source, destination, flow, epoch, sequence, timestamp); }
    bool operator<(const BusinessIdentity& other) const { return Tuple() < other.Tuple(); }
};

class ReliableBusiness final : public IBusinessReliability {
public:
    struct Config {
        uint64_t ackTimeoutUs = 10000;
        uint32_t maxAttempts = 4;
        uint32_t windowPerSource = 64;
        uint32_t receiptLimit = 50000;
        uint64_t receiptLifetimeUs = 2000000;
        // Zero preserves immediate ACK emission for independent endpoint use.
        uint64_t ackBatchDelayUs = 0;
        uint32_t ackBatchRecords = 8;
        bool adaptiveAckTimeout = false;
        uint64_t maxAckTimeoutUs = 100000;
        uint64_t retryLookaheadUs = 0;
        uint64_t ackGraceUs = 0;
        uint64_t maxDeliveryBudgetUs = 0;
        uint64_t retryDeliveryReserveUs = 0;
    };
    struct Ports {
        // Return endpoint-owned material; the relay must not acquire a FlowKey.
        std::function<bool(const BusinessIdentity&, uint16_t endpoint, SecurityKey256&)> key;
        std::function<bool(uint16_t, const std::vector<uint8_t>&, uint64_t)> retry;
        std::function<void(const UnifiedFrame&)> sendAck;
        // The application codec supplies a canonical protected-payload digest
        // after FEC correction; reliability does not own coding policy.
        std::function<SecurityDigest256(const UnifiedFrame&)> fingerprint = {};
    };
    struct Statistics {
        uint64_t uniqueSubmitted = 0, retries = 0, ackSent = 0, ackAccepted = 0;
        uint64_t invalidAck = 0, duplicatesSuppressed = 0, retryExhausted = 0, deadlineExpired = 0;
        uint64_t ackFrames = 0;
    };
    ReliableBusiness(Config config, Ports ports);
    bool CanSubmit(uint16_t source) const override;
    void Submitted(const UnifiedFrame&, const std::vector<uint8_t>&, uint64_t, uint8_t, uint64_t) override;
    void Validated(const UnifiedFrame&, uint64_t nowUs) override;
    bool RetryDue(uint16_t source, uint64_t nowUs) override;
    uint64_t Pending(uint16_t source, int task = -1) const override;
    uint64_t Demand(uint16_t source, uint64_t nowUs) const override;
    uint64_t ProspectiveDemand(uint16_t source, uint8_t task, uint64_t generationUs, uint64_t nowUs) const override;
    uint64_t OldestAge(uint16_t source, uint64_t nowUs) const override;
    void Poll(uint64_t nowUs);
    bool HandleDuplicate(const UnifiedFrame&, uint16_t receiver, uint64_t nowUs);
    bool HandleAck(const UnifiedFrame&, uint16_t receiver, uint64_t nowUs);
    const Statistics& Stats() const { return stats_; }
    void Print() const;
    // An unauthenticated address hint may discard an unrelated broadcast, never
    // accept a receipt. Intended recipients still run full CRC and MAC checks.
    static bool MayAddressSource(const uint8_t* data, uint32_t length, uint16_t source);
private:
    struct PendingRecord {
        std::vector<uint8_t> bytes;
        uint64_t generationUs = 0, deadlineUs = 0, nextRetryUs = 0;
        uint64_t submittedUs = 0;
        uint32_t attempts = 1;
        uint8_t task = 0;
    };
    struct Receipt { SecurityDigest256 fingerprint{}; uint64_t acceptedUs = 0; bool urgent = false; };
    struct AckBatch { UnifiedFrame frame{}; uint64_t dueUs = 0; };
    void EmitAck(const UnifiedFrame& frame);
    void QueueAck(const UnifiedFrame& frame, uint64_t nowUs);
    void SendAck(const BusinessIdentity&, uint16_t receiver, uint64_t nowUs, bool urgent);
    uint64_t RetryInterval(uint16_t source, const PendingRecord&, uint64_t nowUs) const;
    struct RttEstimate { uint64_t meanUs = 0, variationUs = 0, timeoutUs = 0; };
    void ObserveRtt(uint16_t source, uint64_t rttUs);
    bool NeedsSlot(const PendingRecord&, uint64_t nowUs) const;
    uint64_t DeliveryDeadline(uint8_t task, uint64_t generationUs) const;
    uint64_t RetryCutoff(const PendingRecord&) const;
    static BusinessIdentity Identity(const UnifiedFrame&);
    SecurityDigest256 Fingerprint(const UnifiedFrame&) const;
    Config config_;
    Ports ports_;
    Statistics stats_;
    std::map<BusinessIdentity, PendingRecord> pending_;
    std::map<BusinessIdentity, Receipt> receipts_;
    std::deque<std::pair<BusinessIdentity, uint64_t>> receiptOrder_;
    std::map<std::pair<uint16_t, uint16_t>, AckBatch> ackBatches_;
    std::map<uint16_t, RttEstimate> rtt_;
    std::map<uint16_t, std::pair<uint64_t, uint32_t>> lastSubmission_;
};
} // namespace utc
#endif
