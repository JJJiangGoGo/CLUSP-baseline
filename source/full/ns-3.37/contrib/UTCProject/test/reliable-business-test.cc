#include "../model/reliable-business.h"
#include "../model/resource-scheduler.h"
#include <iostream>
#include <stdexcept>

using namespace utc;
namespace {
void Require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
UnifiedFrame Business(uint16_t destination = 0, uint32_t sequence = 1) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_DATA_REPORT;
    frame.header.srcNodeId = 1; frame.header.dstNodeId = destination;
    frame.header.superframeNum = sequence; frame.header.timestampUs = 10;
    frame.header.flowId = destination ? 123 : 0; frame.header.flowKeyEpoch = destination ? 1 : 0;
    frame.dataLen = 300;
    std::fill_n(frame.data, frame.dataLen, 42);
    return frame;
}
std::vector<uint8_t> Bytes(const UnifiedFrame& frame) {
    std::array<uint8_t, BufferConfig::MAX_MESSAGE_SIZE> bytes{};
    const auto count = frame.ToBuffer(bytes.data(), bytes.size());
    Require(count > 0, "test frame serialization");
    return {bytes.begin(), bytes.begin()+count};
}
struct Fixture {
    std::vector<UnifiedFrame> acks;
    std::vector<std::vector<uint8_t>> attempts;
    bool allowRetry = true;
    ReliableBusiness::Ports Ports() {
        return {
            [](const BusinessIdentity& id, uint16_t endpoint, SecurityKey256& key) {
                if (id.destination && endpoint == 0) return false; // Relay never owns endpoint secret.
                key.fill(0x73); return true;
            },
            [this](uint16_t, const std::vector<uint8_t>& bytes, uint64_t) {
                if (!allowRetry) return false;
                attempts.push_back(bytes); return true;
            },
            [this](const UnifiedFrame& ack) { acks.push_back(ack); }
        };
    }
};
void TestAuthenticatedAckAndDedup() {
    Fixture f; ReliableBusiness service({}, f.Ports());
    const auto frame = Business(); const auto bytes = Bytes(frame);
    service.Submitted(frame, bytes, 0, TASK_IDLE, 10);
    Require(service.Pending(1) == 1 && f.acks.empty(), "submission is not delivery");
    service.Validated(frame, 20);
    Require(f.acks.size() == 1, "validated receiver emits ACK");
    auto forged = f.acks.back(); forged.data[40] ^= 1;
    Require(!service.HandleAck(forged, 1, 21) && service.Pending(1) == 1, "forged ACK released retention");
    auto truncated = f.acks.back(); --truncated.dataLen;
    Require(!service.HandleAck(truncated, 1, 21), "short ACK accepted");
    Require(service.HandleDuplicate(frame, 0, 22), "accepted retransmission not recognized");
    Require(f.acks.size() == 2 && service.Stats().duplicatesSuppressed == 1, "lost ACK not regenerated");
    auto altered = frame; altered.data[0] ^= 1;
    Require(!service.HandleDuplicate(altered, 0, 23), "changed ciphertext trusted as accepted duplicate");
    Require(service.HandleAck(f.acks.back(), 1, 24) && service.Pending(1) == 0, "valid ACK did not release source");
    Require(!service.HandleAck(f.acks.back(), 1, 25), "duplicate ACK resurrected state");
    bool reused = false;
    try { service.Submitted(altered, Bytes(altered), 0, TASK_IDLE, 30); }
    catch (const std::logic_error&) { reused = true; }
    Require(reused, "completed identity reused with a different protected payload");
}
void TestAdaptiveRetryTiming() {
    Fixture f; ReliableBusiness::Config config;
    config.ackTimeoutUs = 10; config.maxAckTimeoutUs = 1000; config.adaptiveAckTimeout = true;
    ReliableBusiness service(config, f.Ports());
    const auto first = Business(0, 1);
    service.Submitted(first, Bytes(first), 0, TASK_IDLE, 10);
    service.Validated(first, 110);
    Require(service.HandleAck(f.acks.back(), 1, 110), "RTT sample ACK rejected");
    const auto next = Business(0, 2);
    service.Submitted(next, Bytes(next), 0, TASK_IDLE, 200);
    Require(!service.RetryDue(1, 499) && service.RetryDue(1, 500), "RTO ignored measured ACK round trip");
    Require(!service.RetryDue(1, 1099) && service.RetryDue(1, 1100), "retry did not back off");
    service.Validated(next, 1200); Require(service.HandleAck(f.acks.back(), 1, 1200), "retry ACK rejected");
    const auto third = Business(0, 3);
    service.Submitted(third, Bytes(third), 0, TASK_IDLE, 2000);
    Require(!service.RetryDue(1, 2299) && service.RetryDue(1, 2300), "ambiguous retransmission RTT polluted estimate");
    Fixture critical; config.ackTimeoutUs = 20000; config.maxAckTimeoutUs = 100000;
    ReliableBusiness urgent(config, critical.Ports());
    urgent.Submitted(first, Bytes(first), 0, TASK_COMMAND, 10000);
    Require(!urgent.RetryDue(1, 14999) && urgent.RetryDue(1, 15000), "critical retry interval incorrect");
    urgent.Poll(20000); Require(urgent.Pending(1) == 0, "adaptive retry extended task deadline");
}
void TestSchedulingDemandAndConfirmationGrace() {
    Fixture f; ReliableBusiness::Config config;
    config.ackTimeoutUs = 1000; config.retryLookaheadUs = 100;
    config.maxDeliveryBudgetUs = 2000; config.ackGraceUs = 1000;
    ReliableBusiness service(config, f.Ports());
    const auto frame = Business();
    service.Submitted(frame, Bytes(frame), 0, TASK_IDLE, 100);
    Require(service.ProspectiveDemand(1, TASK_IDLE, 0, 100) == 0, "prospective source demand included an early ACK wait");
    Require(service.Pending(1) == 1 && service.Demand(1, 999) == 0 && service.OldestAge(1, 999) == 0,
            "waiting for ACK was reported as queued transmission demand");
    Require(service.Demand(1, 1000) == 1 && service.OldestAge(1, 1000) == 1000,
            "lookahead failed to request a grant for a pending retry");
    Require(service.RetryDue(1, 1100), "eligible retry missing");
    service.Validated(frame, 1500);
    service.Poll(2100);
    Require(service.Pending(1) == 1 && service.Demand(1, 2100) == 0 && !service.RetryDue(1, 2100),
            "confirmation grace extended retransmission or scheduling demand");
    Require(service.HandleAck(f.acks.back(), 1, 2101), "late ACK for timely delivery was rejected during grace");
    const auto next = Business(0, 2);
    service.Submitted(next, Bytes(next), 4000, TASK_IDLE, 4100);
    service.Poll(7000);
    Require(service.Pending(1) == 0 && service.Stats().deadlineExpired == 1,
            "confirmation grace did not terminate at its bound");
    Fixture critical; config.ackBatchDelayUs = 100;
    ReliableBusiness fast(config, critical.Ports());
    auto command = Business(2); command.nav.reserved = PackTaskStatus(TASK_COMMAND, 0, false);
    fast.Validated(command, 20);
    fast.Poll(120);
    Require(critical.acks.size() == 1 && UnpackTaskType(critical.acks.back().nav.reserved) == TASK_COMMAND,
            "critical feedback waited for a normal ACK batch");
    Require(fast.HandleAck(critical.acks.front(), 0, 121), "critical opaque feedback rejected");
    fast.Poll(221);
    Require(critical.acks.size() == 2,
            "center delayed critical opaque feedback");
}
void TestRetryDeliveryReserve() {
    Fixture f; ReliableBusiness::Config config;
    config.ackTimeoutUs = 20000; config.retryDeliveryReserveUs = 20000;
    config.retryLookaheadUs = 10000;
    ReliableBusiness service(config, f.Ports());
    auto frame = Business();
    service.Submitted(frame, Bytes(frame), 0, TASK_RECONNAISSANCE, 60000);
    Require(service.Demand(1, 75000) == 0 && !service.RetryDue(1, 80000),
            "retry consumed time reserved for final delivery");
    Require(service.Pending(1) == 1, "delivery reserve discarded confirmation state");
    service.Validated(frame, 81000);
    Require(service.HandleAck(f.acks.back(), 1, 90000), "delivery reserve rejected an authentic receipt");

    Fixture c; config.ackTimeoutUs = 5000;
    ReliableBusiness command(config, c.Ports());
    command.Submitted(frame, Bytes(frame), 0, TASK_COMMAND, 0);
    Require(command.RetryDue(1, 5000) && command.RetryDue(1, 10000) && !command.RetryDue(1, 15000),
            "command headroom disabled timely recovery or allowed a late retry");
}
void TestBatchedAcknowledgments() {
    Fixture f; ReliableBusiness::Config config;
    config.ackBatchDelayUs = 1000; config.ackBatchRecords = 3;
    ReliableBusiness service(config, f.Ports());
    for (uint32_t seq = 1; seq <= 3; ++seq) {
        const auto frame = Business(2, seq);
        service.Submitted(frame, Bytes(frame), 0, TASK_IDLE, 10);
        service.Validated(frame, 20);
    }
    Require(f.acks.size() == 1 && f.acks[0].dataLen == 106,
            "three same-context receipts were not compacted from 144 to 106 bytes");
    auto overlong = f.acks[0]; overlong.data[21] = 255;
    Require(!service.HandleAck(overlong, 0, 21) && service.Pending(1) == 3,
            "unbounded grouped receipt count reached the relay");
    Require(service.HandleAck(f.acks[0], 0, 21) && f.acks.size() == 2, "relay did not forward batch once");
    const auto groupedWire = Bytes(f.acks.back());
    Require(ReliableBusiness::MayAddressSource(groupedWire.data(), groupedWire.size(), 1) &&
            !ReliableBusiness::MayAddressSource(groupedWire.data(), groupedWire.size(), 4),
            "grouped broadcast address hint selected the wrong source");
    auto forged = f.acks.back(); forged.data[40] ^= 1;
    Require(service.HandleAck(forged, 1, 22) && service.Pending(1) == 1,
            "one forged batch member affected independently authenticated records");
    Require(service.HandleAck(f.acks.back(), 1, 23) && service.Pending(1) == 0, "batch lost original record authentication");
    auto malformed = f.acks.back(); --malformed.dataLen;
    Require(!service.HandleAck(malformed, 1, 24), "partial batch member accepted");
    const auto direct = Business(0, 4);
    service.Submitted(direct, Bytes(direct), 0, TASK_IDLE, 30);
    service.Validated(direct, 40);
    service.Poll(1039);
    Require(f.acks.size() == 2, "batch delay was not respected");
    service.Poll(1040);
    Require(f.acks.size() == 3 && service.HandleAck(f.acks.back(), 1, 1041), "partial batch failed to flush at deadline");

    Fixture mixed; config.ackBatchRecords = 2;
    ReliableBusiness shared(config, mixed.Ports());
    auto first = Business(2, 5); auto other = Business(2, 6);
    other.header.srcNodeId = 3;
    for (const auto& frame : {first, other}) {
        shared.Submitted(frame, Bytes(frame), 0, TASK_IDLE, 10);
        shared.Validated(frame, 20);
    }
    Require(mixed.acks.size() == 1, "different sources were not coalesced at one receiver");
    Require(shared.HandleAck(mixed.acks.front(), 0, 21) && mixed.acks.size() == 2,
            "mixed-source ACK relay failed");
    const auto wireBatch = Bytes(mixed.acks.back());
    Require(ReliableBusiness::MayAddressSource(wireBatch.data(), wireBatch.size(), 1), "broadcast hint excluded first recipient");
    Require(ReliableBusiness::MayAddressSource(wireBatch.data(), wireBatch.size(), 3), "broadcast hint excluded second recipient");
    Require(!ReliableBusiness::MayAddressSource(wireBatch.data(), wireBatch.size(), 4), "broadcast hint included unrelated recipient");
    Require(ReliableBusiness::MayAddressSource(wireBatch.data(), 2, 4), "malformed address hint bypassed validation");
    Require(!shared.HandleAck(mixed.acks.back(), 4, 22) && shared.Stats().invalidAck == 0,
            "unrelated broadcast receiver treated as invalid authentication");
    Require(shared.HandleAck(mixed.acks.back(), 1, 23) && shared.Pending(1) == 0 && shared.Pending(3) == 1,
            "source accepted another source's receipt");
    Require(shared.HandleAck(mixed.acks.back(), 3, 24) && shared.Pending(3) == 0,
            "second source did not authenticate its broadcast receipt");
}
void TestWireAttemptTimestamp() {
    const UnifiedFrame empty;
    Require(empty.control.cmdCount == 0 && empty.dataLen == 0 && empty.nav.reserved == 0 &&
            empty.GetMetadataSize() == 78 && empty.GetTotalSize() == 80,
            "default frame serialized uninitialized control commands or data");
    auto frame = Business(); frame.header.attemptTimeUs = 1234;
    UnifiedFrame decoded;
    const auto bytes = Bytes(frame);
    Require(decoded.FromBuffer(bytes.data(), bytes.size()) && decoded.header.timestampUs == 10 &&
            decoded.header.attemptTimeUs == 1234, "attempt timestamp corrupted the nonce timestamp");
    auto legacy = bytes; legacy[1] = 1;
    Require(!decoded.FromBuffer(legacy.data(), legacy.size()), "old wire version silently misparsed");
}
void TestOpaqueRelayAck() {
    Fixture f; ReliableBusiness service({}, f.Ports());
    auto frame = Business(2);
    service.Submitted(frame, Bytes(frame), 0, TASK_IDLE, 10);
    frame.header.frameType = FRAME_TYPE_DATA_FORWARD;
    service.Validated(frame, 20);
    Require(f.acks.back().header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK, "missing receiver-to-center ACK");
    const auto uplink = f.acks.back();
    Require(service.HandleAck(uplink, 0, 21), "opaque center did not relay ACK");
    Require(service.HandleAck(f.acks.back(), 1, 22) && service.Pending(1) == 0, "endpoint ACK authentication");
}
void TestRetryAndBounds() {
    Fixture f; ReliableBusiness::Config config;
    config.ackTimeoutUs = 10; config.maxAttempts = 3; config.windowPerSource = 1;
    ReliableBusiness service(config, f.Ports());
    const auto frame = Business(); const auto bytes = Bytes(frame);
    service.Submitted(frame, bytes, 0, TASK_IDLE, 0);
    Require(!service.CanSubmit(1), "source window not bounded");
    Require(!service.RetryDue(1, 9), "retry before timeout");
    f.allowRetry = false;
    Require(!service.RetryDue(1, 10) && service.Stats().retries == 0, "retry bypassed slot authority");
    f.allowRetry = true;
    Require(service.RetryDue(1, 10) && service.RetryDue(1, 20), "eligible retries missing");
    Require(f.attempts.size() == 2 && f.attempts[0] == bytes && f.attempts[1] == bytes,
            "retry changed serialized ciphertext or nonce context");
    service.Poll(30);
    Require(service.Pending(1) == 0 && service.Stats().retryExhausted == 1, "attempt exhaustion did not terminate");
}
void TestDeadlineAndReceiptLimit() {
    Fixture f; ReliableBusiness::Config config; config.receiptLimit = 1;
    ReliableBusiness service(config, f.Ports());
    const auto frame = Business();
    service.Submitted(frame, Bytes(frame), 0, TASK_COMMAND, 0); // 20-ms budget.
    service.Validated(frame, 10);
    Require(!service.HandleAck(f.acks.back(), 1, 20000) && service.Pending(1) == 0 &&
            service.Stats().deadlineExpired == 1, "late ACK restarted the original deadline");
    service.Validated(Business(0, 2), 20);
    Require(!service.HandleDuplicate(frame, 0, 21), "receipt capacity was not enforced");
    service.Poll(2000020);
    Require(!service.HandleDuplicate(Business(0, 2), 0, 2000021), "receipt expiry failed");
}
void TestIndependentLaneAllocation() {
    PriorityGroups groups;
    for (uint16_t node = 1; node <= 8; ++node) {
        ScheduleCandidate c{}; c.nodeId = node; c.task = TASK_COMMAND;
        c.qos = GetTaskRequirement(c.task); c.desiredSlots = 4; c.controlSelected = true;
        groups[0].push_back(c);
    }
    ScheduleCandidate deferred{}; deferred.nodeId = 9; deferred.desiredSlots = 8;
    groups[3].push_back(deferred);
    const auto result = LaneAllocator::Allocate(groups, true);
    std::array<bool, UtcThresholds::SCHED_TOTAL_SLOTS> occupied{};
    uint32_t total = 0;
    for (const auto& group : groups) for (const auto& c : group) {
        if (!c.controlSelected) { Require(c.allocatedSlots == 0, "unadmitted node occupied radio slots"); continue; }
        total += c.allocatedSlots;
        const uint16_t stride = c.distributedSlots ? UtcThresholds::SCHED_TOTAL_SLOTS/c.allocatedSlots : 1;
        for (uint16_t i = 0; i < c.allocatedSlots; ++i) {
            const auto slot = static_cast<std::size_t>(c.startSlot + i*stride);
            Require(slot < occupied.size() && !occupied[slot], "lane allocator overlap"); occupied[slot] = true;
        }
    }
    Require(total+result.remainingSlots == UtcThresholds::SCHED_TOTAL_SLOTS, "lane capacity accounting");
    Require(!result.resourceShortage && total == 32, "normal critical minima allocation");
    PriorityGroups full;
    for (uint16_t node = 1; node <= 101; ++node) {
        ScheduleCandidate c{}; c.nodeId=node; c.task=TASK_COMMAND;
        c.qos=GetTaskRequirement(c.task); c.desiredSlots=2; c.controlSelected=true;
        full[0].push_back(c);
    }
    const auto exhausted=LaneAllocator::Allocate(full,true);
    Require(exhausted.criticalMinimumUnmet && exhausted.resourceShortage, "infeasible minima hidden");
}
}
int main() {
    try {
        TestAuthenticatedAckAndDedup(); TestOpaqueRelayAck();
        TestWireAttemptTimestamp();
        TestBatchedAcknowledgments();
        TestRetryDeliveryReserve();
        TestAdaptiveRetryTiming();
        TestSchedulingDemandAndConfirmationGrace();
        TestRetryAndBounds(); TestDeadlineAndReceiptLimit();
        TestIndependentLaneAllocation();
        std::cout << "PASS: authenticated ACK, opaque relay, duplicate suppression, exact-byte retries, slot gating, bounds and deadlines\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
