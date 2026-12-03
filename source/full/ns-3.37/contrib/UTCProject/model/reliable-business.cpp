#include "reliable-business.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace utc {
namespace {
// Domain-separated, authenticated ACK. It binds the immutable business identity
// uniquely assigned immutable identity; no encryption nonce is introduced by ACKs.
// Receiver receipt hashes still bind duplicate recognition to the protected body.
constexpr uint32_t kAckMagic = 0x324b4152;
constexpr uint32_t kAckAuthenticatedBytes = 4 + 2 + 2 + 8 + 4 + 4 + 8;
constexpr uint32_t kAckBytes = kAckAuthenticatedBytes + 16;
constexpr uint32_t kGroupedAckMagic = 0x334b4152;

void Put(uint8_t*& p, uint64_t n, unsigned bytes) {
    for (unsigned i = 0; i < bytes; ++i) *p++ = static_cast<uint8_t>(n >> (8*i));
}
uint64_t Get(const uint8_t*& p, unsigned bytes) {
    uint64_t n = 0;
    for (unsigned i = 0; i < bytes; ++i) n |= static_cast<uint64_t>(*p++) << (8*i);
    return n;
}
void EncodeAck(uint8_t* p, const BusinessIdentity& id) {
    Put(p, kAckMagic, 4); Put(p, id.source, 2); Put(p, id.destination, 2);
    Put(p, id.flow, 8); Put(p, id.epoch, 4); Put(p, id.sequence, 4); Put(p, id.timestamp, 8);
}
bool DecodeAck(const uint8_t* data, uint32_t length, BusinessIdentity& id) {
    if (length != kAckBytes) return false;
    const uint8_t* p = data;
    if (Get(p, 4) != kAckMagic) return false;
    id.source = static_cast<uint16_t>(Get(p,2)); id.destination = static_cast<uint16_t>(Get(p,2));
    id.flow = Get(p,8); id.epoch = static_cast<uint32_t>(Get(p,4));
    id.sequence = static_cast<uint32_t>(Get(p,4)); id.timestamp = Get(p,8);
    return id.source != 0 && id.source != id.destination && id.sequence != 0 &&
           ((id.destination == 0 && id.flow == 0 && id.epoch == 0) ||
            (id.destination != 0 && id.flow != 0 && id.epoch != 0));
}
bool DecodeAck(const UnifiedFrame& frame, BusinessIdentity& id) {
    return DecodeAck(frame.data, frame.dataLen, id);
}
bool IsGrouped(const uint8_t* data, uint32_t length) {
    if (length < 4) return false;
    const auto* p = data;
    return Get(p, 4) == kGroupedAckMagic;
}
// Share only repeated context bytes. Every sequence, timestamp and original
// 128-bit tag survives unchanged; this is not a cumulative acknowledgment.
std::vector<uint8_t> GroupAck(const UnifiedFrame& frame) {
    using Context = std::tuple<uint16_t, uint16_t, uint64_t, uint32_t>;
    std::map<Context, std::vector<uint32_t>> groups;
    for (uint32_t offset = 0; offset < frame.dataLen; offset += kAckBytes) {
        BusinessIdentity id;
        if (!DecodeAck(frame.data + offset, kAckBytes, id)) return {};
        groups[{id.source, id.destination, id.flow, id.epoch}].push_back(offset);
    }
    const size_t length = 5 + groups.size() * 17 + frame.dataLen / kAckBytes * 28;
    if (length + 8 >= frame.dataLen) return {};
    std::vector<uint8_t> result(length);
    auto* p = result.data();
    Put(p, kGroupedAckMagic, 4); Put(p, groups.size(), 1);
    for (const auto& group : groups) {
        Put(p, std::get<0>(group.first), 2); Put(p, std::get<1>(group.first), 2);
        Put(p, std::get<2>(group.first), 8); Put(p, std::get<3>(group.first), 4);
        Put(p, group.second.size(), 1);
        for (const auto offset : group.second) {
            // Flat identity sequence/timestamp begin at byte 20; the MAC at 32.
            std::copy_n(frame.data + offset + 20, 28, p); p += 28;
        }
    }
    return result;
}
bool ExpandAck(const uint8_t* data, uint32_t length, std::vector<uint8_t>* expanded,
               uint16_t source = 0, bool* addressed = nullptr) {
    if (!IsGrouped(data, length) || length < 5) return false;
    const auto* p = data + 4;
    const auto* end = data + length;
    const uint32_t groups = static_cast<uint32_t>(Get(p, 1));
    if (!groups || groups > BufferConfig::MAX_DATA_SIZE / kAckBytes) return false;
    uint32_t records = 0;
    bool found = false;
    for (uint32_t group = 0; group < groups; ++group) {
        if (end - p < 17) return false;
        BusinessIdentity id;
        id.source = static_cast<uint16_t>(Get(p, 2));
        id.destination = static_cast<uint16_t>(Get(p, 2));
        id.flow = Get(p, 8); id.epoch = static_cast<uint32_t>(Get(p, 4));
        const uint32_t count = static_cast<uint32_t>(Get(p, 1));
        records += count;
        if (!count || records > BufferConfig::MAX_DATA_SIZE / kAckBytes || end - p < count * 28) return false;
        found = found || id.source == source;
        for (uint32_t record = 0; record < count; ++record) {
            id.sequence = static_cast<uint32_t>(Get(p, 4)); id.timestamp = Get(p, 8);
            std::array<uint8_t, kAckBytes> flat{};
            EncodeAck(flat.data(), id); std::copy_n(p, 16, flat.data() + kAckAuthenticatedBytes); p += 16;
            BusinessIdentity checked;
            if (!DecodeAck(flat.data(), flat.size(), checked)) return false;
            if (expanded) expanded->insert(expanded->end(), flat.begin(), flat.end());
        }
    }
    if (p != end) return false;
    if (addressed) *addressed = found;
    return true;
}
} // namespace

ReliableBusiness::ReliableBusiness(Config config, Ports ports)
    : config_(config), ports_(std::move(ports)) {
    if (!config.ackTimeoutUs || !config.maxAttempts || !config.windowPerSource ||
        !config.receiptLimit || !config.receiptLifetimeUs || !ports_.key || !ports_.retry || !ports_.sendAck ||
        !config.ackBatchRecords || config.ackBatchRecords > BufferConfig::MAX_DATA_SIZE / kAckBytes ||
        config.ackBatchDelayUs >= config.ackTimeoutUs)
        throw std::invalid_argument("invalid reliability configuration or ports");
}

BusinessIdentity ReliableBusiness::Identity(const UnifiedFrame& frame) {
    return {frame.header.srcNodeId, frame.header.dstNodeId, frame.header.flowId,
            frame.header.flowKeyEpoch, frame.header.superframeNum, frame.header.timestampUs};
}
SecurityDigest256 ReliableBusiness::Fingerprint(const UnifiedFrame& frame) const {
    // Header identity is authenticated in the ACK. Ciphertext/coding bytes remain
    // immutable across retries; DATA_REPORT -> DATA_FORWARD changes only routing.
    return ports_.fingerprint ? ports_.fingerprint(frame) : SecurityCrypto::Sha256(frame.data, frame.dataLen);
}
uint64_t ReliableBusiness::Pending(uint16_t source, int task) const {
    if (source == 0 && task < 0) return pending_.size();
    uint64_t count = 0;
    BusinessIdentity first; first.source = source;
    for (auto it = source ? pending_.lower_bound(first) : pending_.begin(); it != pending_.end(); ++it) {
        if (source && it->first.source != source) break;
        if (task < 0 || it->second.task == task) ++count;
    }
    return count;
}
bool ReliableBusiness::CanSubmit(uint16_t source) const { return Pending(source) < config_.windowPerSource; }
bool ReliableBusiness::NeedsSlot(const PendingRecord& record, uint64_t now) const {
    const auto cutoff = RetryCutoff(record);
    return now < cutoff && record.attempts < config_.maxAttempts &&
           record.nextRetryUs < cutoff && record.nextRetryUs <= now + config_.retryLookaheadUs;
}
uint64_t ReliableBusiness::RetryCutoff(const PendingRecord& record) const {
    // Admission headroom is a conservative policy, not a guarantee about a
    // future radio queue. Keep short-budget commands eligible for recovery.
    const uint64_t reserve = std::min(config_.retryDeliveryReserveUs,
        (record.deadlineUs - record.generationUs) / 4);
    return record.deadlineUs - reserve;
}
uint64_t ReliableBusiness::Demand(uint16_t source, uint64_t now) const {
    uint64_t count = 0;
    BusinessIdentity first; first.source = source;
    for (auto it = pending_.lower_bound(first); it != pending_.end() && it->first.source == source; ++it)
        if (NeedsSlot(it->second, now)) ++count;
    return count;
}
uint64_t ReliableBusiness::DeliveryDeadline(uint8_t task, uint64_t generation) const {
    uint64_t budget = static_cast<uint64_t>(GetTaskRequirement(static_cast<TaskType>(task)).maxLatencyMs * 1000);
    if (config_.maxDeliveryBudgetUs) budget = std::min(budget, config_.maxDeliveryBudgetUs);
    return generation + budget;
}
uint64_t ReliableBusiness::ProspectiveDemand(uint16_t source, uint8_t task, uint64_t generation, uint64_t now) const {
    PendingRecord record; record.task = task; record.deadlineUs = DeliveryDeadline(task, generation);
    record.nextRetryUs = now + RetryInterval(source, record, now);
    return NeedsSlot(record, now) ? 1 : 0;
}
bool ReliableBusiness::MayAddressSource(const uint8_t* data, uint32_t length, uint16_t source) {
    constexpr uint32_t prefix = UnifiedFrameHeader::GetSize() + NavCorrectionField::GetSize();
    constexpr uint32_t payload = prefix + BufferConfig::CONTROL_FIELD_HEADER_SIZE;
    if (!data || length < payload + 2 || data[0] != FRAME_TYPE_BUSINESS_ACK_DOWNLINK ||
        data[1] != UnifiedFrameHeader::WIRE_VERSION) return true;
    UnifiedFrameHeader header; header.FromBuffer(data);
    if (header.dstNodeId != BROADCAST_NODE_ID || header.frameLen != length || data[prefix] != 0) return true;
    const uint32_t size = length - payload - 2;
    if (IsGrouped(data + payload, size)) {
        bool addressed = false;
        return !ExpandAck(data + payload, size, nullptr, source, &addressed) || addressed;
    }
    if (!size || size > BufferConfig::MAX_DATA_SIZE || size % kAckBytes) return true;
    for (uint32_t offset = payload; offset < length - 2; offset += kAckBytes) {
        BusinessIdentity id;
        if (!DecodeAck(data + offset, kAckBytes, id) || id.source == source) return true;
    }
    return false;
}
uint64_t ReliableBusiness::OldestAge(uint16_t source, uint64_t now) const {
    uint64_t age = 0;
    BusinessIdentity first; first.source = source;
    for (auto it = source ? pending_.lower_bound(first) : pending_.begin(); it != pending_.end(); ++it) {
        if (source && it->first.source != source) break;
        if (NeedsSlot(it->second, now) && now >= it->second.generationUs) age = std::max(age, now-it->second.generationUs);
    }
    return age;
}
void ReliableBusiness::Submitted(const UnifiedFrame& frame, const std::vector<uint8_t>& bytes,
                                 uint64_t generation, uint8_t task, uint64_t now) {
    if (!CanSubmit(frame.header.srcNodeId)) throw std::logic_error("ARQ window full at submission");
    const auto stamp = std::make_pair(frame.header.timestampUs, frame.header.superframeNum);
    const auto previous = lastSubmission_.find(frame.header.srcNodeId);
    if (previous != lastSubmission_.end() && stamp <= previous->second)
        throw std::logic_error("business identity or nonce context reused at source");
    PendingRecord record;
    record.bytes = bytes; record.generationUs = generation; record.submittedUs = now;
    record.deadlineUs = DeliveryDeadline(task, generation);
    record.task = task; record.nextRetryUs = now + RetryInterval(frame.header.srcNodeId, record, now);
    if (!pending_.emplace(Identity(frame), std::move(record)).second)
        throw std::logic_error("duplicate unique business submission");
    lastSubmission_[frame.header.srcNodeId] = stamp;
    ++stats_.uniqueSubmitted;
}
uint64_t ReliableBusiness::RetryInterval(uint16_t source, const PendingRecord& record, uint64_t now) const {
    if (!config_.adaptiveAckTimeout) return config_.ackTimeoutUs;
    const auto state = rtt_.find(source);
    const uint64_t base = state == rtt_.end() ? config_.ackTimeoutUs : state->second.timeoutUs;
    const uint64_t backoff = base * (uint64_t{1} << std::min<uint32_t>(record.attempts - 1, 5));
    (void)now;
    if (record.task == TASK_COMMAND) return std::min<uint64_t>(5000, config_.ackTimeoutUs);
    return std::max<uint64_t>(1, std::min(backoff, std::max(config_.ackTimeoutUs, config_.maxAckTimeoutUs)));
}
void ReliableBusiness::ObserveRtt(uint16_t source, uint64_t sample) {
    auto& state = rtt_[source];
    if (!state.meanUs) { state.meanUs = sample; state.variationUs = sample / 2; }
    else {
        const uint64_t difference = state.meanUs > sample ? state.meanUs - sample : sample - state.meanUs;
        state.variationUs = (3 * state.variationUs + difference) / 4;
        state.meanUs = (7 * state.meanUs + sample) / 8;
    }
    state.timeoutUs = std::clamp(state.meanUs + 4 * state.variationUs,
        config_.ackTimeoutUs, std::max(config_.ackTimeoutUs, config_.maxAckTimeoutUs));
}
void ReliableBusiness::SendAck(const BusinessIdentity& id, uint16_t receiver, uint64_t now, bool urgent) {
    SecurityKey256 key{};
    if (!ports_.key(id, receiver, key)) return;
    UnifiedFrame ack{};
    ack.header.frameType = receiver == 0 ? FRAME_TYPE_BUSINESS_ACK_DOWNLINK : FRAME_TYPE_BUSINESS_ACK_UPLINK;
    ack.header.srcNodeId = receiver;
    ack.header.dstNodeId = receiver == 0 ? id.source : 0;
    ack.header.timestampUs = now;
    ack.nav.reserved = PackTaskStatus(urgent ? TASK_COMMAND : TASK_IDLE, 0, false);
    ack.dataLen = kAckBytes;
    EncodeAck(ack.data, id);
    const auto tag = SecurityCrypto::HmacSha256(key, ack.data, kAckAuthenticatedBytes);
    std::copy_n(tag.begin(), 16, ack.data+kAckAuthenticatedBytes);
    ++stats_.ackSent;
    QueueAck(ack, now);
}
void ReliableBusiness::QueueAck(const UnifiedFrame& ack, uint64_t now) {
    if (!config_.ackBatchDelayUs) { EmitAck(ack); return; }
    const bool urgent = UnpackTaskType(ack.nav.reserved) == TASK_COMMAND;
    const uint64_t batchDelay = urgent ? std::min<uint64_t>(500, config_.ackBatchDelayUs) : config_.ackBatchDelayUs;
    // Coalesce by emitting endpoint, across original sources. Downlink batches
    // use the shared control broadcast; each source authenticates its records.
    const auto receiver = ack.header.srcNodeId;
    const auto route = std::make_pair(receiver, static_cast<uint16_t>(urgent));
    if (ackBatches_.find(route) == ackBatches_.end() && ackBatches_.size() >= config_.receiptLimit) {
        EmitAck(ackBatches_.begin()->second.frame);
        ackBatches_.erase(ackBatches_.begin());
    }
    for (uint32_t offset = 0; offset < ack.dataLen; offset += kAckBytes) {
        auto& batch = ackBatches_[route];
        if (!batch.frame.dataLen) {
            batch.frame = ack; batch.frame.dataLen = 0;
            if (receiver == 0) batch.frame.header.dstNodeId = BROADCAST_NODE_ID;
            batch.dueUs = now + batchDelay;
        }
        std::copy_n(ack.data + offset, kAckBytes, batch.frame.data + batch.frame.dataLen);
        batch.frame.dataLen += kAckBytes;
        if (batch.frame.dataLen / kAckBytes >= config_.ackBatchRecords) {
            EmitAck(batch.frame); ackBatches_.erase(route);
        }
    }
}
void ReliableBusiness::EmitAck(const UnifiedFrame& frame) {
    ++stats_.ackFrames;
    const auto grouped = GroupAck(frame);
    if (grouped.empty()) { ports_.sendAck(frame); return; }
    UnifiedFrame wire = frame;
    wire.dataLen = static_cast<uint16_t>(grouped.size());
    std::copy(grouped.begin(), grouped.end(), wire.data);
    ports_.sendAck(wire);
}
void ReliableBusiness::Validated(const UnifiedFrame& frame, uint64_t now) {
    const auto id = Identity(frame);
    const auto existing = receipts_.find(id);
    if (existing != receipts_.end()) { SendAck(id, id.destination, now, existing->second.urgent); return; }
    if (receipts_.size() >= config_.receiptLimit) {
        receipts_.erase(receiptOrder_.front().first); receiptOrder_.pop_front();
    }
    const bool urgent = UnpackTaskType(frame.nav.reserved) == TASK_COMMAND;
    receipts_[id] = {Fingerprint(frame), now, urgent};
    receiptOrder_.emplace_back(id, now);
    SendAck(id, id.destination, now, urgent);
}
bool ReliableBusiness::HandleDuplicate(const UnifiedFrame& frame, uint16_t receiver, uint64_t now) {
    const auto id = Identity(frame);
    if (receiver != id.destination || frame.dataLen == 0) return false;
    const auto it = receipts_.find(id);
    if (it == receipts_.end() || now-it->second.acceptedUs >= config_.receiptLifetimeUs) return false;
    const auto fingerprint = Fingerprint(frame);
    if (!SecurityCrypto::ConstantTimeEqual(fingerprint.data(), it->second.fingerprint.data(), fingerprint.size())) return false;
    ++stats_.duplicatesSuppressed;
    SendAck(id, receiver, now, it->second.urgent);
    return true;
}
bool ReliableBusiness::HandleAck(const UnifiedFrame& frame, uint16_t receiver, uint64_t now) {
    if (frame.dataLen > BufferConfig::MAX_DATA_SIZE) { ++stats_.invalidAck; return false; }
    if (IsGrouped(frame.data, frame.dataLen)) {
        std::vector<uint8_t> flat;
        if (!ExpandAck(frame.data, frame.dataLen, &flat)) { ++stats_.invalidAck; return false; }
        UnifiedFrame expanded = frame;
        expanded.dataLen = static_cast<uint16_t>(flat.size());
        std::copy(flat.begin(), flat.end(), expanded.data);
        return HandleAck(expanded, receiver, now);
    }
    if (frame.dataLen > kAckBytes) {
        if (frame.dataLen > BufferConfig::MAX_DATA_SIZE || frame.dataLen % kAckBytes) {
            ++stats_.invalidAck; return false;
        }
        if (frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK && receiver == 0) {
            for (uint32_t offset = 0; offset < frame.dataLen; offset += kAckBytes) {
                BusinessIdentity id;
                if (!DecodeAck(frame.data + offset, kAckBytes, id) || frame.header.dstNodeId != 0 ||
                    id.destination != frame.header.srcNodeId) {
                    ++stats_.invalidAck; return false;
                }
            }
            UnifiedFrame forwarded = frame;
            forwarded.header.frameType = FRAME_TYPE_BUSINESS_ACK_DOWNLINK;
            forwarded.header.srcNodeId = 0; forwarded.header.dstNodeId = BROADCAST_NODE_ID;
            QueueAck(forwarded, now); return true;
        }
        bool accepted = false;
        for (uint32_t offset = 0; offset < frame.dataLen; offset += kAckBytes) {
            BusinessIdentity id;
            if (DecodeAck(frame.data + offset, kAckBytes, id) && id.source != receiver) continue;
            UnifiedFrame record = frame; record.dataLen = kAckBytes;
            std::copy_n(frame.data + offset, kAckBytes, record.data);
            accepted = HandleAck(record, receiver, now) || accepted;
        }
        return accepted;
    }
    BusinessIdentity id;
    if (!DecodeAck(frame, id)) { ++stats_.invalidAck; return false; }
    if (frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK && receiver == 0) {
        if (frame.header.srcNodeId != id.destination || frame.header.dstNodeId != 0) { ++stats_.invalidAck; return false; }
        // Opaque center relay. Only the original source authenticates this ACK.
        UnifiedFrame forwarded = frame;
        forwarded.header.frameType = FRAME_TYPE_BUSINESS_ACK_DOWNLINK;
        forwarded.header.srcNodeId = 0; forwarded.header.dstNodeId = id.source;
        QueueAck(forwarded, now);
        return true;
    }
    if (frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK &&
        frame.header.dstNodeId == BROADCAST_NODE_ID && receiver != id.source) return false;
    if (frame.header.frameType != FRAME_TYPE_BUSINESS_ACK_DOWNLINK || receiver != id.source ||
        (frame.header.dstNodeId != id.source && frame.header.dstNodeId != BROADCAST_NODE_ID) ||
        frame.header.srcNodeId != 0) { ++stats_.invalidAck; return false; }
    const auto it = pending_.find(id);
    if (it == pending_.end()) return false; // Late/duplicate ACK cannot resurrect state.
    if (now < it->second.submittedUs) { ++stats_.invalidAck; return false; }
    if (now >= it->second.deadlineUs + config_.ackGraceUs) { ++stats_.deadlineExpired; pending_.erase(it); return false; }
    SecurityKey256 key{};
    if (!ports_.key(id, id.source, key)) { ++stats_.invalidAck; return false; }
    const auto expected = SecurityCrypto::HmacSha256(key, frame.data, kAckAuthenticatedBytes);
    if (!SecurityCrypto::ConstantTimeEqual(expected.data(), frame.data+kAckAuthenticatedBytes, 16)) {
        ++stats_.invalidAck; return false;
    }
    if (config_.adaptiveAckTimeout && it->second.attempts == 1 && it->second.task != TASK_COMMAND)
        ObserveRtt(id.source, now - it->second.submittedUs);
    pending_.erase(it); ++stats_.ackAccepted; return true;
}
void ReliableBusiness::Poll(uint64_t now) {
    for (auto it = ackBatches_.begin(); it != ackBatches_.end();) {
        if (now >= it->second.dueUs) {
            EmitAck(it->second.frame); it = ackBatches_.erase(it);
        } else ++it;
    }
    for (auto it = pending_.begin(); it != pending_.end();) {
        if (now >= it->second.deadlineUs + config_.ackGraceUs) {
            if (it->second.attempts >= config_.maxAttempts) ++stats_.retryExhausted;
            else ++stats_.deadlineExpired;
            it = pending_.erase(it);
        }
        else if (!config_.ackGraceUs && now >= it->second.nextRetryUs && it->second.attempts >= config_.maxAttempts) {
            ++stats_.retryExhausted; it = pending_.erase(it);
        } else ++it;
    }
    while (!receiptOrder_.empty() && now >= receiptOrder_.front().second &&
           now-receiptOrder_.front().second >= config_.receiptLifetimeUs) {
        receipts_.erase(receiptOrder_.front().first); receiptOrder_.pop_front();
    }
}
bool ReliableBusiness::RetryDue(uint16_t source, uint64_t now) {
    BusinessIdentity first; first.source = source;
    for (auto it = pending_.lower_bound(first); it != pending_.end() && it->first.source == source; ++it) {
        auto& entry = *it;
        if (now < entry.second.nextRetryUs ||
            now >= RetryCutoff(entry.second) || entry.second.attempts >= config_.maxAttempts) continue;
        if (!ports_.retry(source, entry.second.bytes, now)) return false;
        ++entry.second.attempts; ++stats_.retries;
        entry.second.nextRetryUs = now + RetryInterval(source, entry.second, now);
        return true;
    }
    return false;
}
void ReliableBusiness::Print() const {
    std::printf("[BUSINESS ARQ] unique=%llu retries=%llu ack_sent=%llu acked=%llu pending=%llu duplicates=%llu invalid_ack=%llu exhausted=%llu expired=%llu ack_frames=%llu\n",
        static_cast<unsigned long long>(stats_.uniqueSubmitted), static_cast<unsigned long long>(stats_.retries),
        static_cast<unsigned long long>(stats_.ackSent), static_cast<unsigned long long>(stats_.ackAccepted),
        static_cast<unsigned long long>(Pending(0)), static_cast<unsigned long long>(stats_.duplicatesSuppressed),
        static_cast<unsigned long long>(stats_.invalidAck), static_cast<unsigned long long>(stats_.retryExhausted),
        static_cast<unsigned long long>(stats_.deadlineExpired), static_cast<unsigned long long>(stats_.ackFrames));
}
} // namespace utc
