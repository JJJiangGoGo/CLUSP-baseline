#ifndef UTC_FLOW_KEY_SECURITY_H
#define UTC_FLOW_KEY_SECURITY_H

#include <array>
#include <cstdint>
#include <map>
#include <vector>

#include "security-crypto.h"

namespace utc {

using FlowId = uint64_t;
using FlowPublicKey = std::array<uint8_t, 32>;
using FlowPrivateKey = std::array<uint8_t, 32>;

enum class FlowKeyState : uint8_t {
    PENDING = 0,
    ESTABLISHING = 1,
    ACTIVE = 2,
    EXPIRED = 3,
    FAILED = 4,
};

inline const char* FlowKeyStateName(FlowKeyState state)
{
    switch (state) {
    case FlowKeyState::PENDING: return "PENDING";
    case FlowKeyState::ESTABLISHING: return "ESTABLISHING";
    case FlowKeyState::ACTIVE: return "ACTIVE";
    case FlowKeyState::EXPIRED: return "EXPIRED";
    case FlowKeyState::FAILED: return "FAILED";
    }
    return "FAILED";
}

struct FlowKeyIdentity {
    FlowId flowId = 0;
    uint16_t srcNodeId = 0;
    uint16_t dstNodeId = 0;
    uint32_t epoch = 0;
    uint8_t version = 1;

    bool operator<(const FlowKeyIdentity& other) const
    {
        if (flowId != other.flowId) return flowId < other.flowId;
        if (srcNodeId != other.srcNodeId) return srcNodeId < other.srcNodeId;
        if (dstNodeId != other.dstNodeId) return dstNodeId < other.dstNodeId;
        if (epoch != other.epoch) return epoch < other.epoch;
        return version < other.version;
    }
};

// Stored only at an endpoint UAV.  The Center directory below intentionally
// has no fields for an ephemeral private key, ECDH shared secret, or FlowKey.
struct EndpointFlowKeyState {
    FlowKeyIdentity identity{};
    FlowKeyState state = FlowKeyState::PENDING;
    FlowPrivateKey localPrivateKey{};
    FlowPublicKey localPublicKey{};
    FlowPublicKey peerPublicKey{};
    SecurityKey256 flowKey{};
    uint64_t nonceA = 0;
    uint64_t nonceB = 0;
    uint64_t createdAtUs = 0;
    uint64_t handshakeDeadlineUs = 0;
    uint64_t activatedAtUs = 0;
    uint64_t expiresAtUs = 0;
    uint32_t handshakeSequence = 0;
    uint32_t nextPacketSequence = 1;
    ReplayWindow dataReplayWindow{};
    ReplayWindow handshakeReplayWindow{};
    bool privateKeyValid = false;
    bool flowKeyValid = false;
    bool peerConfirmationVerified = false;

    void EraseSecrets()
    {
        localPrivateKey.fill(0);
        flowKey.fill(0);
        privateKeyValid = false;
        flowKeyValid = false;
    }
};

struct CenterFlowKeyMetadata {
    FlowKeyIdentity identity{};
    FlowKeyState state = FlowKeyState::PENDING;
    FlowPublicKey publicKeyA{};
    FlowPublicKey publicKeyB{};
    uint64_t nonceA = 0;
    uint64_t nonceB = 0;
    uint64_t createdAtUs = 0;
    uint64_t expiresAtUs = 0;
    uint64_t authorizationVersion = 0;
    uint32_t lastHandshakeSequence = 0;
    bool sourceAuthenticated = false;
    bool destinationAuthenticated = false;
    bool sourceConfirmed = false;
    bool destinationConfirmed = false;
};

struct FlowKeyReplicaDelta {
    uint64_t revision = 0;
    std::vector<CenterFlowKeyMetadata> records;
    std::vector<FlowId> removedFlowIds;
};

class FlowKeyCenterDirectory {
public:
    void Reset()
    {
        m_flows.clear();
        m_recordRevisions.clear();
        m_removalRevisions.clear();
        m_revision = 0;
    }

    bool InsertOrAssign(const CenterFlowKeyMetadata& metadata)
    {
        if (metadata.identity.flowId == 0 ||
            metadata.identity.srcNodeId == 0 ||
            metadata.identity.dstNodeId == 0 ||
            metadata.identity.srcNodeId == metadata.identity.dstNodeId) {
            return false;
        }
        m_flows[metadata.identity.flowId] = metadata;
        m_recordRevisions[metadata.identity.flowId] = ++m_revision;
        m_removalRevisions.erase(metadata.identity.flowId);
        return true;
    }

    CenterFlowKeyMetadata* Find(FlowId flowId)
    {
        auto it = m_flows.find(flowId);
        return it == m_flows.end() ? nullptr : &it->second;
    }

    const CenterFlowKeyMetadata* Find(FlowId flowId) const
    {
        auto it = m_flows.find(flowId);
        return it == m_flows.end() ? nullptr : &it->second;
    }

    std::vector<CenterFlowKeyMetadata> BuildReplicaSnapshot() const
    {
        std::vector<CenterFlowKeyMetadata> snapshot;
        snapshot.reserve(m_flows.size());
        for (const auto& item : m_flows) snapshot.push_back(item.second);
        return snapshot;
    }

    FlowKeyReplicaDelta BuildReplicaDelta(uint64_t afterRevision)
    {
        FlowKeyReplicaDelta delta{};
        delta.revision = m_revision;
        for (const auto& item : m_flows) {
            const auto revision = m_recordRevisions.find(item.first);
            if (revision != m_recordRevisions.end() &&
                revision->second > afterRevision) {
                delta.records.push_back(item.second);
            }
        }
        // The caller's afterRevision is also an acknowledgement from the
        // standby.  Tombstones at or below it are no longer needed; newer
        // ones must remain in the delta so a removed flow cannot reappear
        // after failover.
        for (auto it = m_removalRevisions.begin();
             it != m_removalRevisions.end();) {
            if (it->second <= afterRevision) {
                it = m_removalRevisions.erase(it);
            }
            else {
                delta.removedFlowIds.push_back(it->first);
                ++it;
            }
        }
        return delta;
    }

    template <typename Visitor>
    void ForEachMutable(Visitor&& visitor)
    {
        for (auto& item : m_flows) visitor(item.second);
    }

    void MarkModified(FlowId flowId)
    {
        if (m_flows.find(flowId) == m_flows.end()) return;
        m_recordRevisions[flowId] = ++m_revision;
    }

    bool Remove(FlowId flowId)
    {
        if (m_flows.erase(flowId) == 0) return false;
        m_recordRevisions.erase(flowId);
        m_removalRevisions[flowId] = ++m_revision;
        return true;
    }

    std::size_t RemoveTerminalFlows(uint64_t currentTimeUs,
                                    uint64_t retentionUs)
    {
        std::vector<FlowId> removals;
        for (const auto& item : m_flows) {
            const CenterFlowKeyMetadata& metadata = item.second;
            if (metadata.state != FlowKeyState::EXPIRED &&
                metadata.state != FlowKeyState::FAILED) {
                continue;
            }
            const uint64_t retainFromUs = metadata.expiresAtUs != 0
                ? metadata.expiresAtUs
                : metadata.createdAtUs;
            if (currentTimeUs >= retainFromUs &&
                currentTimeUs - retainFromUs >= retentionUs) {
                removals.push_back(item.first);
            }
        }
        for (FlowId flowId : removals) Remove(flowId);
        return removals.size();
    }

    void ApplyReplicaSnapshot(
        const std::vector<CenterFlowKeyMetadata>& snapshot)
    {
        // A snapshot is authoritative.  Clear records absent from it so a
        // takeover cannot resurrect metadata already purged by the primary.
        Reset();
        for (const auto& metadata : snapshot) InsertOrAssign(metadata);
    }

    void ApplyReplicaDelta(const FlowKeyReplicaDelta& delta)
    {
        for (FlowId flowId : delta.removedFlowIds) {
            m_flows.erase(flowId);
            m_recordRevisions.erase(flowId);
            m_removalRevisions.erase(flowId);
        }
        for (const auto& metadata : delta.records) {
            InsertOrAssign(metadata);
        }
    }

    std::size_t Size() const { return m_flows.size(); }
    uint64_t Revision() const { return m_revision; }

    std::size_t Count(FlowKeyState state) const
    {
        std::size_t count = 0;
        for (const auto& item : m_flows) {
            if (item.second.state == state) ++count;
        }
        return count;
    }

    // Compile-time data modelling is the primary guarantee: Center metadata
    // exposes public material only.  This method makes that invariant visible
    // to tests and operational reporting.
    bool ContainsSecretMaterial() const { return false; }

private:
    std::map<FlowId, CenterFlowKeyMetadata> m_flows;
    std::map<FlowId, uint64_t> m_recordRevisions;
    std::map<FlowId, uint64_t> m_removalRevisions;
    uint64_t m_revision = 0;
};

struct FlowKeyStatistics {
    uint64_t handshakeStarted = 0;
    uint64_t handshakeSuccess = 0;
    uint64_t handshakeFailed = 0;
    uint64_t handshakeTimeout = 0;
    uint64_t handshakeLatencySamples = 0;
    uint64_t handshakeLatencyTotalUs = 0;
    uint64_t handshakeLatencyMaxUs = 0;
    uint64_t activeFlowKeys = 0;
    uint64_t expiredFlowKeys = 0;
    uint64_t e2eEncryptCount = 0;
    uint64_t e2eDecryptCount = 0;
    uint64_t opaqueForwardCount = 0;
    uint64_t centerRelayDecryptCount = 0;
    uint64_t securityQueuePackets = 0;
    uint64_t securityQueueWaitSamples = 0;
    uint64_t securityQueueWaitTotalUs = 0;
    uint64_t securityQueueWaitMaxUs = 0;
    uint64_t ciphertextTamperRejects = 0;
    uint64_t aadTamperRejects = 0;
    uint64_t e2eReplayRejects = 0;
    uint64_t handshakeReplayRejects = 0;
    // Receive-side diagnostics.  These counters separate physical/coding
    // loss from failures after a DATA_FORWARD frame has been decoded.
    uint64_t e2eShapeRejects = 0;
    uint64_t e2eUnknownFlowRejects = 0;
    uint64_t e2eInactiveFlowRejects = 0;
    uint64_t e2eExpiredFlowRejects = 0;
    uint64_t e2eFlowIdentityRejects = 0;
    uint64_t e2ePayloadValidationRejects = 0;
};

class FlowKeyMetrics {
public:
    static void Reset() { Get() = FlowKeyStatistics{}; }
    static FlowKeyStatistics& Mutable() { return Get(); }
    static const FlowKeyStatistics& Snapshot() { return Get(); }

private:
    static FlowKeyStatistics& Get()
    {
        static FlowKeyStatistics statistics;
        return statistics;
    }
};

} // namespace utc

#endif // UTC_FLOW_KEY_SECURITY_H
