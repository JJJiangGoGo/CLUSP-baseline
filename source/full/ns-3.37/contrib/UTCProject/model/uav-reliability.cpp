#include "uav-node.h"

namespace utc {
bool UavNode::TryRetransmitBusiness(uint16_t nodeId,
                                    const std::vector<uint8_t>& bytes,
                                    uint64_t nowUs) {
    UavNodeInfo* uav = GetUavInfoByNodeId(nodeId);
    if (!uav || !uav->hasJoined || nowUs < uav->bandSwitchBlockedUntilUs) return false;
    uint8_t slot = 0xff;
    if (CheckAssignedSlot(*uav, nowUs, slot) != SLOT_ALLOWED) return false;
    UnifiedFrame frame;
    if (!frame.FromBuffer(bytes.data(), static_cast<uint32_t>(bytes.size())) ||
        frame.header.srcNodeId != nodeId || frame.header.frameType != FRAME_TYPE_DATA_REPORT ||
        frame.dataLen == 0) return false;
    // Exact ciphertext replay: never invoke Encrypt again with the old nonce.
    // Authorization is checked at this attempt's actual submission time.
    frame.header.attemptTimeUs = nowUs;
    const auto oldStatus = frame.nav.reserved;
    frame.nav.reserved = PackTaskStatus(UnpackTaskType(oldStatus), UnpackTaskVersion(oldStatus), false,
        uav->resourceCommandExecuted, uav->resourceGrantValid, uav->resourceReservationClass,
        uav->scheduledSlotCount, uav->currentPower, false, UnpackLatencyProtected(oldStatus),
        UnpackRedundancyLevel(oldStatus));
    frame.nav.velCorrectionX = static_cast<int32_t>(uav->pendingPackets.size() +
        (m_businessReliability ? m_businessReliability->Demand(nodeId, nowUs) : 0));
    frame.nav.velCorrectionY = static_cast<int32_t>(std::min<uint64_t>(
        GetNodeOldestPendingAgeUs(nodeId, nowUs), INT32_MAX));
    std::array<uint8_t, BufferConfig::MAX_MESSAGE_SIZE> attempt{};
    const uint32_t length = frame.ToBuffer(attempt.data(), attempt.size());
    if (!length) return false;
    uav->lastExecutedSlotId = slot;
    if (uav->scheduledSlotsUsed < uav->scheduledSlotCount) ++uav->scheduledSlotsUsed;
    ++m_strictSlotTxAttempts; ++m_strictSlotTxSuccesses;
    ++uav->packetsSent; ++g_totalPacketsSent;
    SendFrame(attempt.data(), length);
    return true;
}
} // namespace utc
