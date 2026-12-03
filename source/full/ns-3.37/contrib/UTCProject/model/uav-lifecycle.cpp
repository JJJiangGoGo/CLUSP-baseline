#include "uav-node.h"

namespace utc {
IBusinessReliability* UavNode::m_businessReliability = nullptr;
void UavNode::SetBusinessReliability(IBusinessReliability* service) { m_businessReliability = service; }

std::map<uint32_t, UavNodeInfo>& UavNode::GetUavInfos(){ return m_uavInfos; }

UavNodeInfo* UavNode::GetUavInfoByNodeId(uint16_t nodeId){
        for (auto& kv : m_uavInfos) {
            if (kv.second.nodeId == nodeId) return &kv.second;
        }
        return nullptr;
    }

uint32_t UavNode::GetJoinedCount(){
        uint32_t count = 0;
        for (auto& kv : m_uavInfos) {
            if (kv.second.hasJoined) count++;
        }
        return count;
    }

uint32_t UavNode::ApplySupercomputingCenterSwitch(
        uint8_t activeCenterIndex, uint32_t newEpoch){
        const uint8_t safeCenterIndex = activeCenterIndex > 1 ? 1 : activeCenterIndex;
        uint32_t applied = 0;
        for (auto& kv : m_uavInfos) {
            UavNodeInfo& info = kv.second;
            if (newEpoch <= info.centerEpoch) {
                continue;
            }
            info.centerEpoch = newEpoch;
            info.activeSupercomputingCenterIndex = safeCenterIndex;
            if (info.hasJoined) {
                ++applied;
            }
        }
        return applied;
    }

void UavNode::ConfigureHighBandDegradation(double mmWaveDb,
                                              double terahertzDb){
        m_mmWaveDegradationDb = std::max(0.0, mmWaveDb);
        m_terahertzDegradationDb = std::max(0.0, terahertzDb);
    }

void UavNode::ProcessTimers(uint64_t currentTimeUs){
        for (auto& kv : m_uavInfos) {
            auto& uav = kv.second;

            if (!uav.hasJoined) {
                if (uav.nextActionTimeUs == 0 ||
                    currentTimeUs < uav.nextActionTimeUs) {
                    continue;
                }

                uav.accessRetryCount++;
                SendAccessRequest(kv.first, currentTimeUs);
                if (uav.accessRetryCount >= UavConfig::ACCESS_RETRY_MAX) {
                    uav.nextActionTimeUs = 0;
                    printf("[UAV %u] 接入超时, 停止重试\n", uav.serialNum);
                }
                else {
                    uav.nextActionTimeUs =
                        currentTimeUs + UavConfig::ACCESS_INTERVAL_US;
                }
                continue;
            }

            ProcessFlowKeyLifecycle(uav, currentTimeUs);
            GeneratePendingTraffic(uav, currentTimeUs);
            ProcessFlowKeyLifecycle(uav, currentTimeUs);
            MaybeSendQueueStatus(kv.first, currentTimeUs);
            if (m_businessReliability && m_businessReliability->RetryDue(uav.nodeId, currentTimeUs)) {
                continue;
            }
            const bool businessDue = !uav.pendingPackets.empty();

            if (!businessDue) {
                continue;
            }

            PendingBusinessPacket& headPacket = uav.pendingPackets.front();
            if (!headPacket.directToCenter &&
                !PrepareUavToUavFlow(uav, headPacket, currentTimeUs)) {
                continue;
            }

            if (currentTimeUs < uav.bandSwitchBlockedUntilUs) {
                m_bandSwitchPauseBlockedCount++;
                continue;
            }

            uint8_t currentSlot = 0xFF;
            const SlotCheckResult slotResult =
                CheckAssignedSlot(uav, currentTimeUs, currentSlot);

            if (slotResult == SLOT_WAITING ||
                slotResult == SLOT_ALREADY_USED) {
                continue;
            }

            if (slotResult != SLOT_ALLOWED) {
                if (uav.lastBlockedSuperframeNum !=
                    uav.scheduledSuperframeNum) {
                    uav.lastBlockedSuperframeNum =
                        uav.scheduledSuperframeNum;
                    m_outOfSlotBlockedCount++;
                }
                continue;
            }

            m_strictSlotTxAttempts++;
            if (uav.currentTask == TASK_COMMAND) {
                m_criticalStrictSlotTxAttempts++;
            }

            const bool sent = SendDataReport(
                kv.first,
                currentTimeUs);
            if (sent) {
                uav.lastExecutedSlotId = currentSlot;
                if (uav.scheduledSlotsUsed < uav.scheduledSlotCount) {
                    uav.scheduledSlotsUsed++;
                }
                m_strictSlotTxSuccesses++;
                if (uav.currentTask == TASK_COMMAND) {
                    m_criticalStrictSlotTxSuccesses++;
                }
            }
        }
    }

void UavNode::PrintActualPowerStatistics(){
        uint32_t powerCounts[4] = {0, 0, 0, 0};
        uint32_t joined = 0;
        uint32_t criticalNodes = 0;
        uint32_t criticalPowerGuaranteed = 0;

        for (const auto& kv : m_uavInfos) {
            const auto& uav = kv.second;
            if (!uav.hasJoined) {
                continue;
            }
            joined++;
            const uint8_t power = std::min<uint8_t>(uav.currentPower, 3);
            powerCounts[power]++;

            if (uav.currentTask == TASK_COMMAND) {
                criticalNodes++;
                if (uav.currentPower >=
                    GetTaskRequirement(TASK_COMMAND).minPower) {
                    criticalPowerGuaranteed++;
                }
            }
        }

        const double criticalPowerRate =
            criticalNodes > 0
                ? static_cast<double>(criticalPowerGuaranteed) /
                      static_cast<double>(criticalNodes) * 100.0
                : 0.0;

        printf("[UAV实际功率] 已接入=%u Low=%u Med=%u High=%u Max=%u\n",
            joined, powerCounts[0], powerCounts[1],
            powerCounts[2], powerCounts[3]);
        printf("[UAV实际功率] 指控最低功率保障: %u/%u (%.2f%%)\n",
            criticalPowerGuaranteed, criticalNodes, criticalPowerRate);
    }

uint32_t UavNode::FindUavByNodeId(uint16_t nodeId){
        if (nodeId == BROADCAST_NODE_ID) {
            // 广播帧，返回第一个已接入的UAV（实际会发给所有已接入的）
            for (auto& kv : m_uavInfos) {
                if (kv.second.hasJoined) return kv.first;
            }
            return 0xFFFFFFFF;
        }
        for (auto& kv : m_uavInfos) {
            if (kv.second.nodeId == nodeId) {
                return kv.first;
            }
        }
        return 0xFFFFFFFF;
    }

//==============================================================================
// 静态成员定义
//==============================================================================
std::map<uint32_t, UavNodeInfo> UavNode::m_uavInfos;
uint64_t UavNode::m_trafficGenerationEndTimeUs = 0;
double UavNode::m_mmWaveDegradationDb = 0.0;
double UavNode::m_terahertzDegradationDb = 0.0;
uint32_t UavNode::m_nextSerial = 1000;
uint64_t UavNode::m_resourceCommandsReceived = 0;
uint64_t UavNode::m_resourceCommandsExecuted = 0;
uint64_t UavNode::m_invalidResourceCommands = 0;
uint64_t UavNode::m_mcsCommandMatches = 0;
uint64_t UavNode::m_mcsCommandMismatches = 0;
uint64_t UavNode::m_mcsBelowQosBaselineExecutions = 0;
uint64_t UavNode::m_criticalResourceCommandAttempts = 0;
uint64_t UavNode::m_criticalResourceCommandSuccesses = 0;
uint64_t UavNode::m_surveillanceResourceCommandAttempts = 0;
uint64_t UavNode::m_surveillanceResourceCommandSuccesses = 0;
uint64_t UavNode::m_strictSlotTxAttempts = 0;
uint64_t UavNode::m_strictSlotTxSuccesses = 0;
uint64_t UavNode::m_criticalStrictSlotTxAttempts = 0;
uint64_t UavNode::m_criticalStrictSlotTxSuccesses = 0;
uint64_t UavNode::m_outOfSlotBlockedCount = 0;
uint64_t UavNode::m_bandSwitchExecutions = 0;
uint64_t UavNode::m_bandSwitchPauseBlockedCount = 0;
uint64_t UavNode::m_taskAckReportsSent = 0;
uint64_t UavNode::m_taskAckRedundantCopiesSent = 0;
uint64_t UavNode::m_taskAckRepeatRequests = 0;
uint8_t UavNode::m_taskAckRedundancyCopies = 1;
uint64_t UavNode::m_trafficPoliciesExecuted = 0;
uint64_t UavNode::m_queueStatusReportsSent = 0;
uint64_t UavNode::m_navCorrectionsApplied = 0;
uint64_t UavNode::m_navCorrectionsRejectedStale = 0;
double UavNode::m_navConfidenceSum = 0.0;
double UavNode::m_navPositionAdjustmentAbsCm = 0.0;
double UavNode::m_navVelocityAdjustmentAbsCmPerSec = 0.0;

} // namespace utc
