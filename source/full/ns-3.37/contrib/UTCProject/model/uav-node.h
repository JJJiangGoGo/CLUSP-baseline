// uav-node.h
#ifndef UAV_NODE_H
#define UAV_NODE_H

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <cmath>
#include <map>
#include <queue>
#include <unordered_map>
#include <cstring>
#include <algorithm>
#include <climits>
#include <iterator>
#include "uav-common.h"
#include "unified-frame.h"
#include "buffer-config.h"
#include "repetition-coding.h"
#include "crc-check.h"
#include "crypto-manager.h"
#include "flow-key-security.h"
#include "flow-key-crypto.h"
#include "preloaded-profile.h"
#include "utc-thresholds.h"
#include "link-budget-model.h"
#include "uav-position-model.h"
#include "dynamic-power.h"
#include "simulation-metrics.h"
#include "latency-guard.h"
#include "link-prediction.h"
#include "massive-mimo.h"
#include "multi-band.h"
#include "noma.h"
#include "business-reliability.h"

namespace utc {

//==============================================================================
// UAV配置
//==============================================================================
struct UavConfig {
    static constexpr uint64_t ACCESS_INTERVAL_US =
        UtcThresholds::ACCESS_RETRY_INTERVAL_US;
    static constexpr uint32_t ACCESS_RETRY_MAX =
        UtcThresholds::ACCESS_RETRY_MAX;
    static constexpr uint64_t INITIAL_DELAY_US =
        UtcThresholds::ACCESS_INITIAL_DELAY_US;
    static constexpr uint64_t START_STEP_US =
        UtcThresholds::ACCESS_START_STEP_US;
};

// 终端本地只保存由超算业务流策略产生的FIFO数据。
// 路径、目标地址、周期和优先级均不在UAV端计算。
struct PendingBusinessPacket {
    uint64_t generationTimeUs = 0;
    TaskType task = TASK_IDLE;
    uint16_t dstNodeId = 0;
    bool directToCenter = true;
    FlowId flowId = 0;
    bool securityQueued = false;
    uint64_t securityQueueEnterUs = 0;
};

//==============================================================================
// UAV时钟状态
//==============================================================================
struct UavClockState {
    uint64_t localTimeUs;
    uint64_t lastSyncTime;
    bool clockSynced;
    UavClockState() : localTimeUs(0), lastSyncTime(0), clockSynced(false) {}
};

//==============================================================================
// UAV导航状态
//
// 单位保持与一体化帧一致：位置=cm，速度=cm/s。中心下发的导航修正
// 被解释为“相对基准的当前绝对修正量”，因此终端应用相邻两次修正量之差，
// 避免把同一个绝对修正值在每个10 ms超帧里重复累加。
//==============================================================================
struct UavNavigationState {
    double positionXcm = 0.0;
    double positionYcm = 0.0;
    double positionZcm = 0.0;
    double velocityXcmPerSec = 0.0;
    double velocityYcmPerSec = 0.0;
    double velocityZcmPerSec = 0.0;
    int32_t lastPosCorrectionX = 0;
    int32_t lastPosCorrectionY = 0;
    int32_t lastPosCorrectionZ = 0;
    int32_t lastVelCorrectionX = 0;
    int32_t lastVelCorrectionY = 0;
    int32_t lastVelCorrectionZ = 0;
    uint64_t lastUpdateUs = 0;
    uint64_t appliedCorrections = 0;
    bool initialized = false;
};

//==============================================================================
// UAV节点信息
//==============================================================================
struct UavNodeInfo {
    uint32_t idx;
    PreloadedUavProfile preloadedProfile;
    uint32_t serialNum;
    uint16_t nodeId;
    SecurityKey256 sessionKey{};
    SecurityKey256 relayTrafficKey{};
    bool sessionKeyValid;
    bool relayTrafficKeyValid;
    std::map<FlowId, EndpointFlowKeyState> flowKeys;
    // Direct index for the current outbound flow of each destination.  The
    // flow map keeps full lifecycle history, while the hot data path must not
    // scan that history for every generated packet.
    std::map<uint16_t, FlowId> outboundFlowByDestination;
    uint32_t nextFlowCounter;
    uint32_t nextFlowControlSequence;
    uint64_t nextFlowLifecycleCheckUs;
    ReplayWindow flowControlReplayWindow;
    uint64_t accessClientNonce;
    uint64_t accessServerNonce;
    uint16_t pendingAccessNodeId;
    bool accessChallengeValid;
    bool hasJoined;
    // SessionKey-protected UAV->Center traffic carries a 32-bit sequence in
    // UnifiedFrameHeader and CryptoManager's replay window.  Keep the sender
    // counter equally wide so long runs cannot wrap at 65535 and have every
    // subsequent packet rejected as a replay.
    uint32_t seqNum;
    uint32_t pendingData;
    std::deque<PendingBusinessPacket> pendingPackets;
    uint64_t nextTrafficGenerationUs;
    uint32_t configuredTrafficIntervalUs;
    uint16_t configuredTrafficDstNodeId;
    bool configuredDirectToCenter;
    uint8_t trafficFlowVersion;
    bool trafficPolicyInstalled;
    uint64_t nextQueueStatusReportUs;
    uint64_t lastQueueStatusHeartbeatUs;
    uint32_t lastReportedPendingData;
    uint64_t lastReportedOldestAgeUs;
    bool loadChangePending;
    uint8_t loadChangeBaselineSlots;
    uint32_t packetsSent;
    uint8_t bandId;          // 新增：当前频段
    uint8_t beamId;          // 新增：MIMO波束ID
    uint8_t currentPower;
    uint8_t currentMcs;
    uint8_t currentRedundancyLevel; // 中心下发；UAV仅执行，不自主选择

    // 双超算中心主备状态。
    // activeSupercomputingCenterIndex 仅表示当前应服从 A(0) 还是 B(1)；
    // 它不是 UAV 的本地选举结果，而是中心管理平面下发后的执行状态。
    // centerEpoch 用于拒绝旧中心恢复后发送的过期控制状态，防止双主。
    uint8_t activeSupercomputingCenterIndex;
    uint32_t centerEpoch;
    uint8_t scheduledSlotId;
    uint8_t scheduledSlotCount;
    bool scheduledSlotsDistributed;
    uint8_t scheduledSlotsUsed;
    uint8_t lastExecutedSlotId;
    uint8_t resourceReservationClass;
    uint32_t scheduledSuperframeNum;
    uint64_t scheduledSuperframeStartUs;
    uint32_t lastBlockedSuperframeNum;
    bool resourceCommandExecuted;
    bool resourceGrantValid;
    uint8_t channelId;
    uint64_t bandSwitchBlockedUntilUs;
    UavClockState clock;
    UavNavigationState navigation;
    NavCorrectionField navCorrection;
    uint64_t navCorrectionTime;
    uint16_t navConfidence;
    uint32_t accessRetryCount;
    uint64_t nextActionTimeUs;
    TaskType currentTask;
    uint64_t taskStartTime;
    uint8_t taskVersion;
    bool taskAckPending = false;
    bool taskChanged = false;

    UavNodeInfo()
        : idx(0), preloadedProfile(), serialNum(0), nodeId(0), sessionKey(),
          relayTrafficKey(), sessionKeyValid(false), relayTrafficKeyValid(false),
          nextFlowCounter(1), nextFlowControlSequence(1),
          nextFlowLifecycleCheckUs(0),
          accessClientNonce(0), accessServerNonce(0),
          pendingAccessNodeId(0), accessChallengeValid(false), hasJoined(false),
          seqNum(0), pendingData(0), nextTrafficGenerationUs(0),
          configuredTrafficIntervalUs(0), configuredTrafficDstNodeId(0),
          configuredDirectToCenter(true), trafficFlowVersion(0),
          trafficPolicyInstalled(false), nextQueueStatusReportUs(0),
          lastQueueStatusHeartbeatUs(0), lastReportedPendingData(0),
          lastReportedOldestAgeUs(0),
          loadChangePending(false),
          loadChangeBaselineSlots(0), packetsSent(0),
          bandId(0), beamId(0), currentPower(1),
          currentMcs(1),
          currentRedundancyLevel(static_cast<uint8_t>(
              RepetitionCoder::REDUNDANCY_MEDIUM)),
          activeSupercomputingCenterIndex(0), centerEpoch(1),
          scheduledSlotId(0xFF), scheduledSlotCount(0),
          scheduledSlotsDistributed(false), scheduledSlotsUsed(0),
          lastExecutedSlotId(0xFF),
          resourceReservationClass(UtcThresholds::RESOURCE_CLASS_BEST_EFFORT),
          scheduledSuperframeNum(0), scheduledSuperframeStartUs(0),
          lastBlockedSuperframeNum(0xFFFFFFFFu),
          resourceCommandExecuted(false), resourceGrantValid(false),
          channelId(0), bandSwitchBlockedUntilUs(0),
          navCorrectionTime(0), navConfidence(10000),
          accessRetryCount(0), nextActionTimeUs(0), currentTask(TASK_IDLE),
          taskStartTime(0), taskVersion(0) {}
};

//==============================================================================
// UAV节点类 - 只使用一体化帧
//==============================================================================
class UavNode {
public:
    static void SetBusinessReliability(IBusinessReliability* service);
    static bool TryRetransmitBusiness(uint16_t nodeId, const std::vector<uint8_t>& bytes, uint64_t nowUs);
    // Business generation uses the configured traffic-window cutoff.  Protocol
    // timers remain active after this instant so already-generated work can
    // drain through FlowKey, scheduling and radio queues.
    static void SetTrafficGenerationEndTimeUs(uint64_t cutoffUs);
    static void CreateUavNodes(uint32_t nUavs);

    static std::map<uint32_t, UavNodeInfo>& GetUavInfos();

    static UavNodeInfo* GetUavInfoByNodeId(uint16_t nodeId);

    static uint32_t GetJoinedCount();


    /**
     * 执行超算中心主备切换。
     *
     * 该接口故意只接受“更大的 epoch”。UAV 不比较两个中心的链路质量，
     * 不发起 leader election，也不决定谁应当成为中心；它只是执行中心管理
     * 平面已经确定的 activeCenterIndex。这样仍保持严格集中式职责边界。
     *
     * @return 实际接受并更新中心 epoch 的 UAV 数量，可作为切换执行确认统计。
     */
    static uint32_t ApplySupercomputingCenterSwitch(
        uint8_t activeCenterIndex, uint32_t newEpoch);


    static void ConfigureTaskAckRedundancy(uint8_t copies);

    static void ConfigureHighBandDegradation(double mmWaveDb,
                                              double terahertzDb);

    // v14: 业务周期、路径和目标地址由中心控制命令下发。
    // UAV端不再提供业务策略配置、目标选择或负荷策略计算接口。

    static uint64_t GetPendingPacketCount(TaskType task);

    static uint64_t GetTotalPendingPacketCount();

    static uint64_t GetOldestPendingAgeUs(uint64_t currentTimeUs);

    static uint64_t GetNodeOldestPendingAgeUs(
        uint16_t nodeId,
        uint64_t currentTimeUs);

    static void SendFrame(const uint8_t* data, uint32_t len);

    // ===== 只接收一体化帧 =====
    static void OnFrameReceived(uint16_t srcNodeId, const uint8_t* data, uint32_t len,
                                uint32_t targetUavIdx = 0xFFFFFFFF,
                                uint64_t receiveTimeUs = 0);

    static void ProcessTimers(uint64_t currentTimeUs);

    static void PrintResourceExecutionStatistics();

    static void PrintActualPowerStatistics();

    struct NavigationSummarySnapshot {
        uint32_t joinedNodes = 0;
        uint32_t correctedNodes = 0;
        uint64_t correctionsApplied = 0;
        uint64_t correctionsRejected = 0;
        double averagePositionAdjustmentCm = 0.0;
        double averageVelocityAdjustmentCmPerSec = 0.0;
    };

    static NavigationSummarySnapshot GetNavigationSummarySnapshot();

    static void PrintNavigationStatistics();

private:
    static IBusinessReliability* m_businessReliability;
    enum SlotCheckResult : uint8_t {
        SLOT_ALLOWED = 0,
        SLOT_WAITING = 1,
        SLOT_NO_GRANT = 2,
        SLOT_EXPIRED = 3,
        SLOT_ALREADY_USED = 4
    };

    static SlotCheckResult CheckAssignedSlot(
        const UavNodeInfo& uav,
        uint64_t currentTimeUs,
        uint8_t& outSlotId);

    static void DiscardPendingPacketsForTaskSwitch(UavNodeInfo& uav);

    static void ResetResourceExecutionStatistics();

    static uint32_t NextFlowControlSequence(UavNodeInfo& uav);

    static FlowId AllocateFlowId(UavNodeInfo& uav, uint16_t dstNodeId);

    static bool SendFlowKeyUplink(UavNodeInfo& uav,
                                  FlowKeyControlPayload payload,
                                  uint64_t currentTimeUs);

    static void MarkFlowFailed(EndpointFlowKeyState& state);

    static void SendFlowFailure(UavNodeInfo& uav,
                                const EndpointFlowKeyState& state,
                                FlowKeyFailureCode failureCode,
                                uint64_t currentTimeUs);

    static EndpointFlowKeyState* FindActiveFlowForDestination(
        UavNodeInfo& uav,
        uint16_t dstNodeId,
        uint64_t currentTimeUs);

    static EndpointFlowKeyState* FindEstablishingFlowForDestination(
        UavNodeInfo& uav,
        uint16_t dstNodeId,
        uint64_t currentTimeUs);

    static bool StartFlowHandshake(UavNodeInfo& uav,
                                   PendingBusinessPacket& packet,
                                   uint64_t currentTimeUs);

    static bool PrepareUavToUavFlow(UavNodeInfo& uav,
                                    PendingBusinessPacket& packet,
                                    uint64_t currentTimeUs);

    static void ProcessFlowKeyLifecycle(UavNodeInfo& uav,
                                        uint64_t currentTimeUs);

    static void HandleFlowKeyDownlink(uint32_t uavIdx,
                                      const UnifiedFrame& frame,
                                      uint64_t receiveTimeUs);

    static FlowKeyDerivationContext MakeFlowDerivationContextForNode(
        const EndpointFlowKeyState& state,
        uint16_t ownerNodeId);

    // ===== 安全接入：处理中心 challenge 并返回 HMAC 证明 =====
    static void HandleAccessChallenge(const UnifiedFrame& frame,
                                      uint64_t receiveTimeUs);

    // ===== 验证中心证明，本地派生 SessionKey 后才完成接入 =====
    static void HandleAccessAccept(const UnifiedFrame& frame,
                                   uint64_t receiveTimeUs);

    static uint32_t FindUavByNodeId(uint16_t nodeId);

    static bool ApplyNavigationCorrection(UavNodeInfo& uav,
                                          const NavCorrectionField& nav,
                                          uint64_t receiveTimeUs);

    // ===== 处理信标导航帧（一帧四用） =====
    static void HandleBcnNav(uint32_t uavIdx, const UnifiedFrame& frame, uint64_t receiveTimeUs);

    static void HandleDataForward(uint32_t uavIdx, const UnifiedFrame& frame, uint64_t receiveTimeUs);


    static void ExecuteCommand(uint32_t uavIdx, const ControlField::Command& cmd,
                               uint64_t executionTimeUs,
                               uint64_t superframeStartUs,
                               uint32_t superframeNum);

    static bool SendQueueStatusReport(
        uint32_t uavIdx, uint64_t currentTimeUs);

    static void MaybeSendQueueStatus(
        uint32_t uavIdx, uint64_t currentTimeUs);

    static bool SendTaskAckReport(uint32_t uavIdx, uint64_t currentTimeUs);

    static void SendAccessRequest(uint32_t uavIdx, uint64_t currentTimeUs);

    static void GeneratePendingTraffic(UavNodeInfo& uav,
                                       uint64_t currentTimeUs);

    static bool SendDataReport(uint32_t uavIdx,
                               uint64_t currentTimeUs);

    static std::map<uint32_t, UavNodeInfo> m_uavInfos;
    static uint64_t m_trafficGenerationEndTimeUs;
    static double m_mmWaveDegradationDb;
    static double m_terahertzDegradationDb;
    static uint32_t m_nextSerial;
    static uint64_t m_resourceCommandsReceived;
    static uint64_t m_resourceCommandsExecuted;
    static uint64_t m_invalidResourceCommands;
    static uint64_t m_mcsCommandMatches;
    static uint64_t m_mcsCommandMismatches;
    static uint64_t m_mcsBelowQosBaselineExecutions;
    static uint64_t m_criticalResourceCommandAttempts;
    static uint64_t m_criticalResourceCommandSuccesses;
    static uint64_t m_surveillanceResourceCommandAttempts;
    static uint64_t m_surveillanceResourceCommandSuccesses;
    static uint64_t m_strictSlotTxAttempts;
    static uint64_t m_strictSlotTxSuccesses;
    static uint64_t m_criticalStrictSlotTxAttempts;
    static uint64_t m_criticalStrictSlotTxSuccesses;
    static uint64_t m_outOfSlotBlockedCount;
    static uint64_t m_bandSwitchExecutions;
    static uint64_t m_bandSwitchPauseBlockedCount;
    static uint64_t m_taskAckReportsSent;
    static uint64_t m_taskAckRedundantCopiesSent;
    static uint64_t m_taskAckRepeatRequests;
    static uint8_t m_taskAckRedundancyCopies;
    static uint64_t m_trafficPoliciesExecuted;
    static uint64_t m_queueStatusReportsSent;
    static uint64_t m_navCorrectionsApplied;
    static uint64_t m_navCorrectionsRejectedStale;
    static double m_navConfidenceSum;
    static double m_navPositionAdjustmentAbsCm;
    static double m_navVelocityAdjustmentAbsCmPerSec;
    

};

} // namespace utc

#endif // UAV_NODE_H
