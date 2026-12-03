// center-controller.h
#ifndef CENTER_CONTROLLER_H
#define CENTER_CONTROLLER_H

#include <cstdint>
#include <cstdio>
#include <ctime>
#include <cstdlib>
#include <iterator>
#include <cstring>
#include <array>
#include <set>
#include <vector>
#include <algorithm>
#include "uav-common.h"
#include "unified-frame.h"
#include "navigation-correct.h"
#include "dynamic-power.h"
#include "multi-band.h"
#include "massive-mimo.h"
#include "noma.h"
#include "multi-channel.h"
#include "repetition-coding.h"
#include "crc-check.h"
#include "utc-thresholds.h"
#include "uav-position-model.h"
#include "ai-interference-detector.h"
#include "crypto-manager.h"
#include "flow-key-security.h"
#include "preloaded-profile.h"
#include "simulation-metrics.h"
#include "latency-guard.h"
#include "link-prediction.h"
#include "dqn-scheduler.h"
#include "dsss-spreading.h"
#include "business-reliability.h"

namespace utc {

//==============================================================================
// 中心节点信息
//==============================================================================
struct CenterNodeInfo {
    uint16_t nodeId;
    uint32_t nUavs;
    bool initialized;
    CenterNodeInfo() : nodeId(0), nUavs(0), initialized(false) {}
};


struct PendingAccessAuthentication {
    uint16_t nodeId = 0;
    AccessReqPayload request{};
    uint64_t serverNonce = 0;
    uint64_t createdAtUs = 0;
};

//==============================================================================
// 中心节点类 - 只使用一体化帧
//==============================================================================
class CenterNode {
public:
    static void SetBusinessReliability(IBusinessReliability* service);
    static bool CopySessionKey(uint16_t nodeId, SecurityKey256& key);
    
    static void ConfigureAiInterferenceDetector(
        const AiInterferenceDetector::Config& config);

    static SecurityKey256 DeriveRelayTrafficKey(uint32_t nUavs);

    static void Initialize(uint32_t nUavs);



    static CenterNodeInfo& GetInfo();

    static std::vector<CenterFlowKeyMetadata> BuildFlowKeyReplicaSnapshot();

    static FlowKeyReplicaDelta BuildFlowKeyReplicaDelta(
        uint64_t afterRevision);

    static void ApplyFlowKeyReplicaSnapshot(
        const std::vector<CenterFlowKeyMetadata>& snapshot);

    static void ConfigureEvaluationFeatures(bool criticalReservationEnabled,
                                            bool mcsAdaptationEnabled);



    // v18：空间复用波束由中心Massive-MIMO处理器维护，终端不参与配对。
    static uint16_t GetAssignedMimoBeam(uint16_t nodeId);

    static void SetTrafficGenerationEndTimeUs(uint64_t endTimeUs);

    // v14：超算平台统一维护业务流生成周期、路径与目标寻址。
    static void ConfigureTrafficPolicy(double centerTrafficRatio);

    static uint32_t ApplyLoadSurgeToNodes(
        const std::vector<uint16_t>& nodeIds,
        double multiplier,
        uint64_t currentTimeUs);

    static void ConfigureInitialTask(uint16_t nodeId,
                                     TaskType task,
                                     bool lockTaskSwitch = false);

    static bool IsTaskSwitchLocked(uint16_t nodeId);

    static bool RequestTaskSwitch(uint16_t nodeId, TaskType newTask,
                                  uint64_t currentTimeUs);

    //==========================================================================
    // 任务切换闭环评估
    //
    // 根据中心维护的 UAVState、链路质量和缓存状态判断是否需要调整任务。
    // 这里只负责产生任务切换请求，真正下发由 BroadcastUnifiedFrame 完成。
    //==========================================================================
    static void EvaluateTaskSwitch(uint64_t currentTimeUs);

    static void SendFrame(const uint8_t* data, uint32_t len);

    // ===== 接收一体化帧 =====
    static void OnFrameReceived(uint16_t srcNodeId, const uint8_t* data, uint32_t len, uint64_t receiveTimeUs = 0);

    // ===== 广播一体化帧（一帧四用） =====
    static void BroadcastUnifiedFrame(uint64_t currentTimeUs);

    static uint32_t GetJoinedCount();

    static void PrintFinalResults(double simTime);

    static bool ReadEnvFlag(const char* name, bool fallback);

    static double ReadEnvDouble(const char* name, double fallback);

    static uint32_t ReadEnvUint(const char* name, uint32_t fallback);

    static bool IsReconBoundedPriorityEnabled();

    static double ReconPriorityT1Ms();

    static double ReconPriorityT2Ms();

    static double ReconPriorityAgeWeight();

    static double ReconPriorityUrgentBoost();

    static double ReconPriorityQueueWeight();

    static double ReconPriorityAgeCapMs();

    static uint32_t ReconPriorityQueueCap();

    static double CalculateLatencyPriorityBoost(
        TaskType task,
        uint32_t pendingPackets,
        uint64_t projectedOldestAgeUs,
        bool latencyUrgent);

    static double CalculateSchedulingScore(uint16_t nodeId);


private:
    static IBusinessReliability* m_businessReliability;
    static uint32_t GetTrafficIntervalUs(
        TaskType task, double loadMultiplier);

    static uint16_t SelectRelayTargetFromDirectory(uint16_t sourceNodeId);

    static void RefreshTrafficPolicy(
        uint16_t nodeId, UAVState& state, TaskType task, bool force);

    static const char* TaskName(TaskType task);

    static uint32_t GetPendingTaskSwitchCount();

    static MultiBandManager s_bandManager;
    static MassiveMimoProcessor s_mimoProcessor;

    static MultiChannelManager s_multiChannelManager;

    struct ResourceGrantRecord {
        uint32_t superframeNum = 0;
        uint64_t superframeStartUs = 0;
        uint8_t startSlot = 0xFF;
        uint8_t slotCount = 0;
        bool distributedSlots = false;
        uint8_t power = 0;
        uint8_t resourceClass =
            UtcThresholds::RESOURCE_CLASS_BEST_EFFORT;
        TaskType task = TASK_IDLE;
        bool valid = false;
    };

    static bool IsReportInsideGrant(
        const ResourceGrantRecord& grant,
        uint64_t reportTimeUs);

    struct SelfHealState {

        // 当前是否正在自愈
        bool active;

        // 是否已经执行资源调整
        bool actionExecuted;

        // 连续恢复正常次数
        uint8_t consecutiveNormal;

        SelfHealState()
            : active(false),
            actionExecuted(false),
            consecutiveNormal(0) {
        }
    };

    struct LinkMonitorLogState {
        bool lowSnrActive = false;
        uint64_t lowSnrStartUs = 0;
        uint64_t lastLogUs = 0;
    };

    static AiInterferenceDetector
        s_interferenceDetector;

    static std::map<uint16_t, InterferenceResult>
        m_interferenceResults;

    static std::map<uint16_t, SelfHealState>
        m_selfHealStates;

    // 正式自愈触发次数
    static uint32_t m_selfHealCount;

    // 连续恢复确认成功次数
    static uint32_t m_selfHealSuccessCount;
    static bool ShouldAdjustResources(uint16_t nodeId, double& outNewSnr);
    
    // 执行资源调整 
    // 返回true：实际执行了功率调整或频段切换
    // 返回false：本次没有执行任何调整
    static bool ApplyResourceAdjustment(
        uint16_t nodeId,
        const ChannelSample& sample);

    static bool AccessProfileMatches(const AccessReqPayload& request,
                                     const PreloadedUavProfile& profile);

    static void HandleAccessRequest(uint16_t srcNodeId,
                                    const UnifiedFrame& frame,
                                    uint64_t receiveTimeUs);

    static void FinalizeAuthenticatedAccess(
        const PendingAccessAuthentication& pending,
        const SecurityKey256& sessionKey,
        const SecurityKey256& wrappedRelayTrafficKey,
        const SecurityTag128& serverProof);

    static void HandleAccessAuth(uint16_t srcNodeId,
                                 const UnifiedFrame& frame,
                                 uint64_t receiveTimeUs);

    static uint32_t NextFlowControlSequence();

    static bool SendFlowKeyDownlink(uint16_t recipientNodeId,
                                    FlowKeyControlPayload message,
                                    uint64_t currentTimeUs);

    static void SendFlowFailureToEndpoints(
        const CenterFlowKeyMetadata& metadata,
        FlowKeyFailureCode failureCode,
        uint64_t currentTimeUs);

    static bool HasPublicKey(const FlowPublicKey& key);

    static bool FlowIdMatchesEndpoints(const FlowKeyControlPayload& message);

    static bool MatchesCenterMetadata(
        const FlowKeyControlPayload& message,
        const CenterFlowKeyMetadata& metadata);

    static void HandleFlowKeyControl(uint16_t srcNodeId,
                                     const UnifiedFrame& frame,
                                     uint64_t receiveTimeUs);

    static void ProcessFlowKeyDirectory(uint64_t currentTimeUs);

    static void HandleDataReport(uint16_t srcNodeId, const UnifiedFrame& frame, uint64_t receiveTimeUs);

    static void ForwardData(uint16_t srcNodeId, uint16_t dstNodeId,
                            const UnifiedFrame& frame,
                            uint64_t receiveTimeUs);
    // 控制面环形游标：保存“下一轮公平准入的起始 nodeId”。
    // 它不是 UAV 侧状态，也不是路由游标；仅由活动超算中心维护，用于在
    // >200 UAV 时打破同等待时间/同QoS节点之间的固定排序偏置。
    static uint16_t m_controlCursor;
    static uint32_t m_taskSwitchRequestCount;
    static uint32_t m_taskSwitchCommandCount;
    static uint32_t m_taskSwitchConfirmCount;
    static uint32_t m_lastCriticalTaskNodeCount;
    static uint64_t m_totalReservedSlots;
    static uint64_t m_totalOrdinarySlots;
    static uint64_t m_totalCriticalMinimumSlots;
    static uint64_t m_totalCriticalExtraSlots;
    static uint64_t m_totalSurveillanceMinimumSlots;
    static uint64_t m_totalSurveillanceExtraSlots;
    static uint64_t m_totalReconnaissanceSlots;
    static uint64_t m_totalIdleSlots;
    static uint64_t m_totalUnusedSlots;
    static uint64_t m_totalActiveResourceLanes;
    static uint32_t m_peakActiveResourceLanes;
    static uint64_t m_totalAvailableLaneSlots;
    static std::array<uint64_t, 3> m_totalBandAllocatedSlots;
    static std::array<uint64_t, 3> m_totalBandScheduledGrants;
    static std::array<uint32_t, 3> m_peakBandScheduledNodes;
    static std::array<std::array<uint64_t,
        UtcThresholds::MULTI_CHANNEL_COUNT>, 3> m_totalBandChannelSlots;
    static uint64_t m_distributedCommandGrants;
    static std::array<uint64_t, 4> m_finalMcsCounts;
    static std::vector<double> m_mcsInputSnrSamples;
    static std::vector<double> m_rawSnrSamples;
    static std::vector<double> m_effectiveSnrSamples;
    static std::vector<double> m_beamformingGainSamples;
    static std::array<std::vector<double>, 3> m_rawSnrSamplesByBand;
    static uint64_t m_unmeasuredSnrFallbackCount;
    static std::set<uint16_t> m_unmeasuredSnrFallbackNodes;
    static uint64_t m_reconBoundedFreshCount;
    static uint64_t m_reconBoundedAgingCount;
    static uint64_t m_reconBoundedEscalatedCount;
    static double m_reconBoundedBoostSum;
    static double m_reconBoundedBoostMax;
    static bool m_criticalReservationEnabled;
    static bool m_mcsAdaptationEnabled;
    static uint32_t m_resourceShortageCount;
    static uint32_t m_criticalMinimumShortageFrames;
    static uint32_t m_surveillanceMinimumShortageFrames;
    static uint64_t m_criticalGuaranteeAttempts;
    static uint64_t m_criticalGuaranteeSuccesses;
    static uint64_t m_totalGeneratedControlCommands;
    static uint64_t m_totalSerializedControlCommands;
    static uint32_t m_controlCommandMismatchCount;

    // 控制命令容量与跨超帧公平轮转统计。
    // 这些指标专门描述“单帧最多200条命令”造成的延后，不等同于
    // 频段×信道业务时隙不足，因此与 m_resourceShortageCount 分开。
    static uint64_t m_controlDeferredFrames;
    static uint64_t m_totalControlDeferredCommands;
    static uint32_t m_peakControlDeferredCommands;
    static uint64_t m_controlHardOverflowFrames;
    static uint64_t m_controlRotationFrames;
    static std::array<uint64_t, 4> m_controlDeferredByTask;

    static std::array<uint64_t, 4> m_redundancyCommandDecisions;
    static uint64_t m_redundancyLevelChanges;
    static std::map<uint16_t, uint8_t> m_lastRedundancyByNode;
    static uint64_t m_trafficPoliciesIssued;
    static uint64_t m_centralAddressDecisions;
    static uint64_t m_queueTelemetryReports;
    static uint64_t m_resourceExecutionAckReports;
    static uint64_t m_resourceExecutionAckValidReports;
    static uint64_t m_strictSlotReportAttempts;
    static uint64_t m_strictSlotReportSuccesses;
    static uint64_t m_criticalStrictSlotReportAttempts;
    static uint64_t m_criticalStrictSlotReportSuccesses;
    static std::map<uint16_t, ResourceGrantRecord> m_lastResourceGrants;
    static std::map<uint16_t, ResourceGrantRecord> m_previousResourceGrants;
    // 静态成员
    static CenterNodeInfo m_info;
    static uint32_t m_nextNodeId;
    static uint32_t m_currentSuperframe;
    static uint32_t m_totalBeaconsSent;
    static uint32_t m_globalSlotCounter;
    // 用于保证大量 UAV 节点公平获得控制资源
    static uint16_t m_scheduleNodeId;
    static std::map<uint32_t, uint16_t> m_serialToNodeId;
    static std::map<uint16_t, uint32_t> m_nodeToSerial;
    static std::map<uint16_t, SecurityKey256> m_nodeSessionKeys;
    static std::map<uint32_t, PreloadedUavProfile> m_provisionedProfiles;
    static std::map<uint32_t, PendingAccessAuthentication> m_pendingAccessAuth;
    static uint32_t m_accessNonceCounter;
    static SecurityKey256 m_relayTrafficKey;
    static FlowKeyCenterDirectory m_flowDirectory;
    static std::map<uint16_t, ReplayWindow> m_flowHandshakeReplayWindows;
    static uint32_t m_nextFlowControlSequence;
    static uint64_t m_nextFlowKeyMaintenanceUs;
    static std::map<uint16_t, TaskType> m_initialTaskPlan;
    static std::set<uint16_t> m_taskSwitchLockedNodes;
    static uint64_t m_trafficGenerationEndTimeUs;
    static double m_centerTrafficRatio;
    static NavigationCorrectionGenerator m_navGen;
    static std::map<uint16_t,uint64_t> m_waitTime;
    static std::map<uint16_t, LinkMonitorLogState> m_linkMonitorLogStates;
    static uint64_t m_linkMonitorEntryLogs;
    static uint64_t m_linkMonitorPeriodicLogs;
    static uint64_t m_linkMonitorRecoveryLogs;
    static uint64_t m_linkMonitorSuppressedLogs;
    static std::map<uint16_t, uint64_t> m_dqnLastChannelSwitchUs;
    static std::map<uint16_t, uint64_t> m_dqnLastBandSwitchUs;
};

} // namespace utc

#endif // CENTER_CONTROLLER_H
