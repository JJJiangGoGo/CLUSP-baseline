// scratch/utc-sim.cc
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <filesystem>
#include <ctime>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#if __has_include("ns3/core-module.h") && __has_include("ns3/network-module.h")
#define UTC_HAS_NS3_RUNTIME 1
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#else
#define UTC_HAS_NS3_RUNTIME 0
#endif

#include "../contrib/UTCProject/model/unified-frame.h"
#include "../contrib/UTCProject/model/uav-common.h"
#include "../contrib/UTCProject/model/uav-node.h"
#include "../contrib/UTCProject/model/center-controller.h"
#include "../contrib/UTCProject/model/repetition-coding.h"
#include "../contrib/UTCProject/model/dynamic-power.h"
#include "../contrib/UTCProject/model/buffer-config.h"
#include "../contrib/UTCProject/model/multi-band.h"
#include "../contrib/UTCProject/model/massive-mimo.h"
#include "../contrib/UTCProject/model/noma.h"
#include "../contrib/UTCProject/model/simulation-metrics.h"
#include "../contrib/UTCProject/model/utc-thresholds.h"
#include "../contrib/UTCProject/model/uav-position-model.h"
#include "../contrib/UTCProject/model/utc-spectrum-radio.h"
#include "../contrib/UTCProject/model/interference-ber-model.h"
#include "../contrib/UTCProject/model/dsss-spreading.h"
#include "../contrib/UTCProject/model/anti-jam-resource-coordinator.h"
#include "../contrib/UTCProject/model/latency-guard.h"
#include "../contrib/UTCProject/model/link-prediction.h"
#include "../contrib/UTCProject/model/dqn-scheduler.h"
#include "../contrib/UTCProject/model/downlink-deadline-scheduler.h"
#include "../contrib/UTCProject/model/dual-supercomputing-failover.h"
#include "../contrib/UTCProject/model/reliable-business.h"

using namespace utc;

static std::unique_ptr<ReliableBusiness> g_businessReliability;
static bool g_enableBusinessArq = true;
static bool g_dropFirstBusiness = false, g_dropFirstAck = false, g_dropAllAcks = false;
static uint64_t g_businessAckTimeoutUs = 40000;
static uint32_t g_businessMaxAttempts = 4;

std::map<uint16_t, uint32_t> g_nodeIdToUavIdx;

namespace utc {

// This counter is local to the executable. Shared module counters are defined
// once in model/buffer-config.cpp so every ns-3 executable can link libUTCProject.
uint64_t g_phyDataPackets = 0;

} // namespace utc

#include "../contrib/UTCProject/model/simulation-runtime.h"


//==============================================================================
// 可配置物理层与事件化信道参数
//==============================================================================
static double g_errorRate = 0.0;
static uint64_t g_errorInjected = 0;
static double g_uplinkRateMbps =
    UtcThresholds::DEFAULT_UPLINK_RATE_MBPS;
static double g_downlinkRateMbps =
    UtcThresholds::DEFAULT_DOWNLINK_RATE_MBPS;
static double g_controlRateMbps =
    UtcThresholds::DEFAULT_CONTROL_RATE_MBPS;
static uint64_t g_centerProcessingDelayUs =
    UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US;
static uint64_t g_uavProcessingDelayUs =
    UtcThresholds::DEFAULT_UAV_PROCESSING_DELAY_US;
static double g_loadSurgeMultiplier =
    UtcThresholds::LOAD_SURGE_MULTIPLIER;
static uint64_t g_trafficGenerationEndUs = 0;
static uint64_t g_maxDrainTimeUs = 0;
static bool g_fixedAckStudyCutoff = false;
static uint64_t g_actualEndTimeUs = 0;
static uint64_t g_legacyBusinessFramesInFlight = 0;
static SimulationMetrics::SummarySnapshot g_cutoffSnapshot;
static uint64_t g_postCutoffDeliveryCount = 0;
static uint64_t g_postCutoffOverTargetCount = 0;
static bool g_postCutoffSampleValid = false;
static uint16_t g_postCutoffSampleSrcNodeId = 0;
static uint16_t g_postCutoffSampleDstNodeId = 0;
static uint64_t g_postCutoffSampleGenerationUs = 0;
static uint64_t g_postCutoffSampleDeliveryUs = 0;

enum class DrainState : uint8_t {
    ACTIVE = 0,
    DRAINING = 1,
    COMPLETE = 2,
    TIMEOUT = 3
};

static DrainState g_drainState = DrainState::ACTIVE;
static uint64_t g_positionUpdateIntervalUs = 100000;
static uint64_t g_lastMobilitySummaryUs = 0;
static uint64_t g_mobilityConsistencyWarnings = 0;
static std::vector<uint16_t> g_fixedLoadSurgeNodeIds;

// Console/detail-log split. Detailed diagnostics continue
// to stdout, but stdout is redirected to an automatically named detailed log
// in concise mode.  Only the operator-facing progress/acceptance summary uses
// stderr, keeping the terminal readable without deleting diagnostic evidence.
static bool g_conciseConsole = true;
static uint64_t g_lastConsoleProgressUs = 0;
static std::string g_detailLogPath;

static std::string BuildLogTimestamp()
{
    std::time_t now = std::time(nullptr);
    std::tm local{};
#if defined(_WIN32)
    localtime_s(&local, &now);
#else
    localtime_r(&now, &local);
#endif
    char buffer[32] = {};
    std::strftime(buffer, sizeof(buffer), "%Y%m%d-%H%M%S", &local);
    return buffer;
}

static bool StartDetailedLog(const std::string& requestedPath,
                             const std::string& safeScenario,
                             uint32_t randomSeed,
                             bool berEnabled)
{
    if (!g_conciseConsole) {
        return true;
    }
    std::filesystem::path logPath;
    if (!requestedPath.empty()) {
        logPath = requestedPath;
    } else {
        std::string stem = "utc_" + safeScenario;
        if (berEnabled) {
            stem += "_ber0db";
        }
        stem += "_seed" + std::to_string(randomSeed) + "_" +
                BuildLogTimestamp() + ".log";
        logPath = std::filesystem::path("logs") / stem;
    }
    std::error_code ec;
    if (logPath.has_parent_path()) {
        std::filesystem::create_directories(logPath.parent_path(), ec);
    }
    g_detailLogPath = logPath.string();
    FILE* redirected = std::freopen(g_detailLogPath.c_str(), "w", stdout);
    if (redirected == nullptr) {
        std::fprintf(stderr,
            "[CLUSP] WARNING: cannot create detailed log: %s; falling back to full console.\n",
            g_detailLogPath.c_str());
        g_conciseConsole = false;
        g_detailLogPath.clear();
        return false;
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    return true;
}

// 双超算中心切换专项参数。
// 这里的 centerInterference 与业务面 0 dB BER 专项分离：前者模拟“活动超算
// 中心本身受到持续严重干扰/控制面不可持续使用”，后者模拟某个无线资源上的
// 业务比特误码。分开建模可避免把两种物理含义不同的测试混为同一指标。
static bool g_enableCenterInterferenceTest = false;
static uint64_t g_centerInterferenceStartUs = 6000000;
static uint64_t g_centerInterferenceEndUs = 6200000;

enum class RadioMode {
    SPECTRUM,
    LEGACY
};

static RadioMode g_radioMode = RadioMode::SPECTRUM;
static const char* g_requestedRadioMode = "spectrum";
static const char* g_requestedSpectrumPropagationMode = "targeted";
#if UTC_HAS_NS3_SPECTRUM
static UtcSpectrumRadio::PropagationMode g_spectrumPropagationMode =
    UtcSpectrumRadio::PropagationMode::TARGETED;
#endif
static constexpr uint32_t RX_ENDPOINT_CENTER = 0xFFFFFFFDu;
static constexpr uint32_t RX_ENDPOINT_ALL_UAVS = 0xFFFFFFFFu;

#if UTC_HAS_NS3_SPECTRUM
static UtcSpectrumRadio g_spectrumRadio;
#endif

// 0=高优先级控制信道，1=共享上行信道，2=共享下行信道。
static std::map<uint16_t, uint64_t> g_channelBusyUntilUs;
static uint64_t g_channelFramesScheduled = 0;
static uint64_t g_totalSerializationDelayUs = 0;
static uint64_t g_totalPropagationDelayUs = 0;
static uint64_t g_totalQueueDelayUs = 0;
static uint64_t g_maxQueueDelayUs = 0;
static uint64_t g_bandPhyFrames[3] = {};
static uint64_t g_bandPhyBytes[3] = {};
static uint64_t g_bandReportFrames[3] = {};
static uint64_t g_bandForwardFrames[3] = {};
static uint64_t g_bandChannelFrames[3][UtcThresholds::MULTI_CHANNEL_COUNT] = {};
static uint64_t g_spectrumRouteResolveFailures = 0;

struct PendingDownlinkFrame {
    uint16_t dstNodeId = 0;
    uint16_t srcNodeId = 0;
    uint32_t businessSequence = 0;
    TaskType task = TASK_IDLE;
    uint64_t generationTimeUs = 0;
    uint64_t deadlineTimeUs = 0;
    uint64_t enqueueTimeUs = 0;
    uint64_t sequence = 0;
    std::shared_ptr<std::vector<uint8_t>> bytes;
};

struct DownlinkTransitRecord {
    TaskType task = TASK_IDLE;
    uint64_t generationTimeUs = 0;
    uint64_t centerEnqueueTimeUs = 0;
    uint64_t centerReleaseTimeUs = 0;
    uint64_t sourceToCenterUs = 0;
    uint64_t centerQueueUs = 0;
};

static std::map<uint16_t, std::deque<PendingDownlinkFrame>>
    g_pendingDownlinkFrames;
static bool g_releasingDownlinkFrame = false;
static uint64_t g_downlinkSequence = 0;
static uint64_t g_downlinkEnqueued = 0;
static uint64_t g_downlinkReleased = 0;
static uint64_t g_downlinkQueueDrops = 0;
static uint64_t g_downlinkQueueDelayUs = 0;
static uint64_t g_downlinkMaxQueueDelayUs = 0;
static uint64_t g_downlinkOpportunityCount = 0;
static uint64_t g_downlinkBoostedOpportunityCount = 0;
static uint64_t g_downlinkMultiPacketOpportunityCount = 0;
static uint64_t g_downlinkAirtimeBudgetExhaustions = 0;
static uint32_t g_downlinkMaxPacketsPerOpportunity = 0;
static uint64_t g_downlinkReleasedByTask[4] = {};
static std::map<uint64_t, DownlinkTransitRecord> g_downlinkTransitRecords;

struct PendingMimoUplink {
    uint64_t sequence = 0;
    uint64_t enqueueTimeUs = 0;
    uint16_t nodeId = 0;
    uint32_t uavIndex = 0;
    uint8_t bandId = 0;
    uint8_t channelId = 0;
    uint8_t powerLevel = 1;
    uint8_t mcs = 1;
    uint8_t beamId = 0;
    double channelSnrDb = 20.0;
    double azimuthDeg = 0.0;
    double elevationDeg = 0.0;
    double rateMbps = 1.0;
    UnifiedFrame frame;
    std::shared_ptr<std::vector<uint8_t>> bytes;
};

static bool g_mimoInternalTransmit = false;
static uint64_t g_mimoPendingSequence = 0;
static std::map<uint16_t, PendingMimoUplink> g_pendingMimoUplinks;
static uint64_t g_mimoLegacyConcurrentPairs = 0;
static uint64_t g_mimoLegacyAirtimeSavedUs = 0;

struct PendingNomaUplink {
    uint64_t sequence = 0;
    uint64_t enqueueTimeUs = 0;
    uint16_t nodeId = 0;
    uint32_t uavIndex = 0;
    uint8_t bandId = 0;
    uint8_t channelId = 0;
    uint8_t powerLevel = 1;
    uint8_t mcs = 1;
    double channelSnrDb = 20.0;
    double rateMbps = 1.0;
    UnifiedFrame frame;
    std::shared_ptr<std::vector<uint8_t>> bytes;
};

static bool g_nomaInternalTransmit = false;
static uint64_t g_nomaPendingSequence = 0;
static std::map<uint16_t, PendingNomaUplink> g_pendingNomaUplinks;
static uint64_t g_nomaLegacyConcurrentPairs = 0;
static uint64_t g_nomaLegacyAirtimeSavedUs = 0;

static double GetNodeDistanceKm(uint16_t nodeId)
{
    if (nodeId == 0 || nodeId == BROADCAST_NODE_ID) {
        return UtcThresholds::CENTER_BROADCAST_DISTANCE_KM;
    }
    return UavPositionModel::GetDistanceKm(nodeId);
}

static const UavNodeInfo* GetUavInfo(uint16_t nodeId)
{
    return UavNode::GetUavInfoByNodeId(nodeId);
}

static double GetNomaNodeSnrDb(uint16_t nodeId);

static void GetMimoNodeGeometry(uint16_t nodeId,
                                uint32_t uavIndex,
                                double& azimuthDeg,
                                double& elevationDeg)
{
    (void)uavIndex;
    const UavPosition2d position = UavPositionModel::GetPosition(nodeId);
    azimuthDeg = std::atan2(position.yKm, position.xKm) *
        180.0 / std::acos(-1.0);
    if (azimuthDeg < 0.0) {
        azimuthDeg += 360.0;
    }
    const double horizontalDistanceM = std::max(
        1.0, UavPositionModel::GetDistanceKm(nodeId) * 1000.0);
    const double heightDifferenceM = UavPositionModel::IsLegacyBuckets()
        ? UtcThresholds::SPECTRUM_UAV_ALTITUDE_M -
            UtcThresholds::SPECTRUM_CENTER_ALTITUDE_M
        : 0.0;
    elevationDeg = std::atan2(heightDifferenceM, horizontalDistanceM) *
        180.0 / std::acos(-1.0);
}

static double GetMimoSingleAntennaSnrDb(uint16_t nodeId)
{
    const double reportedArraySnrDb = GetNomaNodeSnrDb(nodeId);
    const double arrayGainDb = 10.0 * std::log10(
        static_cast<double>(std::max<uint16_t>(
            1, UtcThresholds::MIMO_ANTENNA_COUNT)));
    return reportedArraySnrDb - arrayGainDb;
}

static double GetDataRateMbps(const UnifiedFrame& frame)
{
    if (frame.header.frameType == FRAME_TYPE_BCN_NAV ||
        frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
        frame.header.frameType == FRAME_TYPE_ACCESS_CHALLENGE ||
        frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
        frame.header.frameType == FRAME_TYPE_ACCESS_ACCEPT ||
        (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK) ||
        (frame.header.frameType == FRAME_TYPE_FLOW_KEY_DOWNLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK)) {
        return g_controlRateMbps;
    }

    const UavNodeInfo* info = nullptr;
    if (frame.header.frameType == FRAME_TYPE_DATA_REPORT) {
        info = GetUavInfo(frame.header.srcNodeId);
    }
    else if (frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
        info = GetUavInfo(frame.header.dstNodeId);
    }

    const uint8_t mcs = info != nullptr ? std::min<uint8_t>(info->currentMcs, 3) : 1;
    const uint8_t band = info != nullptr ? std::min<uint8_t>(info->bandId, 2) : 0;
    const double mcsFactor[4] = {0.65, 1.0, 1.5, 2.0};
    const double bandFactor[3] = {1.0, 2.5, 4.0};
    const double baseRate =
        frame.header.frameType == FRAME_TYPE_DATA_REPORT
            ? g_uplinkRateMbps
            : g_downlinkRateMbps;
    return std::max(
        1.0,
        baseRate * mcsFactor[mcs] * bandFactor[band]);
}

static void GetFrameBandChannel(const UnifiedFrame& frame,
                                uint8_t& bandId,
                                uint8_t& channelId)
{
    const UavNodeInfo* info = nullptr;
    if (frame.header.frameType == FRAME_TYPE_DATA_REPORT) {
        info = GetUavInfo(frame.header.srcNodeId);
    }
    else if (frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
        info = GetUavInfo(frame.header.dstNodeId);
    }
    bandId = info != nullptr
        ? std::min<uint8_t>(info->bandId, 2)
        : 0;
    channelId = info != nullptr
        ? static_cast<uint8_t>(
              info->channelId % UtcThresholds::MULTI_CHANNEL_COUNT)
        : 0;
}

static uint16_t GetFrameRadioNodeId(const UnifiedFrame& frame)
{
    if (frame.header.frameType == FRAME_TYPE_DATA_REPORT) {
        return frame.header.srcNodeId;
    }
    if (frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
        return frame.header.dstNodeId;
    }
    return 0;
}

static TaskType GetFrameTask(const UnifiedFrame& frame)
{
    const TaskType task = UnpackTaskType(frame.nav.reserved);
    return IsValidTaskType(task) ? task : TASK_IDLE;
}

static AntiJamResourceCoordinator::Decision ResolveFrameTransmissionResource(
    const UnifiedFrame& frame,
    uint64_t timeUs,
    uint8_t originalBandId,
    uint8_t originalChannelId,
    bool recordStatistics)
{
    const bool downlink =
        frame.header.frameType == FRAME_TYPE_DATA_FORWARD;
    return AntiJamResourceCoordinator::Resolve(
        timeUs,
        GetFrameTask(frame),
        GetFrameRadioNodeId(frame),
        originalBandId,
        originalChannelId,
        downlink,
        recordStatistics);
}

static double GetEffectiveDataRateMbpsForResource(
    const UnifiedFrame& frame,
    uint8_t bandId,
    uint8_t channelId,
    bool recordStatistics = true)
{
    return DsssSpreading::ApplyInformationRatePenalty(
        GetDataRateMbps(frame),
        frame.dataLen > 0,
        SimRuntime::NowUs(),
        bandId,
        channelId,
        GetFrameRadioNodeId(frame),
        recordStatistics);
}

[[maybe_unused]] static double GetEffectiveDataRateMbps(const UnifiedFrame& frame,
                                       bool recordStatistics = true)
{
    uint8_t bandId = 0;
    uint8_t channelId = 0;
    GetFrameBandChannel(frame, bandId, channelId);
    const auto decision = ResolveFrameTransmissionResource(
        frame,
        SimRuntime::NowUs(),
        bandId,
        channelId,
        recordStatistics);
    return GetEffectiveDataRateMbpsForResource(
        frame,
        decision.bandId,
        decision.channelId,
        recordStatistics);
}

[[maybe_unused]] static uint16_t GetChannelKey(const UnifiedFrame& frame)
{
    if (frame.header.frameType != FRAME_TYPE_DATA_REPORT &&
        frame.header.frameType != FRAME_TYPE_DATA_FORWARD) {
        return 0;
    }

    uint16_t directionOffset = 0;
    if (frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
        directionOffset = static_cast<uint16_t>(
            3 * UtcThresholds::MULTI_CHANNEL_COUNT);
    }

    uint8_t bandId = 0;
    uint8_t channelId = 0;
    GetFrameBandChannel(frame, bandId, channelId);
    const auto decision = ResolveFrameTransmissionResource(
        frame,
        SimRuntime::NowUs(),
        bandId,
        channelId,
        false);
    const uint16_t resourceLane = static_cast<uint16_t>(
        decision.bandId * UtcThresholds::MULTI_CHANNEL_COUNT +
        decision.channelId);
    return static_cast<uint16_t>(1 + directionOffset + resourceLane);
}

static uint64_t GetPropagationDelayUs(const UnifiedFrame& frame)
{
    uint16_t radioNodeId = 0;
    if (frame.header.frameType == FRAME_TYPE_DATA_REPORT ||
        frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
        frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
        (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK)) {
        radioNodeId = frame.header.srcNodeId;
    }
    else {
        radioNodeId = frame.header.dstNodeId;
    }

    const double distanceMeters = GetNodeDistanceKm(radioNodeId) * 1000.0;
    return static_cast<uint64_t>(std::ceil(
        distanceMeters / UtcThresholds::SPEED_OF_LIGHT_MPS * 1000000.0));
}

#if UTC_HAS_NS3_SPECTRUM
static bool FindUavIndexByNodeId(uint16_t nodeId, uint32_t& uavIndex)
{
    const auto& infos = UavNode::GetUavInfos();
    for (const auto& kv : infos) {
        if (kv.second.nodeId == nodeId) {
            uavIndex = kv.first;
            return true;
        }
    }
    return false;
}

static bool FindUavIndexBySerial(uint32_t serialNum, uint32_t& uavIndex)
{
    const auto& infos = UavNode::GetUavInfos();
    for (const auto& kv : infos) {
        if (kv.second.serialNum == serialNum) {
            uavIndex = kv.first;
            return true;
        }
    }
    return false;
}

static bool ResolveSpectrumSourceUav(const UnifiedFrame& frame,
                                     uint32_t& uavIndex)
{
    if (frame.header.frameType == FRAME_TYPE_ACCESS_REQ) {
        if (frame.dataLen < AccessReqPayload::GetSize()) {
            return false;
        }
        AccessReqPayload request{};
        request.FromBuffer(frame.data);
        return FindUavIndexBySerial(request.serialNum, uavIndex);
    }
    if (frame.header.frameType == FRAME_TYPE_ACCESS_AUTH) {
        if (frame.dataLen < AccessAuthPayload::GetSize()) {
            return false;
        }
        AccessAuthPayload auth{};
        auth.FromBuffer(frame.data);
        return FindUavIndexBySerial(auth.serialNum, uavIndex);
    }
    return FindUavIndexByNodeId(frame.header.srcNodeId, uavIndex);
}

static bool ResolveSpectrumTargetUav(const UnifiedFrame& frame,
                                     uint32_t& uavIndex)
{
    if (frame.header.frameType == FRAME_TYPE_ACCESS_CHALLENGE &&
        frame.dataLen >= AccessChallengePayload::GetSize()) {
        AccessChallengePayload challenge{};
        challenge.FromBuffer(frame.data);
        return FindUavIndexBySerial(challenge.serialNum, uavIndex);
    }
    if (frame.header.frameType == FRAME_TYPE_ACCESS_ACCEPT &&
        frame.dataLen >= AccessAcceptPayload::GetSize()) {
        AccessAcceptPayload accept{};
        accept.FromBuffer(frame.data);
        return FindUavIndexBySerial(accept.serialNum, uavIndex);
    }
    return FindUavIndexByNodeId(frame.header.dstNodeId, uavIndex);
}

#endif

static bool IsUplinkAuthorizedSlot(const UavNodeInfo& uav,
                                   uint16_t slotId)
{
    if (!uav.resourceCommandExecuted || !uav.resourceGrantValid ||
        uav.scheduledSlotId == 0xFF || uav.scheduledSlotCount == 0) {
        return false;
    }
    const uint16_t firstSlot = uav.scheduledSlotId;
    if (uav.scheduledSlotsDistributed) {
        const uint16_t stride = std::max<uint16_t>(
            1,
            UtcThresholds::SCHED_TOTAL_SLOTS / uav.scheduledSlotCount);
        for (uint16_t index = 0; index < uav.scheduledSlotCount; ++index) {
            if (static_cast<uint16_t>(firstSlot + index * stride) == slotId) {
                return true;
            }
        }
        return false;
    }
    return slotId >= firstSlot &&
           slotId < static_cast<uint16_t>(firstSlot + uav.scheduledSlotCount);
}

static uint64_t GetBusinessKey(uint16_t srcNodeId,
                               uint32_t businessSequence)
{
    return (static_cast<uint64_t>(srcNodeId) << 32) |
        static_cast<uint64_t>(businessSequence);
}

static uint64_t GetFrameBusinessGenerationTimeUs(
    const UnifiedFrame& frame,
    uint64_t currentTimeUs)
{
    if (frame.dataLen == 0 ||
        (frame.header.frameType != FRAME_TYPE_DATA_REPORT &&
         frame.header.frameType != FRAME_TYPE_DATA_FORWARD)) {
        return currentTimeUs;
    }
    const uint32_t currentLow = static_cast<uint32_t>(
        currentTimeUs & 0xFFFFFFFFu);
    const uint32_t generatedLow = frame.nav.refTimeUs;
    const uint64_t ageUs = static_cast<uint64_t>(
        static_cast<uint32_t>(currentLow - generatedLow));
    return currentTimeUs >= ageUs ? currentTimeUs - ageUs : 0;
}

static void RecordPostCutoffDeliveryEvidence(
    uint16_t srcNodeId,
    uint16_t dstNodeId,
    uint64_t generationTimeUs,
    uint64_t deliveryTimeUs)
{
    if (generationTimeUs >= g_trafficGenerationEndUs ||
        deliveryTimeUs < g_trafficGenerationEndUs) {
        return;
    }
    ++g_postCutoffDeliveryCount;
    const uint64_t endToEndUs = deliveryTimeUs - generationTimeUs;
    if (endToEndUs > UtcThresholds::END_TO_END_LATENCY_TARGET_US) {
        ++g_postCutoffOverTargetCount;
    }
    if (!g_postCutoffSampleValid) {
        g_postCutoffSampleValid = true;
        g_postCutoffSampleSrcNodeId = srcNodeId;
        g_postCutoffSampleDstNodeId = dstNodeId;
        g_postCutoffSampleGenerationUs = generationTimeUs;
        g_postCutoffSampleDeliveryUs = deliveryTimeUs;
    }
}

static uint64_t GetMinimumDownlinkRemainingBudgetUs(
    const std::deque<PendingDownlinkFrame>& queue,
    uint64_t currentTimeUs)
{
    uint64_t minimum = UINT64_MAX;
    for (const auto& pending : queue) {
        const uint64_t remaining = pending.deadlineTimeUs > currentTimeUs
            ? pending.deadlineTimeUs - currentTimeUs
            : 0;
        minimum = std::min(minimum, remaining);
    }
    return minimum == UINT64_MAX ? 0 : minimum;
}

static uint16_t GetDownlinkOpportunityCount(
    const std::deque<PendingDownlinkFrame>& queue,
    uint64_t currentTimeUs,
    bool predictiveHighRisk)
{
    uint16_t count = std::max<uint16_t>(
        1,
        UtcThresholds::DOWNLINK_RECEIVE_SLOTS_PER_NODE);
    uint64_t oldestCenterQueueAgeUs = 0;
    for (const auto& pending : queue) {
        const uint64_t ageUs = currentTimeUs >= pending.enqueueTimeUs
            ? currentTimeUs - pending.enqueueTimeUs
            : 0;
        oldestCenterQueueAgeUs = std::max(oldestCenterQueueAgeUs, ageUs);
    }
    const uint64_t minimumRemainingBudgetUs =
        GetMinimumDownlinkRemainingBudgetUs(queue, currentTimeUs);

    if (predictiveHighRisk ||
        queue.size() >= UtcThresholds::DOWNLINK_QUEUE_BOOST_HIGH ||
        oldestCenterQueueAgeUs >=
            UtcThresholds::DOWNLINK_CENTER_QUEUE_WAIT_GUARD_US ||
        minimumRemainingBudgetUs <=
            UtcThresholds::DOWNLINK_EMERGENCY_REMAINING_BUDGET_US) {
        count = UtcThresholds::DOWNLINK_RECEIVE_SLOTS_MAX_PER_NODE;
    }
    else if (queue.size() >= UtcThresholds::DOWNLINK_QUEUE_BOOST_MEDIUM ||
             oldestCenterQueueAgeUs >=
                 UtcThresholds::DOWNLINK_QUEUE_AGE_WARNING_US) {
        count = static_cast<uint16_t>(std::min<uint16_t>(
            UtcThresholds::DOWNLINK_RECEIVE_SLOTS_MAX_PER_NODE,
            static_cast<uint16_t>(count + 2)));
    }
    return count;
}

static bool IsDownlinkReceiveOpportunity(const UavNodeInfo& uav,
                                         uint64_t currentTimeUs,
                                         uint16_t opportunityCount,
                                         bool emergency)
{
    if (!uav.hasJoined || !uav.resourceGrantValid ||
        currentTimeUs < uav.scheduledSuperframeStartUs) {
        return false;
    }
    const uint64_t elapsedUs =
        currentTimeUs - uav.scheduledSuperframeStartUs;
    if (elapsedUs >= UtcThresholds::SCHED_SUPERFRAME_DURATION_US) {
        return false;
    }
    const uint16_t currentSlot = static_cast<uint16_t>(
        elapsedUs / UtcThresholds::SCHED_SLOT_DURATION_US);
    if (emergency && !IsUplinkAuthorizedSlot(uav, currentSlot)) {
        return true;
    }
    opportunityCount = std::max<uint16_t>(1, opportunityCount);
    const uint16_t stride = std::max<uint16_t>(
        1,
        UtcThresholds::SCHED_TOTAL_SLOTS / opportunityCount);
    const uint16_t base = static_cast<uint16_t>(
        (static_cast<uint32_t>(uav.nodeId) *
             UtcThresholds::DOWNLINK_SLOT_HASH_MULTIPLIER +
         UtcThresholds::DOWNLINK_SLOT_BASE_OFFSET) % stride);

    for (uint16_t index = 0; index < opportunityCount; ++index) {
        uint16_t slot = static_cast<uint16_t>(base + index * stride);
        for (uint16_t shift = 0; shift < stride; ++shift) {
            if (!IsUplinkAuthorizedSlot(uav, slot)) {
                break;
            }
            slot = static_cast<uint16_t>((slot + 1) %
                UtcThresholds::SCHED_TOTAL_SLOTS);
        }
        if (slot == currentSlot) {
            return true;
        }
    }
    return false;
}

static size_t SelectEarliestDeadlineDownlink(
    const std::deque<PendingDownlinkFrame>& queue)
{
    if (!DownlinkDeadlineScheduler::IsEnabled()) {
        return 0; // FIFO ablation baseline.
    }
    size_t bestIndex = 0;
    uint64_t bestDeadlineUs = UINT64_MAX;
    uint8_t bestPriority = 0xFF;
    uint64_t bestSequence = UINT64_MAX;
    for (size_t index = 0; index < queue.size(); ++index) {
        const uint64_t deadlineUs = queue[index].deadlineTimeUs;
        const uint8_t priority =
            GetTaskRequirement(queue[index].task).priority;
        if (deadlineUs < bestDeadlineUs ||
            (deadlineUs == bestDeadlineUs && priority < bestPriority) ||
            (deadlineUs == bestDeadlineUs && priority == bestPriority &&
             queue[index].sequence < bestSequence)) {
            bestIndex = index;
            bestDeadlineUs = deadlineUs;
            bestPriority = priority;
            bestSequence = queue[index].sequence;
        }
    }
    return bestIndex;
}

static uint64_t EstimateDownlinkAirtimeUs(
    const PendingDownlinkFrame& pending)
{
    if (!pending.bytes || pending.bytes->empty()) {
        return UtcThresholds::SCHED_SLOT_DURATION_US;
    }
    UnifiedFrame frame;
    if (!frame.FromBuffer(
            pending.bytes->data(),
            static_cast<uint32_t>(pending.bytes->size()))) {
        return UtcThresholds::SCHED_SLOT_DURATION_US;
    }
    uint8_t bandId = 0;
    uint8_t channelId = 0;
    GetFrameBandChannel(frame, bandId, channelId);
    const auto decision = ResolveFrameTransmissionResource(
        frame,
        SimRuntime::NowUs(),
        bandId,
        channelId,
        false);
    const double rateMbps = std::max(
        1.0,
        GetEffectiveDataRateMbpsForResource(
            frame,
            decision.bandId,
            decision.channelId,
            false));
    const uint64_t encodedBytes = pending.bytes->size() +
        UtcThresholds::SPECTRUM_TDD_AIRTIME_OVERHEAD_BYTES;
    return std::max<uint64_t>(
        1,
        static_cast<uint64_t>(std::ceil(
            static_cast<double>(encodedBytes) * 8.0 / rateMbps)) +
            UtcThresholds::SPECTRUM_TDD_GUARD_US);
}

[[maybe_unused]] static void EnqueueDownlinkFrame(
    const UnifiedFrame& frame,
    const uint8_t* data,
    uint32_t len)
{
    auto& queue = g_pendingDownlinkFrames[frame.header.dstNodeId];
    if (queue.size() >=
        UtcThresholds::DOWNLINK_QUEUE_MAX_PACKETS_PER_NODE) {
        ++g_downlinkQueueDrops;
        return;
    }
    const TaskType task = UnpackTaskType(frame.nav.reserved);
    const uint64_t nowUs = SimRuntime::NowUs();
    PendingDownlinkFrame pending;
    pending.dstNodeId = frame.header.dstNodeId;
    pending.srcNodeId = frame.header.srcNodeId;
    pending.businessSequence = frame.header.superframeNum;
    pending.task = IsValidTaskType(task) ? task : TASK_IDLE;
    pending.generationTimeUs = GetFrameBusinessGenerationTimeUs(frame, nowUs);
    pending.deadlineTimeUs = DownlinkDeadlineScheduler::DeadlineUs(
        pending.task, pending.generationTimeUs);
    pending.enqueueTimeUs = nowUs;
    pending.sequence = g_downlinkSequence++;
    pending.bytes = std::make_shared<std::vector<uint8_t>>(data, data + len);
    queue.push_back(std::move(pending));
    ++g_downlinkEnqueued;
    DownlinkDeadlineScheduler::RecordEnqueued();
}

void PhyTx(const uint8_t* data, uint32_t len);
static void DeliverFrame(const std::shared_ptr<std::vector<uint8_t>>& bytes,
                         uint32_t receiverEndpoint,
                         uint8_t actualBandId,
                         uint8_t actualChannelId);

static uint16_t GetNomaLaneKey(uint8_t bandId, uint8_t channelId)
{
    return static_cast<uint16_t>(
        std::min<uint8_t>(bandId, 2) *
            UtcThresholds::MULTI_CHANNEL_COUNT +
        channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
}

static double GetNomaNodeSnrDb(uint16_t nodeId)
{
    const auto it = g_linkQualities.find(nodeId);
    return it != g_linkQualities.end() && it->second.hasMeasuredSnr
        ? it->second.snr
        : 20.0;
}

static uint64_t EstimateNomaFrameAirtimeUs(uint32_t len, double rateMbps)
{
    const double safeRateMbps = std::max(1.0, rateMbps);
    const uint32_t airBytes = len +
        UtcThresholds::SPECTRUM_TDD_AIRTIME_OVERHEAD_BYTES;
    return std::max<uint64_t>(
        1,
        static_cast<uint64_t>(std::ceil(
            static_cast<double>(airBytes) * 8.0 / safeRateMbps)));
}

static void TransmitPendingMimoFallback(PendingMimoUplink pending)
{
    if (!pending.bytes || pending.bytes->empty()) {
        return;
    }
    g_mimoInternalTransmit = true;
    PhyTx(
          pending.bytes->data(),
          static_cast<uint32_t>(pending.bytes->size()));
    g_mimoInternalTransmit = false;
}

static void FlushMimoPendingLane(uint16_t laneKey, uint64_t sequence)
{
    const auto it = g_pendingMimoUplinks.find(laneKey);
    if (it == g_pendingMimoUplinks.end() ||
        it->second.sequence != sequence) {
        return;
    }
    PendingMimoUplink pending = std::move(it->second);
    g_pendingMimoUplinks.erase(it);
    MimoSpatialMultiplexingEngine::RecordTimeoutFlush();
    TransmitPendingMimoFallback(std::move(pending));
}

static void StorePendingMimoCandidate(PendingMimoUplink pending)
{
    const uint16_t laneKey = GetNomaLaneKey(
        pending.bandId, pending.channelId);
    g_pendingMimoUplinks[laneKey] = std::move(pending);
}

static void FlushExpiredMimoCandidates(uint64_t currentTimeUs,
                                       bool flushAll = false)
{
    std::vector<std::pair<uint16_t, uint64_t>> expired;
    for (const auto& entry : g_pendingMimoUplinks) {
        const bool expiredByAge = currentTimeUs >= entry.second.enqueueTimeUs &&
            currentTimeUs - entry.second.enqueueTimeUs >=
                MimoSpatialMultiplexingEngine::GetPairWindowUs();
        if (flushAll || expiredByAge) {
            expired.emplace_back(entry.first, entry.second.sequence);
        }
    }
    for (const auto& entry : expired) {
        FlushMimoPendingLane(entry.first, entry.second);
    }
}

static bool ScheduleLegacyMimoPair(const PendingMimoUplink& first,
                                   const PendingMimoUplink& second)
{
    const uint64_t nowUs = SimRuntime::NowUs();
    const uint16_t channelKey = static_cast<uint16_t>(
        1 + first.bandId * UtcThresholds::MULTI_CHANNEL_COUNT +
        first.channelId);
    const uint64_t firstAirtimeUs = EstimateNomaFrameAirtimeUs(
        static_cast<uint32_t>(first.bytes->size()), first.rateMbps);
    const uint64_t secondAirtimeUs = EstimateNomaFrameAirtimeUs(
        static_cast<uint32_t>(second.bytes->size()), second.rateMbps);
    const uint64_t pairAirtimeUs = std::max(firstAirtimeUs,
                                            secondAirtimeUs);
    const uint64_t txStartUs = std::max(nowUs,
                                       g_channelBusyUntilUs[channelKey]);
    const uint64_t queueDelayUs = txStartUs - nowUs;
    g_channelBusyUntilUs[channelKey] = txStartUs + pairAirtimeUs;
    g_channelFramesScheduled += 2;
    g_totalSerializationDelayUs += firstAirtimeUs + secondAirtimeUs;
    g_totalQueueDelayUs += queueDelayUs * 2;
    g_maxQueueDelayUs = std::max(g_maxQueueDelayUs, queueDelayUs);
    ++g_mimoLegacyConcurrentPairs;
    if (firstAirtimeUs + secondAirtimeUs > pairAirtimeUs) {
        g_mimoLegacyAirtimeSavedUs +=
            firstAirtimeUs + secondAirtimeUs - pairAirtimeUs;
    }

    const uint64_t firstDeliveryUs = txStartUs + pairAirtimeUs +
        GetPropagationDelayUs(first.frame) + g_centerProcessingDelayUs;
    const uint64_t secondDeliveryUs = txStartUs + pairAirtimeUs +
        GetPropagationDelayUs(second.frame) + g_centerProcessingDelayUs;
    const auto firstBytes = first.bytes;
    const auto secondBytes = second.bytes;
    const uint8_t bandId = first.bandId;
    const uint8_t channelId = first.channelId;
    g_legacyBusinessFramesInFlight += 2;
    SimRuntime::ScheduleAtUs(
        firstDeliveryUs,
        [firstBytes, bandId, channelId]() {
            DeliverFrame(firstBytes, RX_ENDPOINT_CENTER,
                         bandId, channelId);
            if (g_legacyBusinessFramesInFlight > 0) {
                --g_legacyBusinessFramesInFlight;
            }
        });
    SimRuntime::ScheduleAtUs(
        secondDeliveryUs,
        [secondBytes, bandId, channelId]() {
            DeliverFrame(secondBytes, RX_ENDPOINT_CENTER,
                         bandId, channelId);
            if (g_legacyBusinessFramesInFlight > 0) {
                --g_legacyBusinessFramesInFlight;
            }
        });
    MimoSpatialMultiplexingEngine::RecordPairTransmitted(
        firstAirtimeUs + secondAirtimeUs,
        pairAirtimeUs,
        first.bandId,
        first.channelId,
        first.beamId,
        second.beamId,
        first.nodeId,
        first.frame.header.superframeNum,
        second.nodeId,
        second.frame.header.superframeNum);
    return true;
}

static bool TryHandleMimoUplink(const UnifiedFrame& frame,
                                const uint8_t* data,
                                uint32_t len)
{
    if (!MimoSpatialMultiplexingEngine::IsEnabled() ||
        g_mimoInternalTransmit ||
        frame.header.frameType != FRAME_TYPE_DATA_REPORT ||
        frame.dataLen == 0 || frame.header.srcNodeId == 0 ||
        data == nullptr || len == 0) {
        return false;
    }

    if (!PredictiveLinkHealing::AllowMimo(
            frame.header.srcNodeId, true) ||
        !DqnScheduler::AllowMimo(frame.header.srcNodeId)) {
        return false;
    }

    uint8_t originalBandId = 0;
    uint8_t originalChannelId = 0;
    GetFrameBandChannel(frame, originalBandId, originalChannelId);
    const auto decision = ResolveFrameTransmissionResource(
        frame,
        SimRuntime::NowUs(),
        originalBandId,
        originalChannelId,
        false);
    if (DsssSpreading::ShouldProtect(
            SimRuntime::NowUs(), decision.bandId, decision.channelId,
            frame.header.srcNodeId)) {
        return false;
    }

    const UavNodeInfo* info = GetUavInfo(frame.header.srcNodeId);
    if (info == nullptr) {
        return false;
    }

    PendingMimoUplink current;
    current.sequence = ++g_mimoPendingSequence;
    current.enqueueTimeUs = SimRuntime::NowUs();
    current.nodeId = frame.header.srcNodeId;
    current.bandId = decision.bandId;
    current.channelId = decision.channelId;
    current.powerLevel = std::min<uint8_t>(info->currentPower, 3);
    current.mcs = std::min<uint8_t>(info->currentMcs, 3);
    current.beamId = static_cast<uint8_t>(
        CenterNode::GetAssignedMimoBeam(current.nodeId) %
        std::max<uint16_t>(1, UtcThresholds::MIMO_BEAM_COUNT));
    current.uavIndex = static_cast<uint32_t>(current.nodeId - 1);
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        !FindUavIndexByNodeId(current.nodeId, current.uavIndex)) {
        return false;
    }
#endif
    current.channelSnrDb = GetMimoSingleAntennaSnrDb(current.nodeId);
    GetMimoNodeGeometry(current.nodeId, current.uavIndex,
                        current.azimuthDeg, current.elevationDeg);
    current.rateMbps = GetEffectiveDataRateMbpsForResource(
        frame, current.bandId, current.channelId, false);
    current.frame = frame;
    current.bytes = std::make_shared<std::vector<uint8_t>>(data, data + len);

    const uint16_t laneKey = GetNomaLaneKey(
        current.bandId, current.channelId);
    auto pendingIt = g_pendingMimoUplinks.find(laneKey);
    if (pendingIt == g_pendingMimoUplinks.end()) {
        StorePendingMimoCandidate(std::move(current));
        return true;
    }

    PendingMimoUplink pending = std::move(pendingIt->second);
    g_pendingMimoUplinks.erase(pendingIt);
    const uint64_t ageUs = current.enqueueTimeUs >= pending.enqueueTimeUs
        ? current.enqueueTimeUs - pending.enqueueTimeUs
        : 0;
    if (ageUs > MimoSpatialMultiplexingEngine::GetPairWindowUs()) {
        MimoSpatialMultiplexingEngine::RecordTimeoutFlush();
        TransmitPendingMimoFallback(std::move(pending));
        StorePendingMimoCandidate(std::move(current));
        return true;
    }

    MimoSpatialMultiplexingEngine::User firstUser;
    firstUser.nodeId = pending.nodeId;
    firstUser.channelSnrDb = pending.channelSnrDb;
    firstUser.azimuthDeg = pending.azimuthDeg;
    firstUser.elevationDeg = pending.elevationDeg;
    firstUser.beamId = pending.beamId;
    firstUser.mcs = pending.mcs;
    firstUser.frameBytes = static_cast<uint32_t>(pending.bytes->size());
    firstUser.rateMbps = pending.rateMbps;
    MimoSpatialMultiplexingEngine::User secondUser;
    secondUser.nodeId = current.nodeId;
    secondUser.channelSnrDb = current.channelSnrDb;
    secondUser.azimuthDeg = current.azimuthDeg;
    secondUser.elevationDeg = current.elevationDeg;
    secondUser.beamId = current.beamId;
    secondUser.mcs = current.mcs;
    secondUser.frameBytes = static_cast<uint32_t>(current.bytes->size());
    secondUser.rateMbps = current.rateMbps;
    const auto evaluation = MimoSpatialMultiplexingEngine::Evaluate(
        firstUser, secondUser, current.enqueueTimeUs, true);

    if (!evaluation.spatialSuccess) {
        MimoSpatialMultiplexingEngine::RecordEvaluationFallback(evaluation);
        TransmitPendingMimoFallback(std::move(pending));
        TransmitPendingMimoFallback(std::move(current));
        return true;
    }

    bool pairSent = false;
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        g_spectrumRadio.IsInitialized()) {
        UtcSpectrumRadio::MimoUplinkUser firstRadioUser;
        firstRadioUser.uavIndex = pending.uavIndex;
        firstRadioUser.rateMbps = GetDataRateMbps(pending.frame);
        firstRadioUser.powerLevel = pending.powerLevel;
        firstRadioUser.beamId = pending.beamId;
        firstRadioUser.data = pending.bytes->data();
        firstRadioUser.len = static_cast<uint32_t>(pending.bytes->size());
        UtcSpectrumRadio::MimoUplinkUser secondRadioUser;
        secondRadioUser.uavIndex = current.uavIndex;
        secondRadioUser.rateMbps = GetDataRateMbps(current.frame);
        secondRadioUser.powerLevel = current.powerLevel;
        secondRadioUser.beamId = current.beamId;
        secondRadioUser.data = current.bytes->data();
        secondRadioUser.len = static_cast<uint32_t>(current.bytes->size());
        UtcSpectrumRadio::MimoTransmissionMetrics transmissionMetrics;
        pairSent = g_spectrumRadio.SendMimoUplinkPair(
            firstRadioUser,
            secondRadioUser,
            current.bandId,
            current.channelId,
            &transmissionMetrics);
        if (pairSent) {
            MimoSpatialMultiplexingEngine::RecordPairTransmitted(
                transmissionMetrics.orthogonalAirtimeUs,
                transmissionMetrics.mimoAirtimeUs,
                current.bandId,
                current.channelId,
                pending.beamId,
                current.beamId,
                pending.nodeId,
                pending.frame.header.superframeNum,
                current.nodeId,
                current.frame.header.superframeNum);
        }
    }
#endif
    if (g_radioMode == RadioMode::LEGACY) {
        pairSent = ScheduleLegacyMimoPair(pending, current);
    }

    if (!pairSent) {
        MimoSpatialMultiplexingEngine::RecordBackendFallback();
        TransmitPendingMimoFallback(std::move(pending));
        TransmitPendingMimoFallback(std::move(current));
    }
    return true;
}

static void TransmitPendingNomaAsOma(PendingNomaUplink pending)
{
    if (!pending.bytes || pending.bytes->empty()) {
        return;
    }
    g_nomaInternalTransmit = true;
    PhyTx(
          pending.bytes->data(),
          static_cast<uint32_t>(pending.bytes->size()));
    g_nomaInternalTransmit = false;
}

static void FlushNomaPendingLane(uint16_t laneKey, uint64_t sequence)
{
    const auto it = g_pendingNomaUplinks.find(laneKey);
    if (it == g_pendingNomaUplinks.end() ||
        it->second.sequence != sequence) {
        return;
    }
    PendingNomaUplink pending = std::move(it->second);
    g_pendingNomaUplinks.erase(it);
    NomaSicEngine::RecordTimeoutFlush();
    TransmitPendingNomaAsOma(std::move(pending));
}

static void StorePendingNomaCandidate(PendingNomaUplink pending)
{
    const uint16_t laneKey = GetNomaLaneKey(
        pending.bandId, pending.channelId);
    g_pendingNomaUplinks[laneKey] = std::move(pending);
}

static void FlushExpiredNomaCandidates(uint64_t currentTimeUs,
                                       bool flushAll = false)
{
    std::vector<std::pair<uint16_t, uint64_t>> expired;
    for (const auto& entry : g_pendingNomaUplinks) {
        const bool expiredByAge = currentTimeUs >= entry.second.enqueueTimeUs &&
            currentTimeUs - entry.second.enqueueTimeUs >=
                NomaSicEngine::GetPairWindowUs();
        if (flushAll || expiredByAge) {
            expired.emplace_back(entry.first, entry.second.sequence);
        }
    }
    for (const auto& entry : expired) {
        FlushNomaPendingLane(entry.first, entry.second);
    }
}

static bool ScheduleLegacyNomaPair(const PendingNomaUplink& first,
                                   const PendingNomaUplink& second)
{
    const uint64_t nowUs = SimRuntime::NowUs();
    const uint16_t channelKey = static_cast<uint16_t>(
        1 + first.bandId * UtcThresholds::MULTI_CHANNEL_COUNT +
        first.channelId);
    const uint64_t firstAirtimeUs = EstimateNomaFrameAirtimeUs(
        static_cast<uint32_t>(first.bytes->size()), first.rateMbps);
    const uint64_t secondAirtimeUs = EstimateNomaFrameAirtimeUs(
        static_cast<uint32_t>(second.bytes->size()), second.rateMbps);
    [[maybe_unused]] const uint64_t pairAirtimeUs = std::max(
        firstAirtimeUs, secondAirtimeUs);
    const uint64_t txStartUs = std::max(nowUs,
                                       g_channelBusyUntilUs[channelKey]);
    const uint64_t queueDelayUs = txStartUs - nowUs;
    g_channelBusyUntilUs[channelKey] = txStartUs + pairAirtimeUs;
    g_channelFramesScheduled += 2;
    g_totalSerializationDelayUs += firstAirtimeUs + secondAirtimeUs;
    g_totalQueueDelayUs += queueDelayUs * 2;
    g_maxQueueDelayUs = std::max(g_maxQueueDelayUs, queueDelayUs);
    ++g_nomaLegacyConcurrentPairs;
    if (firstAirtimeUs + secondAirtimeUs > pairAirtimeUs) {
        g_nomaLegacyAirtimeSavedUs +=
            firstAirtimeUs + secondAirtimeUs - pairAirtimeUs;
    }

    const uint64_t firstDeliveryUs = txStartUs + pairAirtimeUs +
        GetPropagationDelayUs(first.frame) + g_centerProcessingDelayUs;
    const uint64_t secondDeliveryUs = txStartUs + pairAirtimeUs +
        GetPropagationDelayUs(second.frame) + g_centerProcessingDelayUs;
    const auto firstBytes = first.bytes;
    const auto secondBytes = second.bytes;
    const uint8_t bandId = first.bandId;
    const uint8_t channelId = first.channelId;
    g_legacyBusinessFramesInFlight += 2;
    SimRuntime::ScheduleAtUs(
        firstDeliveryUs,
        [firstBytes, bandId, channelId]() {
            DeliverFrame(firstBytes, RX_ENDPOINT_CENTER,
                         bandId, channelId);
            if (g_legacyBusinessFramesInFlight > 0) {
                --g_legacyBusinessFramesInFlight;
            }
        });
    SimRuntime::ScheduleAtUs(
        secondDeliveryUs,
        [secondBytes, bandId, channelId]() {
            DeliverFrame(secondBytes, RX_ENDPOINT_CENTER,
                         bandId, channelId);
            if (g_legacyBusinessFramesInFlight > 0) {
                --g_legacyBusinessFramesInFlight;
            }
        });
    NomaSicEngine::RecordPairTransmitted(
        firstAirtimeUs + secondAirtimeUs,
        pairAirtimeUs,
        first.bandId,
        first.channelId,
        first.powerLevel,
        second.powerLevel,
        first.nodeId,
        first.frame.header.superframeNum,
        second.nodeId,
        second.frame.header.superframeNum);
    return true;
}

static bool TryHandleNomaUplink(const UnifiedFrame& frame,
                                const uint8_t* data,
                                uint32_t len)
{
    if (!NomaSicEngine::IsEnabled() || g_nomaInternalTransmit ||
        frame.header.frameType != FRAME_TYPE_DATA_REPORT ||
        frame.dataLen == 0 || frame.header.srcNodeId == 0 ||
        data == nullptr || len == 0) {
        return false;
    }

    if (!PredictiveLinkHealing::AllowNoma(
            frame.header.srcNodeId, true) ||
        !DqnScheduler::AllowNoma(frame.header.srcNodeId)) {
        return false;
    }

    uint8_t originalBandId = 0;
    uint8_t originalChannelId = 0;
    GetFrameBandChannel(frame, originalBandId, originalChannelId);
    const auto decision = ResolveFrameTransmissionResource(
        frame,
        SimRuntime::NowUs(),
        originalBandId,
        originalChannelId,
        false);
    if (DsssSpreading::ShouldProtect(
            SimRuntime::NowUs(), decision.bandId, decision.channelId,
            frame.header.srcNodeId)) {
        return false;
    }

    const UavNodeInfo* info = GetUavInfo(frame.header.srcNodeId);
    if (info == nullptr) {
        return false;
    }

    PendingNomaUplink current;
    current.sequence = ++g_nomaPendingSequence;
    current.enqueueTimeUs = SimRuntime::NowUs();
    current.nodeId = frame.header.srcNodeId;
    current.bandId = decision.bandId;
    current.channelId = decision.channelId;
    current.powerLevel = std::min<uint8_t>(info->currentPower, 3);
    current.mcs = std::min<uint8_t>(info->currentMcs, 3);
    current.channelSnrDb = GetNomaNodeSnrDb(current.nodeId);
    current.rateMbps = GetEffectiveDataRateMbpsForResource(
        frame, current.bandId, current.channelId, false);
    current.frame = frame;
    current.bytes = std::make_shared<std::vector<uint8_t>>(data, data + len);
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM) {
        if (!FindUavIndexByNodeId(current.nodeId, current.uavIndex)) {
            return false;
        }
    }
#endif

    const uint16_t laneKey = GetNomaLaneKey(
        current.bandId, current.channelId);
    auto pendingIt = g_pendingNomaUplinks.find(laneKey);
    if (pendingIt == g_pendingNomaUplinks.end()) {
        StorePendingNomaCandidate(std::move(current));
        return true;
    }

    PendingNomaUplink pending = std::move(pendingIt->second);
    g_pendingNomaUplinks.erase(pendingIt);
    const uint64_t ageUs = current.enqueueTimeUs >= pending.enqueueTimeUs
        ? current.enqueueTimeUs - pending.enqueueTimeUs
        : 0;
    if (ageUs > NomaSicEngine::GetPairWindowUs()) {
        NomaSicEngine::RecordTimeoutFlush();
        TransmitPendingNomaAsOma(std::move(pending));
        StorePendingNomaCandidate(std::move(current));
        return true;
    }

    NomaSicEngine::User firstUser;
    firstUser.nodeId = pending.nodeId;
    firstUser.channelSnrDb = pending.channelSnrDb;
    firstUser.powerLevel = pending.powerLevel;
    firstUser.mcs = pending.mcs;
    firstUser.frameBytes = static_cast<uint32_t>(pending.bytes->size());
    firstUser.rateMbps = pending.rateMbps;
    NomaSicEngine::User secondUser;
    secondUser.nodeId = current.nodeId;
    secondUser.channelSnrDb = current.channelSnrDb;
    secondUser.powerLevel = current.powerLevel;
    secondUser.mcs = current.mcs;
    secondUser.frameBytes = static_cast<uint32_t>(current.bytes->size());
    secondUser.rateMbps = current.rateMbps;
    const auto evaluation = NomaSicEngine::Evaluate(
        firstUser, secondUser, current.enqueueTimeUs, true);

    if (!evaluation.sicSuccess) {
        NomaSicEngine::RecordEvaluationFallback(evaluation);
        TransmitPendingNomaAsOma(std::move(pending));
        StorePendingNomaCandidate(std::move(current));
        return true;
    }

    const uint64_t firstAirtimeUs = EstimateNomaFrameAirtimeUs(
        static_cast<uint32_t>(pending.bytes->size()), pending.rateMbps);
    const uint64_t secondAirtimeUs = EstimateNomaFrameAirtimeUs(
        static_cast<uint32_t>(current.bytes->size()), current.rateMbps);
    [[maybe_unused]] const uint64_t pairAirtimeUs = std::max(
        firstAirtimeUs, secondAirtimeUs);
    bool pairSent = false;
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        g_spectrumRadio.IsInitialized()) {
        UtcSpectrumRadio::NomaUplinkUser firstRadioUser;
        firstRadioUser.uavIndex = pending.uavIndex;
        firstRadioUser.rateMbps = GetDataRateMbps(pending.frame);
        firstRadioUser.powerLevel = pending.powerLevel;
        firstRadioUser.data = pending.bytes->data();
        firstRadioUser.len = static_cast<uint32_t>(pending.bytes->size());
        UtcSpectrumRadio::NomaUplinkUser secondRadioUser;
        secondRadioUser.uavIndex = current.uavIndex;
        secondRadioUser.rateMbps = GetDataRateMbps(current.frame);
        secondRadioUser.powerLevel = current.powerLevel;
        secondRadioUser.data = current.bytes->data();
        secondRadioUser.len = static_cast<uint32_t>(current.bytes->size());
        UtcSpectrumRadio::NomaTransmissionMetrics transmissionMetrics;
        pairSent = g_spectrumRadio.SendNomaUplinkPair(
            firstRadioUser,
            secondRadioUser,
            current.bandId,
            current.channelId,
            &transmissionMetrics);
        if (pairSent) {
            NomaSicEngine::RecordPairTransmitted(
                transmissionMetrics.orthogonalAirtimeUs,
                transmissionMetrics.nomaAirtimeUs,
                current.bandId,
                current.channelId,
                pending.powerLevel,
                current.powerLevel,
                pending.nodeId,
                pending.frame.header.superframeNum,
                current.nodeId,
                current.frame.header.superframeNum);
        }
    }
#endif
    if (g_radioMode == RadioMode::LEGACY) {
        pairSent = ScheduleLegacyNomaPair(pending, current);
    }

    if (!pairSent) {
        NomaSicEngine::RecordBackendFallback();
        TransmitPendingNomaAsOma(std::move(pending));
        TransmitPendingNomaAsOma(std::move(current));
    }
    return true;
}

static void ProcessDownlinkQueues(uint64_t currentTimeUs)
{
    for (auto& kv : g_pendingDownlinkFrames) {
        auto& queue = kv.second;
        if (queue.empty()) {
            continue;
        }
        const UavNodeInfo* info = GetUavInfo(kv.first);
        const auto prediction =
            PredictiveLinkHealing::GetLatestPrediction(kv.first);
        const bool predictiveHighRisk = prediction.valid &&
            prediction.riskLevel >= PredictiveLinkHealing::RISK_HIGH;
        const uint64_t minimumRemainingBudgetUs =
            GetMinimumDownlinkRemainingBudgetUs(queue, currentTimeUs);
        bool emergency = minimumRemainingBudgetUs <=
            UtcThresholds::DOWNLINK_EMERGENCY_REMAINING_BUDGET_US;
        if (!emergency) {
            for (const auto& pending : queue) {
                if (DownlinkDeadlineScheduler::ShouldUseEmergencyService(
                        pending.task,
                        pending.generationTimeUs,
                        pending.enqueueTimeUs,
                        currentTimeUs)) {
                    emergency = true;
                    break;
                }
            }
        }
        const uint16_t opportunityCount =
            GetDownlinkOpportunityCount(
                queue, currentTimeUs, predictiveHighRisk);
        if (info == nullptr ||
            !IsDownlinkReceiveOpportunity(
                *info,
                currentTimeUs,
                opportunityCount,
                emergency)) {
            continue;
        }

        ++g_downlinkOpportunityCount;
        if (emergency) {
            DownlinkDeadlineScheduler::RecordEmergencyReceiveOpportunity();
        }
        else if (predictiveHighRisk) {
            DownlinkDeadlineScheduler::RecordPredictiveReservedOpportunity();
        }
        if (opportunityCount >
            UtcThresholds::DOWNLINK_RECEIVE_SLOTS_PER_NODE) {
            ++g_downlinkBoostedOpportunityCount;
        }

        uint64_t airtimeBudgetUs =
            UtcThresholds::SCHED_SLOT_DURATION_US >
                    UtcThresholds::DOWNLINK_SLOT_AIRTIME_RESERVE_US
                ? UtcThresholds::SCHED_SLOT_DURATION_US -
                      UtcThresholds::DOWNLINK_SLOT_AIRTIME_RESERVE_US
                : UtcThresholds::SCHED_SLOT_DURATION_US;
        uint32_t releasedThisOpportunity = 0;
        bool budgetExhausted = false;

        while (!queue.empty()) {
            const size_t selectedIndex =
                SelectEarliestDeadlineDownlink(queue);
            const bool selectedEmergency =
                DownlinkDeadlineScheduler::ShouldUseEmergencyService(
                    queue[selectedIndex].task,
                    queue[selectedIndex].generationTimeUs,
                    queue[selectedIndex].enqueueTimeUs,
                    currentTimeUs);
            const uint64_t airtimeUs =
                EstimateDownlinkAirtimeUs(queue[selectedIndex]);
            if (!selectedEmergency && releasedThisOpportunity > 0 &&
                airtimeUs > airtimeBudgetUs) {
                budgetExhausted = true;
                break;
            }
            DownlinkDeadlineScheduler::RecordSelection(selectedEmergency);

            PendingDownlinkFrame pending =
                std::move(queue[selectedIndex]);
            queue.erase(queue.begin() +
                        static_cast<std::ptrdiff_t>(selectedIndex));
            const uint64_t centerQueueUs =
                currentTimeUs >= pending.enqueueTimeUs
                    ? currentTimeUs - pending.enqueueTimeUs
                    : 0;
            const uint64_t sourceToCenterUs =
                pending.enqueueTimeUs >= pending.generationTimeUs
                    ? pending.enqueueTimeUs - pending.generationTimeUs
                    : 0;
            g_downlinkQueueDelayUs += centerQueueUs;
            g_downlinkMaxQueueDelayUs = std::max(
                g_downlinkMaxQueueDelayUs,
                centerQueueUs);
            ++g_downlinkReleased;
            const uint8_t taskIndex = static_cast<uint8_t>(pending.task);
            if (taskIndex < 4) {
                ++g_downlinkReleasedByTask[taskIndex];
            }
            DownlinkDeadlineScheduler::RecordReleased(
                pending.task,
                sourceToCenterUs,
                centerQueueUs,
                selectedEmergency);
            if (selectedEmergency) {
                DownlinkDeadlineScheduler::RecordAggregationBypass();
            }

            const uint64_t businessKey = GetBusinessKey(
                pending.srcNodeId, pending.businessSequence);
            g_downlinkTransitRecords[businessKey] = {
                pending.task,
                pending.generationTimeUs,
                pending.enqueueTimeUs,
                currentTimeUs,
                sourceToCenterUs,
                centerQueueUs};
            DownlinkDeadlineScheduler::RecordTransitStarted();

            g_releasingDownlinkFrame = true;
            PhyTx(
                  pending.bytes->data(),
                  static_cast<uint32_t>(pending.bytes->size()));
            g_releasingDownlinkFrame = false;
            ++releasedThisOpportunity;

            if (selectedEmergency) {
                // 紧急EDF帧立即释放，不等待普通多包聚合；下一帧由后续
                // 50us调度周期重新评估，避免一个目标独占当前机会。
                break;
            }
            if (airtimeUs >= airtimeBudgetUs) {
                airtimeBudgetUs = 0;
                if (!queue.empty()) {
                    budgetExhausted = true;
                }
                break;
            }
            airtimeBudgetUs -= airtimeUs;
        }

        if (releasedThisOpportunity > 1) {
            ++g_downlinkMultiPacketOpportunityCount;
        }
        g_downlinkMaxPacketsPerOpportunity = std::max(
            g_downlinkMaxPacketsPerOpportunity,
            releasedThisOpportunity);
        if (budgetExhausted) {
            ++g_downlinkAirtimeBudgetExhaustions;
        }
    }
}

static uint64_t GetPendingDownlinkCount()
{
    uint64_t total = 0;
    for (const auto& kv : g_pendingDownlinkFrames) {
        total += kv.second.size();
    }
    return total;
}

static uint64_t GetOldestDownlinkAgeUs(uint64_t currentTimeUs)
{
    uint64_t oldestAgeUs = 0;
    for (const auto& kv : g_pendingDownlinkFrames) {
        for (const auto& pending : kv.second) {
            oldestAgeUs = std::max(
                oldestAgeUs,
                currentTimeUs >= pending.generationTimeUs
                    ? currentTimeUs - pending.generationTimeUs
                    : 0);
        }
    }
    return oldestAgeUs;
}

static uint64_t GetOldestDownlinkCenterQueueWaitUs(uint64_t currentTimeUs)
{
    uint64_t oldestWaitUs = 0;
    for (const auto& kv : g_pendingDownlinkFrames) {
        for (const auto& pending : kv.second) {
            oldestWaitUs = std::max(
                oldestWaitUs,
                currentTimeUs >= pending.enqueueTimeUs
                    ? currentTimeUs - pending.enqueueTimeUs
                    : 0);
        }
    }
    return oldestWaitUs;
}

static void DeliverFrame(const std::shared_ptr<std::vector<uint8_t>>& bytes,
                         uint32_t receiverEndpoint,
                         uint8_t actualBandId = 0xFF,
                         uint8_t actualChannelId = 0xFF)
{
    if (!bytes || bytes->empty()) {
        return;
    }

    const uint32_t len = static_cast<uint32_t>(bytes->size());
    const uint8_t* data = bytes->data();

    if (g_businessReliability && receiverEndpoint != RX_ENDPOINT_CENTER &&
        receiverEndpoint != RX_ENDPOINT_ALL_UAVS) {
        const auto endpoint = UavNode::GetUavInfos().find(receiverEndpoint);
        if (endpoint != UavNode::GetUavInfos().end() &&
            !ReliableBusiness::MayAddressSource(data, len, endpoint->second.nodeId)) return;
    }

    UnifiedFrame beforeFrame;
    if (!beforeFrame.FromBuffer(data, len)) {
        return;
    }

    const bool enableErrorInjection =
        beforeFrame.header.frameType == FRAME_TYPE_DATA_REPORT ||
        beforeFrame.header.frameType == FRAME_TYPE_DATA_FORWARD;

    std::vector<uint8_t> corrupted;
    bool hasError = false;
    if (enableErrorInjection && g_errorRate > 0.0 && len > UtcThresholds::PHY_ERROR_MIN_FRAME_BYTES) {
        const double randomValue =
            static_cast<double>(rand()) / static_cast<double>(RAND_MAX);
        if (randomValue < g_errorRate) {
            g_phyErrorPackets++;
            if (beforeFrame.header.frameType == FRAME_TYPE_DATA_REPORT) {
                g_dataReportError++;
                if (beforeFrame.header.srcNodeId != 0) {
                    g_nodeErrorPackets[beforeFrame.header.srcNodeId]++;
                }
            }
            else {
                g_dataForwardError++;
            }

            corrupted.assign(bytes->begin(), bytes->end());
            const int numErrors =
                UtcThresholds::PHY_ERROR_MIN_BIT_FLIPS +
                rand() %
                    (UtcThresholds::PHY_ERROR_MAX_BIT_FLIPS -
                     UtcThresholds::PHY_ERROR_MIN_BIT_FLIPS + 1);
            for (int i = 0; i < numErrors; ++i) {
                const size_t bytePosition =
                    static_cast<size_t>(rand()) % corrupted.size();
                const int bitPosition = rand() % 8;
                corrupted[bytePosition] ^=
                    static_cast<uint8_t>(1u << bitPosition);
            }
            data = corrupted.data();
            g_errorInjected++;
            hasError = true;
        }
    }

    if (InterferenceBerModel::IsEnabled() && enableErrorInjection) {
        if (corrupted.empty()) {
            corrupted.assign(bytes->begin(), bytes->end());
        }
        uint8_t berBandId = actualBandId;
        uint8_t berChannelId = actualChannelId;
        if (berBandId == 0xFF || berChannelId == 0xFF) {
            GetFrameBandChannel(beforeFrame, berBandId, berChannelId);
            const auto decision = ResolveFrameTransmissionResource(
                beforeFrame,
                SimRuntime::NowUs(),
                berBandId,
                berChannelId,
                false);
            berBandId = decision.bandId;
            berChannelId = decision.channelId;
        }
        const bool berModified = InterferenceBerModel::Apply(
            beforeFrame,
            berBandId,
            berChannelId,
            SimRuntime::NowUs(),
            g_cascadedCodingEnabled,
            g_repetitionCodingEnabled,
            corrupted);
        data = corrupted.data();
        hasError = hasError || berModified;
    }

    UnifiedFrame frame;
    g_frameCrcVerifyCount++;
    if (!frame.FromBuffer(data, len)) {
        g_frameCrcFailCount++;
        return;
    }
    g_frameCrcPassCount++;

    const uint64_t receiveTimeUs = SimRuntime::NowUs();
    const uint8_t frameType = frame.header.frameType;
    const uint16_t srcId = frame.header.srcNodeId;
    uint16_t actualReceiver = 0;
    if (receiverEndpoint != RX_ENDPOINT_CENTER) {
        if (receiverEndpoint == RX_ENDPOINT_ALL_UAVS) actualReceiver = frame.header.dstNodeId;
        else {
            const auto it = UavNode::GetUavInfos().find(receiverEndpoint);
            if (it != UavNode::GetUavInfos().end()) actualReceiver = it->second.nodeId;
        }
    }
    if (frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK || frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK) {
        if (receiverEndpoint == RX_ENDPOINT_ALL_UAVS && frame.header.dstNodeId == BROADCAST_NODE_ID) {
            if (g_businessReliability) for (const auto& node : UavNode::GetUavInfos())
                g_businessReliability->HandleAck(frame, node.second.nodeId, receiveTimeUs);
            return;
        }
        if (g_businessReliability) g_businessReliability->HandleAck(frame, actualReceiver, receiveTimeUs);
        return;
    }
    if (frame.dataLen > 0 && (frameType == FRAME_TYPE_DATA_REPORT || frameType == FRAME_TYPE_DATA_FORWARD)) {
        if (g_dropFirstBusiness) { g_dropFirstBusiness = false; return; }
        if (g_businessReliability && g_businessReliability->HandleDuplicate(frame, actualReceiver, receiveTimeUs)) return;
    }

    switch (frameType) {
        case FRAME_TYPE_ACCESS_REQ:
            if (receiverEndpoint == RX_ENDPOINT_CENTER) {
                g_accessReqSent++;
                CenterNode::OnFrameReceived(srcId, data, len, receiveTimeUs);
            }
            break;

        case FRAME_TYPE_ACCESS_AUTH:
            if (receiverEndpoint == RX_ENDPOINT_CENTER) {
                CenterNode::OnFrameReceived(srcId, data, len, receiveTimeUs);
            }
            break;

        case FRAME_TYPE_FLOW_KEY_UPLINK:
            if (receiverEndpoint == RX_ENDPOINT_CENTER) {
                CenterNode::OnFrameReceived(srcId, data, len, receiveTimeUs);
            }
            break;

        case FRAME_TYPE_FLOW_KEY_DOWNLINK:
            if (receiverEndpoint != RX_ENDPOINT_CENTER) {
                UavNode::OnFrameReceived(
                    srcId, data, len, receiverEndpoint, receiveTimeUs);
            }
            break;

        case FRAME_TYPE_ACCESS_CHALLENGE: {
            if (receiverEndpoint == RX_ENDPOINT_CENTER) {
                break;
            }
            if (receiverEndpoint != RX_ENDPOINT_ALL_UAVS) {
                UavNode::OnFrameReceived(
                    srcId, data, len, receiverEndpoint, receiveTimeUs);
                break;
            }
            if (frame.dataLen >= AccessChallengePayload::GetSize()) {
                AccessChallengePayload challenge{};
                challenge.FromBuffer(frame.data);
                auto& uavInfos = UavNode::GetUavInfos();
                for (auto& kv : uavInfos) {
                    if (!kv.second.hasJoined &&
                        kv.second.serialNum == challenge.serialNum) {
                        UavNode::OnFrameReceived(
                            srcId, data, len, kv.first, receiveTimeUs);
                        break;
                    }
                }
            }
            break;
        }

        case FRAME_TYPE_ACCESS_ACCEPT: {
            if (receiverEndpoint == RX_ENDPOINT_CENTER) {
                break;
            }
            g_accessAcceptSent++;
            if (receiverEndpoint != RX_ENDPOINT_ALL_UAVS) {
                UavNode::OnFrameReceived(
                    srcId, data, len, receiverEndpoint, receiveTimeUs);
                g_accessAcceptReceived++;
                break;
            }

            if (frame.dataLen >= AccessAcceptPayload::GetSize()) {
                AccessAcceptPayload accept{};
                accept.FromBuffer(frame.data);
                auto& uavInfos = UavNode::GetUavInfos();
                for (auto& kv : uavInfos) {
                    if (!kv.second.hasJoined &&
                        kv.second.serialNum == accept.serialNum) {
                        UavNode::OnFrameReceived(
                            srcId, data, len, kv.first, receiveTimeUs);
                        g_accessAcceptReceived++;
                        break;
                    }
                }
            }
            break;
        }

        case FRAME_TYPE_BCN_NAV:
            if (receiverEndpoint != RX_ENDPOINT_CENTER) {
                UavNode::OnFrameReceived(
                    srcId, data, len, receiverEndpoint, receiveTimeUs);
            }
            break;

        case FRAME_TYPE_DATA_FORWARD:
            if (receiverEndpoint != RX_ENDPOINT_CENTER) {
                const uint64_t businessKey = GetBusinessKey(
                    frame.header.srcNodeId,
                    frame.header.superframeNum);
                const auto transitIt = g_downlinkTransitRecords.find(
                    businessKey);
                if (transitIt != g_downlinkTransitRecords.end()) {
                    const DownlinkTransitRecord& transit = transitIt->second;
                    const uint64_t downlinkAirUs =
                        receiveTimeUs >= transit.centerReleaseTimeUs
                            ? receiveTimeUs - transit.centerReleaseTimeUs
                            : 0;
                    const uint64_t endToEndUs =
                        receiveTimeUs >= transit.generationTimeUs
                            ? receiveTimeUs - transit.generationTimeUs
                            : 0;
                    DownlinkDeadlineScheduler::RecordDelivered(
                        transit.task,
                        downlinkAirUs,
                        endToEndUs);
                    RecordPostCutoffDeliveryEvidence(
                        frame.header.srcNodeId,
                        frame.header.dstNodeId,
                        transit.generationTimeUs,
                        receiveTimeUs);
                    g_downlinkTransitRecords.erase(transitIt);
                }
                UavNode::OnFrameReceived(
                    srcId, data, len, receiverEndpoint, receiveTimeUs);
            }
            break;

        case FRAME_TYPE_DATA_REPORT:
            if (receiverEndpoint == RX_ENDPOINT_CENTER) {
                RecordPostCutoffDeliveryEvidence(
                    frame.header.srcNodeId,
                    0,
                    GetFrameBusinessGenerationTimeUs(frame, receiveTimeUs),
                    receiveTimeUs);
                CenterNode::OnFrameReceived(srcId, data, len, receiveTimeUs);
            }
            break;

        default:
            break;
    }

    (void)hasError;
}

static uint64_t GetFrameBusinessAgeUs(const UnifiedFrame& frame,
                                      uint64_t currentTimeUs)
{
    if (frame.dataLen == 0 ||
        (frame.header.frameType != FRAME_TYPE_DATA_REPORT &&
         frame.header.frameType != FRAME_TYPE_DATA_FORWARD)) {
        return 0;
    }
    const uint64_t generationTimeUs =
        GetFrameBusinessGenerationTimeUs(frame, currentTimeUs);
    return currentTimeUs >= generationTimeUs
        ? currentTimeUs - generationTimeUs
        : 0;
}

static bool IsBusinessFrame(const UnifiedFrame& frame)
{
    return frame.dataLen > 0 &&
        (frame.header.frameType == FRAME_TYPE_DATA_REPORT ||
         frame.header.frameType == FRAME_TYPE_DATA_FORWARD);
}

//==============================================================================
// 物理层发送：通过 ns-3 Simulator 事件调度序列化、排队、传播和处理时延
//==============================================================================
void PhyTx(const uint8_t* data, uint32_t len)
{
    if (data == nullptr || len == 0) {
        return;
    }

    UnifiedFrame frame;
    if (!frame.FromBuffer(data, len)) {
        return;
    }

    if (frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK ||
        frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK) {
        if (g_dropAllAcks) return;
        if (g_dropFirstAck) { g_dropFirstAck = false; return; }
    }

    const bool releasedDownlink = g_releasingDownlinkFrame;
    const bool internalNomaTransmit = g_nomaInternalTransmit;
    const bool internalMimoTransmit = g_mimoInternalTransmit;
    if (!releasedDownlink && !internalNomaTransmit &&
        !internalMimoTransmit) {
        g_phyTxCalls++;
        g_phyTotalPackets++;

        if (frame.header.frameType == FRAME_TYPE_DATA_REPORT ||
            frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
            g_phyDataPackets++;
        }
        if (frame.header.frameType == FRAME_TYPE_DATA_REPORT &&
            frame.dataLen > 0 && frame.header.srcNodeId != 0) {
            g_nodeTxPackets[frame.header.srcNodeId]++;
        }
    }

    if (!releasedDownlink && !internalNomaTransmit &&
        !internalMimoTransmit &&
        (frame.header.frameType == FRAME_TYPE_DATA_REPORT ||
         frame.header.frameType == FRAME_TYPE_DATA_FORWARD)) {
        uint8_t bandId = 0;
        uint8_t channelId = 0;
        GetFrameBandChannel(frame, bandId, channelId);
        g_bandPhyFrames[bandId]++;
        g_bandPhyBytes[bandId] += len;
        g_bandChannelFrames[bandId][channelId]++;
        if (frame.header.frameType == FRAME_TYPE_DATA_REPORT) {
            g_bandReportFrames[bandId]++;
        }
        else {
            g_bandForwardFrames[bandId]++;
        }
    }

#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        frame.header.frameType == FRAME_TYPE_DATA_FORWARD &&
        !releasedDownlink) {
        EnqueueDownlinkFrame(frame, data, len);
        return;
    }
#endif

    const uint64_t businessAgeUs = GetFrameBusinessAgeUs(
        frame, SimRuntime::NowUs());
    const bool latencyPairingBypass =
        !releasedDownlink && !internalMimoTransmit &&
        !internalNomaTransmit &&
        UnpackLatencyProtected(frame.nav.reserved) &&
        LatencyGuard::ShouldBypassPairing(businessAgeUs);
    if (latencyPairingBypass) {
        LatencyGuard::RecordPairingBypass(
            MimoSpatialMultiplexingEngine::IsEnabled(),
            NomaSicEngine::IsEnabled());
    }

    if (!latencyPairingBypass &&
        !releasedDownlink && !internalMimoTransmit &&
        !internalNomaTransmit &&
        TryHandleMimoUplink(frame, data, len)) {
        return;
    }

    if (!latencyPairingBypass &&
        !releasedDownlink && !internalNomaTransmit &&
        TryHandleNomaUplink(frame, data, len)) {
        return;
    }

#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        g_spectrumRadio.IsInitialized()) {
        const bool taskAckManagement =
            frame.header.frameType == FRAME_TYPE_DATA_REPORT &&
            frame.dataLen == 0 &&
            UnpackTaskAck(frame.nav.reserved);
        const bool queueStatusManagement =
            frame.header.frameType == FRAME_TYPE_DATA_REPORT &&
            frame.dataLen == 0 &&
            UnpackQueueStatus(frame.nav.reserved);
        const bool slowReliableManagement =
            taskAckManagement || queueStatusManagement;
        const bool controlManagement =
            slowReliableManagement ||
            (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK) ||
            (frame.header.frameType == FRAME_TYPE_FLOW_KEY_DOWNLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK);
        // Task acknowledgements and queue-status heartbeats deliberately use
        // the low-rate robust profile (and may be duplicated). FlowKey
        // handshakes already have SessionKey authentication, replay checks and
        // timeout handling, and must use the normal shared-control rate so
        // on-demand key exchange cannot delay 10-ms scheduling beacons.
        double rateMbps = slowReliableManagement
            ? UtcThresholds::SPECTRUM_TASK_ACK_PHY_RATE_MBPS
            : GetDataRateMbps(frame);
        uint8_t bandId = 0;
        uint8_t channelId = 0;
        GetFrameBandChannel(frame, bandId, channelId);
        if (!controlManagement && frame.dataLen > 0) {
            const auto antiJamDecision = ResolveFrameTransmissionResource(
                frame,
                SimRuntime::NowUs(),
                bandId,
                channelId,
                true);
            bandId = antiJamDecision.bandId;
            channelId = antiJamDecision.channelId;
        }
        if (controlManagement) {
            // 管理帧均走Sub-6GHz单子带和最大功率；其中仅任务确认/队列
            // 状态使用低速率，FlowKey使用共享控制面的正常可靠速率。
            bandId = 0;
            channelId = 0;
        }

        if (frame.header.frameType == FRAME_TYPE_BCN_NAV ||
            (frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK && frame.header.dstNodeId == BROADCAST_NODE_ID)) {
            // 共享Spectrum控制信道上只发送一次真正的链路层广播。
            // 未接入UAV即使物理接收，也会在HandleBcnNav中直接忽略。
            g_spectrumRadio.BroadcastCenterToUavs(
                g_controlRateMbps,
                3,
                data,
                len,
                frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK && UnpackTaskType(frame.nav.reserved) != TASK_COMMAND);
            return;
        }

        if (frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
            frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
            (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK) ||
            frame.header.frameType == FRAME_TYPE_DATA_REPORT) {
            uint32_t uavIndex = 0;
            if (!ResolveSpectrumSourceUav(frame, uavIndex)) {
                ++g_spectrumRouteResolveFailures;
                return;
            }
            const UavNodeInfo* info =
                frame.header.frameType == FRAME_TYPE_DATA_REPORT
                    ? GetUavInfo(frame.header.srcNodeId)
                    : nullptr;
            uint8_t powerLevel =
                info != nullptr ? std::min<uint8_t>(info->currentPower, 3) : 2;
            if (frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
                frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
                (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK)) {
                bandId = 0;
                channelId = 0;
            }
            if (controlManagement) {
                powerLevel = 3;
            }
            const bool controlPlane =
                frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
                frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
                (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK) ||
                controlManagement;
            g_spectrumRadio.SendUavToCenter(
                uavIndex,
                bandId,
                channelId,
                rateMbps,
                powerLevel,
                data,
                len,
                controlPlane,
                frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK && UnpackTaskType(frame.nav.reserved) != TASK_COMMAND,
                queueStatusManagement && UnpackTaskType(frame.nav.reserved) != TASK_COMMAND);
            return;
        }

        if (frame.header.frameType == FRAME_TYPE_ACCESS_CHALLENGE ||
            frame.header.frameType == FRAME_TYPE_ACCESS_ACCEPT ||
            (frame.header.frameType == FRAME_TYPE_FLOW_KEY_DOWNLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK) ||
            frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
            uint32_t uavIndex = 0;
            if (!ResolveSpectrumTargetUav(frame, uavIndex)) {
                ++g_spectrumRouteResolveFailures;
                return;
            }
            if (frame.header.frameType == FRAME_TYPE_ACCESS_CHALLENGE ||
                frame.header.frameType == FRAME_TYPE_ACCESS_ACCEPT ||
                (frame.header.frameType == FRAME_TYPE_FLOW_KEY_DOWNLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK)) {
                bandId = 0;
                channelId = 0;
            }
            const bool controlPlane =
                frame.header.frameType == FRAME_TYPE_ACCESS_CHALLENGE ||
                frame.header.frameType == FRAME_TYPE_ACCESS_ACCEPT ||
                (frame.header.frameType == FRAME_TYPE_FLOW_KEY_DOWNLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK);
            g_spectrumRadio.SendCenterToUav(
                uavIndex,
                bandId,
                channelId,
                rateMbps,
                3,
                data,
                len,
                controlPlane,
                frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK && UnpackTaskType(frame.nav.reserved) != TASK_COMMAND);
            return;
        }
    }
#endif

    const uint64_t nowUs = SimRuntime::NowUs();
    uint8_t actualBandId = 0;
    uint8_t actualChannelId = 0;
    GetFrameBandChannel(frame, actualBandId, actualChannelId);
    const auto antiJamDecision = ResolveFrameTransmissionResource(
        frame,
        nowUs,
        actualBandId,
        actualChannelId,
        true);
    actualBandId = antiJamDecision.bandId;
    actualChannelId = antiJamDecision.channelId;
    const double rateMbps = GetEffectiveDataRateMbpsForResource(
        frame,
        actualBandId,
        actualChannelId,
        true);
    const uint64_t serializationDelayUs = std::max<uint64_t>(
        1,
        static_cast<uint64_t>(std::ceil(
            static_cast<double>(len) * 8.0 / rateMbps)));
    const uint64_t propagationDelayUs = GetPropagationDelayUs(frame);
    const uint64_t processingDelayUs =
        frame.header.frameType == FRAME_TYPE_DATA_REPORT ||
        frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
        frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
        (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK)
            ? g_centerProcessingDelayUs
            : g_uavProcessingDelayUs;

    uint16_t channelKey = 0;
    if (frame.header.frameType == FRAME_TYPE_DATA_REPORT ||
        frame.header.frameType == FRAME_TYPE_DATA_FORWARD) {
        const uint16_t directionOffset =
            frame.header.frameType == FRAME_TYPE_DATA_FORWARD
                ? static_cast<uint16_t>(
                      3 * UtcThresholds::MULTI_CHANNEL_COUNT)
                : 0;
        const uint16_t resourceLane = static_cast<uint16_t>(
            actualBandId * UtcThresholds::MULTI_CHANNEL_COUNT +
            actualChannelId);
        channelKey = static_cast<uint16_t>(
            1 + directionOffset + resourceLane);
    }
    const uint64_t txStartUs =
        std::max(nowUs, g_channelBusyUntilUs[channelKey]);
    const uint64_t queueDelayUs = txStartUs - nowUs;
    g_channelBusyUntilUs[channelKey] = txStartUs + serializationDelayUs;

    const uint64_t deliveryTimeUs =
        txStartUs + serializationDelayUs +
        propagationDelayUs + processingDelayUs;

    g_channelFramesScheduled++;
    g_totalSerializationDelayUs += serializationDelayUs;
    g_totalPropagationDelayUs += propagationDelayUs;
    g_totalQueueDelayUs += queueDelayUs;
    g_maxQueueDelayUs = std::max(g_maxQueueDelayUs, queueDelayUs);

    uint32_t legacyEndpoint = RX_ENDPOINT_ALL_UAVS;
    if (frame.header.frameType == FRAME_TYPE_ACCESS_REQ ||
        frame.header.frameType == FRAME_TYPE_ACCESS_AUTH ||
        (frame.header.frameType == FRAME_TYPE_FLOW_KEY_UPLINK || frame.header.frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK) ||
        frame.header.frameType == FRAME_TYPE_DATA_REPORT) {
        legacyEndpoint = RX_ENDPOINT_CENTER;
    }

    auto bytes = std::make_shared<std::vector<uint8_t>>(data, data + len);
    const bool businessFrame = IsBusinessFrame(frame);
    if (businessFrame) {
        ++g_legacyBusinessFramesInFlight;
    }
    SimRuntime::ScheduleAtUs(
        deliveryTimeUs,
        [bytes, legacyEndpoint, actualBandId, actualChannelId,
         businessFrame]() {
            DeliverFrame(bytes,
                         legacyEndpoint,
                         actualBandId,
                         actualChannelId);
            if (businessFrame && g_legacyBusinessFramesInFlight > 0) {
                --g_legacyBusinessFramesInFlight;
            }
        });
}


static uint32_t g_configuredUavs = 0;

struct DrainWorkSnapshot {
    uint64_t reliablePending = 0;
    uint64_t sourcePending = 0;
    uint64_t downlinkPending = 0;
    uint64_t mimoPending = 0;
    uint64_t nomaPending = 0;
    uint64_t radioInFlight = 0;

    uint64_t Total() const
    {
        return reliablePending + sourcePending + downlinkPending + mimoPending + nomaPending +
               radioInFlight;
    }
};

static DrainWorkSnapshot GetDrainWorkSnapshot()
{
    DrainWorkSnapshot work;
    work.reliablePending = g_businessReliability ? g_businessReliability->Pending(0) : 0;
    work.sourcePending = UavNode::GetTotalPendingPacketCount();
    work.downlinkPending = GetPendingDownlinkCount();
    work.mimoPending = g_pendingMimoUplinks.size();
    work.nomaPending = g_pendingNomaUplinks.size();
    work.radioInFlight = g_legacyBusinessFramesInFlight;
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        g_spectrumRadio.IsInitialized()) {
        work.radioInFlight +=
            g_spectrumRadio.GetPendingDataTransmissionCount();
    }
#endif
    return work;
}

static void DrainCheckEvent();

static void TrafficCutoffEvent()
{
    g_drainState = DrainState::DRAINING;
    g_cutoffSnapshot = SimulationMetrics::GetSummarySnapshot();
    const DrainWorkSnapshot work = GetDrainWorkSnapshot();
    printf("[DRAIN START] cutoff=%.6fs generated=%llu delivered=%llu "
           "deliveredBytes=%llu pending(source/downlink/mimo/noma/inflight)="
           "%llu/%llu/%llu/%llu/%llu\n",
        static_cast<double>(g_trafficGenerationEndUs) / 1e6,
        static_cast<unsigned long long>(g_cutoffSnapshot.generatedPackets),
        static_cast<unsigned long long>(g_cutoffSnapshot.deliveredPackets),
        static_cast<unsigned long long>(g_cutoffSnapshot.deliveredBytes),
        static_cast<unsigned long long>(work.sourcePending),
        static_cast<unsigned long long>(work.downlinkPending),
        static_cast<unsigned long long>(work.mimoPending),
        static_cast<unsigned long long>(work.nomaPending),
        static_cast<unsigned long long>(work.radioInFlight));
    if (g_conciseConsole) {
        std::fprintf(stderr,
            "[CLUSP] 业务生成结束，正在排空 %llu 个待处理业务单元...\n",
            static_cast<unsigned long long>(work.Total()));
    }
    SimRuntime::ScheduleAtUs(
        g_trafficGenerationEndUs + UtcThresholds::SCHED_SLOT_DURATION_US,
        DrainCheckEvent);
}

static void DrainCheckEvent()
{
    if (g_drainState != DrainState::DRAINING) {
        return;
    }
    const uint64_t nowUs = SimRuntime::NowUs();
    const DrainWorkSnapshot work = GetDrainWorkSnapshot();
    if (work.Total() == 0 && (!g_fixedAckStudyCutoff ||
            nowUs >= g_trafficGenerationEndUs + g_maxDrainTimeUs)) {
        g_drainState = DrainState::COMPLETE;
        g_actualEndTimeUs = nowUs;
        printf("[DRAIN COMPLETE] actualEnd=%.6fs drain=%.3fms "
               "pending(source/downlink/mimo/noma/inflight)=0/0/0/0/0\n",
            static_cast<double>(nowUs) / 1e6,
            static_cast<double>(nowUs - g_trafficGenerationEndUs) / 1000.0);
        if (g_conciseConsole) {
            std::fprintf(stderr,
                "[CLUSP] 排空完成 | 额外 %.3f ms | 正在汇总结果\n",
                static_cast<double>(nowUs - g_trafficGenerationEndUs) / 1000.0);
        }
        SimRuntime::RequestStop();
        return;
    }
    if (g_maxDrainTimeUs > 0 &&
        nowUs >= g_trafficGenerationEndUs + g_maxDrainTimeUs) {
        g_drainState = DrainState::TIMEOUT;
        g_actualEndTimeUs = nowUs;
        printf("[DRAIN TIMEOUT] actualEnd=%.6fs maxDrain=%.3fms "
               "pending(source/downlink/mimo/noma/inflight)="
               "%llu/%llu/%llu/%llu/%llu\n",
            static_cast<double>(nowUs) / 1e6,
            static_cast<double>(g_maxDrainTimeUs) / 1000.0,
            static_cast<unsigned long long>(work.sourcePending),
            static_cast<unsigned long long>(work.downlinkPending),
            static_cast<unsigned long long>(work.mimoPending),
            static_cast<unsigned long long>(work.nomaPending),
            static_cast<unsigned long long>(work.radioInFlight));
        SimRuntime::RequestStop();
        return;
    }
    SimRuntime::ScheduleAtUs(
        nowUs + UtcThresholds::SCHED_SLOT_DURATION_US,
        DrainCheckEvent);
}

static bool IsPrimaryCenterSeverelyInterfered(uint64_t nowUs)
{
    return g_enableCenterInterferenceTest &&
           nowUs < g_trafficGenerationEndUs &&
           nowUs >= g_centerInterferenceStartUs &&
           nowUs < g_centerInterferenceEndUs;
}

static void BeaconEvent()
{
    const uint64_t nowUs = SimRuntime::NowUs();
    if (g_drainState == DrainState::COMPLETE ||
        g_drainState == DrainState::TIMEOUT) {
        return;
    }
    // 在每个 10 ms 超帧开始前先推进双超算中心主备状态机。
    // 如果本周期完成 A->B 接管，则把新的 epoch 一次性应用到全部 UAV。
    // UAV 只执行该 epoch，不进行任何本地中心选择。
    const bool centerSwitched = DualSupercomputingFailover::Tick(
        nowUs,
        IsPrimaryCenterSeverelyInterfered(nowUs),
        UavNode::GetJoinedCount());
    if (centerSwitched) {
        const uint32_t acks = UavNode::ApplySupercomputingCenterSwitch(
            DualSupercomputingFailover::ActiveCenterIndex(),
            DualSupercomputingFailover::CenterEpoch());
        DualSupercomputingFailover::RecordUavSwitchAcks(acks);
    }

    CenterNode::EvaluateTaskSwitch(nowUs);
    CenterNode::BroadcastUnifiedFrame(nowUs);
    SimRuntime::ScheduleAtUs(
        nowUs + UtcThresholds::SCHED_SUPERFRAME_DURATION_US,
        BeaconEvent);
}

static void UavTimerEvent()
{
    const uint64_t nowUs = SimRuntime::NowUs();
    if (g_drainState == DrainState::COMPLETE ||
        g_drainState == DrainState::TIMEOUT) {
        return;
    }
    if (g_businessReliability) g_businessReliability->Poll(nowUs);
    UavNode::ProcessTimers(nowUs);
    FlushExpiredMimoCandidates(nowUs, false);
    FlushExpiredNomaCandidates(nowUs, false);
    ProcessDownlinkQueues(nowUs);
    SimRuntime::ScheduleAtUs(
        nowUs + UtcThresholds::SCHED_SLOT_DURATION_US,
        UavTimerEvent);
}

static void PeriodicPrintEvent()
{
    const uint64_t nowUs = SimRuntime::NowUs();
    if (g_drainState == DrainState::COMPLETE ||
        g_drainState == DrainState::TIMEOUT) {
        return;
    }
    const uint32_t totalReceived =
        g_centerPacketsReceived + g_uavPacketsReceived;
    printf("[%.1fs] 已接入:%u/%u DATA发送:%u DATA接收:%u(中心:%u UAV:%u)\n",
        static_cast<double>(nowUs) / 1000000.0,
        UavNode::GetJoinedCount(),
        g_configuredUavs,
        g_totalPacketsSent,
        totalReceived,
        g_centerPacketsReceived,
        g_uavPacketsReceived);
    std::fprintf(
        stderr,
        "[LIVE_LATENCY] t=%.3fs p9999=%.3fms max=%.3fms samples=%llu realloc=%.3fms reallocSamples=%llu\n",
        static_cast<double>(nowUs) / 1e6,
        SimulationMetrics::GetLiveP9999LatencyMs(),
        SimulationMetrics::GetLiveMaximumLatencyMs(),
        static_cast<unsigned long long>(
            SimulationMetrics::GetLiveLatencySampleCount()),
        SimulationMetrics::GetLiveMaximumReallocationMs(),
        static_cast<unsigned long long>(
            SimulationMetrics::GetLiveReallocationSampleCount()));
    std::fflush(stderr);
    if (g_conciseConsole &&
        (g_lastConsoleProgressUs == 0 ||
         nowUs - g_lastConsoleProgressUs >= 2000000)) {
        g_lastConsoleProgressUs = nowUs;
        if (g_drainState == DrainState::DRAINING) {
            const DrainWorkSnapshot work = GetDrainWorkSnapshot();
            std::fprintf(stderr,
                "[CLUSP] 排空 %.3fs | 待处理 %llu | 发送/接收 %u/%u\n",
                static_cast<double>(nowUs - g_trafficGenerationEndUs) / 1e6,
                static_cast<unsigned long long>(work.Total()),
                g_totalPacketsSent,
                totalReceived);
        }
        else {
            std::fprintf(stderr,
                "[CLUSP] 业务进度 %4.1fs/%4.1fs | 接入 %u/%u | 发送/接收 %u/%u\n",
                static_cast<double>(nowUs) / 1e6,
                static_cast<double>(g_trafficGenerationEndUs) / 1e6,
                UavNode::GetJoinedCount(),
                g_configuredUavs,
                g_totalPacketsSent,
                totalReceived);
        }
    }
    SimRuntime::ScheduleAtUs(
        nowUs + UtcThresholds::PERIODIC_PRINT_INTERVAL_US,
        PeriodicPrintEvent);
}

static void PositionUpdateEvent()
{
    const uint64_t nowUs = SimRuntime::NowUs();
    if (g_drainState == DrainState::COMPLETE ||
        g_drainState == DrainState::TIMEOUT ||
        !UavPositionModel::IsDynamic()) {
        return;
    }

    UavPositionModel::Update(nowUs);
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        g_spectrumRadio.IsInitialized()) {
        for (uint32_t index = 0;
             index < UavPositionModel::GetNodeCount();
             ++index) {
            g_spectrumRadio.SetUavPosition(
                index,
                UavPositionModel::GetPositionMeters(
                    static_cast<uint16_t>(index + 1)));
        }
        g_spectrumRadio.RefreshAllLinkBudgets();
    }
#endif

    if (g_lastMobilitySummaryUs == 0 ||
        nowUs - g_lastMobilitySummaryUs >= 1000000) {
        g_lastMobilitySummaryUs = nowUs;
        double minimumMeters = std::numeric_limits<double>::max();
        double maximumMeters = 0.0;
        long double totalMeters = 0.0;
        const uint32_t nodeCount = UavPositionModel::GetNodeCount();
        for (uint32_t index = 0; index < nodeCount; ++index) {
            const double distanceMeters =
                UavPositionModel::GetDistanceToCenterMeters(
                    static_cast<uint16_t>(index + 1));
            minimumMeters = std::min(minimumMeters, distanceMeters);
            maximumMeters = std::max(maximumMeters, distanceMeters);
            totalMeters += distanceMeters;
        }
        const double meanMeters = nodeCount > 0
            ? static_cast<double>(totalMeters /
                  static_cast<long double>(nodeCount))
            : 0.0;
        if (nodeCount == 0) {
            minimumMeters = 0.0;
        }
        printf("[MOBILITY SUMMARY] t=%.3fs min/mean/max=%.3f/%.3f/%.3f m moving=%u reflections=%llu\n",
            static_cast<double>(nowUs) / 1e6,
            minimumMeters,
            meanMeters,
            maximumMeters,
            UavPositionModel::GetMovingNodeCount(),
            static_cast<unsigned long long>(
                UavPositionModel::GetBoundaryReflectionCount()));

        // GUI ground-truth feed: the radio model still updates at the configured
        // positionUpdateMs interval, while the UI receives one complete snapshot
        // per second.  Sending every node here makes the topology follow actual
        // motion without coupling rendering to resource-command changes.
        for (uint16_t nodeId = 1; nodeId <= nodeCount; ++nodeId) {
            const UavPositionMeters position =
                UavPositionModel::GetPositionMeters(nodeId);
            const UavVelocityMps velocity =
                UavPositionModel::GetVelocityMps(nodeId);
            std::fprintf(
                stderr,
                "[MOBILITY NODE] t=%.3fs Node %u "
                "x/y/z=%.3f/%.3f/%.3f m distance=%.3f m speed=%.3f m/s\n",
                static_cast<double>(nowUs) / 1e6,
                static_cast<unsigned>(nodeId),
                position.x,
                position.y,
                position.z,
                UavPositionModel::GetDistanceToCenterMeters(nodeId),
                std::hypot(velocity.x, velocity.y));
        }
        std::fflush(stderr);

        const uint16_t samples[] = {
            1,
            static_cast<uint16_t>(std::max<uint32_t>(1, nodeCount / 4)),
            static_cast<uint16_t>(std::max<uint32_t>(1, nodeCount / 2)),
            static_cast<uint16_t>(std::max<uint32_t>(1, nodeCount * 3 / 4)),
            static_cast<uint16_t>(nodeCount)
        };
        double maximumConsistencyDeltaMeters = 0.0;
        for (uint16_t nodeId : samples) {
            if (nodeId == 0 || nodeId > nodeCount) {
                continue;
            }
#if UTC_HAS_NS3_SPECTRUM
            if (g_radioMode == RadioMode::SPECTRUM &&
                g_spectrumRadio.IsInitialized()) {
                const double truthDistance =
                    UavPositionModel::GetDistanceToCenterMeters(nodeId);
                const double mobilityDistance =
                    g_spectrumRadio.GetMobilityDistanceMeters(nodeId - 1);
                const double cachedDistance =
                    g_spectrumRadio.GetCachedDistanceMeters(nodeId - 1);
                maximumConsistencyDeltaMeters = std::max(
                    maximumConsistencyDeltaMeters,
                    std::max(std::fabs(truthDistance - mobilityDistance),
                             std::fabs(truthDistance - cachedDistance)));
            }
#endif
        }
        const bool consistent = maximumConsistencyDeltaMeters <= 1e-6;
        if (!consistent) {
            ++g_mobilityConsistencyWarnings;
        }
        printf("[MOBILITY SYNC] t=%.3fs provider/ns3/spectrum maxDelta=%.9f m status=%s\n",
            static_cast<double>(nowUs) / 1e6,
            maximumConsistencyDeltaMeters,
            consistent ? "PASS" : "WARNING");
    }

    if (g_drainState == DrainState::ACTIVE ||
        g_drainState == DrainState::DRAINING) {
        SimRuntime::ScheduleAtUs(
            nowUs + g_positionUpdateIntervalUs,
            PositionUpdateEvent);
    }
}

static void TaskSwitchTestEvent()
{
    uint32_t acceptedSwitches = 0;
    const uint64_t nowUs = SimRuntime::NowUs();
    for (auto& kv : g_uavStates) {
        const uint16_t nodeId = kv.first;
        // 将当前任务循环切换到下一类，四类任务都保留测试覆盖。
        const TaskType newTask = static_cast<TaskType>(nodeId % 4);
        if (CenterNode::RequestTaskSwitch(nodeId, newTask, nowUs)) {
            acceptedSwitches++;
        }
    }
    printf("[测试] 已对当前已接入UAV提交任务切换: %u\n",
        acceptedSwitches);
}

static void LoadSurgeTestEvent()
{
    const uint64_t nowUs = SimRuntime::NowUs();
    const uint32_t affected = CenterNode::ApplyLoadSurgeToNodes(
        g_fixedLoadSurgeNodeIds,
        g_loadSurgeMultiplier,
        nowUs);
    printf("[负荷突变测试] 固定普通任务节点=%u/%zu 业务负荷倍率=%.1f 时间=%.3fs\n",
        affected,
        g_fixedLoadSurgeNodeIds.size(),
        g_loadSurgeMultiplier,
        static_cast<double>(nowUs) / 1000000.0);
}

static void PrintChannelStatistics()
{
#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM &&
        g_spectrumRadio.IsInitialized()) {
        g_spectrumRadio.PrintStatistics(
            static_cast<double>(g_trafficGenerationEndUs) / 1000000.0);
        return;
    }
#endif

    const double denominator =
        g_channelFramesScheduled > 0
            ? static_cast<double>(g_channelFramesScheduled)
            : 1.0;
    printf("\n==================== ns-3事件信道统计 ====================\n");
    printf("运行时: %s\n",
        UTC_HAS_NS3_RUNTIME
            ? "ns-3 Simulator + ns-3 Node"
            : "兼容验证事件队列（仅用于脱离ns-3编译测试）");
    printf("事件化传输帧数: %llu\n",
        static_cast<unsigned long long>(g_channelFramesScheduled));
    printf("平均序列化时延: %.3f us\n",
        static_cast<double>(g_totalSerializationDelayUs) / denominator);
    printf("平均传播时延: %.3f us\n",
        static_cast<double>(g_totalPropagationDelayUs) / denominator);
    printf("平均排队时延: %.3f us\n",
        static_cast<double>(g_totalQueueDelayUs) / denominator);
    printf("最大排队时延: %llu us\n",
        static_cast<unsigned long long>(g_maxQueueDelayUs));
    printf("上行/下行/控制速率: %.1f/%.1f/%.1f Mbps\n",
        g_uplinkRateMbps,
        g_downlinkRateMbps,
        g_controlRateMbps);
    printf("中心/UAV处理时延: %llu/%llu us\n",
        static_cast<unsigned long long>(g_centerProcessingDelayUs),
        static_cast<unsigned long long>(g_uavProcessingDelayUs));

    bool allBandsUsed = true;
    const double simTimeSeconds = g_trafficGenerationEndUs > 0
        ? static_cast<double>(g_trafficGenerationEndUs) / 1000000.0
        : 1.0;
    printf("\n三频段实际空口使用:\n");
    for (uint8_t band = 0; band < 3; ++band) {
        const double encodedAirMbps =
            static_cast<double>(g_bandPhyBytes[band]) * 8.0 /
            simTimeSeconds / 1e6;
        printf("  %s: 帧=%llu(上行=%llu 下行=%llu) 编码后空口吞吐=%.2fMbps\n",
            MultiBandManager::BandName(static_cast<BandType>(band)),
            static_cast<unsigned long long>(g_bandPhyFrames[band]),
            static_cast<unsigned long long>(g_bandReportFrames[band]),
            static_cast<unsigned long long>(g_bandForwardFrames[band]),
            encodedAirMbps);
        printf("    8信道帧数:");
        for (uint8_t channel = 0;
             channel < UtcThresholds::MULTI_CHANNEL_COUNT;
             ++channel) {
            printf(" ch%u=%llu",
                channel,
                static_cast<unsigned long long>(
                    g_bandChannelFrames[band][channel]));
        }
        printf("\n");
        allBandsUsed = allBandsUsed && g_bandPhyFrames[band] > 0;
    }
    printf("三频段实际传输验证: %s\n",
        allBandsUsed ? "通过" : "未通过");
    printf("==========================================================\n");
}

int main(int argc, char* argv[])
{
    uint32_t nUavs = 200;
    double simTime = UtcThresholds::DEFAULT_SIM_TIME_S;
    double maxDrainTimeSeconds = 0.0;
    bool enableCoding = true;
    const char* redundancyLevel = "adaptive";
    uint32_t tLowMs = UtcThresholds::POWER_T_LOW_MS;
    uint32_t tHighMs = UtcThresholds::POWER_T_HIGH_MS;
    bool enableCascadedCoding = true;
    double errorRate = UtcThresholds::DEFAULT_PHY_FRAME_ERROR_RATE;
    double centerTrafficRatio =
        UtcThresholds::DEFAULT_CENTER_TRAFFIC_RATIO;
    uint32_t randomSeed = UtcThresholds::DEFAULT_RANDOM_SEED;
    std::string distanceModel = "clustered_area";
    double scenarioRadiusKm = 3.5;
    double minimumRadiusKm = 0.05;
    double clusterSigmaKm = 0.55;
    uint32_t positionSeed = UtcThresholds::DEFAULT_RANDOM_SEED;
    bool positionSeedSpecified = false;
    std::string mobilityMode = "linear";
    uint32_t mobilitySeed = UtcThresholds::DEFAULT_RANDOM_SEED;
    bool mobilitySeedSpecified = false;
    double minimumSpeedMps = 8.0;
    double maximumSpeedMps = 15.0;
    uint32_t positionUpdateMs = 100;
    InterferenceBerModel::Config berConfig;
    bool enableDsss = false;
    bool dsssOptionSpecified = false;
    uint16_t dsssSpreadingFactor =
        UtcThresholds::DSSS_DEFAULT_SPREADING_FACTOR;
    bool enableNoma = UtcThresholds::NOMA_ENABLED_DEFAULT;
    uint64_t nomaPairWindowUs = UtcThresholds::NOMA_PAIR_WINDOW_US;
    double nomaMinimumPowerGapDb =
        UtcThresholds::NOMA_MIN_RECEIVED_POWER_GAP_DB;
    double nomaResidualSicFactor =
        UtcThresholds::NOMA_RESIDUAL_SIC_FACTOR;
    bool enableMimo = UtcThresholds::MIMO_SPATIAL_ENABLED_DEFAULT;
    uint64_t mimoPairWindowUs = UtcThresholds::MIMO_PAIR_WINDOW_US;
    double mimoMinimumIsolationDb =
        UtcThresholds::MIMO_MIN_ISOLATION_DB;
    double mimoResidualInterStreamFactor =
        UtcThresholds::MIMO_RESIDUAL_INTER_STREAM_FACTOR;
    double mimoChannelEstimationErrorFactor =
        UtcThresholds::MIMO_CHANNEL_ESTIMATION_ERROR_FACTOR;
    bool enablePredictiveHealing =
        UtcThresholds::PREDICTIVE_HEALING_ENABLED_DEFAULT;
    uint64_t predictiveLookAheadUs =
        UtcThresholds::PREDICTIVE_LOOKAHEAD_US;
    uint32_t predictiveHistoryWindow =
        UtcThresholds::PREDICTIVE_HISTORY_WINDOW;
    bool predictiveStressScenario = false;
    bool enableLatencyGuard = true;
    bool enableEdf = true;
    bool enableCriticalReservation = true;
    bool enableDynamicPower = true;
    bool enableMcsAdaptive = true;
    bool mimoCorrelationStress = false;
    double mmWaveDegradationDb = 0.0;
    double terahertzDegradationDb = 0.0;
    std::string scenarioName = "normal";
    bool scenarioNameSpecified = false;
    bool enableDqn = UtcThresholds::DQN_ENABLED_DEFAULT;
    std::string dqnModeText = "train";
    double dqnEpsilon = UtcThresholds::DQN_EPSILON_START;
    uint32_t dqnReplayCapacity = UtcThresholds::DQN_REPLAY_CAPACITY;
    uint32_t dqnBatchSize = UtcThresholds::DQN_BATCH_SIZE;
    uint32_t dqnRandomSeed = 20260805u;
    bool dqnSeedSpecified = false;
    bool dqnLoadModel = false;
    bool dqnSaveModel = true;
    bool dqnModelPathSpecified = false;
    std::string dqnModelPath;
    bool enableAiInterference = true;
    bool aiInterferenceRuleFallback = true;
    double aiInterferenceConfidence = 0.65;
    std::string aiInterferenceModelPath =
        "contrib/UTCProject/models/ai_interference_mlp.model";
    double berStartSeconds =
        static_cast<double>(UtcThresholds::BER_TEST_START_US) / 1e6;
    double berDurationSeconds =
        static_cast<double>(UtcThresholds::BER_TEST_END_US -
                            UtcThresholds::BER_TEST_START_US) / 1e6;
    std::string consoleMode = "concise";
    std::string detailLogPath;

    // 双超算中心主备默认开启，但“中心受干扰专项注入”默认关闭。
    // 因此普通 normal/capacity/BER 试验仍保持原业务条件；只有显式传入
    // --enableCenterInterferenceTest 1 才会触发 A->B 的中心切换验证。
    bool enableDualSupercomputing = true;
    bool enableCenterFailover = true;
    bool enableCenterInterferenceTest = false;
    double centerInterferenceStartSeconds = 6.0;
    double centerInterferenceDurationSeconds = 0.2;
    uint32_t centerFailoverConfirmations = 3;
    double centerFailoverDelayMs = 20.0;

    for (int i = 1; i < argc; ++i) {
        if (i+1 < argc && strcmp(argv[i], "--enableBusinessArq") == 0) { g_enableBusinessArq = atoi(argv[++i]) != 0; continue; }
        if (i+1 < argc && strcmp(argv[i], "--businessAckTimeoutUs") == 0) { g_businessAckTimeoutUs = strtoull(argv[++i], nullptr, 10); continue; }
        if (strcmp(argv[i], "--ackStudyFixedCutoff") == 0) {
            g_fixedAckStudyCutoff = true;
            continue;
        }
#if UTC_HAS_NS3_SPECTRUM
        if (i+1 < argc && strcmp(argv[i], "--ackService") == 0) {
            const std::string mode = argv[++i];
            if (mode == "original") g_spectrumRadio.SetAckServiceMode(AckServiceMode::Original);
            else if (mode == "spd") g_spectrumRadio.SetAckServiceMode(AckServiceMode::SpdQueue);
            else if (mode == "bounded") g_spectrumRadio.SetAckServiceMode(AckServiceMode::Bounded);
            else { std::fprintf(stderr, "ackService must be original, spd or bounded\n"); return 2; }
            std::printf("[PAPER_ACK_SERVICE] mode=%s\n", mode.c_str());
            continue;
        }
#endif
        if (i+1 < argc && strcmp(argv[i], "--businessMaxAttempts") == 0) { g_businessMaxAttempts = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10)); continue; }
        if (i+1 < argc && strcmp(argv[i], "--dropFirstBusiness") == 0) { g_dropFirstBusiness = atoi(argv[++i]) != 0; continue; }
        if (i+1 < argc && strcmp(argv[i], "--dropFirstAck") == 0) { g_dropFirstAck = atoi(argv[++i]) != 0; continue; }
        if (i+1 < argc && strcmp(argv[i], "--dropAllAcks") == 0) { g_dropAllAcks = atoi(argv[++i]) != 0; continue; }
        if (strcmp(argv[i], "--nUavs") == 0 && i + 1 < argc) {
            nUavs = static_cast<uint32_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--simTime") == 0 && i + 1 < argc) {
            simTime = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--maxDrainTime") == 0 &&
                 i + 1 < argc) {
            maxDrainTimeSeconds = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--enableCoding") == 0 && i + 1 < argc) {
            enableCoding = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--redundancy") == 0 && i + 1 < argc) {
            redundancyLevel = argv[++i];
        }
        else if (strcmp(argv[i], "--tLowMs") == 0 && i + 1 < argc) {
            tLowMs = static_cast<uint32_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--tHighMs") == 0 && i + 1 < argc) {
            tHighMs = static_cast<uint32_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--enableCascadedCoding") == 0 && i + 1 < argc) {
            enableCascadedCoding = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--errorRate") == 0 && i + 1 < argc) {
            errorRate = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--centerTrafficRatio") == 0 && i + 1 < argc) {
            centerTrafficRatio = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--uplinkRateMbps") == 0 && i + 1 < argc) {
            g_uplinkRateMbps = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--downlinkRateMbps") == 0 && i + 1 < argc) {
            g_downlinkRateMbps = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--controlRateMbps") == 0 && i + 1 < argc) {
            g_controlRateMbps = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--centerProcessingUs") == 0 && i + 1 < argc) {
            g_centerProcessingDelayUs =
                static_cast<uint64_t>(strtoull(argv[++i], nullptr, 10));
        }
        else if (strcmp(argv[i], "--uavProcessingUs") == 0 && i + 1 < argc) {
            g_uavProcessingDelayUs =
                static_cast<uint64_t>(strtoull(argv[++i], nullptr, 10));
        }
        else if (strcmp(argv[i], "--loadSurgeMultiplier") == 0 &&
                 i + 1 < argc) {
            g_loadSurgeMultiplier = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            randomSeed = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
        }
        else if (strcmp(argv[i], "--distanceModel") == 0 &&
                 i + 1 < argc) {
            distanceModel = argv[++i];
        }
        else if (strcmp(argv[i], "--scenarioRadiusKm") == 0 &&
                 i + 1 < argc) {
            scenarioRadiusKm = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--minRadiusKm") == 0 &&
                 i + 1 < argc) {
            minimumRadiusKm = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--clusterSigmaKm") == 0 &&
                 i + 1 < argc) {
            clusterSigmaKm = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--positionSeed") == 0 &&
                 i + 1 < argc) {
            const char* value = argv[++i];
            if (strcmp(value, "auto") == 0) {
                positionSeedSpecified = false;
            }
            else {
                char* end = nullptr;
                errno = 0;
                const unsigned long long parsed = std::strtoull(
                    value, &end, 10);
                if (value[0] == '\0' || value[0] == '-' ||
                    errno == ERANGE || end == value || *end != '\0' ||
                    parsed > 0xFFFFFFFFULL) {
                    fprintf(stderr,
                        "参数错误: positionSeed必须为auto或0~4294967295的整数\n");
                    return 1;
                }
                positionSeed = static_cast<uint32_t>(parsed);
                positionSeedSpecified = true;
            }
        }
        else if (strcmp(argv[i], "--mobilityMode") == 0 &&
                 i + 1 < argc) {
            mobilityMode = argv[++i];
        }
        else if (strcmp(argv[i], "--mobilitySeed") == 0 &&
                 i + 1 < argc) {
            const char* value = argv[++i];
            if (strcmp(value, "auto") == 0) {
                mobilitySeedSpecified = false;
            }
            else {
                char* end = nullptr;
                errno = 0;
                const unsigned long long parsed = std::strtoull(
                    value, &end, 10);
                if (value[0] == '\0' || value[0] == '-' ||
                    errno == ERANGE || end == value || *end != '\0' ||
                    parsed > 0xFFFFFFFFULL) {
                    fprintf(stderr,
                        "参数错误: mobilitySeed必须为auto或0~4294967295的整数\n");
                    return 1;
                }
                mobilitySeed = static_cast<uint32_t>(parsed);
                mobilitySeedSpecified = true;
            }
        }
        else if (strcmp(argv[i], "--minSpeedMps") == 0 &&
                 i + 1 < argc) {
            minimumSpeedMps = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--maxSpeedMps") == 0 &&
                 i + 1 < argc) {
            maximumSpeedMps = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--positionUpdateMs") == 0 &&
                 i + 1 < argc) {
            positionUpdateMs = static_cast<uint32_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--enableInterferenceBer") == 0 &&
                 i + 1 < argc) {
            berConfig.enabled = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--interferenceStart") == 0 &&
                 i + 1 < argc) {
            berStartSeconds = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--interferenceDuration") == 0 &&
                 i + 1 < argc) {
            berDurationSeconds = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--interferenceJsrDb") == 0 &&
                 i + 1 < argc) {
            berConfig.jammerToSignalDb = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--interferenceBaselineSnrDb") == 0 &&
                 i + 1 < argc) {
            berConfig.baselineSnrDb = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--interferenceBand") == 0 &&
                 i + 1 < argc) {
            berConfig.bandId = static_cast<uint8_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--interferenceChannel") == 0 &&
                 i + 1 < argc) {
            berConfig.channelId = static_cast<uint8_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--interferenceTargetNode") == 0 &&
                 i + 1 < argc) {
            berConfig.targetNodeId = static_cast<uint16_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--interferenceSeed") == 0 &&
                 i + 1 < argc) {
            berConfig.randomSeed = static_cast<uint32_t>(
                strtoul(argv[++i], nullptr, 10));
        }
        else if (strcmp(argv[i], "--enableDsss") == 0 &&
                 i + 1 < argc) {
            enableDsss = atoi(argv[++i]) != 0;
            dsssOptionSpecified = true;
        }
        else if (strcmp(argv[i], "--dsssSpreadingFactor") == 0 &&
                 i + 1 < argc) {
            dsssSpreadingFactor = static_cast<uint16_t>(atoi(argv[++i]));
        }
        else if (strcmp(argv[i], "--enableNoma") == 0 &&
                 i + 1 < argc) {
            enableNoma = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--nomaPairWindowUs") == 0 &&
                 i + 1 < argc) {
            nomaPairWindowUs = static_cast<uint64_t>(
                strtoull(argv[++i], nullptr, 10));
        }
        else if (strcmp(argv[i], "--nomaMinPowerGapDb") == 0 &&
                 i + 1 < argc) {
            nomaMinimumPowerGapDb = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--nomaResidualSic") == 0 &&
                 i + 1 < argc) {
            nomaResidualSicFactor = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--enableMimo") == 0 &&
                 i + 1 < argc) {
            enableMimo = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--mimoPairWindowUs") == 0 &&
                 i + 1 < argc) {
            mimoPairWindowUs = static_cast<uint64_t>(
                strtoull(argv[++i], nullptr, 10));
        }
        else if (strcmp(argv[i], "--mimoMinIsolationDb") == 0 &&
                 i + 1 < argc) {
            mimoMinimumIsolationDb = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--mimoResidualInterStream") == 0 &&
                 i + 1 < argc) {
            mimoResidualInterStreamFactor = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--mimoChannelEstimationError") == 0 &&
                 i + 1 < argc) {
            mimoChannelEstimationErrorFactor = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--enablePredictiveHealing") == 0 &&
                 i + 1 < argc) {
            enablePredictiveHealing = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--predictionLookAheadMs") == 0 &&
                 i + 1 < argc) {
            predictiveLookAheadUs = static_cast<uint64_t>(
                std::max(10.0, atof(argv[++i])) * 1000.0);
        }
        else if (strcmp(argv[i], "--predictionHistoryWindow") == 0 &&
                 i + 1 < argc) {
            predictiveHistoryWindow = static_cast<uint32_t>(
                std::max(4, atoi(argv[++i])));
        }
        else if (strcmp(argv[i], "--predictiveStress") == 0 &&
                 i + 1 < argc) {
            predictiveStressScenario = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableLatencyGuard") == 0 &&
                 i + 1 < argc) {
            enableLatencyGuard = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableEdf") == 0 &&
                 i + 1 < argc) {
            enableEdf = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableCriticalReservation") == 0 &&
                 i + 1 < argc) {
            enableCriticalReservation = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableDynamicPower") == 0 &&
                 i + 1 < argc) {
            enableDynamicPower = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableMcsAdaptive") == 0 &&
                  i + 1 < argc) {
            enableMcsAdaptive = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--mimoCorrelationStress") == 0 &&
                 i + 1 < argc) {
            mimoCorrelationStress = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--mmWaveDegradationDb") == 0 &&
                 i + 1 < argc) {
            mmWaveDegradationDb = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--terahertzDegradationDb") == 0 &&
                 i + 1 < argc) {
            terahertzDegradationDb = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--scenarioName") == 0 &&
                 i + 1 < argc) {
            scenarioName = argv[++i];
            scenarioNameSpecified = true;
        }
        else if (strcmp(argv[i], "--enableDqn") == 0 &&
                 i + 1 < argc) {
            enableDqn = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--dqnMode") == 0 &&
                 i + 1 < argc) {
            dqnModeText = argv[++i];
        }
        else if (strcmp(argv[i], "--dqnEpsilon") == 0 &&
                 i + 1 < argc) {
            dqnEpsilon = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--dqnReplayCapacity") == 0 &&
                 i + 1 < argc) {
            dqnReplayCapacity = static_cast<uint32_t>(
                std::max(128, atoi(argv[++i])));
        }
        else if (strcmp(argv[i], "--dqnBatchSize") == 0 &&
                 i + 1 < argc) {
            dqnBatchSize = static_cast<uint32_t>(
                std::max(1, atoi(argv[++i])));
        }
        else if (strcmp(argv[i], "--dqnSeed") == 0 &&
                 i + 1 < argc) {
            dqnRandomSeed = static_cast<uint32_t>(
                strtoul(argv[++i], nullptr, 10));
            dqnSeedSpecified = true;
        }
        else if (strcmp(argv[i], "--dqnLoadModel") == 0 &&
                 i + 1 < argc) {
            dqnLoadModel = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--dqnSaveModel") == 0 &&
                 i + 1 < argc) {
            dqnSaveModel = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--dqnModelPath") == 0 &&
                 i + 1 < argc) {
            dqnModelPath = argv[++i];
            dqnModelPathSpecified = true;
        }
        else if (strcmp(argv[i], "--enableAiInterference") == 0 &&
                 i + 1 < argc) {
            enableAiInterference = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--aiInterferenceRuleFallback") == 0 &&
                 i + 1 < argc) {
            aiInterferenceRuleFallback = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--aiInterferenceConfidence") == 0 &&
                 i + 1 < argc) {
            aiInterferenceConfidence = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--aiInterferenceModelPath") == 0 &&
                 i + 1 < argc) {
            aiInterferenceModelPath = argv[++i];
        }
        else if (strcmp(argv[i], "--enableDualSupercomputing") == 0 &&
                 i + 1 < argc) {
            enableDualSupercomputing = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableCenterFailover") == 0 &&
                 i + 1 < argc) {
            enableCenterFailover = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--enableCenterInterferenceTest") == 0 &&
                 i + 1 < argc) {
            enableCenterInterferenceTest = atoi(argv[++i]) != 0;
        }
        else if (strcmp(argv[i], "--centerInterferenceStart") == 0 &&
                 i + 1 < argc) {
            centerInterferenceStartSeconds = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--centerInterferenceDuration") == 0 &&
                 i + 1 < argc) {
            centerInterferenceDurationSeconds = atof(argv[++i]);
        }
        else if (strcmp(argv[i], "--centerFailoverConfirmations") == 0 &&
                 i + 1 < argc) {
            centerFailoverConfirmations = static_cast<uint32_t>(
                std::max(1, atoi(argv[++i])));
        }
        else if (strcmp(argv[i], "--centerFailoverDelayMs") == 0 &&
                 i + 1 < argc) {
            centerFailoverDelayMs = std::max(1.0, atof(argv[++i]));
        }
        else if (strcmp(argv[i], "--consoleMode") == 0 && i + 1 < argc) {
            consoleMode = argv[++i];
        }
        else if (strcmp(argv[i], "--detailLogPath") == 0 && i + 1 < argc) {
            detailLogPath = argv[++i];
        }
        else if (strcmp(argv[i], "--radioMode") == 0 && i + 1 < argc) {
            g_requestedRadioMode = argv[++i];
        }
        else if (strcmp(argv[i], "--spectrumPropagationMode") == 0 &&
                 i + 1 < argc) {
            g_requestedSpectrumPropagationMode = argv[++i];
        }
        else if (std::strncmp(argv[i], "--", 2) == 0) {
            fprintf(stderr, "参数警告: 未识别命令行参数 %s\n", argv[i]);
        }
    }

    if (nUavs == 0 || nUavs > UtcThresholds::MAX_UAV_NODES ||
        simTime <= 0.0 || maxDrainTimeSeconds < 0.0) {
        fprintf(stderr, "参数错误: nUavs必须为1~MAX_UAV_NODES，simTime必须大于0，maxDrainTime不能小于0\n");
        return 1;
    }

    centerTrafficRatio = std::max(0.0, std::min(1.0, centerTrafficRatio));
    g_loadSurgeMultiplier = std::max(1.0, g_loadSurgeMultiplier);
    mmWaveDegradationDb = std::max(0.0, mmWaveDegradationDb);
    terahertzDegradationDb = std::max(0.0, terahertzDegradationDb);
    if (!positionSeedSpecified) {
        positionSeed = randomSeed;
    }
    if (!mobilitySeedSpecified) {
        mobilitySeed = positionSeed;
    }
    if (!dqnSeedSpecified) {
        dqnRandomSeed = randomSeed;
    }
    // predictiveStress is an experiment identity, not just an internal
    // perturbation flag.  When the caller does not provide --scenarioName,
    // isolate its DQN checkpoint automatically so a stress training run can
    // never overwrite the normal-scenario model.
    if (predictiveStressScenario && !scenarioNameSpecified) {
        scenarioName = "predictive_stress";
    }
    std::string safeScenario = scenarioName.empty() ? "normal" : scenarioName;
    for (char& ch : safeScenario) {
        const unsigned char value = static_cast<unsigned char>(ch);
        if (!std::isalnum(value) && ch != '-' && ch != '_') {
            ch = '_';
        }
    }
    const DqnScheduler::Mode requestedDqnMode = enableDqn
        ? DqnScheduler::ParseMode(dqnModeText)
        : DqnScheduler::Mode::RULE_ONLY;
    if (!dqnModelPathSpecified) {
        dqnModelPath = "models/dqn_" + safeScenario + "_seed" +
            std::to_string(randomSeed) + ".model";
    }
    if (!enableDqn || requestedDqnMode == DqnScheduler::Mode::RULE_ONLY) {
        dqnLoadModel = false;
        dqnSaveModel = false;
    }
    else if (requestedDqnMode == DqnScheduler::Mode::INFERENCE) {
        dqnLoadModel = true;
        dqnSaveModel = false;
        dqnEpsilon = 0.0;
    }
    if (strcmp(g_requestedRadioMode, "legacy") == 0) {
        g_radioMode = RadioMode::LEGACY;
    }
    else if (strcmp(g_requestedRadioMode, "spectrum") == 0) {
        g_radioMode = RadioMode::SPECTRUM;
    }
    else {
        fprintf(stderr, "参数错误: radioMode只能为spectrum或legacy\n");
        return 1;
    }
#if UTC_HAS_NS3_SPECTRUM
    if (strcmp(g_requestedSpectrumPropagationMode, "targeted") == 0) {
        g_spectrumPropagationMode =
            UtcSpectrumRadio::PropagationMode::TARGETED;
    }
    else if (strcmp(g_requestedSpectrumPropagationMode, "full") == 0) {
        g_spectrumPropagationMode =
            UtcSpectrumRadio::PropagationMode::FULL;
    }
    else {
        fprintf(stderr,
            "参数错误: spectrumPropagationMode只能为targeted或full\n");
        return 1;
    }
#endif
#if !UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM) {
        fprintf(stderr,
            "[无线后端] 当前编译环境没有ns-3 Spectrum/Mobility/Propagation模块，"
            "自动回退到legacy事件信道。\n");
        g_radioMode = RadioMode::LEGACY;
    }
#endif
    std::string distanceModelError;
    if (!UavPositionModel::Configure(distanceModel,
                                     nUavs,
                                     scenarioRadiusKm,
                                     minimumRadiusKm,
                                     clusterSigmaKm,
                                     positionSeed,
                                     &distanceModelError)) {
        fprintf(stderr,
            "参数错误: %s\n",
            distanceModelError.c_str());
        return 1;
    }
    std::string mobilityError;
    if (!UavPositionModel::ConfigureMobility(mobilityMode,
                                             mobilitySeed,
                                             minimumSpeedMps,
                                             maximumSpeedMps,
                                             positionUpdateMs,
                                             &mobilityError)) {
        fprintf(stderr, "参数错误: %s\n", mobilityError.c_str());
        return 1;
    }
    g_positionUpdateIntervalUs =
        static_cast<uint64_t>(positionUpdateMs) * 1000ULL;
    g_lastMobilitySummaryUs = 0;
    g_mobilityConsistencyWarnings = 0;
    if (consoleMode != "concise" && consoleMode != "full") {
        fprintf(stderr, "参数错误: consoleMode只能为concise或full\n");
        return 1;
    }
    g_conciseConsole = consoleMode == "concise";
    if (g_conciseConsole) {
        std::fprintf(stderr,
            "[CLUSP] scenario=%s | UAV=%u | sim=%.1fs | backend=%s\n",
            safeScenario.c_str(),
            nUavs,
            simTime,
            g_radioMode == RadioMode::SPECTRUM ? "Spectrum" : "legacy");
        StartDetailedLog(detailLogPath, safeScenario, randomSeed, berConfig.enabled);
        if (!g_detailLogPath.empty()) {
            std::fprintf(stderr, "[CLUSP] 完整日志: %s\n", g_detailLogPath.c_str());
            std::fprintf(stderr, "[CLUSP] 开始运行...\n");
        }
    }
    srand(randomSeed);
    g_errorRate = std::max(0.0, std::min(1.0, errorRate));
    g_trafficGenerationEndUs = static_cast<uint64_t>(simTime * 1000000.0);
    g_maxDrainTimeUs = static_cast<uint64_t>(
        maxDrainTimeSeconds * 1000000.0);
    g_actualEndTimeUs = 0;
    g_legacyBusinessFramesInFlight = 0;
    g_cutoffSnapshot = SimulationMetrics::SummarySnapshot{};
    g_postCutoffDeliveryCount = 0;
    g_postCutoffOverTargetCount = 0;
    g_postCutoffSampleValid = false;
    g_postCutoffSampleSrcNodeId = 0;
    g_postCutoffSampleDstNodeId = 0;
    g_postCutoffSampleGenerationUs = 0;
    g_postCutoffSampleDeliveryUs = 0;
    g_drainState = DrainState::ACTIVE;

    centerInterferenceStartSeconds = std::max(
        0.0, centerInterferenceStartSeconds);
    centerInterferenceDurationSeconds = std::max(
        0.0, centerInterferenceDurationSeconds);
    g_enableCenterInterferenceTest =
        enableDualSupercomputing && enableCenterInterferenceTest;
    g_centerInterferenceStartUs = static_cast<uint64_t>(
        centerInterferenceStartSeconds * 1e6);
    g_centerInterferenceEndUs = g_centerInterferenceStartUs +
        static_cast<uint64_t>(centerInterferenceDurationSeconds * 1e6);

    DualSupercomputingFailover::Config failoverConfig;
    failoverConfig.enabled = enableDualSupercomputing;
    failoverConfig.failoverEnabled = enableCenterFailover;
    failoverConfig.severeConfirmations = centerFailoverConfirmations;
    failoverConfig.heartbeatIntervalUs =
        UtcThresholds::SCHED_SUPERFRAME_DURATION_US;
    failoverConfig.stateSyncIntervalUs =
        UtcThresholds::SCHED_SUPERFRAME_DURATION_US;
    failoverConfig.takeoverDelayUs = static_cast<uint64_t>(
        centerFailoverDelayMs * 1000.0);
    failoverConfig.targetMaxSwitchUs = 200000;
    DualSupercomputingFailover::Configure(failoverConfig);

    berStartSeconds = std::max(0.0, berStartSeconds);
    berDurationSeconds = std::max(0.0, berDurationSeconds);
    berConfig.startUs = static_cast<uint64_t>(berStartSeconds * 1e6);
    berConfig.endUs = berConfig.startUs +
        static_cast<uint64_t>(berDurationSeconds * 1e6);
    if (berConfig.enabled && !dsssOptionSpecified) {
        enableDsss = true;
    }
    DsssSpreading::Configure(enableDsss,
                              dsssSpreadingFactor,
                              berConfig.enabled,
                              berConfig.startUs,
                              berConfig.endUs,
                              berConfig.bandId,
                              berConfig.channelId,
                              berConfig.targetNodeId,
                              enableAiInterference && !berConfig.enabled);
    AntiJamResourceCoordinator::Configure(
        DsssSpreading::IsEnabled() &&
        (berConfig.enabled || enableAiInterference));
    InterferenceBerModel::Configure(berConfig);
    MimoSpatialMultiplexingEngine::Configure(
        enableMimo,
        mimoPairWindowUs,
        mimoMinimumIsolationDb,
        mimoResidualInterStreamFactor,
        mimoChannelEstimationErrorFactor,
        mimoCorrelationStress);
    NomaSicEngine::Configure(
        enableNoma,
        nomaPairWindowUs,
        nomaMinimumPowerGapDb,
        nomaResidualSicFactor);
    PredictiveLinkHealing::Configure(
        enablePredictiveHealing,
        predictiveLookAheadUs,
        predictiveHistoryWindow,
        predictiveStressScenario);
    AiInterferenceDetector::Config aiInterferenceConfig;
    aiInterferenceConfig.enabled = enableAiInterference;
    aiInterferenceConfig.allowRuleFallback = aiInterferenceRuleFallback;
    aiInterferenceConfig.confidenceThreshold = std::max(
        0.0, std::min(1.0, aiInterferenceConfidence));
    aiInterferenceConfig.modelPath = aiInterferenceModelPath;
    CenterNode::ConfigureAiInterferenceDetector(aiInterferenceConfig);

    DqnScheduler::Config dqnConfig;
    dqnConfig.enabled = enableDqn;
    dqnConfig.mode = requestedDqnMode;
    dqnConfig.randomSeed = dqnRandomSeed;
    dqnConfig.epsilonStart = std::max(0.0, std::min(1.0, dqnEpsilon));
    dqnConfig.epsilonMinimum = UtcThresholds::DQN_EPSILON_MINIMUM;
    dqnConfig.epsilonDecay = UtcThresholds::DQN_EPSILON_DECAY;
    dqnConfig.learningRate = UtcThresholds::DQN_LEARNING_RATE;
    dqnConfig.discount = UtcThresholds::DQN_DISCOUNT;
    dqnConfig.replayCapacity = dqnReplayCapacity;
    dqnConfig.batchSize = dqnBatchSize;
    dqnConfig.trainEveryDecisions =
        UtcThresholds::DQN_TRAIN_EVERY_DECISIONS;
    dqnConfig.targetSyncEverySteps =
        UtcThresholds::DQN_TARGET_SYNC_STEPS;
    dqnConfig.expertWarmupDecisions =
        UtcThresholds::DQN_EXPERT_WARMUP_DECISIONS;
    dqnConfig.minimumQMargin =
        dqnConfig.mode == DqnScheduler::Mode::INFERENCE
            ? 0.0
            : UtcThresholds::DQN_MINIMUM_Q_MARGIN;
    dqnConfig.loadModel = dqnLoadModel;
    dqnConfig.saveModel = dqnSaveModel;
    dqnConfig.modelPath = dqnModelPath;
    DqnScheduler::Configure(dqnConfig);
    const auto dqnInitialValidation = DqnScheduler::GetValidationSnapshot();
    if (dqnConfig.mode == DqnScheduler::Mode::INFERENCE &&
        (dqnInitialValidation.modelLoadAttempts != 1 ||
         dqnInitialValidation.modelLoadSuccess != 1)) {
        fprintf(stderr,
            "[CLUSP验收失败] inference模型加载失败: 成功/尝试=%llu/%llu 路径=%s\n",
            static_cast<unsigned long long>(
                dqnInitialValidation.modelLoadSuccess),
            static_cast<unsigned long long>(
                dqnInitialValidation.modelLoadAttempts),
            dqnConfig.modelPath.c_str());
        return 3;
    }

    g_repetitionCodingEnabled = enableCoding;
    g_cascadedCodingEnabled = enableCascadedCoding;
    if (strcmp(redundancyLevel, "adaptive") == 0) {
        g_adaptiveRedundancyEnabled = true;
        g_fixedRedundancyLevel = static_cast<uint8_t>(
            RepetitionCoder::REDUNDANCY_MEDIUM);
    }
    else {
        g_adaptiveRedundancyEnabled = false;
        g_fixedRedundancyLevel = static_cast<uint8_t>(
            RepetitionCoder::StringToLevel(redundancyLevel));
    }
    g_phyTxCallback = PhyTx;
    if (g_enableBusinessArq) {
        if (g_businessAckTimeoutUs == 0 || g_businessAckTimeoutUs > 1000000 ||
            g_businessMaxAttempts == 0 || g_businessMaxAttempts > 32) {
            fprintf(stderr, "Invalid business ARQ timeout or attempt limit\n"); return 2;
        }
        ReliableBusiness::Config reliabilityConfig;
        reliabilityConfig.ackTimeoutUs = g_businessAckTimeoutUs;
        reliabilityConfig.adaptiveAckTimeout = true;
        reliabilityConfig.windowPerSource = 256;
        reliabilityConfig.retryLookaheadUs = 10000;
        reliabilityConfig.ackGraceUs = 100000;
        reliabilityConfig.maxDeliveryBudgetUs = 100000;
        reliabilityConfig.retryDeliveryReserveUs = 20000;
        reliabilityConfig.ackBatchDelayUs = std::min<uint64_t>(20000, g_businessAckTimeoutUs / 2);
        reliabilityConfig.ackBatchRecords = 16;
        reliabilityConfig.maxAttempts = g_businessMaxAttempts;
        ReliableBusiness::Ports ports;
        ports.key = [](const BusinessIdentity& id, uint16_t endpoint, SecurityKey256& key) {
            if (id.destination == 0) {
                if (endpoint == 0) return CenterNode::CopySessionKey(id.source, key);
                const auto* uav = UavNode::GetUavInfoByNodeId(endpoint);
                if (!uav || !uav->sessionKeyValid || endpoint != id.source) return false;
                key = uav->sessionKey; return true;
            }
            const auto* uav = UavNode::GetUavInfoByNodeId(endpoint);
            if (!uav || (endpoint != id.source && endpoint != id.destination)) return false;
            const auto it = uav->flowKeys.find(id.flow);
            if (it == uav->flowKeys.end() || !it->second.flowKeyValid ||
                it->second.state != FlowKeyState::ACTIVE || it->second.identity.epoch != id.epoch ||
                it->second.identity.srcNodeId != id.source || it->second.identity.dstNodeId != id.destination ||
                SimRuntime::NowUs() >= it->second.expiresAtUs) return false;
            key = it->second.flowKey; return true;
        };
        ports.retry = UavNode::TryRetransmitBusiness;
        ports.fingerprint = [](const UnifiedFrame& frame) {
            std::array<uint8_t, BufferConfig::MAX_PAYLOAD_SIZE> corrected{};
            const auto redundancy = RepetitionCoder::FromUint8(UnpackRedundancyLevel(frame.nav.reserved));
            uint32_t length = 0;
            if (g_cascadedCodingEnabled) length = CascadedCoder::Decode(frame.data, frame.dataLen, corrected.data(), redundancy);
            else if (g_repetitionCodingEnabled) length = RepetitionCoder::Decode(frame.data, frame.dataLen, corrected.data(), redundancy);
            else if (frame.dataLen <= corrected.size()) {
                length = frame.dataLen; std::copy_n(frame.data, length, corrected.begin());
            }
            return SecurityCrypto::Sha256(corrected.data(), length);
        };
        ports.sendAck = [](const UnifiedFrame& frame) {
            std::array<uint8_t, BufferConfig::MAX_MESSAGE_SIZE> buffer{};
            const uint32_t length = frame.ToBuffer(buffer.data(), buffer.size());
            if (length) PhyTx(buffer.data(), length);
        };
        g_businessReliability = std::make_unique<ReliableBusiness>(reliabilityConfig, std::move(ports));
        UavNode::SetBusinessReliability(g_businessReliability.get());
        CenterNode::SetBusinessReliability(g_businessReliability.get());
    }

    SimulationMetrics::Reset();
    LatencyGuard::Configure(enableLatencyGuard);
    LatencyGuard::Reset();
    DownlinkDeadlineScheduler::Configure(enableEdf);
    DownlinkDeadlineScheduler::Reset();
    DynamicPowerController::SetEnabled(enableDynamicPower);
    CenterNode::ConfigureEvaluationFeatures(
        enableCriticalReservation, enableMcsAdaptive);
    UavNode::ConfigureHighBandDegradation(
        mmWaveDegradationDb, terahertzDegradationDb);
    g_pendingDownlinkFrames.clear();
    g_downlinkTransitRecords.clear();
    CenterNode::ConfigureTrafficPolicy(centerTrafficRatio);
    UavNode::ConfigureTaskAckRedundancy(
        g_radioMode == RadioMode::SPECTRUM
            ? UtcThresholds::SPECTRUM_TASK_ACK_REDUNDANCY_COPIES
            : 1);
    DynamicPowerController::Configure(
        tLowMs,
        tHighMs,
        UtcThresholds::POWER_UP_THRESHOLD,
        UtcThresholds::POWER_DOWN_THRESHOLD);

#if UTC_HAS_NS3_RUNTIME
    ns3::NodeContainer centerNodes;
    ns3::NodeContainer radioCenterNodes;
    ns3::NodeContainer uavNodes;

    // 事件内核中创建两个 ns-3 Node 作为两个超算中心管理实体。
    // 当前 Spectrum backend 仍只维护一个“活动中心空口端点”；Center-B 平时不
    // 占用 UAV 无线资源，接管时是逻辑空口所有权切换。这样符合本项目系统级
    // targeted 原型的抽象边界，不能解释为两个独立 RF 基站已经完成硬件级切换。
    centerNodes.Create(enableDualSupercomputing ? 2 : 1);
    radioCenterNodes.Add(centerNodes.Get(0));
    uavNodes.Create(nUavs);
#endif

    printf("[DEBUG] g_errorRate=%f\n", g_errorRate);
    printf("========== CLUSP 集中式大规模异构无人机集群通信仿真 ==========\n");
    printf("实验场景: %s | 模型隔离键: %s/seed%u\n",
        scenarioName.c_str(), safeScenario.c_str(), randomSeed);
    printf("拓扑: 双超算中心主备式集中星型 | 节点: %u UAV + %u超算中心(单活)\n",
        nUavs,
        enableDualSupercomputing ? 2u : 1u);
    printf("事件内核: %s\n",
        UTC_HAS_NS3_RUNTIME
            ? "ns-3 Simulator（已创建ns-3 Node对象）"
            : "兼容验证事件队列");
    printf("仿真时间: %.1f s | 业务生成窗口: [0, %.6f) s | "
           "maxDrainTime: %.6f s (0=不限) | 随机种子: %u\n",
        simTime, simTime, maxDrainTimeSeconds, randomSeed);
    UavPositionModel::PrintConfigurationAndSummary();
    // Publish the complete ground-truth layout before access starts.  The GUI
    // must not draw temporary presentation coordinates and then replace them
    // node-by-node as resource commands arrive; that replacement looks like
    // UAVs are flying toward the center even in static mode.
    for (uint16_t nodeId = 1; nodeId <= nUavs; ++nodeId) {
        const UavPositionMeters position =
            UavPositionModel::GetPositionMeters(nodeId);
        const UavVelocityMps velocity =
            UavPositionModel::GetVelocityMps(nodeId);
        const double speedMps = std::sqrt(
            velocity.x * velocity.x + velocity.y * velocity.y +
            velocity.z * velocity.z);
        std::fprintf(
            stderr,
            "[MOBILITY NODE] t=0.000000s Node %u "
            "x/y/z=%.3f/%.3f/%.3f m distance=%.3f m speed=%.3f m/s\n",
            static_cast<unsigned>(nodeId),
            position.x,
            position.y,
            position.z,
            UavPositionModel::GetDistanceToCenterMeters(nodeId),
            speedMps);
    }
    std::fflush(stderr);
    printf("无线后端请求/实际: %s/%s\n",
        g_requestedRadioMode,
        g_radioMode == RadioMode::SPECTRUM
            ? "ns-3 Spectrum/NetDevice"
            : "legacy事件信道");
    if (g_radioMode == RadioMode::SPECTRUM) {
        printf("Spectrum传播模式: %s\n",
            g_requestedSpectrumPropagationMode);
    }
    printf("业务路径比例: UAV→中心 %.1f%% | UAV→中心→UAV %.1f%%\n",
        centerTrafficRatio * 100.0,
        (1.0 - centerTrafficRatio) * 100.0);
    printf("双超算中心热备: %s | 初始ACTIVE=Center-A | STANDBY=Center-B | failover=%s\n",
        enableDualSupercomputing ? "启用" : "禁用",
        enableCenterFailover ? "启用" : "禁用");
    printf("中心干扰切换专项: %s | 窗口=%.3f~%.3fs | 连续确认=%u | 接管准备=%.1fms\n",
        g_enableCenterInterferenceTest ? "启用" : "禁用",
        centerInterferenceStartSeconds,
        centerInterferenceStartSeconds + centerInterferenceDurationSeconds,
        centerFailoverConfirmations,
        centerFailoverDelayMs);
    printf("控制帧容量: %u命令/帧 | >%u UAV: 中心跨超帧公平轮转(指控优先+等待老化+游标)\n",
        UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME,
        UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME);
    printf("重复码编码: %s | 冗余策略: %s%s\n",
        enableCoding ? "启用" : "禁用",
        g_adaptiveRedundancyEnabled ? "adaptive(中心SNR/FER+干扰保护下限)" : "fixed:",
        g_adaptiveRedundancyEnabled
            ? ""
            : RepetitionCoder::LevelToString(g_fixedRedundancyLevel));
    printf("级联编码(CRC+比特级重复码): %s\n",
        enableCascadedCoding ? "启用" : "禁用");
    printf("DSSS扩频: %s | 扩频因子=%u | 处理增益=%.2f dB | 模式=%s\n",
        DsssSpreading::IsEnabled() ? "启用" : "禁用",
        DsssSpreading::GetSpreadingFactor(),
        DsssSpreading::GetProcessingGainDb(),
        !DsssSpreading::IsEnabled()
            ? "未启用"
            : (DsssSpreading::IsAdaptiveDetectionScoped()
                ? "AI检测自适应"
                : (DsssSpreading::IsStaticInterferenceScoped()
                    ? "BER静态干扰窗口"
                    : "全程扩频")));
    printf("抗干扰资源联动: %s | 非关键业务迁移 | 关键业务DSSS保护 | 前后保护带=%llu us\n",
        AntiJamResourceCoordinator::IsEnabled() ? "启用" : "禁用",
        static_cast<unsigned long long>(
            UtcThresholds::DSSS_RESOURCE_COORDINATION_GUARD_US));
    printf("功率域NOMA: %s | 配对窗口=%llu us | 最小接收功率差=%.2f dB | 残余SIC=%.4f\n",
        NomaSicEngine::IsEnabled() ? "启用" : "禁用",
        static_cast<unsigned long long>(NomaSicEngine::GetPairWindowUs()),
        nomaMinimumPowerGapDb,
        NomaSicEngine::GetResidualInterferenceFactor());
    printf("Massive-MIMO空间复用: %s | 64天线/8波束/2流 | H矩阵+ZF | 配对窗口=%llu us | 最小空间分离=%.2f dB | 残余流间耦合=%.4f | 信道估计误差=%.3f | 相关压力=%s\n",
        MimoSpatialMultiplexingEngine::IsEnabled() ? "启用" : "禁用",
        static_cast<unsigned long long>(
            MimoSpatialMultiplexingEngine::GetPairWindowUs()),
        MimoSpatialMultiplexingEngine::GetMinimumIsolationDb(),
        MimoSpatialMultiplexingEngine::GetResidualInterStreamFactor(),
        MimoSpatialMultiplexingEngine::GetChannelEstimationErrorFactor(),
        mimoCorrelationStress ? "启用" : "禁用");
    printf("剩余时延预算保护: %s | 中心投影队龄>=%.1f ms提升资源 | >=%.1f ms跳过MIMO/NOMA配对等待 | 目标<=%.1f ms\n",
        LatencyGuard::IsEnabled() ? "启用" : "禁用",
        static_cast<double>(UtcThresholds::LATENCY_GUARD_TRIGGER_US) / 1000.0,
        static_cast<double>(UtcThresholds::LATENCY_GUARD_PAIRING_BYPASS_US) / 1000.0,
        UtcThresholds::END_TO_END_LATENCY_TARGET_MS);
    printf("中心下行调度: %s | 继承原始生成时间 | 剩余预算<=%.1f ms或中心排队>=%.1f ms紧急服务 | 预测高风险目标预留接收机会\n",
        DownlinkDeadlineScheduler::IsEnabled() ? "EDF" : "FIFO",
        static_cast<double>(
            UtcThresholds::DOWNLINK_EMERGENCY_REMAINING_BUDGET_US) / 1000.0,
        static_cast<double>(
            UtcThresholds::DOWNLINK_CENTER_QUEUE_WAIT_GUARD_US) / 1000.0);
    printf("预测式链路自愈: %s | 提前量=%.1f ms | 历史窗口=%u | 风险融合(SNR/FER/干扰/队列/时延) | 压力场景=%s\n",
        PredictiveLinkHealing::IsEnabled() ? "启用" : "禁用",
        static_cast<double>(PredictiveLinkHealing::GetLookAheadUs()) / 1000.0,
        predictiveHistoryWindow,
        PredictiveLinkHealing::IsStressScenarioEnabled() ? "启用" : "禁用");
    printf("轻量DQN中心调度: %s | 模式=%s | 网络=18-24-12 | epsilon=%.4f | 回放=%u | 批量=%u | 安全过滤+规则回退\n",
        enableDqn ? "启用" : "禁用",
        DqnScheduler::ModeName(DqnScheduler::GetMode()),
        dqnConfig.epsilonStart,
        dqnConfig.replayCapacity,
        dqnConfig.batchSize);
    printf("DQN模型: 加载=%s 保存=%s 路径=%s | 信道监控重复输出限频=500ms\n",
        dqnConfig.loadModel ? "是" : "否",
        dqnConfig.saveModel ? "是" : "否",
        dqnConfig.modelPath.c_str());
    printf("AI干扰检测: %s | Tiny-MLP=16-32-16-5 | 置信度门限=%.2f | 规则兜底=%s | 模型=%s\n",
        aiInterferenceConfig.enabled ? "启用" : "禁用",
        aiInterferenceConfig.confidenceThreshold,
        aiInterferenceConfig.allowRuleFallback ? "启用" : "禁用",
        aiInterferenceConfig.modelPath.c_str());
    printf("评估开关: 关键任务预留=%s MCS自适应=%s 动态功率=%s 高频段退化(mmWave/THz)=%.1f/%.1f dB\n",
        enableCriticalReservation ? "启用" : "禁用",
        enableMcsAdaptive ? "启用" : "禁用",
        enableDynamicPower ? "启用" : "禁用",
        mmWaveDegradationDb,
        terahertzDegradationDb);
    printf("[MCS] rollback-policy=v21.8 thresholdsDb(MCS1/2/3)="
           "[%.0f,%.0f,%.0f] relativeFactors=[0.65,1.0,1.5,2.0]\n",
        UtcThresholds::MCS_LEVEL1_THRESHOLD_DB,
        UtcThresholds::MCS_LEVEL2_THRESHOLD_DB,
        UtcThresholds::MCS_LEVEL3_THRESHOLD_DB);
    printf("动态功率门限: T_low=%ums, T_high=%ums\n", tLowMs, tHighMs);
    printf("错误率: %.2f %%\n", g_errorRate * 100.0);
    printf("0 dB干扰BER专项: %s",
        berConfig.enabled ? "启用" : "禁用");
    if (berConfig.enabled) {
        printf(" | J/S=%.1fdB 窗口=%.3f~%.3fs 频段=%u 信道=%u",
            berConfig.jammerToSignalDb,
            berStartSeconds,
            berStartSeconds + berDurationSeconds,
            berConfig.bandId,
            berConfig.channelId);
    }
    printf("\n");
    printf("并行资源: 3频段 × %u信道，普通任务负荷突变倍率=%.1f\n",
        UtcThresholds::MULTI_CHANNEL_COUNT,
        g_loadSurgeMultiplier);
    printf("=======================================================\n");

    UavNode::CreateUavNodes(nUavs);
    UavNode::SetTrafficGenerationEndTimeUs(g_trafficGenerationEndUs);
    CenterNode::Initialize(nUavs);
    CenterNode::SetTrafficGenerationEndTimeUs(g_trafficGenerationEndUs);
    DualSupercomputingFailover::ConfigureFlowKeyReplication(
        [](uint64_t afterRevision) {
            return CenterNode::BuildFlowKeyReplicaDelta(afterRevision);
        },
        [](const std::vector<CenterFlowKeyMetadata>& snapshot) {
            CenterNode::ApplyFlowKeyReplicaSnapshot(snapshot);
        });
    if (enableDualSupercomputing) {
        printf("[双超算中心] Center-A=ACTIVE, Center-B=STANDBY, epoch=1；状态同步链路已建立。\n");
    }

    auto& uavInfos = UavNode::GetUavInfos();
    g_fixedLoadSurgeNodeIds.clear();
    const uint32_t taskGroupSize = std::max<uint32_t>(1, (nUavs + 3) / 4);
    uint32_t taskIndex = 0;
    for (auto& kv : uavInfos) {
        TaskType task = TASK_IDLE;
        if (taskIndex < taskGroupSize) {
            task = TASK_RECONNAISSANCE;
        }
        else if (taskIndex < taskGroupSize * 2) {
            task = TASK_SURVEILLANCE;
        }
        else if (taskIndex < taskGroupSize * 3) {
            task = TASK_COMMAND;
        }

        const bool fixedLoadNode =
            task == TASK_IDLE &&
            g_fixedLoadSurgeNodeIds.size() <
                UtcThresholds::LOAD_SURGE_FIXED_NODE_COUNT;
        if (fixedLoadNode) {
            g_fixedLoadSurgeNodeIds.push_back(kv.second.nodeId);
        }

        kv.second.currentTask = task;
        CenterNode::ConfigureInitialTask(
            kv.second.nodeId,
            task,
            fixedLoadNode);

        UAVState& state = g_uavStates[kv.second.nodeId];
        state.nodeId = kv.second.nodeId;
        state.currentTask = task;
        state.targetTask = task;
        state.taskStartTime = 0;
        taskIndex++;
    }
    printf("[测试配置] 固定普通任务负荷突变节点: %zu（任务切换已锁定）\n",
        g_fixedLoadSurgeNodeIds.size());

#if UTC_HAS_NS3_SPECTRUM
    if (g_radioMode == RadioMode::SPECTRUM) {
        const bool initialized = g_spectrumRadio.Initialize(
            radioCenterNodes,
            uavNodes,
            [](const std::shared_ptr<std::vector<uint8_t>>& bytes,
               uint32_t receiverEndpoint,
               uint8_t bandId,
               uint8_t channelId) {
                DeliverFrame(bytes,
                             receiverEndpoint,
                             bandId,
                             channelId);
            },
            g_spectrumPropagationMode);
        if (!initialized) {
            fprintf(stderr,
                "[无线后端] Spectrum/NetDevice初始化失败，停止仿真。\n");
            return 2;
        }
        printf("[无线后端] 控制/数据平面已分离：1条Sub-6控制信道 + "
               "3频段 × %u数据共享信道；每架UAV仅保留1个控制PHY和1个动态调谐数据PHY。\n",
            UtcThresholds::MULTI_CHANNEL_COUNT);
        printf("[无线后端] 控制与24个数据资源统一使用同一个24子带SpectrumModel，支持跨频段动态调谐。\n");
    }
#endif

    const uint64_t slotDurationUs = UtcThresholds::SCHED_SLOT_DURATION_US;
    const uint64_t superframeDurationUs =
        UtcThresholds::SCHED_SUPERFRAME_DURATION_US;
    printf("[仿真] 严格时隙执行: 超帧=%lluus, 时隙=%lluus, 总时隙=%u\n",
        static_cast<unsigned long long>(superframeDurationUs),
        static_cast<unsigned long long>(slotDurationUs),
        UtcThresholds::SCHED_TOTAL_SLOTS);
    printf("[仿真] 已取消手写while时间推进，改为事件调度\n");

    g_configuredUavs = nUavs;
    SimRuntime::ScheduleAtUs(0, BeaconEvent);
    // 信标经事件信道到达后再进入时隙0，避免同步直调。
    SimRuntime::ScheduleAtUs(
        UtcThresholds::FIRST_UAV_TIMER_OFFSET_US,
        UavTimerEvent);
    SimRuntime::ScheduleAtUs(
        UtcThresholds::FIRST_PERIODIC_PRINT_US,
        PeriodicPrintEvent);
    if (UavPositionModel::IsDynamic()) {
        SimRuntime::ScheduleAtUs(
            g_positionUpdateIntervalUs,
            PositionUpdateEvent);
    }
    if (UtcThresholds::TASK_SWITCH_TEST_TIME_US < g_trafficGenerationEndUs) {
        SimRuntime::ScheduleAtUs(
            UtcThresholds::TASK_SWITCH_TEST_TIME_US,
            TaskSwitchTestEvent);
    }
    if (UtcThresholds::LOAD_SURGE_TEST_TIME_US < g_trafficGenerationEndUs) {
        SimRuntime::ScheduleAtUs(
            UtcThresholds::LOAD_SURGE_TEST_TIME_US,
            LoadSurgeTestEvent);
    }
    SimRuntime::ScheduleAtUs(g_trafficGenerationEndUs, TrafficCutoffEvent);

    const auto wallClockStart = std::chrono::steady_clock::now();
    SimRuntime::Run();
    const auto wallClockEnd = std::chrono::steady_clock::now();
    if (g_actualEndTimeUs == 0) {
        g_actualEndTimeUs = SimRuntime::NowUs();
    }
    const double wallClockSeconds = std::chrono::duration<double>(
        wallClockEnd - wallClockStart).count();

    printf("\n==================== 仿真结果 ====================\n");
    const char* drainStateText = g_drainState == DrainState::COMPLETE
        ? "COMPLETE"
        : (g_drainState == DrainState::TIMEOUT ? "TIMEOUT" : "INCOMPLETE");
    printf("业务窗口截止: %.6f s\n", simTime);
    printf("实际仿真结束: %.6f s\n",
        static_cast<double>(g_actualEndTimeUs) / 1e6);
    printf("排空耗时: %.3f ms\n",
        static_cast<double>(g_actualEndTimeUs > g_trafficGenerationEndUs
            ? g_actualEndTimeUs - g_trafficGenerationEndUs : 0) / 1000.0);
    printf("排空状态: %s\n", drainStateText);
    printf("动态位置一致性警告: %llu\n",
        static_cast<unsigned long long>(g_mobilityConsistencyWarnings));
    CenterNode::PrintFinalResults(simTime);
    DualSupercomputingFailover::PrintStatistics();
    UavNode::PrintResourceExecutionStatistics();
    UavNode::PrintNavigationStatistics();

    SimulationMetrics::SetFinalPendingPackets(
        TASK_RECONNAISSANCE,
        UavNode::GetPendingPacketCount(TASK_RECONNAISSANCE));
    SimulationMetrics::SetFinalPendingPackets(
        TASK_SURVEILLANCE,
        UavNode::GetPendingPacketCount(TASK_SURVEILLANCE));
    SimulationMetrics::SetFinalPendingPackets(
        TASK_COMMAND,
        UavNode::GetPendingPacketCount(TASK_COMMAND));
    SimulationMetrics::SetFinalPendingPackets(
        TASK_IDLE,
        UavNode::GetPendingPacketCount(TASK_IDLE));

    SimulationMetrics::Print(simTime, nUavs);
    const SimulationMetrics::SummarySnapshot finalSnapshot =
        SimulationMetrics::GetSummarySnapshot();
    const double trafficWindowThroughputMbps = simTime > 0.0
        ? static_cast<double>(g_cutoffSnapshot.deliveredBytes) * 8.0 /
              simTime / 1e6
        : 0.0;
    const double finalWorkloadThroughputMbps = simTime > 0.0
        ? static_cast<double>(finalSnapshot.deliveredBytes) * 8.0 /
              simTime / 1e6
        : 0.0;
    const double actualDurationSeconds =
        static_cast<double>(g_actualEndTimeUs) / 1e6;
    const double actualRunThroughputMbps = actualDurationSeconds > 0.0
        ? static_cast<double>(finalSnapshot.deliveredBytes) * 8.0 /
              actualDurationSeconds / 1e6
        : 0.0;
    printf("业务窗口吞吐量: %.2f Mbps (cutoff deliveredBytes=%llu)\n",
        trafficWindowThroughputMbps,
        static_cast<unsigned long long>(g_cutoffSnapshot.deliveredBytes));
    printf("最终工作量吞吐量: %.2f Mbps (final deliveredBytes=%llu / trafficWindow)\n",
        finalWorkloadThroughputMbps,
        static_cast<unsigned long long>(finalSnapshot.deliveredBytes));
    printf("实际运行吞吐量: %.2f Mbps (final deliveredBytes / actualDuration)\n",
        actualRunThroughputMbps);
    printf("截止快照 generated/scheduled/delivered=%llu/%llu/%llu bytes=%llu/%llu\n",
        static_cast<unsigned long long>(g_cutoffSnapshot.generatedPackets),
        static_cast<unsigned long long>(g_cutoffSnapshot.scheduledPackets),
        static_cast<unsigned long long>(g_cutoffSnapshot.deliveredPackets),
        static_cast<unsigned long long>(g_cutoffSnapshot.generatedBytes),
        static_cast<unsigned long long>(g_cutoffSnapshot.deliveredBytes));
    printf("最终快照 generated/scheduled/delivered=%llu/%llu/%llu bytes=%llu/%llu\n",
        static_cast<unsigned long long>(finalSnapshot.generatedPackets),
        static_cast<unsigned long long>(finalSnapshot.scheduledPackets),
        static_cast<unsigned long long>(finalSnapshot.deliveredPackets),
        static_cast<unsigned long long>(finalSnapshot.generatedBytes),
        static_cast<unsigned long long>(finalSnapshot.deliveredBytes));
    printf("[POST-CUTOFF E2E] deliveries=%llu over100ms=%llu",
        static_cast<unsigned long long>(g_postCutoffDeliveryCount),
        static_cast<unsigned long long>(g_postCutoffOverTargetCount));
    if (g_postCutoffSampleValid) {
        printf(" sample src=%u dst=%u generation=%.6fs cutoff=%.6fs "
               "delivery=%.6fs e2e=%.3fms\n",
            g_postCutoffSampleSrcNodeId,
            g_postCutoffSampleDstNodeId,
            static_cast<double>(g_postCutoffSampleGenerationUs) / 1e6,
            static_cast<double>(g_trafficGenerationEndUs) / 1e6,
            static_cast<double>(g_postCutoffSampleDeliveryUs) / 1e6,
            static_cast<double>(g_postCutoffSampleDeliveryUs -
                                g_postCutoffSampleGenerationUs) / 1000.0);
    }
    else {
        printf(" sample=none\n");
    }
    printf("仿真结束待发队列总包数: %llu，最老待发包等待: %.3f ms\n",
        static_cast<unsigned long long>(
            UavNode::GetTotalPendingPacketCount()),
        static_cast<double>(
            UavNode::GetOldestPendingAgeUs(g_actualEndTimeUs)) / 1000.0);
    const double averageDownlinkQueueDelayMs = g_downlinkReleased > 0
        ? static_cast<double>(g_downlinkQueueDelayUs) /
              static_cast<double>(g_downlinkReleased) / 1000.0
        : 0.0;
    printf("中心下行队列: 入队/释放/丢弃=%llu/%llu/%llu 结束待发=%llu "
           "平均/最大等待=%.3f/%.3f ms 接收机会=%llu\n",
        static_cast<unsigned long long>(g_downlinkEnqueued),
        static_cast<unsigned long long>(g_downlinkReleased),
        static_cast<unsigned long long>(g_downlinkQueueDrops),
        static_cast<unsigned long long>(GetPendingDownlinkCount()),
        averageDownlinkQueueDelayMs,
        static_cast<double>(g_downlinkMaxQueueDelayUs) / 1000.0,
        static_cast<unsigned long long>(g_downlinkOpportunityCount));
    printf("中心下行最老业务总年龄: %.3f ms\n",
        static_cast<double>(GetOldestDownlinkAgeUs(g_actualEndTimeUs)) / 1000.0);
    printf("中心下行队列最老等待: %.3f ms\n",
        static_cast<double>(
            GetOldestDownlinkCenterQueueWaitUs(g_actualEndTimeUs)) / 1000.0);
    printf("中心下行队列服务: 增强接收机会=%llu 多包机会=%llu "
           "单机会最多=%u 空口预算耗尽=%llu\n",
        static_cast<unsigned long long>(g_downlinkBoostedOpportunityCount),
        static_cast<unsigned long long>(
            g_downlinkMultiPacketOpportunityCount),
        g_downlinkMaxPacketsPerOpportunity,
        static_cast<unsigned long long>(
            g_downlinkAirtimeBudgetExhaustions));
    printf("中心下行按任务释放: 侦察=%llu 监视=%llu 指控=%llu 普通=%llu\n",
        static_cast<unsigned long long>(
            g_downlinkReleasedByTask[TASK_RECONNAISSANCE]),
        static_cast<unsigned long long>(
            g_downlinkReleasedByTask[TASK_SURVEILLANCE]),
        static_cast<unsigned long long>(
            g_downlinkReleasedByTask[TASK_COMMAND]),
        static_cast<unsigned long long>(
            g_downlinkReleasedByTask[TASK_IDLE]));
    PrintChannelStatistics();
    printf("\n==================== 仿真执行效率 ====================\n");
    printf("墙钟运行时间: %.3f s，仿真/墙钟比: %.3fx\n",
        wallClockSeconds,
        wallClockSeconds > 0.0 ? actualDurationSeconds / wallClockSeconds : 0.0);
    printf("协议层显式调度事件: %llu\n",
        static_cast<unsigned long long>(SimRuntime::GetScheduledEventCount()));
    printf("========================================================\n");
    InterferenceBerModel::PrintStatistics();
    DsssSpreading::PrintStatistics();
    AntiJamResourceCoordinator::PrintStatistics();
    MimoSpatialMultiplexingEngine::PrintStatistics();
    NomaSicEngine::PrintStatistics();
    LatencyGuard::PrintStatistics();
    DownlinkDeadlineScheduler::PrintStatistics();
    PredictiveLinkHealing::PrintStatistics();
    DqnScheduler::FinalizeEpisode();
    DqnScheduler::PrintStatistics();
    const auto dqnFinalValidation = DqnScheduler::GetValidationSnapshot();
    bool dqnFormalAcceptance =
        dqnFinalValidation.unsafeExecutedActions == 0;
    if (dqnFinalValidation.mode == DqnScheduler::Mode::INFERENCE) {
        dqnFormalAcceptance = dqnFormalAcceptance &&
            dqnFinalValidation.modelLoadAttempts == 1 &&
            dqnFinalValidation.modelLoadSuccess == 1 &&
            dqnFinalValidation.explorationDecisions == 0 &&
            dqnFinalValidation.networkDecisions > 0 &&
            dqnFinalValidation.trainingSteps == 0 &&
            dqnFinalValidation.expertTrainingSteps == 0 &&
            dqnFinalValidation.transitions == 0 &&
            dqnFinalValidation.replaySize == 0 &&
            dqnFinalValidation.modelSaveAttempts == 0 &&
            dqnFinalValidation.inferenceMutationViolations == 0;
    }
    printf("[DQN_ACCEPTANCE] mode=%s pass=%s load=%llu/%llu network=%llu exploration=%llu training=%llu expertTraining=%llu replay=%zu transitions=%llu save=%llu/%llu unsafeExecuted=%llu inferenceMutation=%llu\n",
        DqnScheduler::ModeName(dqnFinalValidation.mode),
        dqnFormalAcceptance ? "true" : "false",
        static_cast<unsigned long long>(dqnFinalValidation.modelLoadSuccess),
        static_cast<unsigned long long>(dqnFinalValidation.modelLoadAttempts),
        static_cast<unsigned long long>(dqnFinalValidation.networkDecisions),
        static_cast<unsigned long long>(dqnFinalValidation.explorationDecisions),
        static_cast<unsigned long long>(dqnFinalValidation.trainingSteps),
        static_cast<unsigned long long>(dqnFinalValidation.expertTrainingSteps),
        dqnFinalValidation.replaySize,
        static_cast<unsigned long long>(dqnFinalValidation.transitions),
        static_cast<unsigned long long>(dqnFinalValidation.modelSaveSuccess),
        static_cast<unsigned long long>(dqnFinalValidation.modelSaveAttempts),
        static_cast<unsigned long long>(dqnFinalValidation.unsafeExecutedActions),
        static_cast<unsigned long long>(
            dqnFinalValidation.inferenceMutationViolations));
    if (g_radioMode == RadioMode::LEGACY) {
        printf("兼容事件MIMO同时传播对/额外空口节省: %llu/%llu us\n",
            static_cast<unsigned long long>(g_mimoLegacyConcurrentPairs),
            static_cast<unsigned long long>(g_mimoLegacyAirtimeSavedUs));
        printf("兼容事件NOMA同时传播对/额外空口节省: %llu/%llu us\n",
            static_cast<unsigned long long>(g_nomaLegacyConcurrentPairs),
            static_cast<unsigned long long>(g_nomaLegacyAirtimeSavedUs));
    }

    printf("\n==================== 编码统计 ====================\n");
    RepetitionCoder::GetStats().Print();
    CryptoManager::PrintStatistics();
    const FlowKeyStatistics& flowKeyStats = FlowKeyMetrics::Snapshot();
    const double averageFlowHandshakeMs =
        flowKeyStats.handshakeLatencySamples > 0
            ? static_cast<double>(flowKeyStats.handshakeLatencyTotalUs) /
                  static_cast<double>(flowKeyStats.handshakeLatencySamples) /
                  1000.0
            : 0.0;
    const double averageSecurityQueueWaitMs =
        flowKeyStats.securityQueueWaitSamples > 0
            ? static_cast<double>(flowKeyStats.securityQueueWaitTotalUs) /
                  static_cast<double>(flowKeyStats.securityQueueWaitSamples) /
                  1000.0
            : 0.0;
    printf("\n==================== FlowKey端到端安全统计 ====================\n");
    printf("flow_handshake_started=%llu success=%llu failed=%llu timeout=%llu\n",
        static_cast<unsigned long long>(flowKeyStats.handshakeStarted),
        static_cast<unsigned long long>(flowKeyStats.handshakeSuccess),
        static_cast<unsigned long long>(flowKeyStats.handshakeFailed),
        static_cast<unsigned long long>(flowKeyStats.handshakeTimeout));
    printf("flow_handshake_latency_ms average=%.3f max=%.3f samples=%llu\n",
        averageFlowHandshakeMs,
        static_cast<double>(flowKeyStats.handshakeLatencyMaxUs) / 1000.0,
        static_cast<unsigned long long>(
            flowKeyStats.handshakeLatencySamples));
    printf("active_flow_keys=%llu expired_flow_keys=%llu\n",
        static_cast<unsigned long long>(flowKeyStats.activeFlowKeys),
        static_cast<unsigned long long>(flowKeyStats.expiredFlowKeys));
    printf("e2e_encrypt_count=%llu e2e_decrypt_count=%llu "
           "opaque_forward_count=%llu center_relay_decrypt_count=%llu\n",
        static_cast<unsigned long long>(flowKeyStats.e2eEncryptCount),
        static_cast<unsigned long long>(flowKeyStats.e2eDecryptCount),
        static_cast<unsigned long long>(flowKeyStats.opaqueForwardCount),
        static_cast<unsigned long long>(flowKeyStats.centerRelayDecryptCount));
    printf("security_queue_packets=%llu security_queue_wait_ms "
           "average=%.3f max=%.3f samples=%llu\n",
        static_cast<unsigned long long>(flowKeyStats.securityQueuePackets),
        averageSecurityQueueWaitMs,
        static_cast<double>(flowKeyStats.securityQueueWaitMaxUs) / 1000.0,
        static_cast<unsigned long long>(
            flowKeyStats.securityQueueWaitSamples));
    printf("ciphertext_tamper_rejects=%llu aad_tamper_rejects=%llu "
           "e2e_replay_rejects=%llu handshake_replay_rejects=%llu\n",
        static_cast<unsigned long long>(
            flowKeyStats.ciphertextTamperRejects),
        static_cast<unsigned long long>(flowKeyStats.aadTamperRejects),
        static_cast<unsigned long long>(flowKeyStats.e2eReplayRejects),
        static_cast<unsigned long long>(
            flowKeyStats.handshakeReplayRejects));
    printf("e2e_receive_rejects shape=%llu unknown_flow=%llu inactive=%llu "
           "expired=%llu identity=%llu payload=%llu\n",
        static_cast<unsigned long long>(flowKeyStats.e2eShapeRejects),
        static_cast<unsigned long long>(flowKeyStats.e2eUnknownFlowRejects),
        static_cast<unsigned long long>(flowKeyStats.e2eInactiveFlowRejects),
        static_cast<unsigned long long>(flowKeyStats.e2eExpiredFlowRejects),
        static_cast<unsigned long long>(flowKeyStats.e2eFlowIdentityRejects),
        static_cast<unsigned long long>(
            flowKeyStats.e2ePayloadValidationRejects));
    printf("[FLOWKEY_SECURITY] center_opaque_only=%s\n",
        flowKeyStats.centerRelayDecryptCount == 0 ? "PASS" : "FAIL");

    printf("\n==================== 功率统计 ====================\n");
    UavNode::PrintActualPowerStatistics();
    DynamicPowerController::PrintSummary();

    printf("\n==================== 接入与物理层统计 ====================\n");
    printf("接入请求(ACCESS_REQ)到达中心: %u\n", g_accessReqSent);
    printf("接入接受(ACCESS_ACCEPT)发送/接收: %u/%u\n",
        g_accessAcceptSent,
        g_accessAcceptReceived);
    printf("物理层发送调用次数: %llu\n",
        static_cast<unsigned long long>(g_phyTxCalls));
    if (g_radioMode == RadioMode::SPECTRUM) {
        printf("Spectrum路由解析失败次数: %llu\n",
            static_cast<unsigned long long>(g_spectrumRouteResolveFailures));
    }
    printf("DATA及任务确认物理帧: %llu\n",
        static_cast<unsigned long long>(g_phyDataPackets));
    const double physicalErrorRate =
        g_phyDataPackets > 0
            ? 100.0 * static_cast<double>(g_phyErrorPackets) /
                  static_cast<double>(g_phyDataPackets)
            : 0.0;
    printf("DATA及任务确认物理帧错误率: %.2f%%\n", physicalErrorRate);
    printf("CRC失败次数: %llu\n",
        static_cast<unsigned long long>(g_crcFailCount));
    printf("错误注入次数: %llu\n",
        static_cast<unsigned long long>(g_errorInjected));

    if (enableCascadedCoding) {
        printf("[调试] 级联编码已启用\n");
        printf("[调试] MAX_PAYLOAD_SIZE=%u, MAX_CASCADED_SIZE=%u\n",
            BufferConfig::MAX_PAYLOAD_SIZE,
            BufferConfig::MAX_CASCADED_SIZE);
        printf("[调试] MAX_MESSAGE_SIZE=%u\n",
            BufferConfig::MAX_MESSAGE_SIZE);
    }

    const uint32_t totalReceived =
        g_centerPacketsReceived + g_uavPacketsReceived;
    const auto metrics = SimulationMetrics::GetSummarySnapshot();
    const double safeSimTime = simTime > 0.0 ? simTime : 1.0;
    const double trafficWindowThroughputMbpsForAcceptance =
        static_cast<double>(g_cutoffSnapshot.deliveredBytes) * 8.0 /
        safeSimTime / 1e6;
    const uint64_t incompletePackets =
        metrics.generatedPackets >= metrics.deliveredPackets
            ? metrics.generatedPackets - metrics.deliveredPackets
            : 0;
    const double notFinallyDeliveredRate =
        metrics.generatedPackets > 0
            ? static_cast<double>(incompletePackets) /
                  static_cast<double>(metrics.generatedPackets) * 100.0
            : 0.0;
    const uint64_t explicitDrops = metrics.queueDrops +
        metrics.taskSwitchDrops + g_downlinkQueueDrops;
    const double explicitDropRate = metrics.generatedPackets > 0
        ? static_cast<double>(explicitDrops) /
              static_cast<double>(metrics.generatedPackets) * 100.0
        : 0.0;
    const double overallCompletionRate = metrics.generatedPackets > 0
        ? static_cast<double>(metrics.deliveredPackets) /
              static_cast<double>(metrics.generatedPackets) * 100.0
        : 0.0;
    const double scheduledDeliveryRate = metrics.scheduledPackets > 0
        ? static_cast<double>(metrics.deliveredPackets) /
              static_cast<double>(metrics.scheduledPackets) * 100.0
        : 0.0;
    const double oldestUplinkPendingMs =
        static_cast<double>(UavNode::GetOldestPendingAgeUs(g_actualEndTimeUs)) /
        1000.0;
    const double oldestDownlinkPendingMs =
        static_cast<double>(GetOldestDownlinkAgeUs(g_actualEndTimeUs)) / 1000.0;
    const double oldestPendingMs =
        std::max(oldestUplinkPendingMs, oldestDownlinkPendingMs);
    const double reallocMaxMs = std::max(
        std::max(metrics.taskExecutionMaxMs, metrics.taskConfirmationMaxMs),
        std::max(metrics.loadExecutionMaxMs, metrics.loadConfirmationMaxMs));
    const bool deploymentPass =
        metrics.joinedUavs == nUavs &&
        metrics.deploymentFromStartMs <= UtcThresholds::DEPLOYMENT_TARGET_MS;
    const bool throughputPass =
        trafficWindowThroughputMbpsForAcceptance >=
            UtcThresholds::THROUGHPUT_TARGET_MBPS;
    const bool latencyPass =
        metrics.e2eOverTarget == 0 &&
        metrics.e2eMaxMs <= UtcThresholds::END_TO_END_LATENCY_TARGET_MS &&
        oldestPendingMs <= UtcThresholds::END_TO_END_LATENCY_TARGET_MS;
    const bool reallocPass = reallocMaxMs <= 200.0;
    const bool accessScalePass = nUavs >= 200 && metrics.joinedUavs == nUavs;
    const bool drainComplete = g_drainState == DrainState::COMPLETE;
    const auto ber = InterferenceBerModel::GetSummarySnapshot();
    const bool sixMetricAcceptancePass =
        deploymentPass && throughputPass && latencyPass && reallocPass &&
        (nUavs < 200 || accessScalePass) && (!ber.enabled || ber.passed) &&
        drainComplete;

    printf("\n==================== 综合指标 ====================\n");
    printf("总吞吐量: %.2f Mbps\n",
        trafficWindowThroughputMbpsForAcceptance);
    printf("100Mbps吞吐量指标: %s\n",
        trafficWindowThroughputMbpsForAcceptance >=
                UtcThresholds::THROUGHPUT_TARGET_MBPS
            ? "通过"
            : "未通过");
    printf("未最终送达率（旧口径）: %.2f %% (生成到仿真结束仍未最终送达)\n",
        notFinallyDeliveredRate);
    printf("明确丢弃率: %.4f %% (仅代码明确丢弃事件)\n",
        explicitDropRate);
    printf("业务生命周期: 生成/已调度/最终送达/源端待发/中心待转发/明确丢弃=%llu/%llu/%llu/%llu/%llu/%llu\n",
        static_cast<unsigned long long>(metrics.generatedPackets),
        static_cast<unsigned long long>(metrics.scheduledPackets),
        static_cast<unsigned long long>(metrics.deliveredPackets),
        static_cast<unsigned long long>(metrics.finalPendingPackets),
        static_cast<unsigned long long>(GetPendingDownlinkCount()),
        static_cast<unsigned long long>(explicitDrops));
    printf("业务总体完成率/已调度送达率: %.3f %%/%.3f %%\n",
        overallCompletionRate,
        scheduledDeliveryRate);
    printf("旧口径未完成DATA包数: %llu\n",
        static_cast<unsigned long long>(incompletePackets));
    printf("发送DATA包数: %u\n", g_totalPacketsSent);
    printf("接收DATA包数: %u\n", totalReceived);
    printf("  中心最终接收: %u\n", g_centerPacketsReceived);
    printf("  UAV最终接收: %u\n", g_uavPacketsReceived);
    printf("中心转发DATA包数: %u\n", g_totalForwardedPackets);
    printf("==================================================\n");

    if (g_conciseConsole) {
        std::fflush(stdout);
        const auto predictor = PredictiveLinkHealing::GetSummarySnapshot();
        const auto nav = UavNode::GetNavigationSummarySnapshot();

        std::fprintf(stderr, "\n[CLUSP] ===== 精简验收摘要 =====\n");
        std::fprintf(stderr,
            "[CLUSP] 接入部署    %llu/%u | %.3fs | %s\n",
            static_cast<unsigned long long>(metrics.joinedUavs),
            nUavs,
            metrics.deploymentFromStartMs / 1000.0,
            deploymentPass ? "PASS" : "FAIL");
        std::fprintf(stderr,
            "[CLUSP] 吞吐链路    %.2f Mbps | 生成/送达/未完成 %llu/%llu/%llu | 未最终送达 %.2f%% | %s\n",
            trafficWindowThroughputMbpsForAcceptance,
            static_cast<unsigned long long>(metrics.generatedPackets),
            static_cast<unsigned long long>(metrics.deliveredPackets),
            static_cast<unsigned long long>(incompletePackets),
            notFinallyDeliveredRate,
            throughputPass ? "PASS" : "FAIL");
        std::fprintf(stderr,
            "[CLUSP] 端到端时延  平均/P99.99/最大 %.3f/%.3f/%.3f ms | >100ms=%llu | 最老待发=%.3fms | %s\n",
            metrics.e2eAverageMs, metrics.e2eP9999Ms, metrics.e2eMaxMs,
            static_cast<unsigned long long>(metrics.e2eOverTarget),
            oldestPendingMs,
            latencyPass ? "PASS" : "FAIL");
        std::fprintf(stderr,
            "[CLUSP] 资源重分配  最大 %.3f ms | %s\n",
            reallocMaxMs, reallocPass ? "PASS" : "FAIL");
        if (ber.enabled) {
            std::fprintf(stderr,
                "[CLUSP] 0dB BER     纠错后 %.3e | 残余 %.3e | 送达 %.2f%% | %s\n",
                ber.postRepetitionBer, ber.residualBer,
                ber.affectedDeliveryRatePercent, ber.passed ? "PASS" : "FAIL");
        } else {
            std::fprintf(stderr, "[CLUSP] 0dB BER     未运行\n");
        }
        if (predictor.enabled && predictor.stressScenario) {
            std::fprintf(stderr,
                "[CLUSP] 预测自愈    Stress P/R/F1 %.2f/%.2f/%.2f%% | 事件召回 %.2f%% | 平均提前 %.1f ms\n",
                predictor.precisionPercent, predictor.recallPercent,
                predictor.f1Percent, predictor.episodeRecallPercent,
                predictor.episodeLeadAverageMs);
        } else if (predictor.enabled) {
            std::fprintf(stderr,
                "[CLUSP] 预测自愈    Normal诊断 | adverse事件=%llu | 详细P/R见日志\n",
                static_cast<unsigned long long>(predictor.adverseEpisodes));
        }
        std::fprintf(stderr,
            "[CLUSP] 安全接入    认证成功/失败 %llu/%llu | 标签失败 %llu | 重放拒绝 %llu\n",
            static_cast<unsigned long long>(CryptoManager::GetAuthenticationSuccesses()),
            static_cast<unsigned long long>(CryptoManager::GetAuthenticationFailures()),
            static_cast<unsigned long long>(CryptoManager::GetAuthTagFailures()),
            static_cast<unsigned long long>(CryptoManager::GetReplayRejects()));
        std::fprintf(stderr,
            "[CLUSP] 导航修正    节点 %u/%u | 应用/拒绝 %llu/%llu\n",
            nav.correctedNodes, nav.joinedNodes,
            static_cast<unsigned long long>(nav.correctionsApplied),
            static_cast<unsigned long long>(nav.correctionsRejected));
        std::fprintf(stderr,
            "[CLUSP] DQN调度     %s | 模型=%s\n",
            dqnFormalAcceptance ? "PASS" : "FAIL",
            dqnConfig.modelPath.c_str());
        std::fprintf(stderr,
            "[CLUSP] 六项指标    部署=%s 吞吐=%s 时延=%s 重分配=%s 规模接入=%s BER=%s\n",
            deploymentPass ? "PASS" : "FAIL",
            throughputPass ? "PASS" : "FAIL",
            latencyPass ? "PASS" : "FAIL",
            reallocPass ? "PASS" : "FAIL",
            nUavs < 200 ? "N/A" : (accessScalePass ? "PASS" : "FAIL"),
            ber.enabled ? (ber.passed ? "PASS" : "FAIL") : "N/A");
        std::fprintf(stderr,
            "[CLUSP] 排空状态    %s | 业务截止 %.6fs | 实际结束 %.6fs | 额外 %.3fms\n",
            drainComplete ? "COMPLETE" : "TIMEOUT",
            simTime,
            static_cast<double>(g_actualEndTimeUs) / 1e6,
            static_cast<double>(g_actualEndTimeUs > g_trafficGenerationEndUs
                ? g_actualEndTimeUs - g_trafficGenerationEndUs : 0) / 1000.0);
        if (!g_detailLogPath.empty()) {
            std::fprintf(stderr, "[CLUSP] 完整日志: %s\n", g_detailLogPath.c_str());
        }
        std::fprintf(stderr, "[CLUSP] ======================================\n");
    }

    if (g_businessReliability) g_businessReliability->Print();
    SimRuntime::Destroy();
    printf("\n仿真完成!\n");
    if (!dqnFormalAcceptance) {
        return 4;
    }
    if (!drainComplete) {
        return 6;
    }
    // Concise mode is the formal acceptance entry used by the Windows
    // one-click validation script.  A failed metric must not look successful
    // to that script; exploratory/full-console runs keep their normal exit.
    return g_conciseConsole && !sixMetricAcceptancePass ? 5 : 0;
}
