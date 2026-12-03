// uav-common.h
#ifndef UAV_COMMON_H
#define UAV_COMMON_H

#include <cstdint>
#include <map>
#include <vector>
#include <functional>
#include <deque>
#include "utc-thresholds.h"

namespace utc {

//==============================================================================
// 任务优先级
//==============================================================================
enum TaskPriority : uint8_t {
    PRIO_HIGH = 0,
    PRIO_MED = 1,
    PRIO_LOW = 2
};

//==============================================================================
// 任务类型（用于资源分配）
//==============================================================================
enum TaskType : uint8_t {
    TASK_RECONNAISSANCE = 0,   // 侦察：高带宽，大量数据传输
    TASK_SURVEILLANCE = 1,     // 监视：中等带宽，持续传输
    TASK_COMMAND = 2,          // 指控：低时延，高可靠性
    TASK_IDLE = 3              // 空闲：最低资源
};

// 任务 QoS 需求
struct TaskQosRequirement {
    double minBandwidthMbps;   // 最低带宽需求
    double maxLatencyMs;       // 最大时延需求
    uint8_t priority;          // 调度优先级 (0最高)
    // 兼容保留的任务偏好字段。不得再作为物理层最终 MCS 的强制下界；
    // 任务保障由带宽、时延、优先级、功率与时隙资源表达。
    uint8_t minMcs;
    uint8_t minPower;          // 最低发射功率
    uint8_t minSlots;          // 每超帧最少时隙数
};

// 获取任务对应的 QoS 需求
inline TaskQosRequirement GetTaskRequirement(TaskType task) {
    TaskQosRequirement req{};
    switch (task) {
        case TASK_RECONNAISSANCE:
            req.minBandwidthMbps =
                UtcThresholds::QOS_RECON_MIN_BANDWIDTH_MBPS;
            req.maxLatencyMs =
                UtcThresholds::QOS_RECON_MAX_LATENCY_MS;
            req.priority = UtcThresholds::QOS_RECON_PRIORITY;
            req.minMcs = UtcThresholds::QOS_RECON_MIN_MCS;
            req.minPower = UtcThresholds::QOS_RECON_MIN_POWER;
            req.minSlots = UtcThresholds::QOS_RECON_MIN_SLOTS;
            break;
        case TASK_SURVEILLANCE:
            req.minBandwidthMbps =
                UtcThresholds::QOS_SURVEILLANCE_MIN_BANDWIDTH_MBPS;
            req.maxLatencyMs =
                UtcThresholds::QOS_SURVEILLANCE_MAX_LATENCY_MS;
            req.priority = UtcThresholds::QOS_SURVEILLANCE_PRIORITY;
            req.minMcs = UtcThresholds::QOS_SURVEILLANCE_MIN_MCS;
            req.minPower = UtcThresholds::QOS_SURVEILLANCE_MIN_POWER;
            req.minSlots = UtcThresholds::QOS_SURVEILLANCE_MIN_SLOTS;
            break;
        case TASK_COMMAND:
            req.minBandwidthMbps =
                UtcThresholds::QOS_COMMAND_MIN_BANDWIDTH_MBPS;
            req.maxLatencyMs =
                UtcThresholds::QOS_COMMAND_MAX_LATENCY_MS;
            req.priority = UtcThresholds::QOS_COMMAND_PRIORITY;
            req.minMcs = UtcThresholds::QOS_COMMAND_MIN_MCS;
            req.minPower = UtcThresholds::QOS_COMMAND_MIN_POWER;
            req.minSlots = UtcThresholds::QOS_COMMAND_MIN_SLOTS;
            break;
        case TASK_IDLE:
        default:
            req.minBandwidthMbps =
                UtcThresholds::QOS_IDLE_MIN_BANDWIDTH_MBPS;
            req.maxLatencyMs =
                UtcThresholds::QOS_IDLE_MAX_LATENCY_MS;
            req.priority = UtcThresholds::QOS_IDLE_PRIORITY;
            req.minMcs = UtcThresholds::QOS_IDLE_MIN_MCS;
            req.minPower = UtcThresholds::QOS_IDLE_MIN_POWER;
            req.minSlots = UtcThresholds::QOS_IDLE_MIN_SLOTS;
            break;
    }
    return req;
}

//==============================================================================
// UAV状态
//==============================================================================
struct UAVState {
    uint16_t nodeId = 0;
    TaskPriority priority = PRIO_MED;
    bool hasDataToSend = false;
    uint32_t dataRate = 0;
    uint32_t packetsPerSecond = 0;
    uint32_t packetsToSend = 0;
    TaskType currentTask = TASK_IDLE;      // 已确认的终端实际任务
    TaskType targetTask = TASK_IDLE;       // 中心期望切换到的任务
    uint64_t taskStartTime = 0;            // 最近一次确认切换的时间
    uint64_t taskSwitchRequestTime = 0;
    uint64_t lastTaskCommandTime = 0;
    uint8_t taskVersion = 0;               // 中心下发的任务版本
    uint8_t confirmedTaskVersion = 0;      // UAV上报确认的任务版本
    uint32_t taskCommandSendCount = 0;
    bool taskSwitchPending = false;
    bool taskResourceUpdate= true;

    // v14 超算侧业务流策略与终端显式状态副本。中心只使用这些
    // 上报/维护字段调度，不再读取 UavNodeInfo 内存。
    uint32_t trafficIntervalUs = 0;
    double trafficLoadMultiplier = 1.0;
    uint16_t trafficDstNodeId = 0;
    bool trafficDirectToCenter = true;
    uint8_t trafficFlowVersion = 0;
    TaskType trafficPolicyTask = TASK_IDLE;
    uint32_t reportedPendingPackets = 0;
    uint64_t reportedOldestPendingAgeUs = 0;
    uint64_t lastQueueReportTimeUs = 0;
};

inline bool IsValidTaskType(TaskType task) {
    return task >= TASK_RECONNAISSANCE && task <= TASK_IDLE;
}

inline uint32_t PackTaskStatus(
    TaskType task,
    uint8_t version,
    bool taskAck = false,
    bool resourceCommandExecuted = false,
    bool resourceGrantValid = false,
    uint8_t resourceClass = 0,
    uint8_t grantedSlots = 0,
    uint8_t actualPower = 0,
    bool queueStatus = false,
    bool latencyProtected = false,
    uint8_t redundancyLevel = 0)
{
    uint32_t value = 0;

    value |= static_cast<uint32_t>(task);
    value |= static_cast<uint32_t>(version) << 8;

    if (taskAck) {
        value |= (1u << 16);
    }
    if (resourceCommandExecuted) {
        value |= (1u << 17);
    }
    if (resourceGrantValid) {
        value |= (1u << 18);
    }

    value |= (static_cast<uint32_t>(resourceClass & 0x03u) << 19);
    value |= (static_cast<uint32_t>(grantedSlots & 0x0Fu) << 21);
    value |= (static_cast<uint32_t>(actualPower & 0x03u) << 25);
    if (queueStatus) {
        value |= (1u << 27);
    }
    if (latencyProtected) {
        value |= (1u << 28);
    }

    // bit29~30: 本业务帧实际采用的重复码冗余等级。
    // 0=NONE(r=1), 1=LOW(r=2), 2=MEDIUM(r=3), 3=HIGH(r=4)。
    value |= (static_cast<uint32_t>(redundancyLevel & 0x03u) << 29);
    return value;
}

inline TaskType UnpackTaskType(uint32_t packed)
{
    return static_cast<TaskType>(packed & 0xFF);
}


inline uint8_t UnpackTaskVersion(uint32_t packed)
{
    return static_cast<uint8_t>((packed >> 8) & 0xFF);
}


inline bool UnpackTaskAck(uint32_t packed)
{
    return ((packed >> 16) & 0x01) != 0;
}

inline bool UnpackResourceCommandExecuted(uint32_t packed)
{
    return ((packed >> 17) & 0x01u) != 0;
}

inline bool UnpackResourceGrantValid(uint32_t packed)
{
    return ((packed >> 18) & 0x01u) != 0;
}

inline uint8_t UnpackResourceClass(uint32_t packed)
{
    return static_cast<uint8_t>((packed >> 19) & 0x03u);
}

inline uint8_t UnpackGrantedSlots(uint32_t packed)
{
    return static_cast<uint8_t>((packed >> 21) & 0x0Fu);
}

inline uint8_t UnpackActualPower(uint32_t packed)
{
    return static_cast<uint8_t>((packed >> 25) & 0x03u);
}

inline bool UnpackQueueStatus(uint32_t packed)
{
    return ((packed >> 27) & 0x01u) != 0;
}

inline bool UnpackLatencyProtected(uint32_t packed)
{
    return ((packed >> 28) & 0x01u) != 0;
}

inline uint8_t UnpackRedundancyLevel(uint32_t packed)
{
    return static_cast<uint8_t>((packed >> 29) & 0x03u);
}

//==============================================================================
// 链路质量
//==============================================================================
struct LinkQuality {
    double snr;
    double rssi;
    double fer;
    double lastUpdateTime;
    // snr 的初始值只是兼容旧逻辑的占位值，不是物理测量。只有收到
    // UAV 业务上报后该标志才为 true，防止占位的 15 dB 污染统计和决策。
    bool hasMeasuredSnr;
    uint64_t firstMeasurementTimeUs;
    uint64_t lastMeasurementTimeUs;
    std::vector<double> snrHistory;
    std::vector<double> ferHistory;

    LinkQuality()
        : snr(20.0),
          rssi(80.0),
          fer(0.0),
          lastUpdateTime(0.0),
          hasMeasuredSnr(false),
          firstMeasurementTimeUs(0),
          lastMeasurementTimeUs(0)
    {}
    LinkQuality(double s, double r, double f, double t)
        : snr(s),
          rssi(r),
          fer(f),
          lastUpdateTime(t),
          hasMeasuredSnr(true),
          firstMeasurementTimeUs(
              t > 0.0 ? static_cast<uint64_t>(t * 1000000.0) : 0),
          lastMeasurementTimeUs(
              t > 0.0 ? static_cast<uint64_t>(t * 1000000.0) : 0)
    {}
};

// ===== 新增：信道测量历史样本 =====
struct ChannelSample {
    uint64_t timestampUs;
    double snr;
    double rssi;
    double fer;
    uint8_t bandId;
    uint8_t beamId;
    uint8_t powerLevel;
    
    ChannelSample()
        : timestampUs(0), snr(20.0), rssi(80.0), fer(0.0),
          bandId(0), beamId(0), powerLevel(1) {}
    
    ChannelSample(uint64_t t, double s, double r, double f, uint8_t b, uint8_t bm, uint8_t p)
        : timestampUs(t), snr(s), rssi(r), fer(f), bandId(b), beamId(bm), powerLevel(p) {}
};

// ===== 新增：节点的完整信道历史 =====
struct NodeChannelHistory {
    std::deque<ChannelSample> samples;
    static constexpr size_t MAX_SAMPLES = 100;
    
    void AddSample(const ChannelSample& sample) {
        samples.push_back(sample);
        if (samples.size() > MAX_SAMPLES) {
            samples.pop_front();
        }
    }
    
    size_t Size() const { return samples.size(); }
    bool IsEmpty() const { return samples.empty(); }
    
    // 获取最近N个样本
    std::vector<ChannelSample> GetRecent(size_t n) const {
        std::vector<ChannelSample> result;
        size_t start = (samples.size() > n) ? samples.size() - n : 0;
        for (size_t i = start; i < samples.size(); i++) {
            result.push_back(samples[i]);
        }
        return result;
    }
    
    // 计算平均SNR
    double GetAverageSnr(size_t n = 0) const {
        if (samples.empty()) return 20.0;
        if (n == 0 || n > samples.size()) n = samples.size();
        
        double sum = 0;
        size_t start = samples.size() - n;
        for (size_t i = start; i < samples.size(); i++) {
            sum += samples[i].snr;
        }
        return sum / n;
    }
    
    // 计算SNR趋势（正=改善，负=恶化）
    double GetSnrTrend() const {
        if (samples.size() < 3) return 0.0;
        
        size_t half = samples.size() / 2;
        double firstHalf = 0, secondHalf = 0;
        
        for (size_t i = 0; i < half; i++) {
            firstHalf += samples[i].snr;
        }
        for (size_t i = half; i < samples.size(); i++) {
            secondHalf += samples[i].snr;
        }
        firstHalf /= half;
        secondHalf /= (samples.size() - half);
        
        return secondHalf - firstHalf;
    }
    
    // 获取最新样本
    ChannelSample GetLatest() const {
        if (samples.empty()) return ChannelSample();
        return samples.back();
    }
};



//==============================================================================
// 物理层收发回调
//==============================================================================
typedef std::function<void(const uint8_t* data, uint32_t len)> PhyTxCallback;

//==============================================================================
// 全局统计变量
//==============================================================================
extern uint32_t g_totalPacketsSent;

// 最终目的节点接收成功
extern uint32_t g_centerPacketsReceived;
extern uint32_t g_uavPacketsReceived;

// 中心执行转发的次数
extern uint32_t g_totalForwardedPackets;

extern uint64_t g_totalBytesReceived;

extern PhyTxCallback g_phyTxCallback;

extern std::map<uint32_t, UAVState> g_uavStates;
extern std::map<uint32_t, LinkQuality> g_linkQualities;
extern std::map<uint32_t, uint32_t> g_uavPendingData;

extern bool g_repetitionCodingEnabled;
extern bool g_cascadedCodingEnabled;
// 冗余策略由中心统一决定。adaptive=true 时中心依据 SNR/FER
// 选择 NONE/LOW/MEDIUM/HIGH；否则使用 g_fixedRedundancyLevel。
extern bool g_adaptiveRedundancyEnabled;
extern uint8_t g_fixedRedundancyLevel;

// ===== 新增：接入统计变量 =====
extern uint32_t g_accessReqSent;
extern uint32_t g_accessAcceptSent;
extern uint32_t g_accessAcceptReceived;
extern uint64_t g_phyTxCalls;

// ===== 新增：信道历史 =====
extern std::map<uint16_t, NodeChannelHistory> g_channelHistory;


} // namespace utc

#endif // UAV_COMMON_H
