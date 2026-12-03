#include "simulation-metrics.h"

#include <algorithm>
#include <cstdio>
#include <numeric>
#include "utc-thresholds.h"

namespace utc {

std::map<uint32_t, uint64_t> SimulationMetrics::m_accessFirstRequestUs;
std::map<uint32_t, uint64_t> SimulationMetrics::m_accessCompleteUs;
uint64_t SimulationMetrics::m_firstAccessRequestUs = 0;
uint64_t SimulationMetrics::m_lastAccessCompleteUs = 0;

uint64_t SimulationMetrics::m_businessGeneratedDirect = 0;
uint64_t SimulationMetrics::m_businessGeneratedRelay = 0;
uint64_t SimulationMetrics::m_businessDeliveredDirect = 0;
uint64_t SimulationMetrics::m_businessDeliveredRelay = 0;

uint64_t SimulationMetrics::m_taskGeneratedPackets[4] = {};
uint64_t SimulationMetrics::m_taskScheduledPackets[4] = {};
uint64_t SimulationMetrics::m_taskDeliveredPackets[4] = {};
uint64_t SimulationMetrics::m_taskFinalPendingPackets[4] = {};
uint64_t SimulationMetrics::m_taskGeneratedBytes[4] = {};
uint64_t SimulationMetrics::m_taskDeliveredBytes[4] = {};
uint64_t SimulationMetrics::m_taskQueueDrops[4] = {};
uint64_t SimulationMetrics::m_taskSwitchDrops[4] = {};

std::vector<double> SimulationMetrics::m_allLatencyMs;
std::vector<uint64_t> SimulationMetrics::m_liveLatencyHistogram;
double SimulationMetrics::m_liveMaximumLatencyMs = 0.0;
double SimulationMetrics::m_liveMaximumReallocationMs = 0.0;
std::vector<double> SimulationMetrics::m_directLatencyMs;
std::vector<double> SimulationMetrics::m_relayLatencyMs;
std::vector<double> SimulationMetrics::m_taskLatencyMs[4];
std::vector<double> SimulationMetrics::m_allSchedulingWaitMs;
std::vector<double> SimulationMetrics::m_taskSchedulingWaitMs[4];

std::map<uint32_t, SimulationMetrics::SchedulingRecord>
    SimulationMetrics::m_schedulingRecords;
std::vector<double> SimulationMetrics::m_schedulingExecutionDelayMs;
std::vector<double> SimulationMetrics::m_schedulingConfirmationDelayMs;

std::map<uint16_t, SimulationMetrics::LoadSchedulingRecord>
    SimulationMetrics::m_loadSchedulingRecords;
std::vector<double> SimulationMetrics::m_loadExecutionDelayMs;
std::vector<double> SimulationMetrics::m_loadConfirmationDelayMs;
uint64_t SimulationMetrics::m_loadGrantIncreaseCount = 0;

void SimulationMetrics::Reset()
{
    m_accessFirstRequestUs.clear();
    m_accessCompleteUs.clear();
    m_firstAccessRequestUs = 0;
    m_lastAccessCompleteUs = 0;

    m_businessGeneratedDirect = 0;
    m_businessGeneratedRelay = 0;
    m_businessDeliveredDirect = 0;
    m_businessDeliveredRelay = 0;

    for (uint8_t i = 0; i < 4; ++i) {
        m_taskGeneratedPackets[i] = 0;
        m_taskScheduledPackets[i] = 0;
        m_taskDeliveredPackets[i] = 0;
        m_taskFinalPendingPackets[i] = 0;
        m_taskGeneratedBytes[i] = 0;
        m_taskDeliveredBytes[i] = 0;
        m_taskQueueDrops[i] = 0;
        m_taskSwitchDrops[i] = 0;
        m_taskLatencyMs[i].clear();
        m_taskSchedulingWaitMs[i].clear();
    }

    m_allLatencyMs.clear();
    m_liveLatencyHistogram.clear();
    m_liveMaximumLatencyMs = 0.0;
    m_liveMaximumReallocationMs = 0.0;
    m_allSchedulingWaitMs.clear();
    m_directLatencyMs.clear();
    m_relayLatencyMs.clear();

    m_schedulingRecords.clear();
    m_schedulingExecutionDelayMs.clear();
    m_schedulingConfirmationDelayMs.clear();

    m_loadSchedulingRecords.clear();
    m_loadExecutionDelayMs.clear();
    m_loadConfirmationDelayMs.clear();
    m_loadGrantIncreaseCount = 0;
}

void SimulationMetrics::RecordAccessRequest(uint32_t serialNum,
                                            uint64_t timeUs)
{
    if (m_accessFirstRequestUs.find(serialNum) ==
        m_accessFirstRequestUs.end()) {
        m_accessFirstRequestUs[serialNum] = timeUs;
        if (m_firstAccessRequestUs == 0 || timeUs < m_firstAccessRequestUs) {
            m_firstAccessRequestUs = timeUs;
        }
    }
}

void SimulationMetrics::RecordAccessComplete(uint32_t serialNum,
                                             uint64_t timeUs)
{
    if (m_accessCompleteUs.find(serialNum) != m_accessCompleteUs.end()) {
        return;
    }
    m_accessCompleteUs[serialNum] = timeUs;
    if (timeUs > m_lastAccessCompleteUs) {
        m_lastAccessCompleteUs = timeUs;
    }
}

void SimulationMetrics::RecordBusinessGenerated(TaskType task,
                                                bool directToCenter,
                                                uint32_t payloadBytes)
{
    if (directToCenter) {
        m_businessGeneratedDirect++;
    }
    else {
        m_businessGeneratedRelay++;
    }

    const uint8_t taskIndex = static_cast<uint8_t>(task);
    if (taskIndex < 4) {
        m_taskGeneratedPackets[taskIndex]++;
        m_taskGeneratedBytes[taskIndex] += payloadBytes;
    }
}


void SimulationMetrics::RecordBusinessScheduled(TaskType task,
                                                uint64_t generationTimeUs,
                                                uint64_t scheduledTxTimeUs)
{
    if (scheduledTxTimeUs < generationTimeUs) {
        return;
    }

    const double waitMs =
        static_cast<double>(scheduledTxTimeUs - generationTimeUs) / 1000.0;
    m_allSchedulingWaitMs.push_back(waitMs);
    const uint8_t taskIndex = static_cast<uint8_t>(task);
    if (taskIndex < 4) {
        m_taskScheduledPackets[taskIndex]++;
        m_taskSchedulingWaitMs[taskIndex].push_back(waitMs);
    }
}

void SimulationMetrics::RecordBusinessDelivered(TaskType task,
                                                uint64_t txTimeUs,
                                                uint64_t rxTimeUs,
                                                bool directToCenter,
                                                uint32_t payloadBytes)
{
    if (rxTimeUs < txTimeUs) {
        return;
    }

    const uint64_t latencyUs = rxTimeUs - txTimeUs;
    const double latencyMs = static_cast<double>(latencyUs) / 1000.0;
    m_allLatencyMs.push_back(latencyMs);
    constexpr uint64_t histogramBinUs = 10;
    const size_t histogramIndex =
        static_cast<size_t>(latencyUs / histogramBinUs);
    if (histogramIndex >= m_liveLatencyHistogram.size()) {
        m_liveLatencyHistogram.resize(histogramIndex + 1, 0);
    }
    ++m_liveLatencyHistogram[histogramIndex];
    m_liveMaximumLatencyMs = std::max(m_liveMaximumLatencyMs, latencyMs);
    if (directToCenter) {
        m_directLatencyMs.push_back(latencyMs);
        m_businessDeliveredDirect++;
    }
    else {
        m_relayLatencyMs.push_back(latencyMs);
        m_businessDeliveredRelay++;
    }

    const uint8_t taskIndex = static_cast<uint8_t>(task);
    if (taskIndex < 4) {
        m_taskLatencyMs[taskIndex].push_back(latencyMs);
        m_taskDeliveredPackets[taskIndex]++;
        m_taskDeliveredBytes[taskIndex] += payloadBytes;
    }
}

void SimulationMetrics::RecordQueueDrop(TaskType task, uint32_t count)
{
    const uint8_t taskIndex = static_cast<uint8_t>(task);
    if (taskIndex < 4) {
        m_taskQueueDrops[taskIndex] += count;
    }
}

void SimulationMetrics::RecordTaskSwitchDrop(TaskType task, uint32_t count)
{
    const uint8_t taskIndex = static_cast<uint8_t>(task);
    if (taskIndex < 4) {
        m_taskSwitchDrops[taskIndex] += count;
    }
}

void SimulationMetrics::SetFinalPendingPackets(TaskType task, uint64_t count)
{
    const uint8_t taskIndex = static_cast<uint8_t>(task);
    if (taskIndex < 4) {
        m_taskFinalPendingPackets[taskIndex] = count;
    }
}

uint32_t SimulationMetrics::MakeSchedulingKey(uint16_t nodeId,
                                              uint8_t version)
{
    return (static_cast<uint32_t>(nodeId) << 8) |
           static_cast<uint32_t>(version);
}

void SimulationMetrics::RecordSchedulingRequest(uint16_t nodeId,
                                                uint8_t version,
                                                uint64_t timeUs)
{
    SchedulingRecord& record =
        m_schedulingRecords[MakeSchedulingKey(nodeId, version)];
    record.requestTimeUs = timeUs;
}

void SimulationMetrics::RecordSchedulingExecuted(uint16_t nodeId,
                                                 uint8_t version,
                                                 uint64_t timeUs)
{
    auto it = m_schedulingRecords.find(MakeSchedulingKey(nodeId, version));
    if (it == m_schedulingRecords.end() || it->second.executed ||
        timeUs < it->second.requestTimeUs) {
        return;
    }

    it->second.executionTimeUs = timeUs;
    it->second.executed = true;
    const double delayMs =
        static_cast<double>(timeUs - it->second.requestTimeUs) / 1000.0;
    m_schedulingExecutionDelayMs.push_back(delayMs);
    m_liveMaximumReallocationMs =
        std::max(m_liveMaximumReallocationMs, delayMs);
}

void SimulationMetrics::RecordSchedulingConfirmed(uint16_t nodeId,
                                                  uint8_t version,
                                                  uint64_t timeUs)
{
    auto it = m_schedulingRecords.find(MakeSchedulingKey(nodeId, version));
    if (it == m_schedulingRecords.end() || it->second.confirmed ||
        timeUs < it->second.requestTimeUs) {
        return;
    }

    it->second.confirmationTimeUs = timeUs;
    it->second.confirmed = true;
    const double delayMs =
        static_cast<double>(timeUs - it->second.requestTimeUs) / 1000.0;
    m_schedulingConfirmationDelayMs.push_back(delayMs);
    m_liveMaximumReallocationMs =
        std::max(m_liveMaximumReallocationMs, delayMs);
}

void SimulationMetrics::RecordLoadChangeRequested(uint16_t nodeId,
                                                  uint64_t timeUs)
{
    LoadSchedulingRecord& record = m_loadSchedulingRecords[nodeId];
    record = LoadSchedulingRecord{};
    record.requestTimeUs = timeUs;
}

void SimulationMetrics::RecordLoadSchedulingExecuted(uint16_t nodeId,
                                                     uint64_t timeUs,
                                                     bool grantIncreased)
{
    auto it = m_loadSchedulingRecords.find(nodeId);
    if (it == m_loadSchedulingRecords.end() || it->second.executed ||
        timeUs < it->second.requestTimeUs) {
        return;
    }

    it->second.executionTimeUs = timeUs;
    it->second.executed = true;
    it->second.grantIncreased = grantIncreased;
    if (grantIncreased) {
        m_loadGrantIncreaseCount++;
    }
    const double delayMs =
        static_cast<double>(timeUs - it->second.requestTimeUs) / 1000.0;
    m_loadExecutionDelayMs.push_back(delayMs);
    m_liveMaximumReallocationMs =
        std::max(m_liveMaximumReallocationMs, delayMs);
}

void SimulationMetrics::RecordLoadSchedulingConfirmed(uint16_t nodeId,
                                                      uint64_t timeUs)
{
    auto it = m_loadSchedulingRecords.find(nodeId);
    if (it == m_loadSchedulingRecords.end() || it->second.confirmed ||
        timeUs < it->second.requestTimeUs) {
        return;
    }

    it->second.confirmationTimeUs = timeUs;
    it->second.confirmed = true;
    const double delayMs =
        static_cast<double>(timeUs - it->second.requestTimeUs) / 1000.0;
    m_loadConfirmationDelayMs.push_back(delayMs);
    m_liveMaximumReallocationMs =
        std::max(m_liveMaximumReallocationMs, delayMs);
}

double SimulationMetrics::Average(const std::vector<double>& samples)
{
    if (samples.empty()) {
        return 0.0;
    }
    const double sum = std::accumulate(samples.begin(), samples.end(), 0.0);
    return sum / static_cast<double>(samples.size());
}

double SimulationMetrics::Percentile(std::vector<double> samples,
                                     double percentile)
{
    if (samples.empty()) {
        return 0.0;
    }
    std::sort(samples.begin(), samples.end());
    const double position =
        percentile * static_cast<double>(samples.size() - 1);
    const size_t lower = static_cast<size_t>(position);
    const size_t upper = std::min(lower + 1, samples.size() - 1);
    const double fraction = position - static_cast<double>(lower);
    return samples[lower] * (1.0 - fraction) + samples[upper] * fraction;
}

void SimulationMetrics::PrintLatencyLine(const char* label,
                                         const std::vector<double>& samples,
                                         double thresholdMs)
{
    uint64_t exceeded = 0;
    for (double value : samples) {
        if (value > thresholdMs) {
            exceeded++;
        }
    }

    printf("%-16s 包数=%llu 平均=%.3fms P95=%.3fms P99.99=%.3fms 最大=%.3fms 超过%.0fms=%llu\n",
        label,
        static_cast<unsigned long long>(samples.size()),
        Average(samples),
        Percentile(samples, 0.95),
        Percentile(samples, 0.9999),
        samples.empty() ? 0.0 : *std::max_element(samples.begin(), samples.end()),
        thresholdMs,
        static_cast<unsigned long long>(exceeded));
}

void SimulationMetrics::PrintTaskTrafficLine(const char* label,
                                             TaskType task,
                                             double simTimeSeconds)
{
    const uint8_t index = static_cast<uint8_t>(task);
    const double safeTime = simTimeSeconds > 0.0 ? simTimeSeconds : 1.0;
    const double offeredMbps =
        static_cast<double>(m_taskGeneratedBytes[index]) * 8.0 /
        safeTime / 1e6;
    const double deliveredMbps =
        static_cast<double>(m_taskDeliveredBytes[index]) * 8.0 /
        safeTime / 1e6;
    const double overallCompletionRate = m_taskGeneratedPackets[index] > 0
        ? static_cast<double>(m_taskDeliveredPackets[index]) /
          static_cast<double>(m_taskGeneratedPackets[index]) * 100.0
        : 0.0;
    const double sentDeliveryRate = m_taskScheduledPackets[index] > 0
        ? static_cast<double>(m_taskDeliveredPackets[index]) /
          static_cast<double>(m_taskScheduledPackets[index]) * 100.0
        : 0.0;
    const uint64_t accountedPackets =
        m_taskScheduledPackets[index] +
        m_taskFinalPendingPackets[index] +
        m_taskQueueDrops[index] +
        m_taskSwitchDrops[index];
    const TaskQosRequirement qos = GetTaskRequirement(task);

    printf("%-8s 生成=%llu 发送=%llu 送达=%llu 结束待发=%llu 队列满丢弃=%llu 任务切换丢弃=%llu 提供/有效吞吐=%.2f/%.2fMbps 总体完成/已发送送达=%.2f/%.2f%% QoS参考=%.2fMbps/%.0fms 生成对账=%s\n",
        label,
        static_cast<unsigned long long>(m_taskGeneratedPackets[index]),
        static_cast<unsigned long long>(m_taskScheduledPackets[index]),
        static_cast<unsigned long long>(m_taskDeliveredPackets[index]),
        static_cast<unsigned long long>(m_taskFinalPendingPackets[index]),
        static_cast<unsigned long long>(m_taskQueueDrops[index]),
        static_cast<unsigned long long>(m_taskSwitchDrops[index]),
        offeredMbps,
        deliveredMbps,
        overallCompletionRate,
        sentDeliveryRate,
        qos.minBandwidthMbps,
        qos.maxLatencyMs,
        accountedPackets == m_taskGeneratedPackets[index] ? "一致" : "不一致");
}

SimulationMetrics::SummarySnapshot
SimulationMetrics::GetSummarySnapshot()
{
    SummarySnapshot snapshot;
    snapshot.joinedUavs = m_accessCompleteUs.size();
    snapshot.deploymentFromStartMs = m_lastAccessCompleteUs > 0
        ? static_cast<double>(m_lastAccessCompleteUs) / 1000.0
        : 0.0;
    snapshot.e2eAverageMs = Average(m_allLatencyMs);
    snapshot.e2eP95Ms = Percentile(m_allLatencyMs, 0.95);
    snapshot.e2eP99Ms = Percentile(m_allLatencyMs, 0.99);
    snapshot.e2eP9999Ms = Percentile(m_allLatencyMs, 0.9999);
    snapshot.e2eMaxMs = m_liveMaximumLatencyMs;
    for (double value : m_allLatencyMs) {
        if (value > UtcThresholds::END_TO_END_LATENCY_TARGET_MS) {
            ++snapshot.e2eOverTarget;
        }
    }
    const auto maxOrZero = [](const std::vector<double>& values) {
        return values.empty()
            ? 0.0
            : *std::max_element(values.begin(), values.end());
    };
    snapshot.taskExecutionMaxMs = maxOrZero(m_schedulingExecutionDelayMs);
    snapshot.taskConfirmationMaxMs = maxOrZero(m_schedulingConfirmationDelayMs);
    snapshot.loadExecutionMaxMs = maxOrZero(m_loadExecutionDelayMs);
    snapshot.loadConfirmationMaxMs = maxOrZero(m_loadConfirmationDelayMs);
    for (uint8_t i = 0; i < 4; ++i) {
        snapshot.generatedPackets += m_taskGeneratedPackets[i];
        snapshot.scheduledPackets += m_taskScheduledPackets[i];
        snapshot.deliveredPackets += m_taskDeliveredPackets[i];
        snapshot.finalPendingPackets += m_taskFinalPendingPackets[i];
        snapshot.queueDrops += m_taskQueueDrops[i];
        snapshot.taskSwitchDrops += m_taskSwitchDrops[i];
        snapshot.generatedBytes += m_taskGeneratedBytes[i];
        snapshot.deliveredBytes += m_taskDeliveredBytes[i];
    }
    return snapshot;
}

double SimulationMetrics::GetLiveMaximumLatencyMs()
{
    return m_liveMaximumLatencyMs;
}

double SimulationMetrics::GetLiveP9999LatencyMs()
{
    const uint64_t sampleCount =
        static_cast<uint64_t>(m_allLatencyMs.size());
    if (sampleCount == 0 || m_liveLatencyHistogram.empty()) {
        return 0.0;
    }

    // 10 us bins keep live P99.99 deterministic and inexpensive even for
    // multi-million-packet runs. Return the conservative upper edge of the
    // selected bin; final reports still use the exact stored samples.
    const uint64_t targetRank =
        (sampleCount * 9999ULL + 9999ULL) / 10000ULL;
    uint64_t cumulative = 0;
    for (size_t i = 0; i < m_liveLatencyHistogram.size(); ++i) {
        cumulative += m_liveLatencyHistogram[i];
        if (cumulative >= targetRank) {
            return static_cast<double>(i + 1) * 0.01;
        }
    }
    return m_liveMaximumLatencyMs;
}

uint64_t SimulationMetrics::GetLiveLatencySampleCount()
{
    return static_cast<uint64_t>(m_allLatencyMs.size());
}

double SimulationMetrics::GetLiveMaximumReallocationMs()
{
    return m_liveMaximumReallocationMs;
}

uint64_t SimulationMetrics::GetLiveReallocationSampleCount()
{
    return static_cast<uint64_t>(
        m_schedulingExecutionDelayMs.size() +
        m_schedulingConfirmationDelayMs.size() +
        m_loadExecutionDelayMs.size() +
        m_loadConfirmationDelayMs.size());
}

void SimulationMetrics::Print(double configuredSimTimeSeconds,
                              uint32_t expectedUavs)
{
    std::vector<double> accessDelayMs;
    accessDelayMs.reserve(m_accessCompleteUs.size());
    for (const auto& kv : m_accessCompleteUs) {
        auto requestIt = m_accessFirstRequestUs.find(kv.first);
        if (requestIt != m_accessFirstRequestUs.end() &&
            kv.second >= requestIt->second) {
            accessDelayMs.push_back(
                static_cast<double>(kv.second - requestIt->second) / 1000.0);
        }
    }

    const double deploymentFromStartMs =
        m_lastAccessCompleteUs > 0
            ? static_cast<double>(m_lastAccessCompleteUs) / 1000.0
            : 0.0;
    const double deploymentWindowMs =
        m_lastAccessCompleteUs >= m_firstAccessRequestUs
            ? static_cast<double>(m_lastAccessCompleteUs -
                                  m_firstAccessRequestUs) / 1000.0
            : 0.0;

    printf("\n==================== 部署与接入指标 ====================\n");
    printf("完成接入节点: %llu/%u\n",
        static_cast<unsigned long long>(m_accessCompleteUs.size()),
        expectedUavs);
    const bool allJoined = m_accessCompleteUs.size() == expectedUavs;
    printf("从仿真开始到%s: %.3f ms (%.3f s)\n",
        allJoined ? "全部接入" : "最后一个已完成接入节点",
        deploymentFromStartMs,
        deploymentFromStartMs / 1000.0);
    printf("首个请求到%s: %.3f ms (%.3f s)\n",
        allJoined ? "最后接入" : "最后一个已完成接入节点",
        deploymentWindowMs,
        deploymentWindowMs / 1000.0);
    PrintLatencyLine("单节点接入", accessDelayMs,
        UtcThresholds::DEPLOYMENT_TARGET_MS);
    printf("30分钟部署指标: %s\n",
        allJoined &&
        deploymentFromStartMs <= UtcThresholds::DEPLOYMENT_TARGET_MS
            ? "通过"
            : "未通过");
    printf("========================================================\n");

    printf("\n==================== 分任务吞吐量 ====================\n");
    PrintTaskTrafficLine("侦察任务", TASK_RECONNAISSANCE,
                         configuredSimTimeSeconds);
    PrintTaskTrafficLine("监视任务", TASK_SURVEILLANCE,
                         configuredSimTimeSeconds);
    PrintTaskTrafficLine("指控任务", TASK_COMMAND,
                         configuredSimTimeSeconds);
    PrintTaskTrafficLine("普通任务", TASK_IDLE,
                         configuredSimTimeSeconds);

    uint64_t generatedBytes = 0;
    uint64_t deliveredBytes = 0;
    uint64_t generatedPackets = 0;
    uint64_t scheduledPackets = 0;
    uint64_t deliveredPackets = 0;
    uint64_t finalPendingPackets = 0;
    uint64_t queueDrops = 0;
    uint64_t taskSwitchDrops = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        generatedBytes += m_taskGeneratedBytes[i];
        deliveredBytes += m_taskDeliveredBytes[i];
        generatedPackets += m_taskGeneratedPackets[i];
        scheduledPackets += m_taskScheduledPackets[i];
        deliveredPackets += m_taskDeliveredPackets[i];
        finalPendingPackets += m_taskFinalPendingPackets[i];
        queueDrops += m_taskQueueDrops[i];
        taskSwitchDrops += m_taskSwitchDrops[i];
    }
    const double safeTime =
        configuredSimTimeSeconds > 0.0 ? configuredSimTimeSeconds : 1.0;
    const double offeredMbps =
        static_cast<double>(generatedBytes) * 8.0 / safeTime / 1e6;
    const double deliveredMbps =
        static_cast<double>(deliveredBytes) * 8.0 / safeTime / 1e6;
    const double overallCompletionRate = generatedPackets > 0
        ? static_cast<double>(deliveredPackets) /
          static_cast<double>(generatedPackets) * 100.0
        : 0.0;
    const double sentDeliveryRate = scheduledPackets > 0
        ? static_cast<double>(deliveredPackets) /
          static_cast<double>(scheduledPackets) * 100.0
        : 0.0;
    printf("系统提供/有效吞吐量: %.2f/%.2f Mbps\n",
        offeredMbps,
        deliveredMbps);
    printf("系统生成/发送/送达/结束待发/队列满丢弃/任务切换丢弃: %llu/%llu/%llu/%llu/%llu/%llu\n",
        static_cast<unsigned long long>(generatedPackets),
        static_cast<unsigned long long>(scheduledPackets),
        static_cast<unsigned long long>(deliveredPackets),
        static_cast<unsigned long long>(finalPendingPackets),
        static_cast<unsigned long long>(queueDrops),
        static_cast<unsigned long long>(taskSwitchDrops));
    printf("系统总体完成率/已发送链路送达率: %.3f%%/%.3f%%\n",
        overallCompletionRate,
        sentDeliveryRate);
    printf("生成包对账: %s\n",
        generatedPackets == scheduledPackets + finalPendingPackets +
            queueDrops + taskSwitchDrops
            ? "一致"
            : "不一致");
    printf("系统总吞吐量≥%.0fMbps指标: %s\n",
        UtcThresholds::THROUGHPUT_TARGET_MBPS,
        deliveredMbps >= UtcThresholds::THROUGHPUT_TARGET_MBPS
            ? "通过"
            : "未通过");
    printf("======================================================\n");

    printf("\n==================== 端到端时延指标 ====================\n");
    printf("业务生成: 直达中心=%llu 中心转发=%llu\n",
        static_cast<unsigned long long>(m_businessGeneratedDirect),
        static_cast<unsigned long long>(m_businessGeneratedRelay));
    printf("业务送达: 直达中心=%llu 中心转发=%llu\n",
        static_cast<unsigned long long>(m_businessDeliveredDirect),
        static_cast<unsigned long long>(m_businessDeliveredRelay));
    PrintLatencyLine("全部业务", m_allLatencyMs,
        UtcThresholds::END_TO_END_LATENCY_TARGET_MS);
    printf("[E2E_PERCENTILES] samples=%llu P99=%.3fms P99.99=%.3fms\n",
        static_cast<unsigned long long>(m_allLatencyMs.size()),
        Percentile(m_allLatencyMs, 0.99), Percentile(m_allLatencyMs, 0.9999));
    PrintLatencyLine("直达中心", m_directLatencyMs,
        UtcThresholds::END_TO_END_LATENCY_TARGET_MS);
    PrintLatencyLine("中心转发", m_relayLatencyMs,
        UtcThresholds::END_TO_END_LATENCY_TARGET_MS);
    PrintLatencyLine("侦察任务", m_taskLatencyMs[TASK_RECONNAISSANCE],
        GetTaskRequirement(TASK_RECONNAISSANCE).maxLatencyMs);
    PrintLatencyLine("监视任务", m_taskLatencyMs[TASK_SURVEILLANCE],
        GetTaskRequirement(TASK_SURVEILLANCE).maxLatencyMs);
    PrintLatencyLine("指控任务", m_taskLatencyMs[TASK_COMMAND],
        GetTaskRequirement(TASK_COMMAND).maxLatencyMs);
    PrintLatencyLine("普通任务", m_taskLatencyMs[TASK_IDLE],
        GetTaskRequirement(TASK_IDLE).maxLatencyMs);

    printf("\n==================== 业务调度等待时间 ====================\n");
    PrintLatencyLine("全部业务", m_allSchedulingWaitMs,
        UtcThresholds::END_TO_END_LATENCY_TARGET_MS);
    PrintLatencyLine("侦察任务",
        m_taskSchedulingWaitMs[TASK_RECONNAISSANCE],
        GetTaskRequirement(TASK_RECONNAISSANCE).maxLatencyMs);
    PrintLatencyLine("监视任务",
        m_taskSchedulingWaitMs[TASK_SURVEILLANCE],
        GetTaskRequirement(TASK_SURVEILLANCE).maxLatencyMs);
    PrintLatencyLine("指控任务",
        m_taskSchedulingWaitMs[TASK_COMMAND],
        GetTaskRequirement(TASK_COMMAND).maxLatencyMs);
    PrintLatencyLine("普通任务",
        m_taskSchedulingWaitMs[TASK_IDLE],
        GetTaskRequirement(TASK_IDLE).maxLatencyMs);
    printf("==========================================================\n");
    printf("端到端时延≤%.0fms指标: %s\n",
        UtcThresholds::END_TO_END_LATENCY_TARGET_MS,
        !m_allLatencyMs.empty() &&
        *std::max_element(m_allLatencyMs.begin(), m_allLatencyMs.end()) <=
            UtcThresholds::END_TO_END_LATENCY_TARGET_MS
            ? "通过"
            : "未通过");
    printf("========================================================\n");

    uint64_t executionOverTarget = 0;
    for (double value : m_schedulingExecutionDelayMs) {
        if (value > UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS) {
            executionOverTarget++;
        }
    }
    uint64_t confirmationOverTarget = 0;
    for (double value : m_schedulingConfirmationDelayMs) {
        if (value > UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS) {
            confirmationOverTarget++;
        }
    }

    printf("\n==================== 任务变化调度响应 ====================\n");
    PrintLatencyLine("UAV执行新资源", m_schedulingExecutionDelayMs,
        UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS);
    PrintLatencyLine("中心收到确认", m_schedulingConfirmationDelayMs,
        UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS);
    printf("超过%.0fms: 执行=%llu 确认=%llu\n",
        UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS,
        static_cast<unsigned long long>(executionOverTarget),
        static_cast<unsigned long long>(confirmationOverTarget));
    printf("任务变化调度响应指标: %s\n",
        !m_schedulingExecutionDelayMs.empty() &&
        executionOverTarget == 0
            ? "通过"
            : "未通过");
    printf("==========================================================\n");

    uint64_t loadExecutionOverTarget = 0;
    for (double value : m_loadExecutionDelayMs) {
        if (value > UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS) {
            loadExecutionOverTarget++;
        }
    }
    uint64_t loadConfirmationOverTarget = 0;
    for (double value : m_loadConfirmationDelayMs) {
        if (value > UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS) {
            loadConfirmationOverTarget++;
        }
    }

    printf("\n==================== 负荷突变调度响应 ====================\n");
    printf("负荷变化节点: %llu 资源增加节点: %llu\n",
        static_cast<unsigned long long>(m_loadSchedulingRecords.size()),
        static_cast<unsigned long long>(m_loadGrantIncreaseCount));
    PrintLatencyLine("UAV执行新资源", m_loadExecutionDelayMs,
        UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS);
    PrintLatencyLine("中心收到状态", m_loadConfirmationDelayMs,
        UtcThresholds::SCHEDULING_RESPONSE_TARGET_MS);
    const uint64_t loadChangeNodeCount = m_loadSchedulingRecords.size();
    const bool allLoadNodesGrantedMore =
        loadChangeNodeCount > 0 &&
        m_loadGrantIncreaseCount == loadChangeNodeCount;
    const bool allLoadNodesExecuted =
        m_loadExecutionDelayMs.size() == loadChangeNodeCount;
    const bool allLoadNodesConfirmed =
        m_loadConfirmationDelayMs.size() == loadChangeNodeCount;
    printf("负荷变化调度响应指标: %s\n",
        allLoadNodesGrantedMore &&
        allLoadNodesExecuted &&
        allLoadNodesConfirmed &&
        loadExecutionOverTarget == 0 &&
        loadConfirmationOverTarget == 0
            ? "通过"
            : "未通过");
    printf("仿真配置时长: %.3f s\n", configuredSimTimeSeconds);
    printf("==========================================================\n");
}

} // namespace utc
