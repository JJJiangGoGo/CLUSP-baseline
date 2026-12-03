#ifndef DOWNLINK_DEADLINE_SCHEDULER_H
#define DOWNLINK_DEADLINE_SCHEDULER_H

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>

#include "uav-common.h"
#include "utc-thresholds.h"

namespace utc {

/**
 * v19.1 中心下行端到端剩余预算调度。
 *
 * 转发帧在中心保持原始业务生成时间。中心按绝对截止时间执行EDF；
 * 剩余预算不足时，使用额外接收机会并跳过普通批处理等待。该模块只
 * 提供判定与统计，不允许终端自行选择资源、路径或目标地址。
 */
class DownlinkDeadlineScheduler {
public:
    static void Configure(bool enabled) { s_enabled = enabled; }
    static bool IsEnabled() { return s_enabled; }
    static void Reset()
    {
        s_enqueued = 0;
        s_edfSelections = 0;
        s_emergencySelections = 0;
        s_emergencyReceiveOpportunities = 0;
        s_predictiveReservedOpportunities = 0;
        s_aggregationBypass = 0;
        s_released = 0;
        s_delivered = 0;
        s_deadlineMet = 0;
        s_deadlineMissed = 0;
        s_pendingTransit = 0;
        s_sourceToCenterTotalUs = 0;
        s_sourceToCenterMaxUs = 0;
        s_centerQueueTotalUs = 0;
        s_centerQueueMaxUs = 0;
        s_downlinkAirTotalUs = 0;
        s_downlinkAirMaxUs = 0;
        s_endToEndTotalUs = 0;
        s_endToEndMaxUs = 0;
        s_emergencyReleasedByTask.fill(0);
        s_deliveredByTask.fill(0);
        s_missedByTask.fill(0);
    }

    static uint64_t DeadlineUs(uint64_t generationTimeUs)
    {
        return generationTimeUs +
            UtcThresholds::END_TO_END_LATENCY_TARGET_US;
    }

    static uint64_t DeadlineUs(TaskType task, uint64_t generationTimeUs)
    {
        const TaskQosRequirement qos = GetTaskRequirement(task);
        const uint64_t taskBudgetUs = static_cast<uint64_t>(
            std::max(0.0, qos.maxLatencyMs) * 1000.0);
        return generationTimeUs + taskBudgetUs;
    }

    static uint64_t RemainingBudgetUs(uint64_t generationTimeUs,
                                      uint64_t currentTimeUs)
    {
        const uint64_t deadlineUs = DeadlineUs(generationTimeUs);
        return deadlineUs > currentTimeUs ? deadlineUs - currentTimeUs : 0;
    }

    static bool IsEmergency(uint64_t generationTimeUs,
                            uint64_t currentTimeUs)
    {
        if (!s_enabled) { return false; }
        return RemainingBudgetUs(generationTimeUs, currentTimeUs) <=
            UtcThresholds::DOWNLINK_EMERGENCY_REMAINING_BUDGET_US;
    }

    static bool ShouldUseEmergencyService(uint64_t generationTimeUs,
                                          uint64_t enqueueTimeUs,
                                          uint64_t currentTimeUs)
    {
        if (!s_enabled) { return false; }
        const uint64_t centerQueueAgeUs = currentTimeUs >= enqueueTimeUs
            ? currentTimeUs - enqueueTimeUs
            : 0;
        return IsEmergency(generationTimeUs, currentTimeUs) ||
            centerQueueAgeUs >=
                UtcThresholds::DOWNLINK_CENTER_QUEUE_WAIT_GUARD_US;
    }

    static bool ShouldUseEmergencyService(TaskType task,
                                          uint64_t generationTimeUs,
                                          uint64_t enqueueTimeUs,
                                          uint64_t currentTimeUs)
    {
        if (!s_enabled) { return false; }
        const uint64_t deadlineUs = DeadlineUs(task, generationTimeUs);
        const uint64_t remainingUs = deadlineUs > currentTimeUs
            ? deadlineUs - currentTimeUs
            : 0;
        const uint64_t centerQueueAgeUs = currentTimeUs >= enqueueTimeUs
            ? currentTimeUs - enqueueTimeUs
            : 0;
        return remainingUs <=
                   UtcThresholds::DOWNLINK_EMERGENCY_REMAINING_BUDGET_US ||
            centerQueueAgeUs >=
                UtcThresholds::DOWNLINK_CENTER_QUEUE_WAIT_GUARD_US;
    }

    static void RecordEnqueued()
    {
        ++s_enqueued;
    }

    static void RecordSelection(bool emergency)
    {
        ++s_edfSelections;
        if (emergency) {
            ++s_emergencySelections;
        }
    }

    static void RecordEmergencyReceiveOpportunity()
    {
        ++s_emergencyReceiveOpportunities;
    }

    static void RecordPredictiveReservedOpportunity()
    {
        ++s_predictiveReservedOpportunities;
    }

    static void RecordAggregationBypass()
    {
        ++s_aggregationBypass;
    }

    static void RecordReleased(TaskType task,
                               uint64_t sourceToCenterUs,
                               uint64_t centerQueueUs,
                               bool emergency)
    {
        ++s_released;
        s_sourceToCenterTotalUs += sourceToCenterUs;
        s_sourceToCenterMaxUs = std::max(
            s_sourceToCenterMaxUs, sourceToCenterUs);
        s_centerQueueTotalUs += centerQueueUs;
        s_centerQueueMaxUs = std::max(s_centerQueueMaxUs, centerQueueUs);
        if (emergency) {
            ++s_emergencyReleasedByTask[SafeTaskIndex(task)];
        }
    }

    static void RecordTransitStarted()
    {
        ++s_pendingTransit;
    }

    static void RecordDelivered(TaskType task,
                                uint64_t downlinkAirUs,
                                uint64_t endToEndUs)
    {
        ++s_delivered;
        if (s_pendingTransit > 0) {
            --s_pendingTransit;
        }
        ++s_deliveredByTask[SafeTaskIndex(task)];
        // 前两段时延已在 release 阶段统计；这里只统计下行空口与端到端时延。
        s_downlinkAirTotalUs += downlinkAirUs;
        s_downlinkAirMaxUs = std::max(s_downlinkAirMaxUs, downlinkAirUs);
        s_endToEndTotalUs += endToEndUs;
        s_endToEndMaxUs = std::max(s_endToEndMaxUs, endToEndUs);
        if (endToEndUs <= UtcThresholds::END_TO_END_LATENCY_TARGET_US) {
            ++s_deadlineMet;
        }
        else {
            ++s_deadlineMissed;
        }
        const uint64_t taskBudgetUs = static_cast<uint64_t>(
            std::max(0.0, GetTaskRequirement(task).maxLatencyMs) * 1000.0);
        if (endToEndUs > taskBudgetUs) {
            ++s_missedByTask[SafeTaskIndex(task)];
        }
    }


    static void PrintStatistics()
    {
        const double averageSourceMs = s_released > 0
            ? static_cast<double>(s_sourceToCenterTotalUs) /
                  static_cast<double>(s_released) / 1000.0
            : 0.0;
        const double averageCenterMs = s_released > 0
            ? static_cast<double>(s_centerQueueTotalUs) /
                  static_cast<double>(s_released) / 1000.0
            : 0.0;
        const double averageAirMs = s_delivered > 0
            ? static_cast<double>(s_downlinkAirTotalUs) /
                  static_cast<double>(s_delivered) / 1000.0
            : 0.0;
        const double averageEndToEndMs = s_delivered > 0
            ? static_cast<double>(s_endToEndTotalUs) /
                  static_cast<double>(s_delivered) / 1000.0
            : 0.0;
        const double deadlineRate = s_delivered > 0
            ? 100.0 * static_cast<double>(s_deadlineMet) /
                  static_cast<double>(s_delivered)
            : 0.0;

        std::printf("\n==================== 中心下行EDF与剩余预算统计 ====================\n");
        std::printf("端到端目标/紧急剩余预算/中心排队保护: %llu/%llu/%llu us，策略=%s\n",
                    static_cast<unsigned long long>(
                        UtcThresholds::END_TO_END_LATENCY_TARGET_US),
                    static_cast<unsigned long long>(
                        UtcThresholds::DOWNLINK_EMERGENCY_REMAINING_BUDGET_US),
                    static_cast<unsigned long long>(
                        UtcThresholds::DOWNLINK_CENTER_QUEUE_WAIT_GUARD_US),
                    s_enabled ? "绝对截止时间EDF" : "FIFO基线");
        std::printf("入队/EDF选择/紧急选择: %llu/%llu/%llu\n",
                    static_cast<unsigned long long>(s_enqueued),
                    static_cast<unsigned long long>(s_edfSelections),
                    static_cast<unsigned long long>(s_emergencySelections));
        std::printf("紧急接收机会/预测高风险预留机会/跳过普通批处理: %llu/%llu/%llu\n",
                    static_cast<unsigned long long>(
                        s_emergencyReceiveOpportunities),
                    static_cast<unsigned long long>(
                        s_predictiveReservedOpportunities),
                    static_cast<unsigned long long>(s_aggregationBypass));
        std::printf("释放/最终送达/在途未完成: %llu/%llu/%llu\n",
                    static_cast<unsigned long long>(s_released),
                    static_cast<unsigned long long>(s_delivered),
                    static_cast<unsigned long long>(s_pendingTransit));
        std::printf("三段时延 平均/最大: 源端至中心=%.3f/%.3f ms，中心排队=%.3f/%.3f ms，下行空口=%.3f/%.3f ms\n",
                    averageSourceMs,
                    static_cast<double>(s_sourceToCenterMaxUs) / 1000.0,
                    averageCenterMs,
                    static_cast<double>(s_centerQueueMaxUs) / 1000.0,
                    averageAirMs,
                    static_cast<double>(s_downlinkAirMaxUs) / 1000.0);
        std::printf("中心转发端到端 平均/最大=%.3f/%.3f ms，按时/超时=%llu/%llu，按时率=%.2f%%\n",
                    averageEndToEndMs,
                    static_cast<double>(s_endToEndMaxUs) / 1000.0,
                    static_cast<unsigned long long>(s_deadlineMet),
                    static_cast<unsigned long long>(s_deadlineMissed),
                    deadlineRate);
        std::printf("紧急释放按任务: 侦察=%llu 监视=%llu 指控=%llu 普通=%llu\n",
                    static_cast<unsigned long long>(
                        s_emergencyReleasedByTask[0]),
                    static_cast<unsigned long long>(
                        s_emergencyReleasedByTask[1]),
                    static_cast<unsigned long long>(
                        s_emergencyReleasedByTask[2]),
                    static_cast<unsigned long long>(
                        s_emergencyReleasedByTask[3]));
        std::printf("最终送达按任务: 侦察=%llu 监视=%llu 指控=%llu 普通=%llu；超时=%llu/%llu/%llu/%llu\n",
                    static_cast<unsigned long long>(s_deliveredByTask[0]),
                    static_cast<unsigned long long>(s_deliveredByTask[1]),
                    static_cast<unsigned long long>(s_deliveredByTask[2]),
                    static_cast<unsigned long long>(s_deliveredByTask[3]),
                    static_cast<unsigned long long>(s_missedByTask[0]),
                    static_cast<unsigned long long>(s_missedByTask[1]),
                    static_cast<unsigned long long>(s_missedByTask[2]),
                    static_cast<unsigned long long>(s_missedByTask[3]));
        std::printf("说明: 下行帧继承原始业务生成时间；中心按剩余预算调度，UAV不自行选择资源或路径。\n");
        std::printf("====================================================================\n");
    }

private:
    static uint8_t SafeTaskIndex(TaskType task)
    {
        const int value = static_cast<int>(task);
        return value >= 0 && value < 4 ? static_cast<uint8_t>(value) : 3;
    }

    inline static bool s_enabled = true;
    inline static uint64_t s_enqueued = 0;
    inline static uint64_t s_edfSelections = 0;
    inline static uint64_t s_emergencySelections = 0;
    inline static uint64_t s_emergencyReceiveOpportunities = 0;
    inline static uint64_t s_predictiveReservedOpportunities = 0;
    inline static uint64_t s_aggregationBypass = 0;
    inline static uint64_t s_released = 0;
    inline static uint64_t s_delivered = 0;
    inline static uint64_t s_deadlineMet = 0;
    inline static uint64_t s_deadlineMissed = 0;
    inline static uint64_t s_pendingTransit = 0;
    inline static uint64_t s_sourceToCenterTotalUs = 0;
    inline static uint64_t s_sourceToCenterMaxUs = 0;
    inline static uint64_t s_centerQueueTotalUs = 0;
    inline static uint64_t s_centerQueueMaxUs = 0;
    inline static uint64_t s_downlinkAirTotalUs = 0;
    inline static uint64_t s_downlinkAirMaxUs = 0;
    inline static uint64_t s_endToEndTotalUs = 0;
    inline static uint64_t s_endToEndMaxUs = 0;
    inline static std::array<uint64_t, 4> s_emergencyReleasedByTask{};
    inline static std::array<uint64_t, 4> s_deliveredByTask{};
    inline static std::array<uint64_t, 4> s_missedByTask{};
};

} // namespace utc

#endif // DOWNLINK_DEADLINE_SCHEDULER_H
