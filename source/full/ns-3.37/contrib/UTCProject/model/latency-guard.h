#ifndef LATENCY_GUARD_H
#define LATENCY_GUARD_H

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>

#include "uav-common.h"
#include "utc-thresholds.h"

namespace utc {

/**
 * v18.1 端到端时延保护统计与判定。
 *
 * 决策仍由中心完成：中心根据终端上报的队列年龄和上报时间，投影当前
 * 最老包年龄并提高资源授权。终端只执行授权，并在包实际年龄达到保护
 * 门限时设置帧标记。标记后的帧可跳过MIMO/NOMA配对等待，但仍使用中心
 * 已下发的频段、信道、功率、MCS和严格时隙。
 */
class LatencyGuard {
public:
    static void Configure(bool enabled) { s_enabled = enabled; }
    static bool IsEnabled() { return s_enabled; }
    static void Reset()
    {
        s_centerUrgentCandidates = 0;
        s_centerUrgentGrants = 0;
        s_centerMaxProjectedAgeUs = 0;
        s_urgentResourceCandidates = 0;
        s_urgentResourceGranted = 0;
        s_urgentReconCandidates = 0;
        s_urgentReconGranted = 0;
        s_urgentControlDeferred = 0;
        s_urgentLaneSlotsExhausted = 0;
        s_urgentExtraSlotsGranted = 0;
        s_urgentWaitAgeTotalUs = 0;
        s_urgentWaitAgeMaxUs = 0;
        s_terminalProtectedFrames = 0;
        s_terminalProtectedAgeTotalUs = 0;
        s_terminalProtectedAgeMaxUs = 0;
        s_pairingBypassFrames = 0;
        s_mimoBypassFrames = 0;
        s_nomaBypassFrames = 0;
        s_protectedDelivered = 0;
        s_protectedDeadlineMet = 0;
        s_protectedDeadlineMissed = 0;
        s_protectedMaxLatencyUs = 0;
        s_centerUrgentByTask.fill(0);
        s_terminalProtectedByTask.fill(0);
        s_deliveredByTask.fill(0);
    }

    static uint64_t ProjectOldestAgeUs(uint32_t pendingPackets,
                                       uint64_t reportedAgeUs,
                                       uint64_t reportTimeUs,
                                       uint64_t currentTimeUs)
    {
        if (pendingPackets == 0) {
            return 0;
        }
        const uint64_t reportStalenessUs = currentTimeUs >= reportTimeUs
            ? currentTimeUs - reportTimeUs
            : 0;
        return reportedAgeUs + reportStalenessUs;
    }

    static bool IsUrgentAge(uint64_t ageUs)
    {
        return s_enabled &&
            ageUs >= UtcThresholds::LATENCY_GUARD_TRIGGER_US;
    }

    static bool ShouldBypassPairing(uint64_t ageUs)
    {
        return s_enabled &&
            ageUs >= UtcThresholds::LATENCY_GUARD_PAIRING_BYPASS_US;
    }

    static void RecordCenterUrgentCandidate(TaskType task,
                                            uint64_t projectedAgeUs,
                                            bool grantIssued)
    {
        if (!s_enabled) { return; }
        ++s_centerUrgentCandidates;
        s_centerMaxProjectedAgeUs = std::max(
            s_centerMaxProjectedAgeUs, projectedAgeUs);
        const uint8_t taskIndex = SafeTaskIndex(task);
        ++s_centerUrgentByTask[taskIndex];
        if (grantIssued) {
            ++s_centerUrgentGrants;
        }
    }

    // 记录“剩余资源阶段”的紧急候选实际服务结果。
    // urgentGranted 表示该候选最终获得了至少一个可执行时隙；
    // extraSlotsGranted 仅统计在紧急优先阶段追加的时隙，用来确认
    // deadline-aware 排序确实产生了资源效果。控制面未准入与 lane
    // 时隙不足分开计数，便于区分 >200 控制容量与无线资源瓶颈。
    static void RecordUrgentResourceOutcome(TaskType task,
                                            uint64_t projectedAgeUs,
                                            bool controlSelected,
                                            bool urgentGranted,
                                            uint8_t extraSlotsGranted,
                                            bool laneSlotsExhausted)
    {
        if (!s_enabled) { return; }
        ++s_urgentResourceCandidates;
        s_urgentWaitAgeTotalUs += projectedAgeUs;
        s_urgentWaitAgeMaxUs = std::max(
            s_urgentWaitAgeMaxUs, projectedAgeUs);

        const bool isRecon = task == TASK_RECONNAISSANCE;
        if (isRecon) {
            ++s_urgentReconCandidates;
        }
        if (urgentGranted) {
            ++s_urgentResourceGranted;
            if (isRecon) {
                ++s_urgentReconGranted;
            }
        }
        s_urgentExtraSlotsGranted += extraSlotsGranted;

        if (!controlSelected) {
            ++s_urgentControlDeferred;
        }
        if (laneSlotsExhausted) {
            ++s_urgentLaneSlotsExhausted;
        }
    }

    static void RecordTerminalProtected(TaskType task, uint64_t ageUs)
    {
        if (!s_enabled) { return; }
        ++s_terminalProtectedFrames;
        s_terminalProtectedAgeTotalUs += ageUs;
        s_terminalProtectedAgeMaxUs = std::max(
            s_terminalProtectedAgeMaxUs, ageUs);
        ++s_terminalProtectedByTask[SafeTaskIndex(task)];
    }

    static void RecordPairingBypass(bool mimoEnabled, bool nomaEnabled)
    {
        if (!s_enabled) { return; }
        ++s_pairingBypassFrames;
        if (mimoEnabled) {
            ++s_mimoBypassFrames;
        }
        if (nomaEnabled) {
            ++s_nomaBypassFrames;
        }
    }

    static void RecordDelivered(TaskType task,
                                bool protectedFrame,
                                uint64_t generationTimeUs,
                                uint64_t receiveTimeUs)
    {
        if (!s_enabled) { return; }
        if (!protectedFrame || receiveTimeUs < generationTimeUs) {
            return;
        }
        const uint64_t latencyUs = receiveTimeUs - generationTimeUs;
        ++s_protectedDelivered;
        ++s_deliveredByTask[SafeTaskIndex(task)];
        s_protectedMaxLatencyUs = std::max(
            s_protectedMaxLatencyUs, latencyUs);
        if (latencyUs <= UtcThresholds::END_TO_END_LATENCY_TARGET_US) {
            ++s_protectedDeadlineMet;
        }
        else {
            ++s_protectedDeadlineMissed;
        }
    }

    static void PrintStatistics()
    {
        const double grantRate = s_centerUrgentCandidates > 0
            ? 100.0 * static_cast<double>(s_centerUrgentGrants) /
                  static_cast<double>(s_centerUrgentCandidates)
            : 0.0;
        const double deadlineRate = s_protectedDelivered > 0
            ? 100.0 * static_cast<double>(s_protectedDeadlineMet) /
                  static_cast<double>(s_protectedDelivered)
            : 0.0;
        const double terminalProtectedAverageAgeMs =
            s_terminalProtectedFrames > 0
                ? static_cast<double>(s_terminalProtectedAgeTotalUs) /
                      static_cast<double>(s_terminalProtectedFrames) / 1000.0
                : 0.0;
        std::printf("\n==================== 剩余时延预算保护统计 ====================\n");
        std::printf("状态: %s\n", s_enabled ? "启用" : "禁用");
        std::printf("触发/配对旁路/端到端目标: %llu/%llu/%llu us\n",
                    static_cast<unsigned long long>(
                        UtcThresholds::LATENCY_GUARD_TRIGGER_US),
                    static_cast<unsigned long long>(
                        UtcThresholds::LATENCY_GUARD_PAIRING_BYPASS_US),
                    static_cast<unsigned long long>(
                        UtcThresholds::END_TO_END_LATENCY_TARGET_US));
        std::printf("中心紧急候选/已下发保护授权: %llu/%llu (%.2f%%)，最大投影队龄=%.3f ms\n",
                    static_cast<unsigned long long>(s_centerUrgentCandidates),
                    static_cast<unsigned long long>(s_centerUrgentGrants),
                    grantRate,
                    static_cast<double>(s_centerMaxProjectedAgeUs) / 1000.0);
        std::printf("中心紧急候选按任务: 侦察=%llu 监视=%llu 指控=%llu 普通=%llu\n",
                    static_cast<unsigned long long>(s_centerUrgentByTask[0]),
                    static_cast<unsigned long long>(s_centerUrgentByTask[1]),
                    static_cast<unsigned long long>(s_centerUrgentByTask[2]),
                    static_cast<unsigned long long>(s_centerUrgentByTask[3]));
        const double urgentWaitAgeAverageMs = s_urgentResourceCandidates > 0
            ? static_cast<double>(s_urgentWaitAgeTotalUs) /
                  static_cast<double>(s_urgentResourceCandidates) / 1000.0
            : 0.0;
        std::printf("[URGENT RESOURCE] candidates=%llu granted=%llu "
                    "reconCandidates=%llu reconGranted=%llu\n",
                    static_cast<unsigned long long>(s_urgentResourceCandidates),
                    static_cast<unsigned long long>(s_urgentResourceGranted),
                    static_cast<unsigned long long>(s_urgentReconCandidates),
                    static_cast<unsigned long long>(s_urgentReconGranted));
        std::printf("[URGENT RESOURCE] waitAgeMs average=%.3f max=%.3f "
                    "extraSlotsGranted=%llu\n",
                    urgentWaitAgeAverageMs,
                    static_cast<double>(s_urgentWaitAgeMaxUs) / 1000.0,
                    static_cast<unsigned long long>(s_urgentExtraSlotsGranted));
        std::printf("[URGENT RESOURCE] notServedReason "
                    "controlDeferred=%llu laneSlotsExhausted=%llu\n",
                    static_cast<unsigned long long>(s_urgentControlDeferred),
                    static_cast<unsigned long long>(s_urgentLaneSlotsExhausted));
        std::printf("终端保护标记帧: %llu（侦察=%llu 监视=%llu 指控=%llu 普通=%llu）\n",
                    static_cast<unsigned long long>(s_terminalProtectedFrames),
                    static_cast<unsigned long long>(s_terminalProtectedByTask[0]),
                    static_cast<unsigned long long>(s_terminalProtectedByTask[1]),
                    static_cast<unsigned long long>(s_terminalProtectedByTask[2]),
                    static_cast<unsigned long long>(s_terminalProtectedByTask[3]));
        std::printf("终端保护触发队龄: 平均=%.3f ms 最大=%.3f ms\n",
                    terminalProtectedAverageAgeMs,
                    static_cast<double>(s_terminalProtectedAgeMaxUs) / 1000.0);
        std::printf("跳过配对等待: %llu（MIMO=%llu NOMA=%llu）\n",
                    static_cast<unsigned long long>(s_pairingBypassFrames),
                    static_cast<unsigned long long>(s_mimoBypassFrames),
                    static_cast<unsigned long long>(s_nomaBypassFrames));
        std::printf("保护帧最终送达/按时/超时: %llu/%llu/%llu，按时率=%.2f%%，最大端到端=%.3f ms\n",
                    static_cast<unsigned long long>(s_protectedDelivered),
                    static_cast<unsigned long long>(s_protectedDeadlineMet),
                    static_cast<unsigned long long>(s_protectedDeadlineMissed),
                    deadlineRate,
                    static_cast<double>(s_protectedMaxLatencyUs) / 1000.0);
        std::printf("保护后送达按任务: 侦察=%llu 监视=%llu 指控=%llu 普通=%llu\n",
                    static_cast<unsigned long long>(s_deliveredByTask[0]),
                    static_cast<unsigned long long>(s_deliveredByTask[1]),
                    static_cast<unsigned long long>(s_deliveredByTask[2]),
                    static_cast<unsigned long long>(s_deliveredByTask[3]));
        std::printf("说明: 保护授权由中心根据显式队列遥测投影生成；终端不自行选择资源或路径。\n");
        std::printf("==============================================================\n");
    }

private:
    static uint8_t SafeTaskIndex(TaskType task)
    {
        const int value = static_cast<int>(task);
        return value >= 0 && value < 4 ? static_cast<uint8_t>(value) : 3;
    }

    inline static bool s_enabled = true;
    inline static uint64_t s_centerUrgentCandidates = 0;
    inline static uint64_t s_centerUrgentGrants = 0;
    inline static uint64_t s_centerMaxProjectedAgeUs = 0;
    inline static uint64_t s_urgentResourceCandidates = 0;
    inline static uint64_t s_urgentResourceGranted = 0;
    inline static uint64_t s_urgentReconCandidates = 0;
    inline static uint64_t s_urgentReconGranted = 0;
    inline static uint64_t s_urgentControlDeferred = 0;
    inline static uint64_t s_urgentLaneSlotsExhausted = 0;
    inline static uint64_t s_urgentExtraSlotsGranted = 0;
    inline static uint64_t s_urgentWaitAgeTotalUs = 0;
    inline static uint64_t s_urgentWaitAgeMaxUs = 0;
    inline static uint64_t s_terminalProtectedFrames = 0;
    inline static uint64_t s_terminalProtectedAgeTotalUs = 0;
    inline static uint64_t s_terminalProtectedAgeMaxUs = 0;
    inline static uint64_t s_pairingBypassFrames = 0;
    inline static uint64_t s_mimoBypassFrames = 0;
    inline static uint64_t s_nomaBypassFrames = 0;
    inline static uint64_t s_protectedDelivered = 0;
    inline static uint64_t s_protectedDeadlineMet = 0;
    inline static uint64_t s_protectedDeadlineMissed = 0;
    inline static uint64_t s_protectedMaxLatencyUs = 0;
    inline static std::array<uint64_t, 4> s_centerUrgentByTask{};
    inline static std::array<uint64_t, 4> s_terminalProtectedByTask{};
    inline static std::array<uint64_t, 4> s_deliveredByTask{};
};

} // namespace utc

#endif // LATENCY_GUARD_H
