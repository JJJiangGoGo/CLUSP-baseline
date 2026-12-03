#ifndef UTC_ANTI_JAM_RESOURCE_COORDINATOR_H
#define UTC_ANTI_JAM_RESOURCE_COORDINATOR_H

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>

#include "dsss-spreading.h"
#include "uav-common.h"
#include "utc-thresholds.h"

namespace utc {

/**
 * Center-side resource coordination used while DSSS protection is active.
 *
 * Critical traffic (command/surveillance) stays on the configured protected
 * resource and pays the DSSS chip-airtime cost.  Non-critical traffic is
 * temporarily moved to one of the remaining logical channels in the same
 * band.  This keeps the protected lane from accumulating unrelated packets
 * while preserving the strict star topology and center-owned addressing.
 */
class AntiJamResourceCoordinator {
public:
    struct Decision {
        uint8_t bandId = 0;
        uint8_t channelId = 0;
        bool migrated = false;
        bool protectedCritical = false;
    };

    static void Configure(bool enabled)
    {
        GetEnabled() = enabled;
        GetStats() = Stats{};
    }

    static bool IsEnabled()
    {
        return GetEnabled();
    }

    static Decision Resolve(uint64_t timeUs,
                            TaskType task,
                            uint16_t nodeId,
                            uint8_t originalBandId,
                            uint8_t originalChannelId,
                            bool downlink,
                            bool recordStatistics = true)
    {
        Decision decision;
        decision.bandId = std::min<uint8_t>(originalBandId, 2);
        decision.channelId = static_cast<uint8_t>(
            originalChannelId % UtcThresholds::MULTI_CHANNEL_COUNT);

        if (!GetEnabled() || !DsssSpreading::IsInterferenceScoped()) {
            return decision;
        }

        const bool adaptiveScope = DsssSpreading::IsAdaptiveDetectionScoped();
        const bool protectedScope = adaptiveScope
            ? DsssSpreading::IsDynamicProtectionActive(
                timeUs, nodeId, decision.bandId, decision.channelId)
            : (IsNodeInScope(nodeId) && IsCoordinationWindow(timeUs) &&
               decision.bandId == DsssSpreading::GetProtectedBandId() &&
               decision.channelId == DsssSpreading::GetProtectedChannelId());
        if (!protectedScope) {
            return decision;
        }

        const bool critical = task == TASK_COMMAND ||
                              task == TASK_SURVEILLANCE;
        Stats& stats = GetStats();
        if (critical) {
            decision.protectedCritical = true;
            if (recordStatistics) {
                ++stats.protectedCriticalFrames;
                ++stats.protectedByDirection[downlink ? 1 : 0];
                const uint8_t index = static_cast<uint8_t>(task);
                if (index < stats.protectedByTask.size()) {
                    ++stats.protectedByTask[index];
                }
            }
            return decision;
        }

        if (UtcThresholds::MULTI_CHANNEL_COUNT <= 1) {
            return decision;
        }

        const uint8_t protectedChannel = adaptiveScope
            ? decision.channelId
            : DsssSpreading::GetProtectedChannelId();
        const uint8_t alternatives = static_cast<uint8_t>(
            UtcThresholds::MULTI_CHANNEL_COUNT - 1);
        const uint64_t superframe = timeUs /
            std::max<uint64_t>(1, UtcThresholds::SCHED_SUPERFRAME_DURATION_US);
        const uint8_t offset = static_cast<uint8_t>(
            (static_cast<uint64_t>(nodeId) + superframe +
             (downlink ? 3u : 0u)) % alternatives);
        uint8_t candidate = static_cast<uint8_t>(
            (protectedChannel + 1u + offset) %
            UtcThresholds::MULTI_CHANNEL_COUNT);
        if (candidate == protectedChannel) {
            candidate = static_cast<uint8_t>(
                (candidate + 1u) % UtcThresholds::MULTI_CHANNEL_COUNT);
        }

        decision.channelId = candidate;
        decision.migrated = true;
        if (recordStatistics) {
            ++stats.migratedFrames;
            ++stats.migratedByDirection[downlink ? 1 : 0];
            const uint8_t index = static_cast<uint8_t>(task);
            if (index < stats.migratedByTask.size()) {
                ++stats.migratedByTask[index];
            }
            if (candidate < stats.migratedToChannel.size()) {
                ++stats.migratedToChannel[candidate];
            }
        }
        return decision;
    }

    static void RecordProtectedAirtime(uint64_t queueDelayUs,
                                       uint64_t airtimeUs,
                                       bool downlink)
    {
        if (!GetEnabled()) {
            return;
        }
        Stats& stats = GetStats();
        ++stats.protectedAirtimeFrames;
        stats.protectedQueueDelayUs += queueDelayUs;
        stats.protectedMaxQueueDelayUs = std::max(
            stats.protectedMaxQueueDelayUs, queueDelayUs);
        stats.protectedAirtimeUs += airtimeUs;
        ++stats.protectedAirtimeByDirection[downlink ? 1 : 0];
        if (queueDelayUs > UtcThresholds::DSSS_MAX_ACCEPTABLE_QUEUE_DELAY_US) {
            ++stats.protectedQueueDelayViolations;
        }
    }

    static void PrintStatistics()
    {
        const Stats& stats = GetStats();
        const double averageQueueUs = stats.protectedAirtimeFrames > 0
            ? static_cast<double>(stats.protectedQueueDelayUs) /
                  static_cast<double>(stats.protectedAirtimeFrames)
            : 0.0;
        std::printf("\n==================== 抗干扰资源联动统计 ====================\n");
        std::printf("状态: %s，迁移保护前后保护带=%llu us\n",
                    GetEnabled() ? "启用" : "禁用",
                    static_cast<unsigned long long>(
                        UtcThresholds::DSSS_RESOURCE_COORDINATION_GUARD_US));
        std::printf("非关键业务迁移: %llu（上行=%llu 下行=%llu）\n",
                    static_cast<unsigned long long>(stats.migratedFrames),
                    static_cast<unsigned long long>(stats.migratedByDirection[0]),
                    static_cast<unsigned long long>(stats.migratedByDirection[1]));
        std::printf("  按任务: 侦察=%llu 监视=%llu 指控=%llu 普通=%llu\n",
                    static_cast<unsigned long long>(stats.migratedByTask[0]),
                    static_cast<unsigned long long>(stats.migratedByTask[1]),
                    static_cast<unsigned long long>(stats.migratedByTask[2]),
                    static_cast<unsigned long long>(stats.migratedByTask[3]));
        std::printf("  迁移到信道:");
        for (uint8_t channel = 0;
             channel < UtcThresholds::MULTI_CHANNEL_COUNT;
             ++channel) {
            std::printf(" ch%u=%llu",
                        channel,
                        static_cast<unsigned long long>(
                            stats.migratedToChannel[channel]));
        }
        std::printf("\n");
        std::printf("关键业务留在DSSS保护资源: %llu（上行=%llu 下行=%llu）\n",
                    static_cast<unsigned long long>(
                        stats.protectedCriticalFrames),
                    static_cast<unsigned long long>(
                        stats.protectedByDirection[0]),
                    static_cast<unsigned long long>(
                        stats.protectedByDirection[1]));
        std::printf("  按任务: 监视=%llu 指控=%llu\n",
                    static_cast<unsigned long long>(stats.protectedByTask[1]),
                    static_cast<unsigned long long>(stats.protectedByTask[2]));
        std::printf("DSSS保护帧空口预留: 帧=%llu 空口=%llu us，排队平均/最大=%.3f/%llu us\n",
                    static_cast<unsigned long long>(stats.protectedAirtimeFrames),
                    static_cast<unsigned long long>(stats.protectedAirtimeUs),
                    averageQueueUs,
                    static_cast<unsigned long long>(
                        stats.protectedMaxQueueDelayUs));
        std::printf("DSSS保护帧排队超过%llu us: %llu\n",
                    static_cast<unsigned long long>(
                        UtcThresholds::DSSS_MAX_ACCEPTABLE_QUEUE_DELAY_US),
                    static_cast<unsigned long long>(
                        stats.protectedQueueDelayViolations));
        std::printf("============================================================\n");
    }

private:
    struct Stats {
        uint64_t migratedFrames = 0;
        std::array<uint64_t, 2> migratedByDirection{};
        std::array<uint64_t, 4> migratedByTask{};
        std::array<uint64_t, UtcThresholds::MULTI_CHANNEL_COUNT>
            migratedToChannel{};
        uint64_t protectedCriticalFrames = 0;
        std::array<uint64_t, 2> protectedByDirection{};
        std::array<uint64_t, 4> protectedByTask{};
        uint64_t protectedAirtimeFrames = 0;
        std::array<uint64_t, 2> protectedAirtimeByDirection{};
        uint64_t protectedQueueDelayUs = 0;
        uint64_t protectedMaxQueueDelayUs = 0;
        uint64_t protectedAirtimeUs = 0;
        uint64_t protectedQueueDelayViolations = 0;
    };

    static bool& GetEnabled()
    {
        static bool enabled = false;
        return enabled;
    }

    static Stats& GetStats()
    {
        static Stats stats;
        return stats;
    }

    static bool IsNodeInScope(uint16_t nodeId)
    {
        const uint16_t target = DsssSpreading::GetProtectedTargetNodeId();
        return target == 0 || nodeId == target;
    }

    static bool IsCoordinationWindow(uint64_t timeUs)
    {
        const uint64_t guard =
            UtcThresholds::DSSS_RESOURCE_COORDINATION_GUARD_US;
        const uint64_t start = DsssSpreading::GetProtectedStartUs();
        const uint64_t end = DsssSpreading::GetProtectedEndUs();
        const uint64_t guardedStart = start > guard ? start - guard : 0;
        const uint64_t guardedEnd = end > UINT64_MAX - guard
            ? UINT64_MAX
            : end + guard;
        return timeUs >= guardedStart && timeUs < guardedEnd;
    }
};

} // namespace utc

#endif // UTC_ANTI_JAM_RESOURCE_COORDINATOR_H
