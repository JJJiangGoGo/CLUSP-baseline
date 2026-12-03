#include "resource-scheduler.h"
#include <algorithm>

namespace utc {
LaneAllocationResult LaneAllocator::Allocate(PriorityGroups& groups, bool reserveCritical) {
    constexpr uint16_t totalSlotsPerLane = UtcThresholds::SCHED_TOTAL_SLOTS;
    uint16_t remainingSlots = totalSlotsPerLane;
    bool laneResourceShortage = false;
    bool criticalMinimumUnmet = false;
    bool surveillanceMinimumUnmet = false;

    auto reserveMinimum =
        [&](std::vector<ScheduleCandidate>& group,
            bool& minimumUnmet) {
        for (auto& candidate : group) {
            // 未进入本超帧控制帧的节点不能占用本超帧业务时隙。
            // 它们由控制面公平轮转机制延后到后续超帧。
            if (!candidate.controlSelected) {
                candidate.allocatedSlots = 0;
                continue;
            }

            const uint8_t minimum = candidate.qos.minSlots;
            if (minimum == 0) {
                continue;
            }

            if (!minimumUnmet && remainingSlots >= minimum) {
                candidate.allocatedSlots = minimum;
                remainingSlots -= minimum;
            }
            else {
                minimumUnmet = true;
                laneResourceShortage = true;
                candidate.allocatedSlots = 0;
            }
        }
    };

    // 每个正交“频段×信道”资源通道都独立执行优先级预留。
    // v21消融开关关闭时，不预先锁定最低时隙，但仍保留中心
    // 的任务优先级排序，避免改变严格星型控制职责。
    if (reserveCritical) {
        reserveMinimum(groups[0], criticalMinimumUnmet);
        if (!criticalMinimumUnmet) {
            reserveMinimum(groups[1], surveillanceMinimumUnmet);
        }
        else {
            // 只有本超帧真正进入控制帧的监视节点才需要在本 lane
            // 继续检查最低资源。若该 lane 的监视候选全部被控制轮转
            // 延后，则不能把“未准入”误记成无线时隙不足。
            const bool hasSelectedSurveillance = std::any_of(
                groups[1].begin(),
                groups[1].end(),
                [](const ScheduleCandidate& candidate) {
                    return candidate.controlSelected;
                });
            if (hasSelectedSurveillance) {
                surveillanceMinimumUnmet = true;
                laneResourceShortage = true;
            }
        }
    }

    // 保持原始剩余资源顺序不变：
    // COMMAND -> SURVEILLANCE -> RECON -> IDLE。
    // 下面新增的 urgent 字段只做结果记账，不改变候选顺序、
    // desiredSlots、minimum reservation 或实际授予逻辑。
    auto allocateRemaining =
        [&](std::vector<ScheduleCandidate>& group) {
        for (auto& candidate : group) {
            if (!candidate.controlSelected) {
                candidate.allocatedSlots = 0;
                continue;
            }

            if (remainingSlots == 0) {
                if (candidate.desiredSlots >
                    candidate.allocatedSlots) {
                    laneResourceShortage = true;
                    if (candidate.latencyUrgent) {
                        candidate.urgentLaneSlotsExhausted = true;
                    }
                }
                continue;
            }

            const uint8_t needed =
                candidate.desiredSlots > candidate.allocatedSlots
                    ? static_cast<uint8_t>(
                          candidate.desiredSlots -
                          candidate.allocatedSlots)
                    : 0;
            const uint8_t granted = static_cast<uint8_t>(
                std::min<uint16_t>(needed, remainingSlots));
            candidate.allocatedSlots += granted;
            remainingSlots -= granted;
            if (candidate.latencyUrgent) {
                candidate.urgentExtraSlotsGranted =
                    static_cast<uint8_t>(
                        candidate.urgentExtraSlotsGranted + granted);
            }
            if (granted < needed) {
                laneResourceShortage = true;
                if (candidate.latencyUrgent) {
                    candidate.urgentLaneSlotsExhausted = true;
                }
            }
        }
    };

    if (!criticalMinimumUnmet &&
        !surveillanceMinimumUnmet) {
        allocateRemaining(groups[0]);
        allocateRemaining(groups[1]);
        allocateRemaining(groups[2]);
        allocateRemaining(groups[3]);
    }

    std::array<bool, totalSlotsPerLane> slotUsed{};

    auto assignDistributedSlots =
        [&](ScheduleCandidate& candidate) {
        if (candidate.allocatedSlots == 0) {
            return true;
        }
        const uint16_t stride = std::max<uint16_t>(
            1,
            totalSlotsPerLane / candidate.allocatedSlots);
        for (uint16_t base = 0; base < stride; ++base) {
            bool available = true;
            for (uint16_t index = 0;
                 index < candidate.allocatedSlots;
                 ++index) {
                const uint16_t slot = static_cast<uint16_t>(
                    base + index * stride);
                if (slot >= totalSlotsPerLane || slotUsed[slot]) {
                    available = false;
                    break;
                }
            }
            if (!available) {
                continue;
            }
            candidate.startSlot = static_cast<uint8_t>(base);
            candidate.distributedSlots = true;
            for (uint16_t index = 0;
                 index < candidate.allocatedSlots;
                 ++index) {
                slotUsed[base + index * stride] = true;
            }
            return true;
        }
        return false;
    };

    auto assignContiguousSlots =
        [&](ScheduleCandidate& candidate) {
        if (candidate.allocatedSlots == 0) {
            return true;
        }
        for (uint16_t start = 0;
             start + candidate.allocatedSlots <=
                 totalSlotsPerLane;
             ++start) {
            bool available = true;
            for (uint16_t offset = 0;
                 offset < candidate.allocatedSlots;
                 ++offset) {
                if (slotUsed[start + offset]) {
                    available = false;
                    break;
                }
            }
            if (!available) {
                continue;
            }
            candidate.startSlot = static_cast<uint8_t>(start);
            candidate.distributedSlots = false;
            for (uint16_t offset = 0;
                 offset < candidate.allocatedSlots;
                 ++offset) {
                slotUsed[start + offset] = true;
            }
            return true;
        }
        return false;
    };

    // 指控任务使用跨超帧均匀分布的严格优先时隙，
    // 使5ms周期产生的业务不必等到下一超帧。
    for (auto& candidate : groups[0]) {
        if (!candidate.controlSelected) {
            continue;
        }
        if (!assignDistributedSlots(candidate) &&
            !assignContiguousSlots(candidate)) {
            remainingSlots += candidate.allocatedSlots;
            candidate.allocatedSlots = 0;
            candidate.startSlot = 0xFF;
            if (candidate.latencyUrgent) {
                candidate.urgentExtraSlotsGranted = 0;
                candidate.urgentLaneSlotsExhausted = true;
            }
            criticalMinimumUnmet = true;
            laneResourceShortage = true;
        }
    }

    // 监视任务同样采用跨超帧均匀分布的时隙，避免动态调谐
    // 或短暂排队后错过整个连续窗口。若离散分配失败再退化为连续窗口。
    for (auto& candidate : groups[1]) {
        if (!candidate.controlSelected) {
            continue;
        }
        if (!assignDistributedSlots(candidate) &&
            !assignContiguousSlots(candidate)) {
            remainingSlots += candidate.allocatedSlots;
            candidate.allocatedSlots = 0;
            candidate.startSlot = 0xFF;
            if (candidate.latencyUrgent) {
                candidate.urgentExtraSlotsGranted = 0;
                candidate.urgentLaneSlotsExhausted = true;
            }
            surveillanceMinimumUnmet = true;
            laneResourceShortage = true;
        }
    }

    // 侦察与普通任务若拥有多个发送机会，也跨超帧均匀分布。
    // 这与业务生成周期匹配，避免连续窗口结束后新生成的数据
    // 被迫等待到下一超帧。单时隙任务仍使用连续分配。
    for (size_t groupIndex = 2;
         groupIndex < groups.size();
         ++groupIndex) {
        for (auto& candidate : groups[groupIndex]) {
            if (!candidate.controlSelected) {
                continue;
            }
            const bool assigned =
                candidate.allocatedSlots > 1
                    ? (assignDistributedSlots(candidate) ||
                       assignContiguousSlots(candidate))
                    : assignContiguousSlots(candidate);
            if (!assigned) {
                remainingSlots += candidate.allocatedSlots;
                candidate.allocatedSlots = 0;
                candidate.startSlot = 0xFF;
                if (candidate.latencyUrgent) {
                    candidate.urgentExtraSlotsGranted = 0;
                    candidate.urgentLaneSlotsExhausted = true;
                }
                laneResourceShortage = true;
            }
        }
    }

    return {remainingSlots, laneResourceShortage, criticalMinimumUnmet, surveillanceMinimumUnmet};
}
}
