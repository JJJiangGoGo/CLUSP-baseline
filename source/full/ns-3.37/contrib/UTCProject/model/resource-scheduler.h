#ifndef UTC_RESOURCE_SCHEDULER_H
#define UTC_RESOURCE_SCHEDULER_H
#include "uav-common.h"
#include <array>
#include <vector>

namespace utc {
struct ScheduleCandidate {
    uint16_t nodeId;
    TaskType task;
    TaskQosRequirement qos;
    double score;
    uint8_t desiredSlots;
    uint8_t allocatedSlots;
    uint8_t startSlot;
    uint8_t mcs;
    uint8_t minimumPower;
    uint8_t resourceClass;
    uint8_t bandId;
    uint8_t channelId;
    uint16_t laneId;

    // 控制面轮转准入标志。
    //
    // 对于 >200 UAV 场景，单个 UnifiedFrame 的控制域仍然最多只能
    // 携带 200 条命令。candidate 是否进入本超帧的控制帧由中心统一
    // 决定。未入选节点不会在本超帧占用业务时隙，其 m_waitTime 会递增，
    // 下一超帧将因“等待老化 + 轮转游标”获得更高准入机会。
    //
    // 该标志只解决“单帧控制命令容量”问题；真正的频段×信道时隙不足
    // 仍由 laneResourceShortage 单独统计，不能把两种瓶颈混为一谈。
    bool controlSelected;

    bool distributedSlots;
    bool latencyUrgent;
    uint64_t projectedOldestAgeUs;

    // 仅用于时延保护诊断，不参与资源优先级或调度决策。
    // urgentExtraSlotsGranted 记录在原任务顺序的剩余资源阶段
    // 实际追加给紧急候选的时隙数；urgentLaneSlotsExhausted
    // 区分 lane 时隙不足与 >200 控制面未准入。
    uint8_t urgentExtraSlotsGranted;
    bool urgentLaneSlotsExhausted;
};

using PriorityGroups = std::array<std::vector<ScheduleCandidate>, 4>;
struct LaneAllocationResult {
    uint16_t remainingSlots;
    bool resourceShortage, criticalMinimumUnmet, surveillanceMinimumUnmet;
};
// Pure resource policy. No radio, security, metrics, controller state or clock.
class LaneAllocator {
public:
    static LaneAllocationResult Allocate(PriorityGroups& groups, bool reserveCritical);
};
}
#endif
