#ifndef DUAL_SUPERCOMPUTING_FAILOVER_H
#define DUAL_SUPERCOMPUTING_FAILOVER_H

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <vector>

#include "flow-key-security.h"

namespace utc {

/**
 * @brief 双超算中心“单活 + 热备”切换管理器。
 *
 * 设计边界
 * --------
 * 1. 系统同时存在两个超算中心：Center-A（主）与 Center-B（备）。
 * 2. 任意时刻只能有一个中心处于 ACTIVE 状态，另一个必须处于 STANDBY。
 * 3. UAV 不执行主备选举，不根据本地 SNR/FER 自主选择中心；中心切换由本管理器
 *    代表的中心管理平面统一决定，然后由 UAV 只执行新的 active-center epoch。
 * 4. A/B 之间的心跳与状态同步被建模为独立的管理/同步平面，不占用 UAV 无线业务
 *    的 3×8 数据资源。这样可避免把“中心主备状态同步”错误地混入 UAV 星型业务面。
 * 5. 当前实现为 ns-3 系统级主备切换模型：两个超算中心在事件内核中作为两个
 *    管理实体存在；业务调度器状态通过热备镜像保持连续。它不宣称已经实现真实双机
 *    操作系统、真实 RDMA/数据库复制或硬件级双基站 RF 切换。
 *
 * 为什么使用 epoch
 * -----------------
 * 如果主中心 A 暂时失联，B 接管后 A 又恢复，二者可能同时认为自己是 ACTIVE。
 * 这就是 split-brain（双主）风险。为避免该问题，每次接管都递增 centerEpoch。
 * UAV 与恢复后的旧中心只接受更大的 epoch，因此旧中心不能重新抢占控制权。
 *
 * 切换时延定义
 * ------------
 * T_switch = T_backup_active - T_failover_trigger
 *
 * 其中 trigger 是连续严重干扰达到确认次数的时刻；backup_active 是 B 正式进入
 * ACTIVE 并向 UAV 发布新 epoch 的时刻。该统计是“中心切换补充指标”，不替代
 * 中已有的“资源重分配时间 <= 200 ms”指标。
 */
class DualSupercomputingFailover {
public:
    enum class Role : uint8_t {
        ACTIVE = 0,
        STANDBY = 1
    };

    struct Config {
        bool enabled = true;
        bool failoverEnabled = true;
        uint32_t severeConfirmations = 3;
        uint64_t heartbeatIntervalUs = 10000;
        uint64_t stateSyncIntervalUs = 10000;
        uint64_t takeoverDelayUs = 20000;
        uint64_t targetMaxSwitchUs = 200000;
    };

    struct Stats {
        uint64_t heartbeatSent = 0;
        uint64_t heartbeatReceived = 0;
        uint64_t stateSyncSent = 0;
        uint64_t stateSyncApplied = 0;
        uint64_t severeInterferenceSamples = 0;
        uint64_t failoverRequests = 0;
        uint64_t failoverSuccesses = 0;
        uint64_t failoverFailures = 0;
        uint64_t splitBrainConflicts = 0;
        uint64_t triggerTimeUs = 0;
        uint64_t backupActiveTimeUs = 0;
        uint64_t switchLatencyUs = 0;
        uint32_t uavsAtTrigger = 0;
        uint32_t uavsAfterSwitch = 0;
        uint32_t uavSwitchAcks = 0;
        uint64_t flowKeySnapshotsCaptured = 0;
        uint64_t flowKeySnapshotsApplied = 0;
        uint64_t flowKeyMetadataRecordsReplicated = 0;
        uint64_t flowKeySecretMaterialReplicated = 0;
    };

    static void Configure(const Config& config)
    {
        GetConfig() = config;
        GetConfig().severeConfirmations = std::max<uint32_t>(
            1, GetConfig().severeConfirmations);
        GetConfig().heartbeatIntervalUs = std::max<uint64_t>(
            1000, GetConfig().heartbeatIntervalUs);
        GetConfig().stateSyncIntervalUs = std::max<uint64_t>(
            1000, GetConfig().stateSyncIntervalUs);
        GetConfig().takeoverDelayUs = std::max<uint64_t>(
            1000, GetConfig().takeoverDelayUs);
        Reset();
    }

    static void Reset()
    {
        GetStats() = Stats{};
        GetActiveCenterIndex() = 0;   // 0 = Center-A
        GetCenterEpoch() = 1;
        GetPrimaryRole() = Role::ACTIVE;
        GetBackupRole() = Role::STANDBY;
        GetConsecutiveSevere() = 0;
        GetFailoverPending() = false;
        GetPendingCompleteUs() = 0;
        GetLastHeartbeatUs() = 0;
        GetLastStateSyncUs() = 0;
        GetBackupFlowKeyDirectory().Reset();
        GetLastFlowKeyRevision() = 0;
    }

    using FlowKeyCaptureCallback =
        std::function<FlowKeyReplicaDelta(uint64_t)>;
    using FlowKeyApplyCallback =
        std::function<void(const std::vector<CenterFlowKeyMetadata>&)>;

    static void ConfigureFlowKeyReplication(
        FlowKeyCaptureCallback capture,
        FlowKeyApplyCallback apply)
    {
        GetFlowKeyCaptureCallback() = std::move(capture);
        GetFlowKeyApplyCallback() = std::move(apply);
    }

    static bool IsEnabled()
    {
        return GetConfig().enabled;
    }

    static uint8_t ActiveCenterIndex()
    {
        return GetActiveCenterIndex();
    }

    static uint32_t CenterEpoch()
    {
        return GetCenterEpoch();
    }

    static const char* ActiveCenterName()
    {
        return GetActiveCenterIndex() == 0 ? "Center-A" : "Center-B";
    }

    static const Stats& GetStatistics()
    {
        return GetStats();
    }

    /**
     * @brief 每个超帧调用一次，推进主备心跳、状态同步与切换状态机。
     *
     * @param nowUs 当前仿真时间。
     * @param primarySevereInterference 当前活动主中心 A 是否处于“严重干扰”样本。
     * @param joinedUavs 当前已经接入的 UAV 数，用于记录切换前后业务连续性。
     * @return true 仅在本次调用中完成了 A->B 的角色切换。
     */
    static bool Tick(uint64_t nowUs,
                     bool primarySevereInterference,
                     uint32_t joinedUavs)
    {
        if (!GetConfig().enabled) {
            return false;
        }

        // 热备同步只发生在 A 仍为 ACTIVE、B 为 STANDBY 时。
        // 状态同步是“镜像调度状态”的系统级模型，不产生 UAV 无线数据帧。
        if (GetActiveCenterIndex() == 0) {
            if (nowUs >= GetLastHeartbeatUs() +
                         GetConfig().heartbeatIntervalUs) {
                ++GetStats().heartbeatSent;
                ++GetStats().heartbeatReceived;
                GetLastHeartbeatUs() = nowUs;
            }
            if (nowUs >= GetLastStateSyncUs() +
                         GetConfig().stateSyncIntervalUs) {
                ++GetStats().stateSyncSent;
                ++GetStats().stateSyncApplied;
                if (GetFlowKeyCaptureCallback()) {
                    const FlowKeyReplicaDelta delta =
                        GetFlowKeyCaptureCallback()(
                            GetLastFlowKeyRevision());
                    if (delta.revision > GetLastFlowKeyRevision()) {
                        GetBackupFlowKeyDirectory().ApplyReplicaDelta(delta);
                        GetLastFlowKeyRevision() = delta.revision;
                        ++GetStats().flowKeySnapshotsCaptured;
                        GetStats().flowKeyMetadataRecordsReplicated +=
                            delta.records.size() +
                            delta.removedFlowIds.size();
                        // CenterFlowKeyMetadata has no private key, shared
                        // secret, or final FlowKey fields by construction.
                        if (GetBackupFlowKeyDirectory()
                                .ContainsSecretMaterial()) {
                            ++GetStats().flowKeySecretMaterialReplicated;
                        }
                    }
                }
                GetLastStateSyncUs() = nowUs;
            }
        }

        // 只对 Primary/Center-A 的持续严重干扰做切换确认。
        // 单个瞬时异常不会直接触发 failover，避免中心在短时波动下频繁抖动。
        if (GetActiveCenterIndex() == 0 &&
            GetConfig().failoverEnabled &&
            !GetFailoverPending()) {
            if (primarySevereInterference) {
                ++GetStats().severeInterferenceSamples;
                ++GetConsecutiveSevere();
            }
            else {
                GetConsecutiveSevere() = 0;
            }

            if (GetConsecutiveSevere() >=
                GetConfig().severeConfirmations) {
                GetFailoverPending() = true;
                GetPendingCompleteUs() = nowUs + GetConfig().takeoverDelayUs;
                ++GetStats().failoverRequests;
                GetStats().triggerTimeUs = nowUs;
                GetStats().uavsAtTrigger = joinedUavs;
                std::printf(
                    "[双超算中心] Center-A 连续%u次严重干扰，触发主备切换；"
                    "epoch=%u，预计B在%.3f ms后接管。\n",
                    GetConsecutiveSevere(),
                    GetCenterEpoch(),
                    static_cast<double>(GetConfig().takeoverDelayUs) / 1000.0);
            }
        }

        if (GetFailoverPending() && nowUs >= GetPendingCompleteUs()) {
            // Restore only public/authorization FlowKey metadata to the new
            // active center. Endpoint secrets never enter this snapshot.
            if (GetFlowKeyApplyCallback()) {
                GetFlowKeyApplyCallback()(
                    GetBackupFlowKeyDirectory().BuildReplicaSnapshot());
                ++GetStats().flowKeySnapshotsApplied;
            }
            // 原子角色变更：先提升 epoch，再把 B 设为 ACTIVE，最后把 A 降为 STANDBY。
            // 由于整个顺序在同一事件中完成，不允许出现两个 ACTIVE 的可见状态。
            ++GetCenterEpoch();
            GetBackupRole() = Role::ACTIVE;
            GetPrimaryRole() = Role::STANDBY;
            GetActiveCenterIndex() = 1;
            GetFailoverPending() = false;
            ++GetStats().failoverSuccesses;
            GetStats().backupActiveTimeUs = nowUs;
            GetStats().switchLatencyUs =
                nowUs >= GetStats().triggerTimeUs
                    ? nowUs - GetStats().triggerTimeUs
                    : 0;
            GetStats().uavsAfterSwitch = joinedUavs;

            std::printf(
                "[双超算中心] Center-B 接管完成：ACTIVE=Center-B，epoch=%u，"
                "切换时延=%.3f ms。\n",
                GetCenterEpoch(),
                static_cast<double>(GetStats().switchLatencyUs) / 1000.0);
            return true;
        }
        return false;
    }

    static void RecordUavSwitchAcks(uint32_t count)
    {
        GetStats().uavSwitchAcks += count;
    }

    static void PrintStatistics()
    {
        const Stats& s = GetStats();
        const Config& c = GetConfig();
        std::printf("\n==================== 双超算中心主备统计 ====================\n");
        std::printf("状态: %s | 架构: Center-A主用 + Center-B热备 | 单活约束\n",
                    c.enabled ? "启用" : "禁用");
        std::printf("当前活动超算中心: %s | centerEpoch=%u\n",
                    ActiveCenterName(), CenterEpoch());
        std::printf("主备心跳发送/接收: %llu/%llu\n",
                    static_cast<unsigned long long>(s.heartbeatSent),
                    static_cast<unsigned long long>(s.heartbeatReceived));
        std::printf("状态同步发送/应用: %llu/%llu\n",
                    static_cast<unsigned long long>(s.stateSyncSent),
                    static_cast<unsigned long long>(s.stateSyncApplied));
        std::printf("中心严重干扰样本/切换请求/成功/失败: %llu/%llu/%llu/%llu\n",
                    static_cast<unsigned long long>(s.severeInterferenceSamples),
                    static_cast<unsigned long long>(s.failoverRequests),
                    static_cast<unsigned long long>(s.failoverSuccesses),
                    static_cast<unsigned long long>(s.failoverFailures));
        std::printf("双Active冲突次数: %llu\n",
                    static_cast<unsigned long long>(s.splitBrainConflicts));
        std::printf("FlowKey公开元数据快照捕获/接管应用: %llu/%llu | "
                    "累计记录=%llu | 密钥秘密复制=%llu\n",
                    static_cast<unsigned long long>(
                        s.flowKeySnapshotsCaptured),
                    static_cast<unsigned long long>(
                        s.flowKeySnapshotsApplied),
                    static_cast<unsigned long long>(
                        s.flowKeyMetadataRecordsReplicated),
                    static_cast<unsigned long long>(
                        s.flowKeySecretMaterialReplicated));
        if (s.failoverSuccesses > 0) {
            std::printf("切换触发/Backup生效: %.6f/%.6f s\n",
                        static_cast<double>(s.triggerTimeUs) / 1e6,
                        static_cast<double>(s.backupActiveTimeUs) / 1e6);
            std::printf("中心切换时延: %.3f ms | 补充目标<=%.1f ms: %s\n",
                        static_cast<double>(s.switchLatencyUs) / 1000.0,
                        static_cast<double>(c.targetMaxSwitchUs) / 1000.0,
                        s.switchLatencyUs <= c.targetMaxSwitchUs
                            ? "通过" : "未通过");
            std::printf("切换前/切换后已接入UAV: %u/%u | UAV切换执行确认: %u\n",
                        s.uavsAtTrigger,
                        s.uavsAfterSwitch,
                        s.uavSwitchAcks);
        }
        std::printf("说明: 本项为补充可靠性验证，不替代系统六项最终验收指标。\n");
        std::printf("============================================================\n");
    }

private:
    static Config& GetConfig() { static Config value; return value; }
    static Stats& GetStats() { static Stats value; return value; }
    static uint8_t& GetActiveCenterIndex() { static uint8_t value = 0; return value; }
    static uint32_t& GetCenterEpoch() { static uint32_t value = 1; return value; }
    static Role& GetPrimaryRole() { static Role value = Role::ACTIVE; return value; }
    static Role& GetBackupRole() { static Role value = Role::STANDBY; return value; }
    static uint32_t& GetConsecutiveSevere() { static uint32_t value = 0; return value; }
    static bool& GetFailoverPending() { static bool value = false; return value; }
    static uint64_t& GetPendingCompleteUs() { static uint64_t value = 0; return value; }
    static uint64_t& GetLastHeartbeatUs() { static uint64_t value = 0; return value; }
    static uint64_t& GetLastStateSyncUs() { static uint64_t value = 0; return value; }
    static FlowKeyCenterDirectory& GetBackupFlowKeyDirectory()
    {
        static FlowKeyCenterDirectory value;
        return value;
    }
    static uint64_t& GetLastFlowKeyRevision()
    {
        static uint64_t value = 0;
        return value;
    }
    static FlowKeyCaptureCallback& GetFlowKeyCaptureCallback()
    {
        static FlowKeyCaptureCallback value;
        return value;
    }
    static FlowKeyApplyCallback& GetFlowKeyApplyCallback()
    {
        static FlowKeyApplyCallback value;
        return value;
    }
};

} // namespace utc

#endif // DUAL_SUPERCOMPUTING_FAILOVER_H
