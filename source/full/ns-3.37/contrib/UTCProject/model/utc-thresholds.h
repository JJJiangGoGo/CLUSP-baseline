#ifndef UTC_THRESHOLDS_H
#define UTC_THRESHOLDS_H

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <string>
#include "buffer-config.h"

namespace utc {

//==============================================================================
// UTC 系统统一配置与判决门限
//
// 说明：
// 1. 只保存跨模块使用、会影响协议行为或指标判定的参数。
// 2. 帧尺寸等纯缓冲区容量继续放在 buffer-config.h。
// 3. 命令行参数仍可覆盖仿真默认值。
//==============================================================================
struct UtcThresholds {

    // -------------------------------------------------------------------------
    // 仿真默认配置
    // -------------------------------------------------------------------------
    // 协议接入/集中管理上限。
    //
    // 系统采用 >200 UAV 的跨超帧控制命令公平轮转：
    // - 单个 UnifiedFrame 最多携带 200 条紧凑 Command，不修改 cmdCount(uint8_t)；
    // - 指控任务优先进入控制帧；
    // - 其余节点通过等待时间老化 + QoS优先级 + m_controlCursor 环形游标轮转；
    // - 未在本帧准入的节点不占用本帧业务时隙，而是在后续超帧继续获得授权；
    // - 控制轮转延后与真实 lane/slot 资源不足分别统计。
    //
    // 因此 MAX_UAV_NODES=400 表示协议接入/集中管理规模上限，不表示在当前
    // 业务负载下 400 UAV 必然满足吞吐/时延/完成率等稳定性能指标。
    static constexpr uint32_t MAX_UAV_NODES = 400;
    static constexpr double DEFAULT_SIM_TIME_S = 10.0;
    static constexpr double DEFAULT_PHY_FRAME_ERROR_RATE = 0.01;
    static constexpr double DEFAULT_CENTER_TRAFFIC_RATIO = 0.30;
    static constexpr uint32_t DEFAULT_RANDOM_SEED = 12345;

    static constexpr double DEFAULT_UPLINK_RATE_MBPS = 240.0;
    static constexpr double DEFAULT_DOWNLINK_RATE_MBPS = 320.0;
    static constexpr double DEFAULT_CONTROL_RATE_MBPS = 5000.0;
    static constexpr uint64_t DEFAULT_CENTER_PROCESSING_DELAY_US = 20;
    static constexpr uint64_t DEFAULT_UAV_PROCESSING_DELAY_US = 10;

    static constexpr uint64_t PERIODIC_PRINT_INTERVAL_US = 500000;
    static constexpr uint64_t FIRST_PERIODIC_PRINT_US = 100000;
    static constexpr uint64_t TASK_SWITCH_TEST_TIME_US = 1000050;
    static constexpr uint64_t LOAD_SURGE_TEST_TIME_US = 5000050;
    static constexpr uint64_t EVENT_DRAIN_TIME_US = 10000;
    static constexpr uint64_t FIRST_UAV_TIMER_OFFSET_US = 20;

    // CRC调试只打印前若干次失败，最终统计仍记录全部失败。
    static constexpr uint32_t CRC_DEBUG_FAILURE_PRINT_LIMIT = 10;

    // 旧32-bit群组会话密钥/WES权重常量已删除。
    // 业务层仅保留明文结构magic；真实安全材料由预烧录Profile、
    // HMAC/HKDF和运行期Relay Traffic Key管理。
    static constexpr uint32_t BUSINESS_PAYLOAD_MAGIC = 0x55544331u; // "UTC1"

    // -------------------------------------------------------------------------
    // 事件信道、多频段、多信道和 MIMO 默认配置
    // -------------------------------------------------------------------------
    static constexpr uint8_t MULTI_CHANNEL_COUNT = 8;
    static constexpr double MULTI_CHANNEL_BASE_FREQUENCY_MHZ = 2400.0;
    static constexpr double MULTI_CHANNEL_BANDWIDTH_MHZ = 20.0;
    static constexpr uint16_t MIMO_ANTENNA_COUNT = 64;
    static constexpr uint16_t MIMO_BEAM_COUNT = 8;

    // 多频段物理参数与选择评分。
    static constexpr double SUB6_CENTER_FREQUENCY_GHZ = 2.4;
    static constexpr double SUB6_BANDWIDTH_MHZ = 20.0;
    static constexpr double SUB6_COVERAGE_KM = 5.0;
    static constexpr double SUB6_PATH_LOSS_EXPONENT = 3.5;
    static constexpr double SUB6_MAX_TX_POWER_DBM = 23.0;

    static constexpr double MMWAVE_CENTER_FREQUENCY_GHZ = 28.0;
    static constexpr double MMWAVE_BANDWIDTH_MHZ = 400.0;
    static constexpr double MMWAVE_COVERAGE_KM = 0.8;
    static constexpr double MMWAVE_PATH_LOSS_EXPONENT = 4.5;
    static constexpr double MMWAVE_MAX_TX_POWER_DBM = 30.0;

    static constexpr double THZ_CENTER_FREQUENCY_GHZ = 100.0;
    static constexpr double THZ_BANDWIDTH_MHZ = 2000.0;
    static constexpr double THZ_COVERAGE_KM = 0.1;
    static constexpr double THZ_PATH_LOSS_EXPONENT = 5.5;
    static constexpr double THZ_MAX_TX_POWER_DBM = 20.0;

    // Band-selection utilities are each normalized to [0, 1].  The physical
    // per-channel bandwidths above remain unchanged; only the selector uses a
    // logarithmic utility so 20/400/2000 MHz do not become 1/20/100 scores.
    static constexpr double BAND_SELECTION_BANDWIDTH_REFERENCE_MHZ = 20.0;
    static constexpr double BAND_SELECTION_SNR_MIN_DB = 0.0;
    static constexpr double BAND_SELECTION_SNR_REFERENCE_DB = 30.0;
    static constexpr double BAND_SELECTION_CAPACITY_WEIGHT = 0.40;
    static constexpr double BAND_SELECTION_SNR_WEIGHT = 0.35;
    static constexpr double BAND_SELECTION_COVERAGE_WEIGHT = 0.25;
    // Soft congestion cost based on the currently assigned node share.  This
    // is deliberately not a quota and never makes a band unavailable.
    static constexpr double BAND_SELECTION_LOAD_PENALTY_WEIGHT = 0.35;
    // A measured current-band SNR can calibrate the common link-budget bias,
    // but one transient sample must not shift every candidate without bound.
    static constexpr double BAND_SELECTION_SNR_RESIDUAL_LIMIT_DB = 12.0;
    static constexpr double BANDWIDTH_TO_RATE_FACTOR = 5.0;

    // 正常频段选择使用滞回、连续确认和最小驻留时间；自愈强制回退
    // Sub-6GHz时可绕过这些限制。
    static constexpr double BAND_SWITCH_SCORE_HYSTERESIS = 0.08;
    static constexpr uint8_t BAND_SWITCH_CONFIRM_COUNT = 3;
    static constexpr uint64_t BAND_MIN_DWELL_TIME_US = 200000;
    static constexpr uint64_t BAND_SWITCH_PAUSE_US = 100;

    // Massive-MIMO简化增益模型。
    static constexpr double MIMO_ALIGNMENT_MIN_FACTOR = 0.7;
    static constexpr double MIMO_ALIGNMENT_RANDOM_RANGE = 0.3;
    static constexpr double MIMO_ISOLATION_SEPARATION_FACTOR = 2.0;
    static constexpr double MIMO_MAX_ISOLATION_DB = 30.0;

    // v18 两流上行MU-MIMO空间复用。
    static constexpr bool MIMO_SPATIAL_ENABLED_DEFAULT = false;
    static constexpr uint64_t MIMO_PAIR_WINDOW_US = 50;
    static constexpr double MIMO_MIN_ISOLATION_DB = 6.0;
    static constexpr double MIMO_RESIDUAL_INTER_STREAM_FACTOR = 0.10;
    static constexpr double MIMO_DETERMINISTIC_CHANNEL_VARIATION_DB = 0.8;
    static constexpr uint8_t MIMO_MAX_SPATIAL_STREAMS = 2;
    static constexpr double MIMO_RICIAN_K_DB = 8.0;
    static constexpr uint8_t MIMO_NLOS_PATH_COUNT = 3;
    static constexpr double MIMO_ELEMENT_SPACING_WAVELENGTH = 0.5;
    static constexpr double MIMO_CHANNEL_ESTIMATION_ERROR_FACTOR = 0.03;
    static constexpr double MIMO_MAX_CONDITION_NUMBER = 80.0;
    static constexpr double MIMO_MIN_GRAM_DETERMINANT = 1e-8;

    // NOMA简化功率分配与容量模型。

    // v17 功率域上行NOMA与非理想SIC。
    static constexpr bool NOMA_ENABLED_DEFAULT = false;
    static constexpr uint64_t NOMA_PAIR_WINDOW_US = 50;
    static constexpr double NOMA_MIN_RECEIVED_POWER_GAP_DB = 5.0;
    static constexpr double NOMA_RESIDUAL_SIC_FACTOR = 0.05;
    static constexpr double NOMA_DETERMINISTIC_FADING_DB = 1.0;
    static constexpr double NOMA_MCS0_REQUIRED_SINR_DB = -2.0;
    static constexpr double NOMA_MCS1_REQUIRED_SINR_DB = 0.0;
    static constexpr double NOMA_MCS2_REQUIRED_SINR_DB = 2.0;
    static constexpr double NOMA_MCS3_REQUIRED_SINR_DB = 4.0;

    // Legacy-only deterministic distance buckets.  New scenario execution
    // reads UavPositionModel; these constants remain solely for
    // --distanceModel legacy_buckets and compatibility helpers.
    // Compatibility constants only. Normal scenarios read UavPositionModel;
    // this bucket function is retained for legacy_buckets reproduction.
    static constexpr uint16_t NODE_DISTANCE_PATTERN = 10;
    static constexpr uint16_t THZ_DISTANCE_BUCKETS = 2;
    static constexpr uint16_t MMWAVE_DISTANCE_BUCKETS = 6;
    static constexpr double THZ_TEST_DISTANCE_KM = 0.05;
    static constexpr double MMWAVE_TEST_DISTANCE_KM = 0.40;
    static constexpr double SUB6_TEST_DISTANCE_KM = 1.20;
    static constexpr double CENTER_BROADCAST_DISTANCE_KM = 1.80;

    static constexpr double GetNodeDistanceKm(uint16_t nodeId) {
        if (nodeId == 0) {
            return CENTER_BROADCAST_DISTANCE_KM;
        }
        const uint16_t bucket = static_cast<uint16_t>(
            (nodeId - 1) % NODE_DISTANCE_PATTERN);
        return bucket < THZ_DISTANCE_BUCKETS
            ? THZ_TEST_DISTANCE_KM
            : (bucket < MMWAVE_DISTANCE_BUCKETS
                ? MMWAVE_TEST_DISTANCE_KM
                : SUB6_TEST_DISTANCE_KM);
    }
    static constexpr double SPEED_OF_LIGHT_MPS = 299792458.0;

    static constexpr uint32_t PHY_ERROR_MIN_FRAME_BYTES = 20;
    static constexpr uint8_t PHY_ERROR_MIN_BIT_FLIPS = 1;
    static constexpr uint8_t PHY_ERROR_MAX_BIT_FLIPS = 3;

    // -------------------------------------------------------------------------
    // DSSS抗干扰（系统级处理增益 + 空口码片开销）
    // -------------------------------------------------------------------------
    static constexpr uint16_t DSSS_DEFAULT_SPREADING_FACTOR = 8;
    static constexpr uint16_t DSSS_MAX_SPREADING_FACTOR = 64;
    static constexpr double DSSS_MIN_INFORMATION_RATE_MBPS = 1.0;
    // 中心抗干扰资源联动：在干扰窗口前后提前清空/恢复受保护资源。
    static constexpr uint64_t DSSS_RESOURCE_COORDINATION_GUARD_US = 5000;
    static constexpr uint64_t DSSS_MAX_ACCEPTABLE_QUEUE_DELAY_US = 100000;

    // -------------------------------------------------------------------------
    // 技术指标判定值
    // -------------------------------------------------------------------------
    static constexpr double DEPLOYMENT_TARGET_MS = 1800000.0;
    static constexpr double END_TO_END_LATENCY_TARGET_MS = 100.0;
    static constexpr uint64_t END_TO_END_LATENCY_TARGET_US = 100000;

    // 剩余时延预算保护。FlowKey 控制面与中心透明转发会占用少量真实
    // 端到端预算，因此最老包达到75ms时提前提高资源，达到80ms时
    // 保护帧不再等待MIMO/NOMA配对窗口，给100ms目标保留转发余量。
    static constexpr uint64_t LATENCY_GUARD_TRIGGER_US = 75000;
    static constexpr uint64_t LATENCY_GUARD_PAIRING_BYPASS_US = 80000;
    static constexpr uint8_t LATENCY_GUARD_MIN_SLOTS = 6;
    static constexpr uint8_t LATENCY_GUARD_EXTRA_SLOTS = 3;
    static constexpr double LATENCY_GUARD_SCORE_BOOST = 10000.0;
    static constexpr double SCHEDULING_RESPONSE_TARGET_MS = 200.0;
    static constexpr double THROUGHPUT_TARGET_MBPS = 100.0;

    // -------------------------------------------------------------------------
    // UAV 接入和业务生成
    // -------------------------------------------------------------------------
    static constexpr uint64_t ACCESS_RETRY_INTERVAL_US = 1000000;
    static constexpr uint32_t ACCESS_RETRY_MAX = 5;
    // Spectrum控制帧在超帧边界发送。接入请求放在控制帧结束后的
    // 独立接入窗口，避免HalfDuplexIdealPhy收发冲突；重试保持同一相位。
    static constexpr uint64_t ACCESS_BEACON_GUARD_US = 500;
    static constexpr uint64_t ACCESS_INITIAL_DELAY_US =
        100000 + ACCESS_BEACON_GUARD_US;
    static constexpr uint64_t ACCESS_START_STEP_US = 20000;

    // 四类任务的基础业务生成周期。负载倍率大于 1 时周期按比例缩短。
    static constexpr uint64_t TRAFFIC_INTERVAL_RECON_US = 2000;
    static constexpr uint64_t TRAFFIC_INTERVAL_SURVEILLANCE_US = 4000;
    static constexpr uint64_t TRAFFIC_INTERVAL_COMMAND_US = 5000;
    static constexpr uint64_t TRAFFIC_INTERVAL_IDLE_US = 10000;

    // v14 终端队列遥测：状态变化时快速上报，静默期保留低频心跳。
    static constexpr uint64_t QUEUE_STATUS_MIN_INTERVAL_US = 25000;
    static constexpr uint64_t QUEUE_STATUS_HEARTBEAT_US = 250000;
    static constexpr uint32_t QUEUE_STATUS_MIN_PACKET_DELTA = 4;
    static constexpr uint64_t QUEUE_STATUS_AGE_ALERT_US = 20000;
    static constexpr uint32_t TRAFFIC_QUEUE_MAX_PACKETS = 4096;
    static constexpr uint32_t TRAFFIC_GENERATION_BURST_CAP = 64;
    static constexpr double LOAD_SURGE_MULTIPLIER = 3.0;
    static constexpr uint32_t LOAD_SURGE_FIXED_NODE_COUNT = 50;

    // 按需端到端FlowKey。握手控制帧使用现有SessionKey逐跳认证；
    // 业务密钥仅保存在两个端UAV。生命周期结束必须重新执行ECDH，禁止
    // 回退到旧RelayTrafficKey。
    static constexpr uint64_t FLOW_KEY_HANDSHAKE_TIMEOUT_US = 250000;
    static constexpr uint64_t FLOW_KEY_LIFETIME_US = 120000000;
    static constexpr uint64_t FLOW_KEY_MAINTENANCE_INTERVAL_US = 100000;
    // Keep terminal public metadata briefly for audit/replay diagnostics,
    // then erase endpoint state and replicate the deletion to the standby.
    static constexpr uint64_t FLOW_KEY_TERMINAL_RETENTION_US = 5000000;

    // SessionKey traffic uses timestamp(64) || sequence(32) as its ChaCha20
    // nonce.  The bounded authenticated timestamp keeps packets from an old
    // 32-bit sequence cycle from being replayed after a legitimate wrap.
    static constexpr uint64_t SESSION_TRAFFIC_MAX_AGE_US = 1000000;
    static constexpr uint64_t SESSION_TRAFFIC_MAX_FUTURE_SKEW_US = 100000;

    // -------------------------------------------------------------------------
    // 任务 QoS 需求
    // -------------------------------------------------------------------------
    static constexpr double QOS_RECON_MIN_BANDWIDTH_MBPS = 50.0;
    static constexpr double QOS_RECON_MAX_LATENCY_MS = 100.0;
    static constexpr uint8_t QOS_RECON_PRIORITY = 2;
    static constexpr uint8_t QOS_RECON_MIN_MCS = 2;
    static constexpr uint8_t QOS_RECON_MIN_POWER = 0;
    static constexpr uint8_t QOS_RECON_MIN_SLOTS = 0;

    static constexpr double QOS_SURVEILLANCE_MIN_BANDWIDTH_MBPS = 10.0;
    static constexpr double QOS_SURVEILLANCE_MAX_LATENCY_MS = 100.0;
    static constexpr uint8_t QOS_SURVEILLANCE_PRIORITY = 1;
    static constexpr uint8_t QOS_SURVEILLANCE_MIN_MCS = 1;
    static constexpr uint8_t QOS_SURVEILLANCE_MIN_POWER = 1;
    static constexpr uint8_t QOS_SURVEILLANCE_MIN_SLOTS = 4;

    static constexpr double QOS_COMMAND_MIN_BANDWIDTH_MBPS = 2.0;
    static constexpr double QOS_COMMAND_MAX_LATENCY_MS = 20.0;
    static constexpr uint8_t QOS_COMMAND_PRIORITY = 0;
    static constexpr uint8_t QOS_COMMAND_MIN_MCS = 0;
    static constexpr uint8_t QOS_COMMAND_MIN_POWER = 2;
    static constexpr uint8_t QOS_COMMAND_MIN_SLOTS = 2;

    static constexpr double QOS_IDLE_MIN_BANDWIDTH_MBPS = 0.5;
    static constexpr double QOS_IDLE_MAX_LATENCY_MS = 500.0;
    static constexpr uint8_t QOS_IDLE_PRIORITY = 3;
    static constexpr uint8_t QOS_IDLE_MIN_MCS = 0;
    static constexpr uint8_t QOS_IDLE_MIN_POWER = 0;
    static constexpr uint8_t QOS_IDLE_MIN_SLOTS = 0;

    // -------------------------------------------------------------------------
    // 链路状态和任务切换判决
    // -------------------------------------------------------------------------
    static constexpr double SNR_GOOD = 20.0;
    static constexpr double TASK_SWITCH_BAD_SNR_DB = 10.0;
    static constexpr double TASK_SWITCH_BAD_FER_PERCENT = 15.0;
    static constexpr double TASK_SWITCH_RECOVER_SNR_DB = 16.0;
    static constexpr double TASK_SWITCH_RECOVER_FER_PERCENT = 8.0;
    static constexpr uint64_t MIN_TASK_HOLD_TIME_US = 3000000;
    static constexpr uint64_t TASK_COMMAND_RETRY_INTERVAL_US = 50000;

    // -------------------------------------------------------------------------
    // 动态功率
    // -------------------------------------------------------------------------
    static constexpr double POWER_UP_THRESHOLD = 8.0;
    static constexpr double POWER_DOWN_THRESHOLD = 20.0;
    static constexpr uint32_t POWER_T_LOW_MS = 200;
    static constexpr uint32_t POWER_T_HIGH_MS = 500;

    // -------------------------------------------------------------------------
    // MCS 选择（回到已验收的 v21.8 行为）
    // -------------------------------------------------------------------------
    static constexpr double MCS_LEVEL3_THRESHOLD_DB = 25.0;
    static constexpr double MCS_LEVEL2_THRESHOLD_DB = 18.0;
    static constexpr double MCS_LEVEL1_THRESHOLD_DB = 10.0;

    // -------------------------------------------------------------------------
    // 频段切换和链路监控
    // -------------------------------------------------------------------------
    static constexpr double LINK_MONITOR_LOW_SNR_DB = 10.0;
    static constexpr double LINK_MONITOR_RECOVERY_SNR_DB = 20.0;
    static constexpr double LINK_MONITOR_TREND_THRESHOLD = -0.5;
    static constexpr double LINK_MONITOR_TREND_GUARD_SNR_DB = 18.0;
    static constexpr double LINK_MONITOR_TREND_COMPENSATION_DB = 5.0;
    static constexpr double LINK_MONITOR_HIGH_FER_PERCENT = 10.0;
    static constexpr uint32_t LINK_MONITOR_MIN_SAMPLES = 5;
    static constexpr uint32_t LINK_MONITOR_AVERAGE_SAMPLES = 10;
    // 信道监控日志仅在状态变化或低SNR持续500ms时输出。
    static constexpr uint64_t LINK_MONITOR_LOG_INTERVAL_US = 500000;
    static constexpr double LINK_MONITOR_LOG_RECOVERY_SNR_DB = 12.0;

    // -------------------------------------------------------------------------
    // 自愈
    // -------------------------------------------------------------------------
    static constexpr double SELF_HEAL_RECOVERY_SNR_DB = 15.0;
    static constexpr double SELF_HEAL_RECOVERY_FER_PERCENT = 5.0;
    static constexpr double SELF_HEAL_RECOVERY_TREND = -0.5;
    static constexpr uint8_t SELF_HEAL_CONFIRM_COUNT = 3;

    // -------------------------------------------------------------------------
    // 规则式干扰检测
    // -------------------------------------------------------------------------
    static constexpr uint32_t INTERFERENCE_HISTORY_SAMPLES = 10;
    static constexpr double INTERFERENCE_SCORE_SNR_REFERENCE_DB = 15.0;
    static constexpr double INTERFERENCE_SCORE_SNR_WEIGHT = 5.0;
    static constexpr double INTERFERENCE_SCORE_FER_WEIGHT = 2.0;
    static constexpr double INTERFERENCE_SCORE_TREND_WEIGHT = 6.0;
    static constexpr double INTERFERENCE_HIGH_RSSI_DB = 75.0;
    static constexpr double INTERFERENCE_LOW_SNR_DB = 12.0;
    static constexpr double INTERFERENCE_RSSI_SNR_SCORE = 25.0;
    static constexpr double INTERFERENCE_PULSE_LATEST_FER_PERCENT = 20.0;
    static constexpr double INTERFERENCE_PULSE_AVERAGE_FER_PERCENT = 15.0;
    static constexpr double INTERFERENCE_WIDEBAND_SNR_DB = 10.0;
    static constexpr double INTERFERENCE_WIDEBAND_FER_PERCENT = 10.0;
    static constexpr double INTERFERENCE_NARROWBAND_FER_PERCENT = 8.0;
    static constexpr double INTERFERENCE_SWEEP_TREND = -2.0;
    static constexpr double INTERFERENCE_SWEEP_FER_PERCENT = 8.0;
    static constexpr double INTERFERENCE_DETECTION_SCORE = 40.0;
    static constexpr double INTERFERENCE_MEDIUM_SCORE = 50.0;
    static constexpr double INTERFERENCE_HIGH_SCORE = 70.0;

    // 干扰发生后的资源补偿。
    static constexpr uint8_t INTERFERENCE_HIGH_MCS = 0;
    static constexpr uint8_t INTERFERENCE_MEDIUM_MAX_MCS = 1;
    static constexpr uint8_t INTERFERENCE_LOW_MAX_MCS = 2;
    static constexpr uint8_t INTERFERENCE_HIGH_SLOT_COMPENSATION = 2;
    static constexpr uint8_t INTERFERENCE_MEDIUM_SLOT_COMPENSATION = 1;
    static constexpr uint8_t INTERFERENCE_LOW_SLOT_COMPENSATION = 1;
    static constexpr uint8_t INTERFERENCE_HIGH_MIN_POWER = 2;
    static constexpr uint8_t INTERFERENCE_MEDIUM_MIN_POWER = 2;
    static constexpr uint8_t INTERFERENCE_LOW_MIN_POWER = 1;

    // -------------------------------------------------------------------------
    // 编码和重复码自适应
    // -------------------------------------------------------------------------
    static constexpr double CODING_MCS_HIGH_SNR_DB = 20.0;
    static constexpr double CODING_MCS_MEDIUM_SNR_DB = 10.0;
    static constexpr double CODING_POWER_DOWN_SNR_DB = 25.0;
    static constexpr double CODING_POWER_UP_SNR_DB = 8.0;
    static constexpr double CODING_EWMA_ALPHA = 0.3;

    // -------------------------------------------------------------------------
    // FER
    // -------------------------------------------------------------------------

    // -------------------------------------------------------------------------
    // 动态时隙分配
    // -------------------------------------------------------------------------
    static constexpr double SLOT_SNR_POOR_DB = 10.0;
    static constexpr double SLOT_SNR_MEDIUM_DB = 18.0;

    // 这里表示“当前待发队列中的包数”，不是累计待发送总量。
    static constexpr uint32_t SLOT_QUEUE_MEDIUM = 4;
    static constexpr uint32_t SLOT_QUEUE_HIGH = 12;

    static constexpr uint8_t SLOT_ADD_POOR_SNR = 2;
    static constexpr uint8_t SLOT_ADD_MEDIUM_SNR = 1;
    static constexpr uint8_t SLOT_ADD_MEDIUM_QUEUE = 1;
    static constexpr uint8_t SLOT_ADD_HIGH_QUEUE = 2;
    static constexpr uint8_t SLOT_MAX_PER_NODE = 8;
    static constexpr uint8_t BEST_EFFORT_BASE_SLOTS = 1;

    // 指控任务低时延调度：至少增加一个跨超帧分布的发送机会。
    static constexpr uint8_t COMMAND_LOW_LATENCY_EXTRA_SLOTS = 1;

    // v13改为队列闭环资源控制。监视任务只保留QoS最低保障，不再无条件
    // 叠加固定弹性时隙；所有任务根据本地待发队列和最老包等待时间获得
    // 额外发送机会，避免监视过度占用后挤压侦察业务。
    static constexpr uint8_t SURVEILLANCE_LOW_LATENCY_EXTRA_SLOTS = 0;
    static constexpr uint32_t SLOT_BACKLOG_DRAIN_SUPERFRAMES = 2;
    static constexpr uint64_t SLOT_QUEUE_AGE_WARNING_US = 20000;
    static constexpr uint64_t SLOT_QUEUE_AGE_CRITICAL_US = 50000;
    static constexpr uint8_t SLOT_QUEUE_AGE_WARNING_BOOST = 1;
    static constexpr uint8_t SLOT_QUEUE_AGE_CRITICAL_BOOST = 2;
    static constexpr uint8_t RESOURCE_DISTRIBUTED_SLOT_FLAG = 0x80;
    static constexpr uint8_t RESOURCE_BEAM_ID_MASK = 0x7F;
    static constexpr uint64_t SCHED_WAIT_COUNTER_MAX = 1000000;

    static constexpr double SCHED_SCORE_COMMAND_WEIGHT = 300.0;
    static constexpr double SCHED_SCORE_SURVEILLANCE_WEIGHT = 200.0;
    static constexpr double SCHED_SCORE_RECON_WEIGHT = 100.0;
    static constexpr double SCHED_SCORE_DEFAULT_SNR_DB = 20.0;
    static constexpr double SCHED_SCORE_SNR_WEIGHT = 5.0;
    static constexpr double SCHED_SCORE_QUEUE_WEIGHT = 0.001;
    static constexpr uint16_t SCHED_MAX_COMMANDS_PER_FRAME =
        BufferConfig::MAX_CONTROL_COMMANDS;
    static constexpr uint16_t SCHED_TOTAL_SLOTS = 200;
    static constexpr uint64_t SCHED_SUPERFRAME_DURATION_US = 10000;
    static constexpr uint64_t SCHED_SLOT_DURATION_US =
        SCHED_SUPERFRAME_DURATION_US / SCHED_TOTAL_SLOTS;

    // 资源预留等级：0=尽力而为，1=监视预留，2=指控预留。
    static constexpr uint8_t RESOURCE_CLASS_BEST_EFFORT = 0;
    static constexpr uint8_t RESOURCE_CLASS_SURVEILLANCE = 1;
    static constexpr uint8_t RESOURCE_CLASS_COMMAND = 2;

    // -------------------------------------------------------------------------
    // ns-3 Spectrum/NetDevice无线后端
    // -------------------------------------------------------------------------
    static constexpr uint16_t SPECTRUM_PROTOCOL_NUMBER = 0x88B5;
    static constexpr uint16_t SPECTRUM_NETDEVICE_MTU_MARGIN_BYTES = 64;
    static constexpr double SPECTRUM_INITIAL_PHY_RATE_MBPS = 240.0;
    static constexpr double SPECTRUM_THERMAL_TEMPERATURE_K = 290.0;
    static constexpr double SPECTRUM_BOLTZMANN_CONSTANT = 1.380649e-23;
    static constexpr double SPECTRUM_NOISE_FIGURE_DB = 5.0;

    // 组合链路增益包括中心/UAV阵列增益和链路预算余量。
    // Spectrum后端按“每个逻辑信道拥有完整频段带宽”建模。Sub-6GHz
    // 的19 dB合并增益表示中心与UAV天线/波束的固定链路预算增益，
    // 不计入后续Massive-MIMO空间复用增益。
    static constexpr double SPECTRUM_SUB6_COMBINED_LINK_GAIN_DB = 19.0;
    static constexpr double SPECTRUM_MMWAVE_COMBINED_LINK_GAIN_DB = 30.0;
    static constexpr double SPECTRUM_THZ_COMBINED_LINK_GAIN_DB = 42.0;
    static constexpr double SPECTRUM_LOW_POWER_BACKOFF_DB = 9.0;
    static constexpr double SPECTRUM_MEDIUM_POWER_BACKOFF_DB = 6.0;
    static constexpr double SPECTRUM_HIGH_POWER_BACKOFF_DB = 3.0;
    static constexpr double SPECTRUM_MAX_POWER_BACKOFF_DB = 0.0;

    // HalfDuplexIdealPhy使用Shannon容量判定。控制帧占用一个频段的
    // 全部8个子带；业务帧只占一个逻辑信道。以下速率上限避免把
    // legacy抽象速率直接设置成超过Spectrum链路容量的值。
    // 共享信道版本的控制帧只占Sub-6GHz信道0，并通过一次广播覆盖
    // 全部UAV，不再依靠8子带宽带PSD和200次定向发送。
    static constexpr double SPECTRUM_SHARED_CONTROL_PHY_RATE_MBPS = 120.0;
    static constexpr double SPECTRUM_SUB6_MAX_PHY_RATE_MBPS = 180.0;
    static constexpr double SPECTRUM_MMWAVE_MAX_PHY_RATE_MBPS = 1500.0;
    static constexpr double SPECTRUM_THZ_MAX_PHY_RATE_MBPS = 3000.0;

    // HalfDuplexIdealPhy同一条中心-UAV链路不能同时收发。Spectrum后端
    // 对上下行帧进行逐链路TDD串行仲裁，避免中心转发与目标UAV上报重叠。
    static constexpr uint64_t SPECTRUM_TDD_GUARD_US = 2;
    // TDD串行仲裁必须覆盖传播时延、NetDevice封装开销和数值误差。
    static constexpr uint64_t SPECTRUM_TDD_EXTRA_GUARD_US = 2;
    static constexpr uint32_t SPECTRUM_TDD_AIRTIME_OVERHEAD_BYTES = 64;
    static constexpr uint64_t SPECTRUM_TDD_QUEUE_WARNING_US = 50;
    // UAV仅保留一个活动数据PHY；中心资源改变时执行动态调谐。
    static constexpr uint64_t SPECTRUM_DATA_PHY_TUNE_DELAY_US = 20;

    // 中心透明转发下行队列。每个目标UAV在一个超帧内获得若干个
    // 与上行授权错开的接收机会，避免中心收到上行后立即下发而与目标
    // UAV的半双工上行冲突。
    static constexpr uint8_t DOWNLINK_RECEIVE_SLOTS_PER_NODE = 3;
    static constexpr uint8_t DOWNLINK_RECEIVE_SLOTS_MAX_PER_NODE = 8;
    static constexpr uint32_t DOWNLINK_QUEUE_BOOST_MEDIUM = 4;
    static constexpr uint32_t DOWNLINK_QUEUE_BOOST_HIGH = 8;
    static constexpr uint64_t DOWNLINK_QUEUE_AGE_WARNING_US = 20000;
    static constexpr uint16_t DOWNLINK_SLOT_HASH_MULTIPLIER = 7;
    static constexpr uint16_t DOWNLINK_SLOT_BASE_OFFSET = 11;
    static constexpr uint32_t DOWNLINK_QUEUE_MAX_PACKETS_PER_NODE = 4096;
    static constexpr uint64_t DOWNLINK_SLOT_AIRTIME_RESERVE_US = 4;
    // v19.1: 中心下行继承原始业务截止时间；剩余预算不足20ms时
    // 进入紧急EDF服务并使用非上行冲突的最早接收机会。
    static constexpr uint64_t DOWNLINK_EMERGENCY_REMAINING_BUDGET_US = 20000;
    static constexpr uint64_t DOWNLINK_CENTER_QUEUE_WAIT_GUARD_US = 19000;

    // Spectrum传播模式：targeted用于200节点综合验收，只向目标端执行
    // 系统级传播；full使用共享SpectrumChannel传播，用于干扰/BER/NOMA/MIMO。

    // HalfDuplexIdealPhy按Shannon容量进行成功判定。为避免低功率
    // Sub-6GHz链路长期贴近理论容量边界，实际速率只使用估算容量的一部分。
    static constexpr double SPECTRUM_RELIABLE_RATE_SAFETY_FACTOR = 0.78;
    static constexpr double SPECTRUM_MIN_RELIABLE_PHY_RATE_MBPS = 1.0;

    // 任务确认管理帧使用Sub-6GHz、最大功率和低速率发送，并在Spectrum
    // 模式发送两个副本；中心按任务版本去重。
    static constexpr double SPECTRUM_TASK_ACK_PHY_RATE_MBPS = 30.0;
    static constexpr uint8_t SPECTRUM_TASK_ACK_REDUNDANCY_COPIES = 2;

    // 仿真结束前停止产生新的自动任务切换请求，给控制命令重发和确认
    // 留出收敛时间。已有待确认任务仍继续下发。
    static constexpr uint64_t TASK_SWITCH_FINALIZATION_GUARD_US = 1000000;

    // ---------------------------------------------------------------------
    // 共享Spectrum信道上的0 dB干扰/BER专项测试
    // ---------------------------------------------------------------------
    static constexpr uint64_t BER_TEST_START_US = 6000000;
    static constexpr uint64_t BER_TEST_END_US = 6100000;
    static constexpr double BER_TEST_JSR_DB = 0.0;
    static constexpr double BER_TEST_BASELINE_SNR_DB = 30.0;
    static constexpr uint8_t BER_TEST_BAND_ID = 0;
    static constexpr uint8_t BER_TEST_CHANNEL_ID = 0;
    // 0表示该资源上的全部业务帧；非0时只影响涉及指定节点的业务。
    static constexpr uint16_t BER_TEST_TARGET_NODE_ID = 0;
    static constexpr uint32_t BER_TEST_RANDOM_SEED = 20260803u;
    static constexpr double BER_TEST_MAX_RAW_BER = 0.499999;
    static constexpr double BER_TARGET = 1e-3;
    static constexpr double BER_MIN_AFFECTED_FRAME_DELIVERY_RATE = 0.95;

    static constexpr double SPECTRUM_CENTER_ALTITUDE_M = 20.0;
    static constexpr double SPECTRUM_UAV_ALTITUDE_M = 100.0;

    // -------------------------------------------------------------------------
    // 链路测量仿真范围
    // -------------------------------------------------------------------------
    static constexpr double LINK_SAMPLE_BASE_SNR_DB = 15.0;
    static constexpr uint32_t LINK_SAMPLE_SNR_RANDOM_RANGE = 10;
    static constexpr double LINK_SAMPLE_RSSI_BASE_DB = 60.0;
    static constexpr double LINK_SAMPLE_RSSI_SNR_FACTOR = 1.5;
    static constexpr double LINK_SAMPLE_BASE_FER_PERCENT = 2.0;
    static constexpr uint32_t LINK_SAMPLE_FER_RANDOM_RANGE = 8;
    static constexpr uint16_t NAV_CONFIDENCE_DEFAULT = 10000;

    // 非深度学习链路趋势预测器（当前保留为可选模块）。
    static constexpr uint32_t LINK_PREDICTION_HISTORY_WINDOW = 20;
    static constexpr double LINK_PREDICTION_DEFAULT_SNR_DB = 20.0;
    static constexpr double LINK_PREDICTION_DEFAULT_FER_PERCENT = 0.0;
    static constexpr double LINK_PREDICTION_DEFAULT_CONFIDENCE = 0.5;
    static constexpr double LINK_PREDICTION_LOOKAHEAD_S = 0.5;
    static constexpr double LINK_PREDICTION_HEAL_LOOKAHEAD_S = 0.2;
    static constexpr double LINK_PREDICTION_MIN_CONFIDENCE = 0.3;
    static constexpr double LINK_PREDICTION_MAX_CONFIDENCE = 0.95;
    static constexpr double LINK_PREDICTION_CONFIDENCE_SAMPLE_SCALE = 50.0;
    static constexpr double LINK_PREDICTION_DEGRADATION_RATE = -0.1;
    static constexpr double LINK_PREDICTION_PREDICTED_HANDOVER_SNR_DB = 3.0;
    static constexpr double LINK_PREDICTION_HANDOVER_SNR_DB = 5.0;
    static constexpr double LINK_PREDICTION_HANDOVER_FER_PERCENT = 20.0;
    static constexpr double LINK_PREDICTION_STABLE_SNR_DB = 15.0;
    static constexpr double LINK_PREDICTION_STABLE_SLOPE = -1.0;
    static constexpr double LINK_PREDICTION_POWER_UP_SNR_DB = 8.0;
    static constexpr double LINK_PREDICTION_POWER_DOWN_SNR_DB = 25.0;

    // v19 预测式链路自愈与风险感知调度
    static constexpr bool PREDICTIVE_HEALING_ENABLED_DEFAULT = true;
    static constexpr uint64_t PREDICTIVE_LOOKAHEAD_US = 200000;
    static constexpr uint32_t PREDICTIVE_HISTORY_WINDOW = 12;
    static constexpr double PREDICTIVE_RISK_MEDIUM = 0.45;
    static constexpr double PREDICTIVE_RISK_HIGH = 0.65;
    static constexpr double PREDICTIVE_RISK_CRITICAL = 0.82;
    static constexpr double PREDICTIVE_BAD_SNR_DB = 10.0;
    static constexpr double PREDICTIVE_WARN_SNR_DB = 14.0;
    static constexpr double PREDICTIVE_BAD_FER_PERCENT = 8.0;
    // FER from very few packets is statistically unstable. The predictor
    // only treats FER as a reliable adverse signal after this many TX samples.
    static constexpr uint64_t PREDICTIVE_MIN_FER_TX_SAMPLES = 30;
    static constexpr double PREDICTIVE_FER_EARLY_OBS_PERCENT = 4.0;
    static constexpr double PREDICTIVE_BAD_INTERFERENCE_SCORE = 50.0;
    static constexpr uint32_t PREDICTIVE_BAD_QUEUE_PACKETS = 40;
    static constexpr uint64_t PREDICTIVE_BAD_QUEUE_AGE_US = 80000;
    static constexpr uint8_t PREDICTIVE_MEDIUM_EXTRA_SLOTS = 1;
    static constexpr uint8_t PREDICTIVE_HIGH_EXTRA_SLOTS = 2;
    static constexpr uint8_t PREDICTIVE_CRITICAL_EXTRA_SLOTS = 3;
    static constexpr uint8_t PREDICTIVE_MEDIUM_MAX_MCS = 2;
    static constexpr uint8_t PREDICTIVE_HIGH_MAX_MCS = 1;
    static constexpr uint8_t PREDICTIVE_CRITICAL_MAX_MCS = 0;
    static constexpr uint8_t PREDICTIVE_MEDIUM_MIN_POWER = 1;
    static constexpr uint8_t PREDICTIVE_HIGH_MIN_POWER = 2;
    static constexpr uint8_t PREDICTIVE_CRITICAL_MIN_POWER = 3;
    static constexpr double PREDICTIVE_MIMO_MAX_RISK = 0.75;
    static constexpr double PREDICTIVE_NOMA_MAX_RISK = 0.85;
    static constexpr double PREDICTIVE_MIMO_MIN_SNR_DB = 10.0;
    static constexpr double PREDICTIVE_NOMA_MIN_SNR_DB = 7.0;
    static constexpr uint64_t PREDICTIVE_STRESS_START_US = 4000000;
    static constexpr uint64_t PREDICTIVE_STRESS_END_US = 6500000;
    static constexpr uint16_t PREDICTIVE_STRESS_NODE_MODULO = 17;

    // 中心轻量 DQN（18-24-12，无外部深度学习框架）。
    static constexpr bool DQN_ENABLED_DEFAULT = true;
    static constexpr double DQN_EPSILON_START = 0.08;
    static constexpr double DQN_EPSILON_MINIMUM = 0.01;
    static constexpr double DQN_EPSILON_DECAY = 0.99995;
    static constexpr double DQN_LEARNING_RATE = 0.002;
    static constexpr double DQN_DISCOUNT = 0.95;
    static constexpr uint32_t DQN_REPLAY_CAPACITY = 4096;
    static constexpr uint32_t DQN_BATCH_SIZE = 8;
    static constexpr uint32_t DQN_TRAIN_EVERY_DECISIONS = 32;
    static constexpr uint32_t DQN_TARGET_SYNC_STEPS = 200;
    static constexpr uint32_t DQN_EXPERT_WARMUP_DECISIONS = 1200;
    static constexpr double DQN_MINIMUM_Q_MARGIN = 0.03;
    static constexpr uint64_t DQN_CHANNEL_SWITCH_COOLDOWN_US = 500000;
    static constexpr uint64_t DQN_BAND_SWITCH_COOLDOWN_US = 500000;
    static constexpr double DQN_CHANNEL_OVERLOAD_RATIO = 1.25;
};

static_assert(
    UtcThresholds::SCHED_SUPERFRAME_DURATION_US %
            UtcThresholds::SCHED_TOTAL_SLOTS == 0,
    "Superframe duration must be divisible by total slot count");
static_assert(
    UtcThresholds::SCHED_SLOT_DURATION_US > 0,
    "Slot duration must be greater than zero");
static_assert(
    UtcThresholds::MULTI_CHANNEL_COUNT > 0 &&
            UtcThresholds::MULTI_CHANNEL_COUNT <= 8,
    "Multi-channel count must be in range 1..8");
static_assert(
    UtcThresholds::QOS_COMMAND_MIN_SLOTS > 0,
    "Command task must keep non-zero reserved slots");

} // namespace utc

#endif // UTC_THRESHOLDS_H
