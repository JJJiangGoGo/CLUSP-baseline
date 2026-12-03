#ifndef BUFFER_CONFIG_H
#define BUFFER_CONFIG_H

#include <cstdint>
#include <map>

namespace utc {


struct BufferConfig {

    static constexpr uint32_t MAX_PAYLOAD_SIZE = 300;

    static constexpr uint32_t MAX_REPETITION_FACTOR = 4;

    static constexpr uint32_t MAX_ENCODED_SIZE =
        MAX_PAYLOAD_SIZE * MAX_REPETITION_FACTOR + 265;

    static constexpr uint32_t MAX_CASCADED_SIZE =
        (MAX_PAYLOAD_SIZE + 2) * MAX_REPETITION_FACTOR + 256;

    static constexpr uint32_t MAX_DATA_SIZE =
        MAX_CASCADED_SIZE;

    // 一体化帧控制域容量。必须与 UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME 一致。
    //
    // 保持已验收的 200 条命令协议边界和 26 字节线格式。
    // 超过 200 个候选使用中心侧跨超帧公平轮转。
    static constexpr uint32_t MAX_CONTROL_COMMANDS = 200;
    static constexpr uint32_t CONTROL_FIELD_HEADER_SIZE = 4;
    static constexpr uint32_t CONTROL_COMMAND_SIZE = 26;

    // v21.9在外层头增加flowId和keyEpoch；业务负载仍保持300字节，
    // 不改变原有纠错编码的块大小。
    static constexpr uint32_t UNIFIED_FRAME_HEADER_SIZE = 40;
    static constexpr uint32_t NAV_CORRECTION_FIELD_SIZE = 34;
    static constexpr uint32_t CRC16_SIZE = 2;



    // 可同时容纳最大控制命令数和最大编码业务负载。
    static constexpr uint32_t MAX_MESSAGE_SIZE =
        UNIFIED_FRAME_HEADER_SIZE +
        NAV_CORRECTION_FIELD_SIZE +
        CONTROL_FIELD_HEADER_SIZE +
        MAX_CONTROL_COMMANDS * CONTROL_COMMAND_SIZE +
        MAX_DATA_SIZE +
        CRC16_SIZE;


};


extern uint64_t g_phyTotalPackets;
extern uint64_t g_phyErrorPackets;


extern uint64_t g_crcVerifyCount;
extern uint64_t g_crcPassCount;
extern uint64_t g_crcFailCount;
extern uint64_t g_crcRecoverCount;

// 一体化帧元数据完整性CRC统计（帧头+导航域+控制域）
extern uint64_t g_frameCrcVerifyCount;
extern uint64_t g_frameCrcPassCount;
extern uint64_t g_frameCrcFailCount;


extern uint64_t g_dataReportError;
extern uint64_t g_dataForwardError;


extern std::map<uint16_t,uint64_t> g_nodeTxPackets;
extern std::map<uint16_t,uint64_t> g_nodeErrorPackets;


}

#endif
