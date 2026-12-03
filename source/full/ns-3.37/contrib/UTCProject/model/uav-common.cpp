// uav-common.cpp
#include "uav-common.h"

namespace utc {

//==============================================================================
// 全局变量定义
//==============================================================================
uint32_t g_totalPacketsSent = 0;

// 发给中心，并被中心成功解码
uint32_t g_centerPacketsReceived = 0;

// 发给其他无人机，并被目标无人机成功解码
uint32_t g_uavPacketsReceived = 0;

// 中心实际执行的转发次数
uint32_t g_totalForwardedPackets = 0;

uint64_t g_totalBytesReceived = 0;

PhyTxCallback g_phyTxCallback = nullptr;

std::map<uint32_t, UAVState> g_uavStates;
std::map<uint32_t, LinkQuality> g_linkQualities;
std::map<uint32_t, uint32_t> g_uavPendingData;

bool g_repetitionCodingEnabled = true;
bool g_cascadedCodingEnabled = false;
bool g_adaptiveRedundancyEnabled = true;
uint8_t g_fixedRedundancyLevel = 2; // MEDIUM(r=3), fixed-mode/default fallback



// ===== 新增：接入统计定义 =====
uint32_t g_accessReqSent = 0;
uint32_t g_accessAcceptSent = 0;
uint32_t g_accessAcceptReceived = 0;
uint64_t g_phyTxCalls = 0;

// ===== 新增：信道历史 =====
std::map<uint16_t, NodeChannelHistory> g_channelHistory;

} // namespace utc