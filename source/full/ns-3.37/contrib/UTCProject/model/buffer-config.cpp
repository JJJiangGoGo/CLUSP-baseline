#include "buffer-config.h"

namespace utc {

uint64_t g_phyTotalPackets = 0;
uint64_t g_phyErrorPackets = 0;

uint64_t g_crcVerifyCount = 0;
uint64_t g_crcPassCount = 0;
uint64_t g_crcFailCount = 0;
uint64_t g_crcRecoverCount = 0;

uint64_t g_frameCrcVerifyCount = 0;
uint64_t g_frameCrcPassCount = 0;
uint64_t g_frameCrcFailCount = 0;

uint64_t g_dataReportError = 0;
uint64_t g_dataForwardError = 0;

std::map<uint16_t, uint64_t> g_nodeTxPackets;
std::map<uint16_t, uint64_t> g_nodeErrorPackets;

} // namespace utc
