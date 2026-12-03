

// ===== 诊断宏 =====
#define CRC_DEBUG_ENABLED 1
#if CRC_DEBUG_ENABLED
#define CRC_DEBUG(fmt, ...) printf("[CRC-DBG] " fmt, ##__VA_ARGS__)
#else
#define CRC_DEBUG(fmt, ...)
#endif

#include "crc-check.h"
#include "utc-thresholds.h"
#include <cstring>

namespace utc {

//==============================================================================
// Crc16 实现
//==============================================================================

uint16_t Crc16::UpdateCrc(uint16_t crc, uint8_t byte)
{
    crc ^= (static_cast<uint16_t>(byte) << 8);
    for (int i = 0; i < 8; i++) {
        if (crc & 0x8000) {
            crc = (crc << 1) ^ CRC_POLY;
        } else {
            crc <<= 1;
        }
    }
    return crc;
}

uint16_t Crc16::Calculate(const uint8_t* data, uint32_t len)
{
    uint16_t crc = CRC_INIT;
    for (uint32_t i = 0; i < len; i++) {
        crc = UpdateCrc(crc, data[i]);
    }
    return crc ^ 0xFFFF;
}

uint32_t Crc16::AppendCrc(const uint8_t* input, uint32_t inputLen, uint8_t* output)
{
    if (!input || !output || inputLen == 0) return 0;
    
    memcpy(output, input, inputLen);
    uint16_t crc = Calculate(input, inputLen);
    output[inputLen] = (crc >> 8) & 0xFF;
    output[inputLen + 1] = crc & 0xFF;
    return inputLen + 2;
}

//==============================================================================
// VerifyAndExtract - 修复 sign-compare 警告
//==============================================================================

uint32_t Crc16::VerifyAndExtract(const uint8_t* buffer, uint32_t bufferLen,
                                 uint8_t* output, uint32_t maxOutputLen)
{   
    g_crcVerifyCount++;
    if (!buffer || bufferLen < 2) return 0;

    static uint32_t verifyFailCount = 0;
    
    // 使用 uint32_t 代替 int，避免符号比较警告
    for (uint32_t offset = 0; offset <= 4; offset++) {
        if (bufferLen < 2 + offset) break;
        
        uint32_t dataLen = bufferLen - 2 - offset;
        if (dataLen > maxOutputLen) continue;
        
        uint16_t receivedCrc = (static_cast<uint16_t>(buffer[dataLen + offset]) << 8)
                             | buffer[dataLen + offset + 1];
        uint16_t calculatedCrc = Calculate(buffer, dataLen);
        
        if (receivedCrc == calculatedCrc) {
            g_crcPassCount++;
            memcpy(output, buffer, dataLen);
            return dataLen;
        }
    }

    // ===== 调试：CRC验证失败 =====
    verifyFailCount++;
    g_crcFailCount++;
    if (verifyFailCount <= UtcThresholds::CRC_DEBUG_FAILURE_PRINT_LIMIT) {
        printf("[调试-CRC] 验证失败#%u: bufferLen=%u, maxOutput=%u\n",
               verifyFailCount, bufferLen, maxOutputLen);
        printf("  CRC(高字节): %02x %02x, 计算CRC: %04x\n",
               buffer[bufferLen-2], buffer[bufferLen-1],
               Calculate(buffer, bufferLen-2));
    }
    
    return 0;
}

//==============================================================================
// CascadedCoder 实现
//==============================================================================

uint32_t CascadedCoder::Encode(const uint8_t* input, uint32_t inputLen,
                               uint8_t* output,
                               RepetitionCoder::RedundancyLevel redundancy)
{
    uint8_t crcBuffer[BufferConfig::MAX_PAYLOAD_SIZE + 2 + 256];
    uint32_t crcLen = Crc16::AppendCrc(input, inputLen, crcBuffer);
    return RepetitionCoder::Encode(crcBuffer, static_cast<uint16_t>(crcLen), 
                                   output, redundancy);
}

// crc-check.cpp

// crc-check.cpp

uint32_t CascadedCoder::Decode(const uint8_t* input, uint32_t inputLen,
                                uint8_t* output,
                                RepetitionCoder::RedundancyLevel redundancy)
{
    uint8_t r = RepetitionCoder::GetRepetitionFactor(redundancy);
    
    static uint32_t decodeCount = 0;
    decodeCount++;
    
    

    uint32_t maxDecodedLen = inputLen / r;
    if (maxDecodedLen > BufferConfig::MAX_CASCADED_SIZE) {
        maxDecodedLen = BufferConfig::MAX_CASCADED_SIZE;
    }
    
    if (maxDecodedLen < BufferConfig::MAX_PAYLOAD_SIZE + 2) {
        // 数据太短，无法包含完整的CRC
        if (decodeCount <= 10) {
            printf("数据太短: inputLen=%u, r=%u, maxDecodedLen=%u, 需要至少%u\n",
                   inputLen, r, maxDecodedLen, BufferConfig::MAX_PAYLOAD_SIZE + 2);
        }
        return 0;
    }
    
    static uint8_t decodeBuffer[BufferConfig::MAX_CASCADED_SIZE + 256];
    static uint8_t safeBuffer[BufferConfig::MAX_CASCADED_SIZE + 256];
    
    // ===== 使用 inputLen 作为编码长度 =====
    uint32_t crcLen = RepetitionCoder::Decode(input, static_cast<uint16_t>(inputLen),
                                               decodeBuffer, redundancy);
    if (crcLen > 0)
    {
        g_crcRecoverCount++;
    }
    if (crcLen == 0) {

        return 0;
    }
    

    
    memcpy(safeBuffer, decodeBuffer, crcLen);
    uint32_t result = Crc16::VerifyAndExtract(safeBuffer, crcLen, output, maxDecodedLen);
    
    if (result == 0 &&
        decodeCount <= UtcThresholds::CRC_DEBUG_FAILURE_PRINT_LIMIT) {
        printf("CRC验证失败: crcLen=%u, maxDecoded=%u\n", crcLen, maxDecodedLen);
        printf("  safeBuffer前20字节: ");
        for (uint32_t i = 0; i < 20 && i < crcLen; i++) {
            printf("%02x ", safeBuffer[i]);
        }
        printf("\n");
    }
    
    return result;
}

uint32_t CascadedCoder::GetMaxEncodedLength(uint32_t originalLen,
                                            RepetitionCoder::RedundancyLevel redundancy)
{
    uint32_t result = (originalLen + 2) * RepetitionCoder::GetRepetitionFactor(redundancy);
    if (result > BufferConfig::MAX_CASCADED_SIZE) {
        result = BufferConfig::MAX_CASCADED_SIZE;
    }
    return result;
}

} // namespace utc