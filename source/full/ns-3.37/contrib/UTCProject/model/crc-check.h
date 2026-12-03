#ifndef CRC_CHECK_H
#define CRC_CHECK_H

#include <cstdint>
#include "repetition-coding.h"

namespace utc {

//==============================================================================
// CRC-16校验（外码）
// 多项式: CRC-16-IBM x^16 + x^15 + x^2 + 1 (0x8005)
//==============================================================================

class Crc16 {
public:
    // 计算CRC-16校验值
    static uint16_t Calculate(const uint8_t* data, uint32_t len);
    
    // 验证并提取数据（格式: [数据][CRC16]）
    static uint32_t VerifyAndExtract(const uint8_t* buffer, uint32_t bufferLen,
                                     uint8_t* output, uint32_t maxOutputLen);
    
    // 编码：添加CRC到数据末尾
    static uint32_t AppendCrc(const uint8_t* input, uint32_t inputLen,
                              uint8_t* output);
    
private:
    static const uint16_t CRC_POLY = 0x8005;
    static const uint16_t CRC_INIT = 0xFFFF;
    
    static uint16_t UpdateCrc(uint16_t crc, uint8_t byte);
};

//==============================================================================
// 级联编码器：CRC外码 + 重复码内码
//==============================================================================

class CascadedCoder {
public:
    // 编码：先CRC，再重复码
    static uint32_t Encode(const uint8_t* input, uint32_t inputLen,
                           uint8_t* output,
                           RepetitionCoder::RedundancyLevel redundancy);
    
    // 解码：先重复码，再CRC验证
    static uint32_t Decode(const uint8_t* input, uint32_t inputLen,
                           uint8_t* output,
                           RepetitionCoder::RedundancyLevel redundancy);
    
    // 获取编码后最大长度
    static uint32_t GetMaxEncodedLength(uint32_t originalLen,
                                        RepetitionCoder::RedundancyLevel redundancy);
};

} // namespace utc

#endif // CRC_CHECK_H