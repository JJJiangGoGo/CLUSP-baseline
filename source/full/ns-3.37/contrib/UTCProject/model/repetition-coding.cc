
#include "repetition-coding.h"
#include <cstdio>
#include <vector>
#include <algorithm>
#include <cstring>

namespace utc {

static RepetitionCoder::Stats g_codingStats;

//==============================================================================
// 统计打印
//==============================================================================
void RepetitionCoder::Stats::Print() const {
    printf("=== 重复码编码统计 ===\n");
    printf("编码调用次数: %llu\n", (unsigned long long)totalEncodeCalls);
    printf("解码调用次数: %llu\n", (unsigned long long)totalDecodeCalls);
    printf("原始字节数: %llu\n", (unsigned long long)totalOriginalBytes);
    printf("编码后字节数: %llu\n", (unsigned long long)totalEncodedBytes);
    if (totalOriginalBytes > 0) {
        printf("编码率: %.2f\n", (double)totalEncodedBytes / totalOriginalBytes);
    }
    printf("纠正错误字节: %llu\n", (unsigned long long)totalCorrectedErrors);
    printf("编码等级调用 NONE/LOW/MEDIUM/HIGH: %llu/%llu/%llu/%llu\n",
           (unsigned long long)encodeCallsByLevel[0],
           (unsigned long long)encodeCallsByLevel[1],
           (unsigned long long)encodeCallsByLevel[2],
           (unsigned long long)encodeCallsByLevel[3]);
    printf("解码等级调用 NONE/LOW/MEDIUM/HIGH: %llu/%llu/%llu/%llu\n",
           (unsigned long long)decodeCallsByLevel[0],
           (unsigned long long)decodeCallsByLevel[1],
           (unsigned long long)decodeCallsByLevel[2],
           (unsigned long long)decodeCallsByLevel[3]);
    printf("=====================\n");
}

RepetitionCoder::Stats& RepetitionCoder::GetStats() {
    return g_codingStats;
}

//==============================================================================
// GetRepetitionFactor
//==============================================================================
uint8_t RepetitionCoder::GetRepetitionFactor(RedundancyLevel level) {
    switch (level) {
        case REDUNDANCY_NONE: return 1;
        case REDUNDANCY_LOW: return 2;
        case REDUNDANCY_MEDIUM: return 3;
        case REDUNDANCY_HIGH: return 4;
        default: return 1;
    }
}

//==============================================================================
// Encode
//==============================================================================
uint16_t RepetitionCoder::Encode(const uint8_t* input, uint16_t inputLen,
                                  uint8_t* output, RedundancyLevel level) {
    if (!input || !output || inputLen == 0) return 0;

    uint8_t r = GetRepetitionFactor(level);
    if (r == 1) {
        memcpy(output, input, inputLen);
        g_codingStats.totalEncodeCalls++;
        const uint8_t levelIndex = static_cast<uint8_t>(level);
        if (levelIndex < 4) {
            g_codingStats.encodeCallsByLevel[levelIndex]++;
        }
        g_codingStats.totalOriginalBytes += inputLen;
        g_codingStats.totalEncodedBytes += inputLen;
        return inputLen;
    }

    for (uint16_t i = 0; i < inputLen; i++) {
        for (uint8_t j = 0; j < r; j++) {
            output[i * r + j] = input[i];
        }
    }

    uint16_t encodedLen = inputLen * r;
    g_codingStats.totalEncodeCalls++;
    const uint8_t levelIndex = static_cast<uint8_t>(level);
    if (levelIndex < 4) {
        g_codingStats.encodeCallsByLevel[levelIndex]++;
    }
    g_codingStats.totalOriginalBytes += inputLen;
    g_codingStats.totalEncodedBytes += encodedLen;
    return encodedLen;
}

//==============================================================================
// Decode
//==============================================================================
uint16_t RepetitionCoder::Decode(const uint8_t* input, uint16_t inputLen,
                                  uint8_t* output, RedundancyLevel level) {
    if (!input || !output || inputLen == 0) return 0;

    uint8_t r = GetRepetitionFactor(level);
    if (r == 1) {
        memcpy(output, input, inputLen);
        g_codingStats.totalDecodeCalls++;
        const uint8_t levelIndex = static_cast<uint8_t>(level);
        if (levelIndex < 4) {
            g_codingStats.decodeCallsByLevel[levelIndex]++;
        }
        return inputLen;
    }

    uint16_t alignedLen = (inputLen / r) * r;
    if (alignedLen == 0) return 0;

    uint16_t outputLen = alignedLen / r;
    uint64_t correctedErrors = 0;

    for (uint16_t i = 0; i < outputLen; i++) {
        // 对每一个比特独立多数判决。旧实现按完整字节投票，
        // 当三个副本分别在不同位发生错误时会出现三个不同字节，
        // 从而退化为选择第一个副本。比特级判决才是重复码的正确译码。
        uint8_t decodedByte = 0;
        bool hasError = false;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            uint8_t oneVotes = 0;
            for (uint8_t copy = 0; copy < r; ++copy) {
                const uint8_t value = input[i * r + copy];
                oneVotes += static_cast<uint8_t>((value >> bit) & 1u);
            }
            const uint8_t firstBit = static_cast<uint8_t>(
                (input[i * r] >> bit) & 1u);
            const uint8_t decodedBit = oneVotes * 2u == r
                ? firstBit
                : static_cast<uint8_t>(oneVotes * 2u > r);
            decodedByte |= static_cast<uint8_t>(decodedBit << bit);
            for (uint8_t copy = 0; copy < r; ++copy) {
                const uint8_t copyBit = static_cast<uint8_t>(
                    (input[i * r + copy] >> bit) & 1u);
                if (copyBit != decodedBit) {
                    hasError = true;
                }
            }
        }
        if (hasError) {
            correctedErrors++;
        }
        output[i] = decodedByte;
    }

    g_codingStats.totalDecodeCalls++;
    const uint8_t levelIndex = static_cast<uint8_t>(level);
    if (levelIndex < 4) {
        g_codingStats.decodeCallsByLevel[levelIndex]++;
    }
    g_codingStats.totalCorrectedErrors += correctedErrors;
    return outputLen;
}

//==============================================================================
// GetEncodedLength
//==============================================================================
uint16_t RepetitionCoder::GetEncodedLength(uint16_t originalLen, RedundancyLevel level) {
    uint32_t result = static_cast<uint32_t>(originalLen) * GetRepetitionFactor(level);
    if (result > BufferConfig::MAX_ENCODED_SIZE) {
        result = BufferConfig::MAX_ENCODED_SIZE;
    }
    return static_cast<uint16_t>(result);
}

//==============================================================================
// GetBufferSize
//==============================================================================
uint16_t RepetitionCoder::GetBufferSize(RedundancyLevel level) {
    return BufferConfig::MAX_PAYLOAD_SIZE * GetRepetitionFactor(level);
}

//==============================================================================
// StringToLevel
//==============================================================================
RepetitionCoder::RedundancyLevel RepetitionCoder::StringToLevel(const char* str) {
    if (!str) return REDUNDANCY_NONE;
    if (strcmp(str, "none") == 0 || strcmp(str, "0") == 0) return REDUNDANCY_NONE;
    if (strcmp(str, "low") == 0 || strcmp(str, "1") == 0) return REDUNDANCY_LOW;
    if (strcmp(str, "medium") == 0 || strcmp(str, "2") == 0) return REDUNDANCY_MEDIUM;
    if (strcmp(str, "high") == 0 || strcmp(str, "3") == 0) return REDUNDANCY_HIGH;
    return REDUNDANCY_NONE;
}

//==============================================================================
// LevelToString
//==============================================================================
const char* RepetitionCoder::LevelToString(RedundancyLevel level) {
    switch (level) {
        case REDUNDANCY_NONE: return "NONE(r=1)";
        case REDUNDANCY_LOW: return "LOW(r=2)";
        case REDUNDANCY_MEDIUM: return "MEDIUM(r=3)";
        case REDUNDANCY_HIGH: return "HIGH(r=4)";
        default: return "UNKNOWN";
    }
}

//==============================================================================
// LinkQualityMonitor 实现
//==============================================================================
RepetitionCoder::RedundancyLevel LinkQualityMonitor::SuggestRedundancy(double snr, double fer) {
    if (snr < 0 || fer > 20) {
        return RepetitionCoder::REDUNDANCY_HIGH;
    } else if (snr < 5 || fer > 10) {
        return RepetitionCoder::REDUNDANCY_MEDIUM;
    } else if (snr < 10 || fer > 5) {
        return RepetitionCoder::REDUNDANCY_LOW;
    } else {
        return RepetitionCoder::REDUNDANCY_NONE;
    }
}

void LinkQualityMonitor::UpdateEWMA(double& avg, double newVal, double alpha) {
    avg = alpha * newVal + (1 - alpha) * avg;
}

} // namespace utc