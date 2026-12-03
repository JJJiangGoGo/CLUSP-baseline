// repetition-coding.h - 确保包含必要的头文件
#ifndef REPETITION_CODING_H
#define REPETITION_CODING_H

#include <cstdint>
#include <cstring>
#include <cstdio>
#include <string>
#include "buffer-config.h"
#include "utc-thresholds.h"

namespace utc {

//==============================================================================
// 重复码编码器
//==============================================================================
class RepetitionCoder {
public:
    enum RedundancyLevel : uint8_t {
        REDUNDANCY_NONE = 0,
        REDUNDANCY_LOW = 1,
        REDUNDANCY_MEDIUM = 2,
        REDUNDANCY_HIGH = 3
    };

    static uint8_t GetRepetitionFactor(RedundancyLevel level);

    static RedundancyLevel FromUint8(uint8_t value) {
        switch (value) {
            case 0: return REDUNDANCY_NONE;
            case 1: return REDUNDANCY_LOW;
            case 2: return REDUNDANCY_MEDIUM;
            case 3: return REDUNDANCY_HIGH;
            default: return REDUNDANCY_NONE;
        }
    }

    static uint16_t Encode(const uint8_t* input, uint16_t inputLen,
                           uint8_t* output, RedundancyLevel level);

    static uint16_t Decode(const uint8_t* input, uint16_t inputLen,
                           uint8_t* output, RedundancyLevel level);

    static uint16_t Encode(const uint8_t* input, uint16_t inputLen,
                           uint8_t* output, uint8_t redundancy) {
        return Encode(input, inputLen, output, FromUint8(redundancy));
    }

    static uint16_t Decode(const uint8_t* input, uint16_t inputLen,
                           uint8_t* output, uint8_t redundancy) {
        return Decode(input, inputLen, output, FromUint8(redundancy));
    }

    static uint16_t GetEncodedLength(uint16_t originalLen, RedundancyLevel level);

    static uint16_t GetEncodedLength(uint16_t originalLen, uint8_t redundancy) {
        return GetEncodedLength(originalLen, FromUint8(redundancy));
    }

    static uint16_t GetBufferSize(RedundancyLevel level);

    static uint16_t GetBufferSize(uint8_t redundancy) {
        return GetBufferSize(FromUint8(redundancy));
    }

    static RedundancyLevel StringToLevel(const char* str);
    static const char* LevelToString(RedundancyLevel level);

    static const char* LevelToString(uint8_t redundancy) {
        return LevelToString(FromUint8(redundancy));
    }

    struct Stats {
        uint64_t totalEncodeCalls;
        uint64_t totalDecodeCalls;
        uint64_t totalOriginalBytes;
        uint64_t totalEncodedBytes;
        uint64_t totalCorrectedErrors;
        uint64_t encodeCallsByLevel[4];
        uint64_t decodeCallsByLevel[4];

        Stats() : totalEncodeCalls(0), totalDecodeCalls(0),
                  totalOriginalBytes(0), totalEncodedBytes(0),
                  totalCorrectedErrors(0), encodeCallsByLevel{},
                  decodeCallsByLevel{} {}

        void Reset() {
            totalEncodeCalls = 0;
            totalDecodeCalls = 0;
            totalOriginalBytes = 0;
            totalEncodedBytes = 0;
            totalCorrectedErrors = 0;
            for (uint8_t i = 0; i < 4; ++i) {
                encodeCallsByLevel[i] = 0;
                decodeCallsByLevel[i] = 0;
            }
        }

        void Print() const;
    };

    static Stats& GetStats();
};

//==============================================================================
// 链路质量监控器
//==============================================================================
class LinkQualityMonitor {
public:
    struct QualityStats {
        double avgSnr;
        double avgFer;
        double lastUpdateTime;
        uint32_t packetLoss;
        uint32_t totalPackets;

        QualityStats() : avgSnr(20.0), avgFer(0.0), lastUpdateTime(0.0),
                         packetLoss(0), totalPackets(0) {}
    };

    static RepetitionCoder::RedundancyLevel SuggestRedundancy(double snr, double fer);


    static void UpdateEWMA(double& avg, double newVal,
                           double alpha = UtcThresholds::CODING_EWMA_ALPHA);


};

} // namespace utc

#endif // REPETITION_CODING_H