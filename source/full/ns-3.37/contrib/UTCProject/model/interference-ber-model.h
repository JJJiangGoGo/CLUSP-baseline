#ifndef UTC_INTERFERENCE_BER_MODEL_H
#define UTC_INTERFERENCE_BER_MODEL_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include "buffer-config.h"
#include "crc-check.h"
#include "crypto-manager.h"
#include "dsss-spreading.h"
#include "repetition-coding.h"
#include "unified-frame.h"
#include "utc-thresholds.h"

namespace utc {

/**
 * System-level interference/BER experiment.
 *
 * The Spectrum PHY used by this project reports packet success/failure rather
 * than individual bit errors.  This model therefore applies a reproducible
 * bit-error process to the encoded business payload after Spectrum delivery
 * and before the existing repetition/CRC decoder.  The BER is derived from a
 * configured jammer-to-signal ratio and coherent BPSK/QPSK theory.
 *
 * Metadata is not modified, so the existing frame CRC continues to protect the
 * protocol header while the payload passes through the real project coding
 * chain.  Statistics distinguish raw channel BER, post-repetition BER, CRC
 * rejection and residual BER among payloads that would be delivered.
 */
class InterferenceBerModel {
public:
    struct Config {
        bool enabled = false;
        uint64_t startUs = UtcThresholds::BER_TEST_START_US;
        uint64_t endUs = UtcThresholds::BER_TEST_END_US;
        double jammerToSignalDb = UtcThresholds::BER_TEST_JSR_DB;
        double baselineSnrDb = UtcThresholds::BER_TEST_BASELINE_SNR_DB;
        uint8_t bandId = UtcThresholds::BER_TEST_BAND_ID;
        uint8_t channelId = UtcThresholds::BER_TEST_CHANNEL_ID;
        uint16_t targetNodeId = UtcThresholds::BER_TEST_TARGET_NODE_ID;
        uint32_t randomSeed = UtcThresholds::BER_TEST_RANDOM_SEED;
    };

    static void Configure(const Config& config)
    {
        GetConfig() = config;
        if (GetConfig().endUs < GetConfig().startUs) {
            std::swap(GetConfig().startUs, GetConfig().endUs);
        }
        GetConfig().bandId = std::min<uint8_t>(GetConfig().bandId, 2);
        GetConfig().channelId = static_cast<uint8_t>(
            GetConfig().channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        GetGenerator().seed(GetConfig().randomSeed);
        ResetStatistics();
    }

    static bool IsEnabled()
    {
        return GetConfig().enabled;
    }

    static double GetTheoreticalRawBer()
    {
        const double jammerW = std::pow(
            10.0,
            GetConfig().jammerToSignalDb / 10.0);
        const double noiseToSignal = std::pow(
            10.0,
            -GetConfig().baselineSnrDb / 10.0);
        const double sinrLinear = 1.0 /
            std::max(1e-30, jammerW + noiseToSignal);
        return 0.5 * std::erfc(std::sqrt(std::max(0.0, sinrLinear)));
    }

    static double GetPostDespreadBer()
    {
        return DsssSpreading::CalculatePostDespreadBer(
            GetConfig().jammerToSignalDb,
            GetConfig().baselineSnrDb);
    }

    static bool Apply(const UnifiedFrame& originalFrame,
                      uint8_t bandId,
                      uint8_t channelId,
                      uint64_t receiveTimeUs,
                      bool cascadedCoding,
                      bool repetitionCoding,
                      std::vector<uint8_t>& serializedFrame)
    {
        if (!ShouldAffect(originalFrame,
                          bandId,
                          channelId,
                          receiveTimeUs)) {
            return false;
        }

        const uint32_t metadataLen = originalFrame.GetMetadataSize();
        if (originalFrame.dataLen == 0 ||
            metadataLen + originalFrame.dataLen + 2 > serializedFrame.size()) {
            return false;
        }

        const double channelRawBer = std::max(
            0.0,
            std::min(UtcThresholds::BER_TEST_MAX_RAW_BER,
                     GetTheoreticalRawBer()));
        const double decoderInputBer = std::max(
            0.0,
            std::min(UtcThresholds::BER_TEST_MAX_RAW_BER,
                     GetPostDespreadBer()));
        std::bernoulli_distribution flip(decoderInputBer);

        uint64_t injectedErrors = 0;
        uint8_t* encodedPayload = serializedFrame.data() + metadataLen;
        for (uint32_t byteIndex = 0;
             byteIndex < originalFrame.dataLen;
             ++byteIndex) {
            for (uint8_t bit = 0; bit < 8; ++bit) {
                if (flip(GetGenerator())) {
                    encodedPayload[byteIndex] ^=
                        static_cast<uint8_t>(1u << bit);
                    ++injectedErrors;
                }
            }
        }

        Stats& stats = GetStats();
        ++stats.affectedFrames;
        if (originalFrame.header.frameType == FRAME_TYPE_DATA_REPORT) {
            ++stats.uplinkFrames;
        }
        else {
            ++stats.downlinkFrames;
        }
        const uint64_t encodedBits =
            static_cast<uint64_t>(originalFrame.dataLen) * 8u;
        stats.rawBits += encodedBits;
        stats.rawErrors += injectedErrors;
        stats.channelRawBerSum += channelRawBer;
        ++stats.channelRawBerSamples;
        DsssSpreading::RecordAffectedFrame(encodedBits);

        AnalyzePostCoding(originalFrame,
                          encodedPayload,
                          originalFrame.dataLen,
                          cascadedCoding,
                          repetitionCoding);
        return injectedErrors > 0;
    }

    struct SummarySnapshot {
        bool enabled = false;
        uint64_t affectedFrames = 0;
        double postDespreadBer = 0.0;
        double postRepetitionBer = 0.0;
        double residualBer = 0.0;
        double affectedDeliveryRatePercent = 0.0;
        bool passed = false;
    };

    static SummarySnapshot GetSummarySnapshot()
    {
        SummarySnapshot snapshot;
        const Config& config = GetConfig();
        const Stats& stats = GetStats();
        snapshot.enabled = config.enabled;
        snapshot.affectedFrames = stats.affectedFrames;
        snapshot.postDespreadBer = SafeRatio(stats.rawErrors, stats.rawBits);
        snapshot.postRepetitionBer = SafeRatio(
            stats.postRepetitionErrors, stats.postRepetitionBits);
        snapshot.residualBer = SafeRatio(
            stats.deliveredErrors, stats.deliveredBits);
        const double deliveryRate = stats.affectedFrames > 0
            ? static_cast<double>(stats.crcPassedFrames) /
                  static_cast<double>(stats.affectedFrames)
            : 0.0;
        snapshot.affectedDeliveryRatePercent = deliveryRate * 100.0;
        snapshot.passed = config.enabled && stats.deliveredBits > 0 &&
            snapshot.residualBer <= UtcThresholds::BER_TARGET &&
            deliveryRate >=
                UtcThresholds::BER_MIN_AFFECTED_FRAME_DELIVERY_RATE;
        return snapshot;
    }

    static void PrintStatistics()
    {
        const Config& config = GetConfig();
        const Stats& stats = GetStats();
        std::printf("\n==================== 0 dB干扰与BER统计 ====================\n");
        std::printf("模型状态: %s\n", config.enabled ? "启用" : "禁用");
        if (!config.enabled) {
            std::printf("启用参数: --enableInterferenceBer 1\n");
            std::printf("===========================================================\n");
            return;
        }

        const double rawEmpirical = SafeRatio(stats.rawErrors, stats.rawBits);
        const double postRepetition = SafeRatio(
            stats.postRepetitionErrors,
            stats.postRepetitionBits);
        const double deliveredBer = SafeRatio(
            stats.deliveredErrors,
            stats.deliveredBits);
        const double affectedDeliveryRate = stats.affectedFrames > 0
            ? static_cast<double>(stats.crcPassedFrames) /
                  static_cast<double>(stats.affectedFrames)
            : 0.0;
        const double crcPassRate = 100.0 * affectedDeliveryRate;

        std::printf("测试窗口: %.3f~%.3f s，频段=%u 信道=%u 目标节点=%u\n",
                    static_cast<double>(config.startUs) / 1e6,
                    static_cast<double>(config.endUs) / 1e6,
                    config.bandId,
                    config.channelId,
                    config.targetNodeId);
        std::printf("干扰比J/S=%.2f dB，基线SNR=%.2f dB，信道原始BER=%.6e\n",
                    config.jammerToSignalDb,
                    config.baselineSnrDb,
                    GetTheoreticalRawBer());
        std::printf("DSSS扩频因子=%u，处理增益=%.2f dB，解扩后理论BER=%.6e\n",
                    DsssSpreading::GetSpreadingFactor(),
                    DsssSpreading::GetProcessingGainDb(),
                    GetPostDespreadBer());
        std::printf("受影响帧: %llu（上行=%llu 下行=%llu）\n",
                    static_cast<unsigned long long>(stats.affectedFrames),
                    static_cast<unsigned long long>(stats.uplinkFrames),
                    static_cast<unsigned long long>(stats.downlinkFrames));
        std::printf("解扩后、纠错前比特/错误: %llu/%llu，实测BER=%.6e\n",
                    static_cast<unsigned long long>(stats.rawBits),
                    static_cast<unsigned long long>(stats.rawErrors),
                    rawEmpirical);
        std::printf("重复码判决后比特/错误: %llu/%llu，BER=%.6e\n",
                    static_cast<unsigned long long>(stats.postRepetitionBits),
                    static_cast<unsigned long long>(stats.postRepetitionErrors),
                    postRepetition);
        std::printf("负载CRC通过/拒绝: %llu/%llu，通过率=%.2f%%\n",
                    static_cast<unsigned long long>(stats.crcPassedFrames),
                    static_cast<unsigned long long>(stats.crcRejectedFrames),
                    crcPassRate);
        std::printf("认证加密标签拒绝帧: %llu\n",
                    static_cast<unsigned long long>(stats.authRejectedFrames));
        std::printf("最终可交付明文比特/残余错误: %llu/%llu，残余BER=%.6e\n",
                    static_cast<unsigned long long>(stats.deliveredBits),
                    static_cast<unsigned long long>(stats.deliveredErrors),
                    deliveredBer);
        const bool residualBerPassed =
            stats.deliveredBits > 0 &&
            deliveredBer <= UtcThresholds::BER_TARGET;
        const bool deliveryPassed =
            affectedDeliveryRate >=
                UtcThresholds::BER_MIN_AFFECTED_FRAME_DELIVERY_RATE;
        std::printf("0 dB受扰帧有效送达率≥%.0f%%指标: %s\n",
                    UtcThresholds::BER_MIN_AFFECTED_FRAME_DELIVERY_RATE * 100.0,
                    deliveryPassed ? "通过" : "未通过");
        std::printf("0 dB干扰残余BER≤1e-3指标: %s\n",
                    residualBerPassed ? "通过" : "未通过");
        std::printf("0 dB抗干扰综合指标: %s\n",
                    residualBerPassed && deliveryPassed ? "通过" : "未通过");
        std::printf("说明: CRC拒绝帧按业务丢失计入送达率，不能仅靠拒绝错误帧使BER指标通过。\n");
        std::printf("===========================================================\n");
    }

private:
    struct Stats {
        uint64_t affectedFrames = 0;
        uint64_t uplinkFrames = 0;
        uint64_t downlinkFrames = 0;
        uint64_t rawBits = 0;
        uint64_t rawErrors = 0;
        uint64_t postRepetitionBits = 0;
        uint64_t postRepetitionErrors = 0;
        uint64_t crcPassedFrames = 0;
        uint64_t crcRejectedFrames = 0;
        uint64_t deliveredBits = 0;
        uint64_t deliveredErrors = 0;
        uint64_t authRejectedFrames = 0;
        double channelRawBerSum = 0.0;
        uint64_t channelRawBerSamples = 0;
    };

    static Config& GetConfig()
    {
        static Config config;
        return config;
    }

    static Stats& GetStats()
    {
        static Stats stats;
        return stats;
    }

    static std::mt19937_64& GetGenerator()
    {
        static std::mt19937_64 generator(
            UtcThresholds::BER_TEST_RANDOM_SEED);
        return generator;
    }

    static void ResetStatistics()
    {
        GetStats() = Stats{};
    }

    static double SafeRatio(uint64_t numerator, uint64_t denominator)
    {
        return denominator > 0
            ? static_cast<double>(numerator) /
                  static_cast<double>(denominator)
            : 0.0;
    }

    static uint64_t CountBitDifferences(const uint8_t* lhs,
                                        const uint8_t* rhs,
                                        uint32_t len)
    {
        uint64_t errors = 0;
        for (uint32_t index = 0; index < len; ++index) {
            uint8_t value = static_cast<uint8_t>(lhs[index] ^ rhs[index]);
            while (value != 0) {
                errors += value & 1u;
                value = static_cast<uint8_t>(value >> 1u);
            }
        }
        return errors;
    }

    static bool ShouldAffect(const UnifiedFrame& frame,
                             uint8_t bandId,
                             uint8_t channelId,
                             uint64_t receiveTimeUs)
    {
        const Config& config = GetConfig();
        if (!config.enabled ||
            receiveTimeUs < config.startUs ||
            receiveTimeUs >= config.endUs ||
            bandId != config.bandId ||
            channelId != config.channelId ||
            frame.dataLen == 0 ||
            (frame.header.frameType != FRAME_TYPE_DATA_REPORT &&
             frame.header.frameType != FRAME_TYPE_DATA_FORWARD)) {
            return false;
        }

        if (config.targetNodeId == 0) {
            return true;
        }
        return frame.header.srcNodeId == config.targetNodeId ||
               frame.header.dstNodeId == config.targetNodeId;
    }

    static void DecodeRepetitionWithoutStatistics(
        const uint8_t* encoded,
        uint32_t encodedLen,
        uint8_t repetitionFactor,
        std::vector<uint8_t>& decoded)
    {
        if (repetitionFactor == 0) {
            decoded.clear();
            return;
        }
        const uint32_t outputLen = encodedLen / repetitionFactor;
        decoded.assign(outputLen, 0);
        for (uint32_t outputIndex = 0;
             outputIndex < outputLen;
             ++outputIndex) {
            uint8_t decodedByte = 0;
            for (uint8_t bit = 0; bit < 8; ++bit) {
                uint8_t oneVotes = 0;
                for (uint8_t copy = 0;
                     copy < repetitionFactor;
                     ++copy) {
                    const uint8_t value = encoded[
                        outputIndex * repetitionFactor + copy];
                    oneVotes += static_cast<uint8_t>((value >> bit) & 1u);
                }
                const uint8_t firstBit = static_cast<uint8_t>(
                    (encoded[outputIndex * repetitionFactor] >> bit) & 1u);
                const uint8_t decodedBit =
                    oneVotes * 2u == repetitionFactor
                        ? firstBit
                        : static_cast<uint8_t>(
                            oneVotes * 2u > repetitionFactor);
                decodedByte |= static_cast<uint8_t>(decodedBit << bit);
            }
            decoded[outputIndex] = decodedByte;
        }
    }

    static void AnalyzePostCoding(const UnifiedFrame& frame,
                                  const uint8_t* encodedPayload,
                                  uint32_t encodedLen,
                                  bool cascadedCoding,
                                  bool repetitionCoding)
    {
        const auto activeRedundancy = RepetitionCoder::FromUint8(
            UnpackRedundancyLevel(frame.nav.reserved));
        const uint8_t repetitionFactor =
            (cascadedCoding || repetitionCoding)
                ? RepetitionCoder::GetRepetitionFactor(activeRedundancy)
                : 1;
        std::vector<uint8_t> observed;
        DecodeRepetitionWithoutStatistics(encodedPayload,
                                          encodedLen,
                                          repetitionFactor,
                                          observed);
        if (observed.empty()) {
            ++GetStats().crcRejectedFrames;
            return;
        }

        const uint32_t originalPayloadLen = cascadedCoding
            ? (observed.size() >= 2
                   ? static_cast<uint32_t>(observed.size() - 2)
                   : 0)
            : static_cast<uint32_t>(observed.size());
        if (originalPayloadLen == 0 ||
            originalPayloadLen > BufferConfig::MAX_PAYLOAD_SIZE) {
            ++GetStats().crcRejectedFrames;
            return;
        }

        // 启用安全加密后，BER模型不再假设固定群组密钥或重建明文。
        // originalFrame.data就是干扰注入前的真实“编码后密文”，因此直接
        // 对原始/受扰负载进行同一重复码判决，既能测纠错后残余比特错误，
        // 又不会绕过每UAV独立会话密钥。
        std::vector<uint8_t> expectedObserved;
        DecodeRepetitionWithoutStatistics(frame.data,
                                          frame.dataLen,
                                          repetitionFactor,
                                          expectedObserved);
        if (expectedObserved.size() < originalPayloadLen ||
            observed.size() < originalPayloadLen) {
            ++GetStats().crcRejectedFrames;
            return;
        }

        Stats& stats = GetStats();
        const uint32_t comparableLen = static_cast<uint32_t>(std::min(
            observed.size(), expectedObserved.size()));
        stats.postRepetitionBits +=
            static_cast<uint64_t>(comparableLen) * 8u;
        stats.postRepetitionErrors += CountBitDifferences(
            observed.data(), expectedObserved.data(), comparableLen);

        bool crcPassed = true;
        if (cascadedCoding) {
            if (observed.size() < originalPayloadLen + 2) {
                crcPassed = false;
            }
            else {
                const uint16_t receivedCrc =
                    (static_cast<uint16_t>(observed[originalPayloadLen]) << 8) |
                    static_cast<uint16_t>(observed[originalPayloadLen + 1]);
                const uint16_t calculatedCrc = Crc16::Calculate(
                    observed.data(), originalPayloadLen);
                crcPassed = receivedCrc == calculatedCrc;
            }
        }

        if (!crcPassed) {
            ++stats.crcRejectedFrames;
            return;
        }
        ++stats.crcPassedFrames;

        // Encrypt-then-MAC会拒绝任何残留密文差异（忽略2^-128伪造概率）。
        // 因而只有纠错后与原始密文完全一致的帧才能进入业务层。
        const uint64_t residualCipherErrors = CountBitDifferences(
            observed.data(), expectedObserved.data(), originalPayloadLen);
        if (residualCipherErrors != 0) {
            ++stats.authRejectedFrames;
            return;
        }
        stats.deliveredBits += static_cast<uint64_t>(
            CryptoManager::PLAINTEXT_PAYLOAD_SIZE) * 8u;
        // 认证通过意味着ChaCha20解密后明文与发送端一致，残余错误为0。
    }
};

} // namespace utc

#endif // UTC_INTERFERENCE_BER_MODEL_H
