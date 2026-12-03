#ifndef UTC_SPECTRUM_RADIO_H
#define UTC_SPECTRUM_RADIO_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <deque>
#include <map>
#include <memory>
#include <vector>

#include "buffer-config.h"
#include "ack-service-policy.h"
#include "utc-thresholds.h"
#include "link-budget-model.h"
#include "uav-position-model.h"
#include "dsss-spreading.h"
#include "anti-jam-resource-coordinator.h"

#if __has_include("ns3/spectrum-module.h") && \
    __has_include("ns3/mobility-module.h") && \
    __has_include("ns3/propagation-module.h")
#define UTC_HAS_NS3_SPECTRUM 1

#include "ns3/aloha-noack-net-device.h"
#include "ns3/core-module.h"
#include "ns3/data-rate.h"
#include "ns3/half-duplex-ideal-phy.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"

namespace utc {

/**
 * Optimized shared ns-3 Spectrum/NetDevice backend.
 *
 * Control plane:
 *   one dedicated Sub-6 GHz SpectrumChannel, one center control PHY and one
 *   control PHY per UAV.
 *
 * Data plane:
 *   3 bands x 8 channels = 24 shared data lanes, one center PHY per lane and
 *   only one dynamically tuned data PHY per UAV.  A UAV data PHY is detached
 *   from the old SpectrumChannel and attached to the lane selected by the
 *   center resource command before its next data transmission.
 *
 * This reduces the UAV device count from N x 24 to N x 2 while preserving a
 * real shared medium for every active band/channel resource.
 */
class UtcSpectrumRadio {
public:
    static constexpr uint32_t CENTER_ENDPOINT = 0xFFFFFFFDu;

    enum class PropagationMode : uint8_t {
        TARGETED = 0,
        FULL = 1
    };

    using DeliveryCallback = std::function<void(
        const std::shared_ptr<std::vector<uint8_t>>& bytes,
        uint32_t receiverEndpoint,
        uint8_t bandId,
        uint8_t channelId)>;

    struct NomaUplinkUser {
        uint32_t uavIndex = 0;
        double rateMbps = 1.0;
        uint8_t powerLevel = 1;
        const uint8_t* data = nullptr;
        uint32_t len = 0;
    };

    struct NomaTransmissionMetrics {
        uint64_t orthogonalAirtimeUs = 0;
        uint64_t nomaAirtimeUs = 0;
        uint64_t queueDelayUs = 0;
    };

    struct MimoUplinkUser {
        uint32_t uavIndex = 0;
        double rateMbps = 1.0;
        uint8_t powerLevel = 1;
        uint8_t beamId = 0;
        const uint8_t* data = nullptr;
        uint32_t len = 0;
    };

    struct MimoTransmissionMetrics {
        uint64_t orthogonalAirtimeUs = 0;
        uint64_t mimoAirtimeUs = 0;
        uint64_t queueDelayUs = 0;
    };

    UtcSpectrumRadio() = default;

    bool Initialize(const ns3::NodeContainer& centerNodes,
                    const ns3::NodeContainer& uavNodes,
                    DeliveryCallback deliveryCallback,
                    PropagationMode propagationMode =
                        PropagationMode::TARGETED)
    {
        if (centerNodes.GetN() != 1 || uavNodes.GetN() == 0 ||
            !deliveryCallback) {
            return false;
        }

        m_centerNode = centerNodes.Get(0);
        m_uavNodes = uavNodes;
        m_deliveryCallback = std::move(deliveryCallback);
        m_propagationMode = propagationMode;
        m_links.assign(uavNodes.GetN(), {});
        m_uavRadios.assign(uavNodes.GetN(), {});
        ResetStatistics();

        InstallMobility();
        BuildSpectrumModels();
        BuildLinkBudgets();

        if (!InstallControlPlane()) {
            m_initialized = false;
            return false;
        }

        for (uint8_t bandId = 0; bandId < BAND_COUNT; ++bandId) {
            for (uint8_t channelId = 0;
                 channelId < UtcThresholds::MULTI_CHANNEL_COUNT;
                 ++channelId) {
                if (!InstallDataCenterLane(bandId, channelId)) {
                    m_initialized = false;
                    return false;
                }
            }
        }

        for (uint32_t uavIndex = 0; uavIndex < m_uavNodes.GetN(); ++uavIndex) {
            const uint16_t laneIndex = static_cast<uint16_t>(
                uavIndex % (BAND_COUNT * UtcThresholds::MULTI_CHANNEL_COUNT));
            const uint8_t bandId = static_cast<uint8_t>(
                laneIndex / UtcThresholds::MULTI_CHANNEL_COUNT);
            const uint8_t channelId = static_cast<uint8_t>(
                laneIndex % UtcThresholds::MULTI_CHANNEL_COUNT);
            if (!InstallUavDataRadio(uavIndex, bandId, channelId)) {
                m_initialized = false;
                return false;
            }
        }

        m_initialized = true;
        return true;
    }

    bool IsInitialized() const
    {
        return m_initialized;
    }

    uint64_t GetPendingDataTransmissionCount() const
    {
        return m_pendingDataTransmissions;
    }

    PropagationMode GetPropagationMode() const
    {
        return m_propagationMode;
    }

    const char* GetPropagationModeName() const
    {
        return m_propagationMode == PropagationMode::FULL
            ? "full"
            : "targeted";
    }

    bool SetUavPosition(uint32_t uavIndex,
                        const UavPositionMeters& position)
    {
        if (!m_initialized || uavIndex >= m_uavNodes.GetN()) {
            return false;
        }
        ns3::Ptr<ns3::MobilityModel> mobility =
            m_uavNodes.Get(uavIndex)->GetObject<ns3::MobilityModel>();
        if (!mobility) {
            return false;
        }
        mobility->SetPosition(ns3::Vector(position.x,
                                          position.y,
                                          position.z));
        return true;
    }

    void RefreshAllLinkBudgets()
    {
        if (m_initialized) {
            BuildLinkBudgets();
        }
    }

    double GetCachedDistanceMeters(uint32_t uavIndex,
                                   uint8_t bandId = 0) const
    {
        if (uavIndex >= m_links.size() || bandId >= BAND_COUNT) {
            return -1.0;
        }
        return m_links[uavIndex][bandId].distanceMeters;
    }

    double GetMobilityDistanceMeters(uint32_t uavIndex) const
    {
        if (uavIndex >= m_uavNodes.GetN() || !m_centerNode) {
            return -1.0;
        }
        const ns3::Ptr<ns3::MobilityModel> centerMobility =
            m_centerNode->GetObject<ns3::MobilityModel>();
        const ns3::Ptr<ns3::MobilityModel> uavMobility =
            m_uavNodes.Get(uavIndex)->GetObject<ns3::MobilityModel>();
        if (!centerMobility || !uavMobility) {
            return -1.0;
        }
        return centerMobility->GetDistanceFrom(uavMobility);
    }

    void SetAckServiceMode(AckServiceMode mode) { m_ackServiceMode = mode; }

    bool SendUavToCenter(uint32_t uavIndex,
                         uint8_t bandId,
                         uint8_t channelId,
                         double rateMbps,
                         uint8_t powerLevel,
                         const uint8_t* data,
                         uint32_t len,
                         bool controlPlane = false,
                         bool backgroundControl = false,
                         bool eligibleReport = false)
    {
        return SendUnicast(uavIndex,
                           bandId,
                           channelId,
                           rateMbps,
                           powerLevel,
                           false,
                           controlPlane,
                           data,
                           len, backgroundControl, eligibleReport);
    }

    bool SendNomaUplinkPair(const NomaUplinkUser& first,
                              const NomaUplinkUser& second,
                              uint8_t bandId,
                              uint8_t channelId,
                              NomaTransmissionMetrics* metrics = nullptr)
    {
        if (!m_initialized ||
            m_propagationMode != PropagationMode::TARGETED ||
            first.uavIndex == second.uavIndex ||
            first.uavIndex >= m_uavRadios.size() ||
            second.uavIndex >= m_uavRadios.size() ||
            first.data == nullptr || second.data == nullptr ||
            first.len == 0 || second.len == 0) {
            return false;
        }

        bandId = std::min<uint8_t>(bandId, BAND_COUNT - 1);
        channelId = static_cast<uint8_t>(
            channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        const uint64_t decisionTimeUs = static_cast<uint64_t>(
            ns3::Simulator::Now().GetMicroSeconds());
        if (DsssSpreading::ShouldProtect(
                decisionTimeUs, bandId, channelId,
                static_cast<uint16_t>(first.uavIndex + 1)) ||
            DsssSpreading::ShouldProtect(
                decisionTimeUs, bandId, channelId,
                static_cast<uint16_t>(second.uavIndex + 1))) {
            return false;
        }

        UavRadio& firstRadio = m_uavRadios[first.uavIndex];
        UavRadio& secondRadio = m_uavRadios[second.uavIndex];
        DataLane& lane = m_dataLanes[bandId][channelId];
        if (!lane.centerDevice || !lane.centerPhy ||
            !firstRadio.dataDevice || !firstRadio.dataPhy ||
            !secondRadio.dataDevice || !secondRadio.dataPhy) {
            return false;
        }

        const uint8_t firstPower = std::min<uint8_t>(first.powerLevel, 3);
        const uint8_t secondPower = std::min<uint8_t>(second.powerLevel, 3);
        const LinkBudget& firstLink = m_links[first.uavIndex][bandId];
        const LinkBudget& secondLink = m_links[second.uavIndex][bandId];
        const double firstReliableMbps = EstimateReliableRateMbpsForDistance(
            firstLink.distanceMeters, bandId, firstPower, false);
        const double secondReliableMbps = EstimateReliableRateMbpsForDistance(
            secondLink.distanceMeters, bandId, secondPower, false);
        const double firstAppliedMbps = ApplyRateLimit(
            first.rateMbps, bandId, firstReliableMbps, false);
        const double secondAppliedMbps = ApplyRateLimit(
            second.rateMbps, bandId, secondReliableMbps, false);
        const uint64_t firstRateBps = ToRateBps(firstAppliedMbps);
        const uint64_t secondRateBps = ToRateBps(secondAppliedMbps);
        const ns3::Time firstDuration = CalculateTxDuration(
            first.len, firstRateBps);
        const ns3::Time secondDuration = CalculateTxDuration(
            second.len, secondRateBps);
        const ns3::Time pairDuration = std::max(firstDuration,
                                                secondDuration);
        const uint64_t firstAirtimeUs = static_cast<uint64_t>(
            std::max<int64_t>(1, firstDuration.GetMicroSeconds()));
        const uint64_t secondAirtimeUs = static_cast<uint64_t>(
            std::max<int64_t>(1, secondDuration.GetMicroSeconds()));
        const uint64_t orthogonalAirtimeUs = firstAirtimeUs +
            secondAirtimeUs;
        const uint64_t pairAirtimeUs = static_cast<uint64_t>(
            std::max<int64_t>(1, pairDuration.GetMicroSeconds()));
        const bool firstTune = firstRadio.activeBandId != bandId ||
            firstRadio.activeChannelId != channelId;
        const bool secondTune = secondRadio.activeBandId != bandId ||
            secondRadio.activeChannelId != channelId;
        const ns3::Time now = ns3::Simulator::Now();
        const ns3::Time tuneDelay = firstTune || secondTune
            ? ns3::MicroSeconds(
                  UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US)
            : ns3::MicroSeconds(0);
        const ns3::Time txStart = std::max(
            std::max(now + tuneDelay, lane.nextAvailable),
            std::max(firstRadio.dataNextAvailable,
                     secondRadio.dataNextAvailable));
        const uint64_t guardUs = std::max(firstLink.propagationGuardUs,
                                          secondLink.propagationGuardUs);
        const ns3::Time busyUntil = txStart + pairDuration +
            ns3::MicroSeconds(guardUs);
        lane.nextAvailable = busyUntil;
        firstRadio.dataNextAvailable = busyUntil;
        secondRadio.dataNextAvailable = busyUntil;
        m_pendingDataTransmissions += 2;
        ns3::Simulator::Schedule(
            busyUntil - now + ns3::MicroSeconds(
                UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US +
                UtcThresholds::SCHED_SLOT_DURATION_US),
            [this]() {
                m_pendingDataTransmissions =
                    m_pendingDataTransmissions >= 2
                        ? m_pendingDataTransmissions - 2
                        : 0;
            });
        RecordDataQueueDelay(txStart - now);
        RecordDataQueueDelay(txStart - now);
        const uint64_t queueDelayUs = static_cast<uint64_t>(
            std::max<int64_t>(0, (txStart - now).GetMicroSeconds()));
        if (metrics != nullptr) {
            metrics->orthogonalAirtimeUs = orthogonalAirtimeUs;
            metrics->nomaAirtimeUs = pairAirtimeUs;
            metrics->queueDelayUs = queueDelayUs;
        }
        ++m_nomaPairTransmissions;
        m_nomaPairedUserFrames += 2;
        if (orthogonalAirtimeUs > pairAirtimeUs) {
            m_nomaAirtimeSavedUs += orthogonalAirtimeUs - pairAirtimeUs;
        }
        if (firstTune) {
            ++m_dataTuneCount;
            m_dataTuneDelayUs +=
                UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US;
        }
        if (secondTune) {
            ++m_dataTuneCount;
            m_dataTuneDelayUs +=
                UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US;
        }

        auto firstBytes = std::make_shared<std::vector<uint8_t>>(
            first.data, first.data + first.len);
        auto secondBytes = std::make_shared<std::vector<uint8_t>>(
            second.data, second.data + second.len);
        ++m_sendCalls;
        ++m_sendCalls;
        ++m_dataSendCalls;
        ++m_dataSendCalls;
        ns3::Simulator::Schedule(
            txStart - now,
            [this, first, second, firstBytes, secondBytes, bandId,
             channelId, firstPower, secondPower, firstAppliedMbps,
             secondAppliedMbps, firstReliableMbps, secondReliableMbps,
             pairDuration, firstLink, secondLink]() {
                if (!TuneUavDataRadio(first.uavIndex, bandId, channelId,
                                      firstPower) ||
                    !TuneUavDataRadio(second.uavIndex, bandId, channelId,
                                      secondPower)) {
                    m_sendFailures += 2;
                    return;
                }

                RecordSuccessfulSend(bandId, channelId, first.len,
                                     first.rateMbps, firstAppliedMbps,
                                     firstReliableMbps, false);
                RecordSuccessfulSend(bandId, channelId, second.len,
                                     second.rateMbps, secondAppliedMbps,
                                     secondReliableMbps, false);
                m_targetedDataFrames += 2;

                const uint32_t activeReceivers =
                    m_dataLanes[bandId][channelId].activeUavCount + 1;
                if (activeReceivers > 1) {
                    m_targetedAvoidedPhyCandidates +=
                        static_cast<uint64_t>(activeReceivers - 1) * 2;
                }

                const uint64_t firstPropagationUs = static_cast<uint64_t>(
                    std::ceil(std::max(1.0, firstLink.distanceMeters) /
                              UtcThresholds::SPEED_OF_LIGHT_MPS * 1e6));
                const uint64_t secondPropagationUs = static_cast<uint64_t>(
                    std::ceil(std::max(1.0, secondLink.distanceMeters) /
                              UtcThresholds::SPEED_OF_LIGHT_MPS * 1e6));
                const uint64_t processingUs =
                    UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US;
                const ns3::Time firstDelivery = pairDuration +
                    ns3::MicroSeconds(firstPropagationUs + processingUs);
                const ns3::Time secondDelivery = pairDuration +
                    ns3::MicroSeconds(secondPropagationUs + processingUs);
                ns3::Simulator::Schedule(
                    firstDelivery,
                    [this, firstBytes, bandId, channelId, first]() {
                        ++m_receiveSuccess;
                        ++m_bandRxFrames[bandId];
                        ++m_bandChannelRxFrames[bandId][channelId];
                        m_bandRxBytes[bandId] += first.len;
                        if (m_deliveryCallback) {
                            m_deliveryCallback(firstBytes, CENTER_ENDPOINT,
                                               bandId, channelId);
                        }
                    });
                ns3::Simulator::Schedule(
                    secondDelivery,
                    [this, secondBytes, bandId, channelId, second]() {
                        ++m_receiveSuccess;
                        ++m_bandRxFrames[bandId];
                        ++m_bandChannelRxFrames[bandId][channelId];
                        m_bandRxBytes[bandId] += second.len;
                        if (m_deliveryCallback) {
                            m_deliveryCallback(secondBytes, CENTER_ENDPOINT,
                                               bandId, channelId);
                        }
                    });
            });
        return true;
    }

    bool SendMimoUplinkPair(const MimoUplinkUser& first,
                              const MimoUplinkUser& second,
                              uint8_t bandId,
                              uint8_t channelId,
                              MimoTransmissionMetrics* metrics = nullptr)
    {
        if (!m_initialized ||
            m_propagationMode != PropagationMode::TARGETED ||
            first.uavIndex == second.uavIndex ||
            first.uavIndex >= m_uavRadios.size() ||
            second.uavIndex >= m_uavRadios.size() ||
            first.data == nullptr || second.data == nullptr ||
            first.len == 0 || second.len == 0 ||
            first.beamId == second.beamId) {
            return false;
        }

        bandId = std::min<uint8_t>(bandId, BAND_COUNT - 1);
        channelId = static_cast<uint8_t>(
            channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        const uint64_t decisionTimeUs = static_cast<uint64_t>(
            ns3::Simulator::Now().GetMicroSeconds());
        if (DsssSpreading::ShouldProtect(
                decisionTimeUs, bandId, channelId,
                static_cast<uint16_t>(first.uavIndex + 1)) ||
            DsssSpreading::ShouldProtect(
                decisionTimeUs, bandId, channelId,
                static_cast<uint16_t>(second.uavIndex + 1))) {
            return false;
        }

        UavRadio& firstRadio = m_uavRadios[first.uavIndex];
        UavRadio& secondRadio = m_uavRadios[second.uavIndex];
        DataLane& lane = m_dataLanes[bandId][channelId];
        if (!lane.centerDevice || !lane.centerPhy ||
            !firstRadio.dataDevice || !firstRadio.dataPhy ||
            !secondRadio.dataDevice || !secondRadio.dataPhy) {
            return false;
        }

        const uint8_t firstPower = std::min<uint8_t>(first.powerLevel, 3);
        const uint8_t secondPower = std::min<uint8_t>(second.powerLevel, 3);
        const LinkBudget& firstLink = m_links[first.uavIndex][bandId];
        const LinkBudget& secondLink = m_links[second.uavIndex][bandId];
        const double firstReliableMbps = EstimateReliableRateMbpsForDistance(
            firstLink.distanceMeters, bandId, firstPower, false);
        const double secondReliableMbps = EstimateReliableRateMbpsForDistance(
            secondLink.distanceMeters, bandId, secondPower, false);
        const double firstAppliedMbps = ApplyRateLimit(
            first.rateMbps, bandId, firstReliableMbps, false);
        const double secondAppliedMbps = ApplyRateLimit(
            second.rateMbps, bandId, secondReliableMbps, false);
        const ns3::Time firstDuration = CalculateTxDuration(
            first.len, ToRateBps(firstAppliedMbps));
        const ns3::Time secondDuration = CalculateTxDuration(
            second.len, ToRateBps(secondAppliedMbps));
        const ns3::Time pairDuration = std::max(firstDuration,
                                                secondDuration);
        const uint64_t firstAirtimeUs = static_cast<uint64_t>(
            std::max<int64_t>(1, firstDuration.GetMicroSeconds()));
        const uint64_t secondAirtimeUs = static_cast<uint64_t>(
            std::max<int64_t>(1, secondDuration.GetMicroSeconds()));
        const uint64_t orthogonalAirtimeUs = firstAirtimeUs +
            secondAirtimeUs;
        const uint64_t pairAirtimeUs = static_cast<uint64_t>(
            std::max<int64_t>(1, pairDuration.GetMicroSeconds()));
        const bool firstTune = firstRadio.activeBandId != bandId ||
            firstRadio.activeChannelId != channelId;
        const bool secondTune = secondRadio.activeBandId != bandId ||
            secondRadio.activeChannelId != channelId;
        const ns3::Time now = ns3::Simulator::Now();
        const ns3::Time tuneDelay = firstTune || secondTune
            ? ns3::MicroSeconds(
                  UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US)
            : ns3::MicroSeconds(0);
        const ns3::Time txStart = std::max(
            std::max(now + tuneDelay, lane.nextAvailable),
            std::max(firstRadio.dataNextAvailable,
                     secondRadio.dataNextAvailable));
        const uint64_t guardUs = std::max(firstLink.propagationGuardUs,
                                          secondLink.propagationGuardUs);
        const ns3::Time busyUntil = txStart + pairDuration +
            ns3::MicroSeconds(guardUs);
        lane.nextAvailable = busyUntil;
        firstRadio.dataNextAvailable = busyUntil;
        secondRadio.dataNextAvailable = busyUntil;
        m_pendingDataTransmissions += 2;
        ns3::Simulator::Schedule(
            busyUntil - now + ns3::MicroSeconds(
                UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US +
                UtcThresholds::SCHED_SLOT_DURATION_US),
            [this]() {
                m_pendingDataTransmissions =
                    m_pendingDataTransmissions >= 2
                        ? m_pendingDataTransmissions - 2
                        : 0;
            });
        RecordDataQueueDelay(txStart - now);
        RecordDataQueueDelay(txStart - now);
        const uint64_t queueDelayUs = static_cast<uint64_t>(
            std::max<int64_t>(0, (txStart - now).GetMicroSeconds()));
        if (metrics != nullptr) {
            metrics->orthogonalAirtimeUs = orthogonalAirtimeUs;
            metrics->mimoAirtimeUs = pairAirtimeUs;
            metrics->queueDelayUs = queueDelayUs;
        }
        ++m_mimoPairTransmissions;
        m_mimoSpatialUserFrames += 2;
        if (orthogonalAirtimeUs > pairAirtimeUs) {
            m_mimoAirtimeSavedUs += orthogonalAirtimeUs - pairAirtimeUs;
        }
        if (firstTune) {
            ++m_dataTuneCount;
            m_dataTuneDelayUs +=
                UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US;
        }
        if (secondTune) {
            ++m_dataTuneCount;
            m_dataTuneDelayUs +=
                UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US;
        }

        auto firstBytes = std::make_shared<std::vector<uint8_t>>(
            first.data, first.data + first.len);
        auto secondBytes = std::make_shared<std::vector<uint8_t>>(
            second.data, second.data + second.len);
        m_sendCalls += 2;
        m_dataSendCalls += 2;
        ns3::Simulator::Schedule(
            txStart - now,
            [this, first, second, firstBytes, secondBytes, bandId,
             channelId, firstPower, secondPower, firstAppliedMbps,
             secondAppliedMbps, firstReliableMbps, secondReliableMbps,
             pairDuration, firstLink, secondLink]() {
                if (!TuneUavDataRadio(first.uavIndex, bandId, channelId,
                                      firstPower) ||
                    !TuneUavDataRadio(second.uavIndex, bandId, channelId,
                                      secondPower)) {
                    m_sendFailures += 2;
                    return;
                }

                RecordSuccessfulSend(bandId, channelId, first.len,
                                     first.rateMbps, firstAppliedMbps,
                                     firstReliableMbps, false);
                RecordSuccessfulSend(bandId, channelId, second.len,
                                     second.rateMbps, secondAppliedMbps,
                                     secondReliableMbps, false);
                m_targetedDataFrames += 2;
                const uint32_t activeReceivers =
                    m_dataLanes[bandId][channelId].activeUavCount + 1;
                if (activeReceivers > 1) {
                    m_targetedAvoidedPhyCandidates +=
                        static_cast<uint64_t>(activeReceivers - 1) * 2;
                }

                const uint64_t firstPropagationUs = static_cast<uint64_t>(
                    std::ceil(std::max(1.0, firstLink.distanceMeters) /
                              UtcThresholds::SPEED_OF_LIGHT_MPS * 1e6));
                const uint64_t secondPropagationUs = static_cast<uint64_t>(
                    std::ceil(std::max(1.0, secondLink.distanceMeters) /
                              UtcThresholds::SPEED_OF_LIGHT_MPS * 1e6));
                const uint64_t processingUs =
                    UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US;
                const ns3::Time firstDelivery = pairDuration +
                    ns3::MicroSeconds(firstPropagationUs + processingUs);
                const ns3::Time secondDelivery = pairDuration +
                    ns3::MicroSeconds(secondPropagationUs + processingUs);
                ns3::Simulator::Schedule(
                    firstDelivery,
                    [this, firstBytes, bandId, channelId, first]() {
                        ++m_receiveSuccess;
                        ++m_bandRxFrames[bandId];
                        ++m_bandChannelRxFrames[bandId][channelId];
                        m_bandRxBytes[bandId] += first.len;
                        if (m_deliveryCallback) {
                            m_deliveryCallback(firstBytes, CENTER_ENDPOINT,
                                               bandId, channelId);
                        }
                    });
                ns3::Simulator::Schedule(
                    secondDelivery,
                    [this, secondBytes, bandId, channelId, second]() {
                        ++m_receiveSuccess;
                        ++m_bandRxFrames[bandId];
                        ++m_bandChannelRxFrames[bandId][channelId];
                        m_bandRxBytes[bandId] += second.len;
                        if (m_deliveryCallback) {
                            m_deliveryCallback(secondBytes, CENTER_ENDPOINT,
                                               bandId, channelId);
                        }
                    });
            });
        return true;
    }

    bool SendCenterToUav(uint32_t uavIndex,
                         uint8_t bandId,
                         uint8_t channelId,
                         double rateMbps,
                         uint8_t powerLevel,
                         const uint8_t* data,
                         uint32_t len,
                         bool controlPlane = false,
                         bool backgroundControl = false)
    {
        return SendUnicast(uavIndex,
                           bandId,
                           channelId,
                           rateMbps,
                           powerLevel,
                           true,
                           controlPlane,
                           data,
                           len, backgroundControl);
    }

    uint32_t BroadcastCenterToUavs(double rateMbps,
                                   uint8_t powerLevel,
                                   const uint8_t* data,
                                   uint32_t len,
                                   bool backgroundControl = false)
    {
        ++m_sendCalls;
        ++m_controlSendCalls;
        if (!m_initialized || data == nullptr || len == 0 ||
            m_uavNodes.GetN() == 0 || !m_controlLane.centerDevice ||
            !m_controlLane.centerPhy) {
            ++m_sendFailures;
            return 0;
        }

        powerLevel = std::min<uint8_t>(powerLevel, 3);
        const double reliableRateLimitMbps = EstimateReliableRateMbpsForDistance(
            m_maxDistanceMeters,
            CONTROL_BAND_ID,
            powerLevel,
            true);
        const double appliedRateMbps = ApplyRateLimit(
            rateMbps,
            CONTROL_BAND_ID,
            reliableRateLimitMbps,
            true);
        const uint64_t rateBps = ToRateBps(appliedRateMbps);
        ns3::Ptr<ns3::Packet> packet = ns3::Create<ns3::Packet>(data, len);
        const ns3::Address broadcastAddress =
            m_controlLane.centerDevice->GetBroadcast();

        QueueControlBroadcast(
            len,
            rateBps,
            [this,
             packet,
             broadcastAddress,
             rateBps,
             powerLevel,
             len,
             rateMbps,
             appliedRateMbps,
             reliableRateLimitMbps]() {
                m_controlLane.centerPhy->SetRate(ns3::DataRate(rateBps));
                m_controlLane.centerPhy->SetTxPowerSpectralDensity(
                    m_controlTxPsd[CONTROL_BAND_ID][CONTROL_CHANNEL_ID]
                                  [powerLevel]);
                const bool sent = m_controlLane.centerDevice->Send(
                    packet,
                    broadcastAddress,
                    UtcThresholds::SPECTRUM_PROTOCOL_NUMBER);
                if (!sent) {
                    ++m_sendFailures;
                    return;
                }
                RecordSuccessfulSend(CONTROL_BAND_ID,
                                     CONTROL_CHANNEL_ID,
                                     len,
                                     rateMbps,
                                     appliedRateMbps,
                                     reliableRateLimitMbps,
                                     true);
                ++m_broadcastFrames;
            }, backgroundControl);
        return m_uavNodes.GetN();
    }

    void PrintStatistics(double simTimeSeconds) const
    {
        const double safeSeconds = simTimeSeconds > 0.0
            ? simTimeSeconds
            : 1.0;
        const uint64_t centerDevices =
            1 + BAND_COUNT * UtcThresholds::MULTI_CHANNEL_COUNT;
        const uint64_t uavDevices =
            static_cast<uint64_t>(m_uavRadios.size()) * 2;

        std::printf("\n==================== ns-3 Spectrum/NetDevice统计 ====================\n");
        std::printf("后端: 控制/数据分离 + UAV单活动数据PHY + 动态调谐\n");
        std::printf("Spectrum传播模式: %s（targeted=目标端系统级传播，full=共享PHY传播）\n",
                    GetPropagationModeName());
        std::printf("控制信道: 1条Sub-6GHz专用共享信道；数据资源: %u频段 × %u信道 = %u条\n",
                    BAND_COUNT,
                    UtcThresholds::MULTI_CHANNEL_COUNT,
                    BAND_COUNT * UtcThresholds::MULTI_CHANNEL_COUNT);
        std::printf("设备总量: 中心=%llu，UAV=%zu × 2PHY = %llu，总计=%llu（v10为%zu）\n",
                    static_cast<unsigned long long>(centerDevices),
                    m_uavRadios.size(),
                    static_cast<unsigned long long>(uavDevices),
                    static_cast<unsigned long long>(centerDevices + uavDevices),
                    m_uavRadios.size() * BAND_COUNT *
                        UtcThresholds::MULTI_CHANNEL_COUNT +
                        BAND_COUNT * UtcThresholds::MULTI_CHANNEL_COUNT);
        std::printf("NetDevice发送调用/成功/失败: %llu/%llu/%llu\n",
                    static_cast<unsigned long long>(m_sendCalls),
                    static_cast<unsigned long long>(m_sendSuccess),
                    static_cast<unsigned long long>(m_sendFailures));
        std::printf("控制/数据发送调用: %llu/%llu，共享广播=%llu，成功接收=%llu，PHY错误=%llu\n",
                    static_cast<unsigned long long>(m_controlSendCalls),
                    static_cast<unsigned long long>(m_dataSendCalls),
                    static_cast<unsigned long long>(m_broadcastFrames),
                    static_cast<unsigned long long>(m_receiveSuccess),
                    static_cast<unsigned long long>(m_phyRxErrors));
        std::printf("targeted/full数据帧: %llu/%llu，targeted避免的非目标PHY候选接收约=%llu\n",
                    static_cast<unsigned long long>(m_targetedDataFrames),
                    static_cast<unsigned long long>(m_fullDataFrames),
                    static_cast<unsigned long long>(m_targetedAvoidedPhyCandidates));
        std::printf("NOMA同时传播对/用户帧/统一空口节省: %llu/%llu/%llu us\n",
                    static_cast<unsigned long long>(m_nomaPairTransmissions),
                    static_cast<unsigned long long>(m_nomaPairedUserFrames),
                    static_cast<unsigned long long>(m_nomaAirtimeSavedUs));
        std::printf("MIMO同时传播对/空间流帧/统一空口节省: %llu/%llu/%llu us\n",
                    static_cast<unsigned long long>(m_mimoPairTransmissions),
                    static_cast<unsigned long long>(m_mimoSpatialUserFrames),
                    static_cast<unsigned long long>(m_mimoAirtimeSavedUs));

        const double averageRequestedRate = m_sendSuccess > 0
            ? m_requestedRateSumMbps / static_cast<double>(m_sendSuccess)
            : 0.0;
        const double averageAppliedRate = m_sendSuccess > 0
            ? m_appliedRateSumMbps / static_cast<double>(m_sendSuccess)
            : 0.0;
        const double averageReliableRate = m_sendSuccess > 0
            ? m_reliableRateSumMbps / static_cast<double>(m_sendSuccess)
            : 0.0;
        std::printf("请求/实际平均PHY速率: %.2f/%.2f Mbps，配置限幅=%llu次\n",
                    averageRequestedRate,
                    averageAppliedRate,
                    static_cast<unsigned long long>(m_rateClamped));
        std::printf("功率/距离自适应可靠速率: 平均上限=%.2f Mbps 容量限幅=%llu次 最大传播保护=%llu us\n",
                    averageReliableRate,
                    static_cast<unsigned long long>(m_capacityRateClamped),
                    static_cast<unsigned long long>(m_maxPropagationGuardUs));

        const double averageControlDelayUs = m_controlQueuedFrames > 0
            ? static_cast<double>(m_controlQueueDelayUs) /
                  static_cast<double>(m_controlQueuedFrames)
            : 0.0;
        const double averageDataDelayUs = m_dataQueuedFrames > 0
            ? static_cast<double>(m_dataQueueDelayUs) /
                  static_cast<double>(m_dataQueuedFrames)
            : 0.0;
        const char* classes[] = {"ack", "report", "protected"};
        for (size_t i = 0; i < 3; ++i) {
            const size_t pending[] = {m_backgroundControl.size(),
                                     m_foregroundControl.size() - m_protectedControlCount,
                                     m_protectedControlCount};
            std::printf("[ACK_SERVICE] class=%s served=%llu wait_sum_us=%llu wait_max_us=%llu airtime_ns=%llu pending=%zu advances=%llu\n",
                classes[i], static_cast<unsigned long long>(m_ackStudyServed[i]),
                static_cast<unsigned long long>(m_ackStudyWaitUs[i]),
                static_cast<unsigned long long>(m_ackStudyMaxWaitUs[i]),
                static_cast<unsigned long long>(m_ackStudyAirtimeNs[i]), pending[i],
                static_cast<unsigned long long>(m_ackAdvances));
        }
        std::printf("控制信道仲裁: 排队=%llu 平均/最大=%.3f/%llu us\n",
                    static_cast<unsigned long long>(m_controlQueuedFrames),
                    averageControlDelayUs,
                    static_cast<unsigned long long>(m_controlMaxQueueDelayUs));
        std::printf("数据PHY/TDD仲裁: 排队=%llu 平均/最大=%.3f/%llu us 超过%llu us=%llu\n",
                    static_cast<unsigned long long>(m_dataQueuedFrames),
                    averageDataDelayUs,
                    static_cast<unsigned long long>(m_dataMaxQueueDelayUs),
                    static_cast<unsigned long long>(
                        UtcThresholds::SPECTRUM_TDD_QUEUE_WARNING_US),
                    static_cast<unsigned long long>(m_dataQueueWarnings));
        std::printf("UAV数据PHY动态调谐: 次数=%llu 累计调谐等待=%llu us 单次=%llu us\n",
                    static_cast<unsigned long long>(m_dataTuneCount),
                    static_cast<unsigned long long>(m_dataTuneDelayUs),
                    static_cast<unsigned long long>(
                        UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US));

        for (uint8_t bandId = 0; bandId < BAND_COUNT; ++bandId) {
            const double txMbps = static_cast<double>(m_bandTxBytes[bandId]) *
                                  8.0 / safeSeconds / 1e6;
            const double rxMbps = static_cast<double>(m_bandRxBytes[bandId]) *
                                  8.0 / safeSeconds / 1e6;
            std::printf("  频段%u: 活动UAV=%u 发送帧=%llu 接收帧=%llu PHY错误=%llu 空口=%.2f/%.2fMbps\n",
                        bandId,
                        CountActiveUavsInBand(bandId),
                        static_cast<unsigned long long>(m_bandTxFrames[bandId]),
                        static_cast<unsigned long long>(m_bandRxFrames[bandId]),
                        static_cast<unsigned long long>(m_bandPhyErrors[bandId]),
                        txMbps,
                        rxMbps);
            std::printf("    8数据共享信道 活动UAV/发送/接收:");
            for (uint8_t channelId = 0;
                 channelId < UtcThresholds::MULTI_CHANNEL_COUNT;
                 ++channelId) {
                std::printf(" ch%u=%u/%llu/%llu",
                            channelId,
                            m_dataLanes[bandId][channelId].activeUavCount,
                            static_cast<unsigned long long>(
                                m_bandChannelTxFrames[bandId][channelId]),
                            static_cast<unsigned long long>(
                                m_bandChannelRxFrames[bandId][channelId]));
            }
            std::printf("\n");
        }
        std::printf("===================================================================\n");
    }

private:
    static constexpr uint8_t BAND_COUNT = 3;
    static constexpr uint8_t CONTROL_BAND_ID = 0;
    static constexpr uint8_t CONTROL_CHANNEL_ID = 0;

    struct LinkBudget {
        double distanceMeters = 1.0;
        uint64_t propagationGuardUs = UtcThresholds::SPECTRUM_TDD_GUARD_US;
    };

    struct ControlLane {
        ns3::Ptr<ns3::SpectrumChannel> channel;
        ns3::Ptr<ns3::NetDevice> centerDevice;
        ns3::Ptr<ns3::HalfDuplexIdealPhy> centerPhy;
        std::vector<ns3::Ptr<ns3::NetDevice>> uavDevices;
        std::vector<ns3::Ptr<ns3::HalfDuplexIdealPhy>> uavPhys;
        ns3::Time nextAvailable = ns3::Seconds(0);
    };

    struct DataLane {
        ns3::Ptr<ns3::SpectrumChannel> channel;
        ns3::Ptr<ns3::NetDevice> centerDevice;
        ns3::Ptr<ns3::HalfDuplexIdealPhy> centerPhy;
        ns3::Time nextAvailable = ns3::Seconds(0);
        uint32_t activeUavCount = 0;
    };

    struct UavRadio {
        ns3::Ptr<ns3::NetDevice> controlDevice;
        ns3::Ptr<ns3::HalfDuplexIdealPhy> controlPhy;
        ns3::Ptr<ns3::NetDevice> dataDevice;
        ns3::Ptr<ns3::HalfDuplexIdealPhy> dataPhy;
        uint8_t activeBandId = 0;
        uint8_t activeChannelId = 0;
        ns3::Time controlNextAvailable = ns3::Seconds(0);
        ns3::Time dataNextAvailable = ns3::Seconds(0);
    };

    struct DeviceEndpoint {
        uint32_t receiverEndpoint = CENTER_ENDPOINT;
        uint8_t bandId = 0;
        uint8_t channelId = 0;
        bool controlPlane = false;
    };

    static double DbmToW(double dbm)
    {
        return std::pow(10.0, (dbm - 30.0) / 10.0);
    }

    static uint64_t ToRateBps(double rateMbps)
    {
        return std::max<uint64_t>(
            1,
            static_cast<uint64_t>(rateMbps * 1e6));
    }

    static double GetBandCenterHz(uint8_t bandId)
    {
        return LinkBudgetModel::GetBandCenterHz(bandId);
    }

    static double GetBandBandwidthHz(uint8_t bandId)
    {
        return LinkBudgetModel::GetBandBandwidthHz(bandId);
    }

    static double GetBandMaxTxDbm(uint8_t bandId)
    {
        return LinkBudgetModel::GetBandMaxTxDbm(bandId);
    }

    static double GetBandLinkGainDb(uint8_t bandId)
    {
        return LinkBudgetModel::GetBandLinkGainDb(bandId);
    }

    static double GetPowerBackoffDb(uint8_t powerLevel)
    {
        return LinkBudgetModel::GetPowerBackoffDb(powerLevel);
    }

    static double GetBandRateLimitMbps(uint8_t bandId)
    {
        return LinkBudgetModel::GetBandRateLimitMbps(bandId);
    }

    void ResetStatistics()
    {
        m_sendCalls = 0;
        m_sendSuccess = 0;
        m_sendFailures = 0;
        m_pendingDataTransmissions = 0;
        m_receiveSuccess = 0;
        m_phyRxErrors = 0;
        m_broadcastFrames = 0;
        m_controlSendCalls = 0;
        m_dataSendCalls = 0;
        m_rateClamped = 0;
        m_capacityRateClamped = 0;
        m_reliableRateSumMbps = 0.0;
        m_maxPropagationGuardUs = 0;
        m_maxDistanceMeters = 1.0;
        m_controlQueuedFrames = 0;
        m_controlQueueDelayUs = 0;
        m_controlMaxQueueDelayUs = 0;
        m_dataQueuedFrames = 0;
        m_dataQueueDelayUs = 0;
        m_dataMaxQueueDelayUs = 0;
        m_dataQueueWarnings = 0;
        m_dataTuneCount = 0;
        m_dataTuneDelayUs = 0;
        m_targetedDataFrames = 0;
        m_fullDataFrames = 0;
        m_targetedAvoidedPhyCandidates = 0;
        m_nomaPairTransmissions = 0;
        m_nomaPairedUserFrames = 0;
        m_nomaAirtimeSavedUs = 0;
        m_mimoPairTransmissions = 0;
        m_mimoSpatialUserFrames = 0;
        m_mimoAirtimeSavedUs = 0;
        m_requestedRateSumMbps = 0.0;
        m_appliedRateSumMbps = 0.0;
        m_bandTxFrames.fill(0);
        m_bandRxFrames.fill(0);
        m_bandPhyErrors.fill(0);
        m_bandTxBytes.fill(0);
        m_bandRxBytes.fill(0);
        m_maxPropagationGuardUsByBand.fill(0);
        for (auto& row : m_bandChannelTxFrames) {
            row.fill(0);
        }
        for (auto& row : m_bandChannelRxFrames) {
            row.fill(0);
        }
        m_deviceEndpoints.clear();
    }

    void InstallMobility()
    {
        ns3::MobilityHelper mobility;
        mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        ns3::NodeContainer centerContainer;
        centerContainer.Add(m_centerNode);
        mobility.Install(centerContainer);
        mobility.Install(m_uavNodes);

        m_centerNode->GetObject<ns3::MobilityModel>()->SetPosition(
            ns3::Vector(0.0,
                        0.0,
                        UtcThresholds::SPECTRUM_CENTER_ALTITUDE_M));
        for (uint32_t index = 0; index < m_uavNodes.GetN(); ++index) {
            const uint16_t nodeId = static_cast<uint16_t>(index + 1);
            const UavPositionMeters position =
                UavPositionModel::GetPositionMeters(nodeId);
            m_uavNodes.Get(index)->GetObject<ns3::MobilityModel>()->SetPosition(
                ns3::Vector(position.x, position.y, position.z));
        }
    }

    void BuildLinkBudgets()
    {
        const ns3::Vector centerPosition =
            m_centerNode->GetObject<ns3::MobilityModel>()->GetPosition();
        for (uint32_t uavIndex = 0;
             uavIndex < m_uavNodes.GetN();
             ++uavIndex) {
            const ns3::Vector uavPosition =
                m_uavNodes.Get(uavIndex)
                    ->GetObject<ns3::MobilityModel>()
                    ->GetPosition();
            const double dx = centerPosition.x - uavPosition.x;
            const double dy = centerPosition.y - uavPosition.y;
            const double dz = centerPosition.z - uavPosition.z;
            const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            m_maxDistanceMeters = std::max(m_maxDistanceMeters, distance);
            const uint64_t propagationDelayUs = static_cast<uint64_t>(
                std::ceil(distance /
                          UtcThresholds::SPEED_OF_LIGHT_MPS * 1e6));
            const uint64_t guardUs = std::max<uint64_t>(
                UtcThresholds::SPECTRUM_TDD_GUARD_US,
                propagationDelayUs +
                    UtcThresholds::SPECTRUM_TDD_EXTRA_GUARD_US);
            for (uint8_t bandId = 0; bandId < BAND_COUNT; ++bandId) {
                m_links[uavIndex][bandId].distanceMeters = distance;
                m_links[uavIndex][bandId].propagationGuardUs = guardUs;
                m_maxPropagationGuardUsByBand[bandId] = std::max(
                    m_maxPropagationGuardUsByBand[bandId],
                    guardUs);
            }
            m_maxPropagationGuardUs = std::max(
                m_maxPropagationGuardUs,
                guardUs);
        }
    }

    void BuildSpectrumModels()
    {
        // All dynamically tuned PHYs must use the exact same SpectrumModel
        // object.  HalfDuplexIdealPhy keeps SpectrumValue state internally;
        // switching a PHY between channels backed by different models causes
        // SpectrumValue arithmetic to assert even when the channel bands do
        // not overlap.  A single 24-bin model also preserves the physical
        // separation of the 3 bands x 8 logical channels.
        ns3::Bands bands;
        for (uint8_t bandId = 0; bandId < BAND_COUNT; ++bandId) {
            const double centerHz = GetBandCenterHz(bandId);
            const double channelBandwidthHz = GetBandBandwidthHz(bandId);
            const double totalBandwidthHz = channelBandwidthHz *
                static_cast<double>(UtcThresholds::MULTI_CHANNEL_COUNT);
            const double firstLowHz = centerHz - totalBandwidthHz / 2.0;
            for (uint8_t channelId = 0;
                 channelId < UtcThresholds::MULTI_CHANNEL_COUNT;
                 ++channelId) {
                ns3::BandInfo info;
                info.fl = firstLowHz + channelId * channelBandwidthHz;
                info.fh = info.fl + channelBandwidthHz;
                info.fc = (info.fl + info.fh) / 2.0;
                bands.push_back(info);
            }
        }

        m_spectrumModel = ns3::Create<ns3::SpectrumModel>(bands);
        m_noisePsd = ns3::Create<ns3::SpectrumValue>(m_spectrumModel);
        const double noiseFigureLinear = std::pow(
            10.0,
            UtcThresholds::SPECTRUM_NOISE_FIGURE_DB / 10.0);
        const double noiseWPerHz =
            UtcThresholds::SPECTRUM_BOLTZMANN_CONSTANT *
            UtcThresholds::SPECTRUM_THERMAL_TEMPERATURE_K *
            noiseFigureLinear;
        *m_noisePsd = noiseWPerHz;

        for (uint8_t bandId = 0; bandId < BAND_COUNT; ++bandId) {
            for (uint8_t channelId = 0;
                 channelId < UtcThresholds::MULTI_CHANNEL_COUNT;
                 ++channelId) {
                for (uint8_t powerLevel = 0; powerLevel < 4; ++powerLevel) {
                    m_txPsd[bandId][channelId][powerLevel] =
                        CreateTxPsd(bandId, channelId, powerLevel);
                    m_controlTxPsd[bandId][channelId][powerLevel] =
                        CreateTxPsd(bandId, channelId, powerLevel);
                }
            }
        }
    }

    static uint32_t GetSpectrumBinIndex(uint8_t bandId,
                                        uint8_t channelId)
    {
        return static_cast<uint32_t>(bandId) *
                   UtcThresholds::MULTI_CHANNEL_COUNT +
               static_cast<uint32_t>(channelId);
    }

    ns3::Ptr<ns3::SpectrumValue> CreateTxPsd(uint8_t bandId,
                                              uint8_t channelId,
                                              uint8_t powerLevel) const
    {
        ns3::Ptr<ns3::SpectrumValue> psd = ns3::Create<ns3::SpectrumValue>(
            m_spectrumModel);
        *psd = 0.0;
        const double effectiveTxDbm =
            GetBandMaxTxDbm(bandId) + GetBandLinkGainDb(bandId) -
            GetPowerBackoffDb(powerLevel);
        const double txPowerW = DbmToW(effectiveTxDbm);
        const uint32_t binIndex = GetSpectrumBinIndex(bandId, channelId);
        (*psd)[binIndex] = txPowerW / GetBandBandwidthHz(bandId);
        return psd;
    }

    double EstimateReliableRateMbpsForDistance(double distanceMeters,
                                                uint8_t bandId,
                                                uint8_t powerLevel,
                                                bool controlFrame) const
    {
        return LinkBudgetModel::EstimateReliableRateMbps(
            distanceMeters, bandId, powerLevel, controlFrame);
    }

    ns3::AdhocAlohaNoackIdealPhyHelper MakeHelper(
        ns3::Ptr<ns3::SpectrumChannel> channel,
        uint8_t bandId,
        uint8_t channelId) const
    {
        ns3::AdhocAlohaNoackIdealPhyHelper helper;
        helper.SetChannel(channel);
        helper.SetTxPowerSpectralDensity(
            m_txPsd[bandId][channelId][2]);
        helper.SetNoisePowerSpectralDensity(m_noisePsd);
        helper.SetPhyAttribute(
            "Rate",
            ns3::DataRateValue(ns3::DataRate(
                static_cast<uint64_t>(
                    UtcThresholds::SPECTRUM_INITIAL_PHY_RATE_MBPS * 1e6))));
        return helper;
    }

    bool InstallControlPlane()
    {
        ns3::SpectrumChannelHelper channelHelper =
            ns3::SpectrumChannelHelper::Default();
        m_controlLane.channel = channelHelper.Create();
        ns3::AdhocAlohaNoackIdealPhyHelper helper = MakeHelper(
            m_controlLane.channel,
            CONTROL_BAND_ID,
            CONTROL_CHANNEL_ID);

        ns3::NodeContainer allNodes;
        allNodes.Add(m_centerNode);
        allNodes.Add(m_uavNodes);
        ns3::NetDeviceContainer devices = helper.Install(allNodes);
        if (devices.GetN() != m_uavNodes.GetN() + 1) {
            return false;
        }

        m_controlLane.centerDevice = devices.Get(0);
        ns3::Ptr<ns3::AlohaNoackNetDevice> centerAloha =
            ns3::DynamicCast<ns3::AlohaNoackNetDevice>(
                m_controlLane.centerDevice);
        if (!centerAloha) {
            return false;
        }
        m_controlLane.centerPhy =
            ns3::DynamicCast<ns3::HalfDuplexIdealPhy>(centerAloha->GetPhy());
        if (!m_controlLane.centerPhy) {
            return false;
        }
        ConfigureDevice(m_controlLane.centerDevice,
                        m_controlLane.centerPhy,
                        centerAloha,
                        CENTER_ENDPOINT,
                        CONTROL_BAND_ID,
                        CONTROL_CHANNEL_ID,
                        true);

        m_controlLane.uavDevices.resize(m_uavNodes.GetN());
        m_controlLane.uavPhys.resize(m_uavNodes.GetN());
        for (uint32_t uavIndex = 0;
             uavIndex < m_uavNodes.GetN();
             ++uavIndex) {
            m_controlLane.uavDevices[uavIndex] = devices.Get(uavIndex + 1);
            ns3::Ptr<ns3::AlohaNoackNetDevice> uavAloha =
                ns3::DynamicCast<ns3::AlohaNoackNetDevice>(
                    m_controlLane.uavDevices[uavIndex]);
            if (!uavAloha) {
                return false;
            }
            m_controlLane.uavPhys[uavIndex] =
                ns3::DynamicCast<ns3::HalfDuplexIdealPhy>(uavAloha->GetPhy());
            if (!m_controlLane.uavPhys[uavIndex]) {
                return false;
            }
            ConfigureDevice(m_controlLane.uavDevices[uavIndex],
                            m_controlLane.uavPhys[uavIndex],
                            uavAloha,
                            uavIndex,
                            CONTROL_BAND_ID,
                            CONTROL_CHANNEL_ID,
                            true);
            m_uavRadios[uavIndex].controlDevice =
                m_controlLane.uavDevices[uavIndex];
            m_uavRadios[uavIndex].controlPhy =
                m_controlLane.uavPhys[uavIndex];
        }
        return true;
    }

    bool InstallDataCenterLane(uint8_t bandId, uint8_t channelId)
    {
        ns3::SpectrumChannelHelper channelHelper =
            ns3::SpectrumChannelHelper::Default();
        DataLane& lane = m_dataLanes[bandId][channelId];
        lane.channel = channelHelper.Create();
        ns3::AdhocAlohaNoackIdealPhyHelper helper = MakeHelper(
            lane.channel,
            bandId,
            channelId);
        ns3::NodeContainer centerContainer;
        centerContainer.Add(m_centerNode);
        ns3::NetDeviceContainer devices = helper.Install(centerContainer);
        if (devices.GetN() != 1) {
            return false;
        }
        lane.centerDevice = devices.Get(0);
        ns3::Ptr<ns3::AlohaNoackNetDevice> aloha =
            ns3::DynamicCast<ns3::AlohaNoackNetDevice>(lane.centerDevice);
        if (!aloha) {
            return false;
        }
        lane.centerPhy =
            ns3::DynamicCast<ns3::HalfDuplexIdealPhy>(aloha->GetPhy());
        if (!lane.centerPhy) {
            return false;
        }
        ConfigureDevice(lane.centerDevice,
                        lane.centerPhy,
                        aloha,
                        CENTER_ENDPOINT,
                        bandId,
                        channelId,
                        false);
        return true;
    }

    bool InstallUavDataRadio(uint32_t uavIndex,
                             uint8_t bandId,
                             uint8_t channelId)
    {
        if (uavIndex >= m_uavNodes.GetN()) {
            return false;
        }
        DataLane& lane = m_dataLanes[bandId][channelId];
        ns3::AdhocAlohaNoackIdealPhyHelper helper = MakeHelper(
            lane.channel,
            bandId,
            channelId);
        ns3::NodeContainer nodeContainer;
        nodeContainer.Add(m_uavNodes.Get(uavIndex));
        ns3::NetDeviceContainer devices = helper.Install(nodeContainer);
        if (devices.GetN() != 1) {
            return false;
        }

        UavRadio& radio = m_uavRadios[uavIndex];
        radio.dataDevice = devices.Get(0);
        ns3::Ptr<ns3::AlohaNoackNetDevice> aloha =
            ns3::DynamicCast<ns3::AlohaNoackNetDevice>(radio.dataDevice);
        if (!aloha) {
            return false;
        }
        radio.dataPhy =
            ns3::DynamicCast<ns3::HalfDuplexIdealPhy>(aloha->GetPhy());
        if (!radio.dataPhy) {
            return false;
        }
        radio.activeBandId = bandId;
        radio.activeChannelId = channelId;
        ConfigureDevice(radio.dataDevice,
                        radio.dataPhy,
                        aloha,
                        uavIndex,
                        bandId,
                        channelId,
                        false);
        ++lane.activeUavCount;
        return true;
    }

    void ConfigureDevice(ns3::Ptr<ns3::NetDevice> device,
                         ns3::Ptr<ns3::HalfDuplexIdealPhy> phy,
                         ns3::Ptr<ns3::AlohaNoackNetDevice> aloha,
                         uint32_t receiverEndpoint,
                         uint8_t bandId,
                         uint8_t channelId,
                         bool controlPlane)
    {
        device->SetMtu(static_cast<uint16_t>(
            BufferConfig::MAX_MESSAGE_SIZE +
            UtcThresholds::SPECTRUM_NETDEVICE_MTU_MARGIN_BYTES));
        device->SetReceiveCallback(
            ns3::MakeCallback(&UtcSpectrumRadio::ReceiveFromDevice, this));
        m_deviceEndpoints[ns3::PeekPointer(device)] =
            {receiverEndpoint, bandId, channelId, controlPlane};
        phy->SetGenericPhyRxEndErrorCallback(
            ns3::MakeBoundCallback(
                &UtcSpectrumRadio::PhyRxErrorStatic,
                this,
                aloha));
    }

    static void PhyRxErrorStatic(
        UtcSpectrumRadio* self,
        ns3::Ptr<ns3::AlohaNoackNetDevice> device)
    {
        if (self == nullptr) {
            return;
        }
        ++self->m_phyRxErrors;
        const auto endpointIt = self->m_deviceEndpoints.find(
            ns3::PeekPointer(device));
        if (endpointIt != self->m_deviceEndpoints.end()) {
            ++self->m_bandPhyErrors[std::min<uint8_t>(
                endpointIt->second.bandId,
                BAND_COUNT - 1)];
        }
        if (device) {
            device->NotifyReceptionEndError();
        }
    }

    bool ReceiveFromDevice(ns3::Ptr<ns3::NetDevice> device,
                           ns3::Ptr<const ns3::Packet> packet,
                           uint16_t protocol,
                           const ns3::Address& sender)
    {
        (void)sender;
        if (protocol != UtcThresholds::SPECTRUM_PROTOCOL_NUMBER || !packet) {
            return false;
        }
        auto endpointIt = m_deviceEndpoints.find(ns3::PeekPointer(device));
        if (endpointIt == m_deviceEndpoints.end()) {
            return false;
        }

        const uint32_t len = packet->GetSize();
        auto bytes = std::make_shared<std::vector<uint8_t>>(len);
        if (len > 0) {
            packet->CopyData(bytes->data(), len);
        }

        ++m_receiveSuccess;
        const DeviceEndpoint endpointInfo = endpointIt->second;
        ++m_bandRxFrames[endpointInfo.bandId];
        ++m_bandChannelRxFrames[endpointInfo.bandId][endpointInfo.channelId];
        m_bandRxBytes[endpointInfo.bandId] += len;

        const uint64_t processingDelayUs =
            endpointInfo.receiverEndpoint == CENTER_ENDPOINT
                ? UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US
                : UtcThresholds::DEFAULT_UAV_PROCESSING_DELAY_US;
        ns3::Simulator::Schedule(
            ns3::MicroSeconds(processingDelayUs),
            [this, bytes, endpointInfo]() {
                if (m_deliveryCallback) {
                    m_deliveryCallback(bytes,
                                       endpointInfo.receiverEndpoint,
                                       endpointInfo.bandId,
                                       endpointInfo.channelId);
                }
            });
        return true;
    }

    double ApplyRateLimit(double requestedRateMbps,
                          uint8_t bandId,
                          double reliableRateLimitMbps,
                          bool controlFrame)
    {
        const double configuredLimitMbps = controlFrame
            ? UtcThresholds::SPECTRUM_SHARED_CONTROL_PHY_RATE_MBPS
            : GetBandRateLimitMbps(bandId);
        const double rateLimitMbps = std::min(configuredLimitMbps,
                                              reliableRateLimitMbps);
        const double appliedRateMbps = std::max(
            UtcThresholds::SPECTRUM_MIN_RELIABLE_PHY_RATE_MBPS,
            std::min(requestedRateMbps, rateLimitMbps));
        if (appliedRateMbps + 1e-9 < requestedRateMbps) {
            ++m_rateClamped;
        }
        if (reliableRateLimitMbps + 1e-9 < configuredLimitMbps) {
            ++m_capacityRateClamped;
        }
        return appliedRateMbps;
    }

    static ns3::Time CalculateTxDuration(uint32_t len, uint64_t rateBps)
    {
        const uint64_t airBytes = static_cast<uint64_t>(len) +
            UtcThresholds::SPECTRUM_TDD_AIRTIME_OVERHEAD_BYTES;
        return ns3::NanoSeconds(std::max<uint64_t>(
            1,
            static_cast<uint64_t>(std::ceil(
                static_cast<double>(airBytes) * 8.0 * 1e9 /
                static_cast<double>(rateBps)))));
    }

    struct PendingControlTx {
        ns3::Time enqueuedAt;
        ns3::Time occupiedTime;
        std::function<void()> send;
        bool protectedControl;
    };

    void ServiceControlQueue()
    {
        if (m_foregroundControl.empty() && m_backgroundControl.empty()) {
            m_controlServiceScheduled = false;
            return;
        }
        const auto now = ns3::Simulator::Now();
        const bool foreground = !m_foregroundControl.empty();
        const bool ack = !m_backgroundControl.empty();
        const auto age = [now](const PendingControlTx& tx) {
            return static_cast<uint64_t>((now - tx.enqueuedAt).GetMicroSeconds());
        };
        const bool useAck = SelectBackgroundAck(m_ackServiceMode, {
            foreground, ack, m_protectedControlCount != 0,
            foreground ? age(m_foregroundControl.front()) : 0,
            ack ? age(m_backgroundControl.front()) : 0,
            ack ? static_cast<uint64_t>((m_backgroundControl.front().occupiedTime.GetNanoSeconds() + 999) / 1000) : 0,
            m_reportOwed});
        auto& queue = useAck ? m_backgroundControl : m_foregroundControl;
        auto next = std::move(queue.front());
        queue.pop_front();
        if (next.protectedControl) --m_protectedControlCount;
        if (useAck && foreground) ++m_ackAdvances;
        m_reportOwed = useAck && foreground;
        const size_t kind = useAck ? 0 : (next.protectedControl ? 2 : 1);
        ++m_ackStudyServed[kind];
        m_ackStudyWaitUs[kind] += age(next);
        m_ackStudyMaxWaitUs[kind] = std::max(m_ackStudyMaxWaitUs[kind], age(next));
        m_ackStudyAirtimeNs[kind] += next.occupiedTime.GetNanoSeconds();
        RecordControlQueueDelay(now - next.enqueuedAt);
        m_controlLane.nextAvailable = now + next.occupiedTime;
        next.send();
        // Priority applies only at a frame boundary. An ACK already on air keeps
        // its full serialization time and propagation guard; no overlap or rate
        // increase is introduced to make scheduling beacons appear faster.
        ns3::Simulator::Schedule(next.occupiedTime, [this]() { ServiceControlQueue(); });
    }

    template <typename SendAction>
    void EnqueueControl(ns3::Time occupiedTime, SendAction sendAction, bool background, bool eligibleReport = false)
    {
        auto& queue = background ? m_backgroundControl : m_foregroundControl;
        const bool protectedControl = !background && !eligibleReport;
        queue.push_back({ns3::Simulator::Now(), occupiedTime, std::move(sendAction), protectedControl});
        if (protectedControl) ++m_protectedControlCount;
        if (!m_controlServiceScheduled) {
            m_controlServiceScheduled = true;
            ns3::Simulator::ScheduleNow([this]() { ServiceControlQueue(); });
        }
    }

    template <typename SendAction>
    void QueueControlBroadcast(uint32_t len,
                               uint64_t rateBps,
                               SendAction sendAction,
                               bool backgroundControl = false)
    {
        const ns3::Time txDuration = CalculateTxDuration(len, rateBps);
        const ns3::Time guard = ns3::MicroSeconds(
            m_maxPropagationGuardUsByBand[CONTROL_BAND_ID]);
        EnqueueControl(txDuration + guard, std::move(sendAction), backgroundControl);
    }

    template <typename SendAction>
    void QueueControlUnicast(UavRadio& radio,
                             uint64_t propagationGuardUs,
                             uint32_t len,
                             uint64_t rateBps,
                             SendAction sendAction,
                             bool backgroundControl = false,
                             bool eligibleReport = false)
    {
        (void)radio; // All control transmissions share this one serialized lane.
        const ns3::Time txDuration = CalculateTxDuration(len, rateBps);
        const ns3::Time guard = ns3::MicroSeconds(propagationGuardUs);
        EnqueueControl(txDuration + guard, std::move(sendAction), backgroundControl, eligibleReport);
    }

    template <typename SendAction>
    void QueueDataTransmission(DataLane& lane,
                               UavRadio& radio,
                               bool tuningNeeded,
                               uint64_t propagationGuardUs,
                               uint32_t len,
                               uint64_t rateBps,
                               bool dsssProtected,
                               bool centerToUav,
                               SendAction sendAction)
    {
        const ns3::Time now = ns3::Simulator::Now();
        const ns3::Time tuneDelay = tuningNeeded
            ? ns3::MicroSeconds(
                  UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US)
            : ns3::MicroSeconds(0);
        const ns3::Time readyAfterTune = now + tuneDelay;
        const ns3::Time txStart = std::max(
            std::max(readyAfterTune, lane.nextAvailable),
            radio.dataNextAvailable);
        const ns3::Time txDuration = CalculateTxDuration(len, rateBps);
        const ns3::Time guard = ns3::MicroSeconds(propagationGuardUs);
        RecordDataQueueDelay(txStart - now);
        if (dsssProtected) {
            AntiJamResourceCoordinator::RecordProtectedAirtime(
                static_cast<uint64_t>(std::max<int64_t>(
                    0, (txStart - now).GetMicroSeconds())),
                static_cast<uint64_t>(std::max<int64_t>(
                    1, txDuration.GetMicroSeconds())),
                centerToUav);
        }
        const ns3::Time busyUntil = txStart + txDuration + guard;
        lane.nextAvailable = busyUntil;
        radio.dataNextAvailable = busyUntil;
        // Every non-control data transmission is business traffic in the
        // current UTC framing model.  Keep it pending until its complete radio
        // service window (including receiver processing) has elapsed.  This
        // also closes failed/full-propagation sends that have no delivery
        // callback, so drain-to-empty cannot hang or finish early.
        ++m_pendingDataTransmissions;
        const uint64_t processingUs = centerToUav
            ? UtcThresholds::DEFAULT_UAV_PROCESSING_DELAY_US
            : UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US;
        ns3::Simulator::Schedule(
            busyUntil - now + ns3::MicroSeconds(
                processingUs + UtcThresholds::SCHED_SLOT_DURATION_US),
            // One scheduler slot keeps a same-time delivery callback ahead of
            // the drain check even when propagation guard equals propagation.
            [this]() {
                if (m_pendingDataTransmissions > 0) {
                    --m_pendingDataTransmissions;
                }
            });
        if (tuningNeeded) {
            ++m_dataTuneCount;
            m_dataTuneDelayUs +=
                UtcThresholds::SPECTRUM_DATA_PHY_TUNE_DELAY_US;
        }
        ns3::Simulator::Schedule(txStart - now, sendAction);
    }

    void RecordControlQueueDelay(ns3::Time queueDelay)
    {
        const uint64_t queueDelayUs = static_cast<uint64_t>(
            std::max<int64_t>(0, queueDelay.GetMicroSeconds()));
        if (queueDelayUs == 0) {
            return;
        }
        ++m_controlQueuedFrames;
        m_controlQueueDelayUs += queueDelayUs;
        m_controlMaxQueueDelayUs = std::max(m_controlMaxQueueDelayUs,
                                            queueDelayUs);
    }

    void RecordDataQueueDelay(ns3::Time queueDelay)
    {
        const uint64_t queueDelayUs = static_cast<uint64_t>(
            std::max<int64_t>(0, queueDelay.GetMicroSeconds()));
        if (queueDelayUs == 0) {
            return;
        }
        ++m_dataQueuedFrames;
        m_dataQueueDelayUs += queueDelayUs;
        m_dataMaxQueueDelayUs = std::max(m_dataMaxQueueDelayUs,
                                         queueDelayUs);
        if (queueDelayUs > UtcThresholds::SPECTRUM_TDD_QUEUE_WARNING_US) {
            ++m_dataQueueWarnings;
        }
    }

    bool TuneUavDataRadio(uint32_t uavIndex,
                          uint8_t bandId,
                          uint8_t channelId,
                          uint8_t powerLevel)
    {
        UavRadio& radio = m_uavRadios[uavIndex];
        if (!radio.dataPhy || !radio.dataDevice) {
            return false;
        }
        bandId = std::min<uint8_t>(bandId, BAND_COUNT - 1);
        channelId = static_cast<uint8_t>(
            channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        powerLevel = std::min<uint8_t>(powerLevel, 3);

        if (radio.activeBandId != bandId ||
            radio.activeChannelId != channelId) {
            DataLane& oldLane =
                m_dataLanes[radio.activeBandId][radio.activeChannelId];
            DataLane& newLane = m_dataLanes[bandId][channelId];
            if (oldLane.channel) {
                oldLane.channel->RemoveRx(radio.dataPhy);
                if (oldLane.activeUavCount > 0) {
                    --oldLane.activeUavCount;
                }
            }
            radio.dataPhy->SetChannel(newLane.channel);
            newLane.channel->AddRx(radio.dataPhy);
            ++newLane.activeUavCount;
            radio.activeBandId = bandId;
            radio.activeChannelId = channelId;
            m_deviceEndpoints[ns3::PeekPointer(radio.dataDevice)] =
                {uavIndex, bandId, channelId, false};
        }

        radio.dataPhy->SetNoisePowerSpectralDensity(m_noisePsd);
        radio.dataPhy->SetTxPowerSpectralDensity(
            m_txPsd[bandId][channelId][powerLevel]);
        return true;
    }

    bool SendUnicast(uint32_t uavIndex,
                     uint8_t bandId,
                     uint8_t channelId,
                     double rateMbps,
                     uint8_t powerLevel,
                     bool centerToUav,
                     bool controlPlane,
                     const uint8_t* data,
                     uint32_t len,
                     bool backgroundControl,
                     bool eligibleReport = false)
    {
        ++m_sendCalls;
        if (controlPlane) {
            ++m_controlSendCalls;
        }
        else {
            ++m_dataSendCalls;
        }
        if (!m_initialized || data == nullptr || len == 0 ||
            uavIndex >= m_uavRadios.size()) {
            ++m_sendFailures;
            return false;
        }

        powerLevel = std::min<uint8_t>(powerLevel, 3);
        UavRadio& radio = m_uavRadios[uavIndex];
        const LinkBudget& link = m_links[uavIndex][
            controlPlane ? CONTROL_BAND_ID :
                std::min<uint8_t>(bandId, BAND_COUNT - 1)];

        if (controlPlane) {
            const double reliableRateLimitMbps =
                EstimateReliableRateMbpsForDistance(link.distanceMeters,
                                                    CONTROL_BAND_ID,
                                                    powerLevel,
                                                    true);
            const double appliedRateMbps = ApplyRateLimit(
                rateMbps,
                CONTROL_BAND_ID,
                reliableRateLimitMbps,
                true);
            const uint64_t rateBps = ToRateBps(appliedRateMbps);
            ns3::Ptr<ns3::NetDevice> sourceDevice = centerToUav
                ? m_controlLane.centerDevice
                : radio.controlDevice;
            ns3::Ptr<ns3::NetDevice> targetDevice = centerToUav
                ? radio.controlDevice
                : m_controlLane.centerDevice;
            ns3::Ptr<ns3::HalfDuplexIdealPhy> sourcePhy = centerToUav
                ? m_controlLane.centerPhy
                : radio.controlPhy;
            if (!sourceDevice || !targetDevice || !sourcePhy) {
                ++m_sendFailures;
                return false;
            }
            ns3::Ptr<ns3::Packet> packet =
                ns3::Create<ns3::Packet>(data, len);
            const ns3::Address targetAddress = targetDevice->GetAddress();
            QueueControlUnicast(
                radio,
                link.propagationGuardUs,
                len,
                rateBps,
                [this,
                 sourceDevice,
                 sourcePhy,
                 packet,
                 targetAddress,
                 rateBps,
                 powerLevel,
                 len,
                 rateMbps,
                 appliedRateMbps,
                 reliableRateLimitMbps]() {
                    sourcePhy->SetRate(ns3::DataRate(rateBps));
                    sourcePhy->SetTxPowerSpectralDensity(
                        m_controlTxPsd[CONTROL_BAND_ID][CONTROL_CHANNEL_ID]
                                      [powerLevel]);
                    const bool sent = sourceDevice->Send(
                        packet,
                        targetAddress,
                        UtcThresholds::SPECTRUM_PROTOCOL_NUMBER);
                    if (!sent) {
                        ++m_sendFailures;
                        return;
                    }
                    RecordSuccessfulSend(CONTROL_BAND_ID,
                                         CONTROL_CHANNEL_ID,
                                         len,
                                         rateMbps,
                                         appliedRateMbps,
                                         reliableRateLimitMbps,
                                         true);
                }, backgroundControl, eligibleReport);
            return true;
        }

        bandId = std::min<uint8_t>(bandId, BAND_COUNT - 1);
        channelId = static_cast<uint8_t>(
            channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        DataLane& lane = m_dataLanes[bandId][channelId];
        if (!lane.centerDevice || !lane.centerPhy ||
            !radio.dataDevice || !radio.dataPhy) {
            ++m_sendFailures;
            return false;
        }
        const bool tuningNeeded =
            radio.activeBandId != bandId ||
            radio.activeChannelId != channelId;
        const double reliableRateLimitMbps =
            EstimateReliableRateMbpsForDistance(link.distanceMeters,
                                                bandId,
                                                powerLevel,
                                                false);
        const double rateLimitedMbps = ApplyRateLimit(rateMbps,
                                                      bandId,
                                                      reliableRateLimitMbps,
                                                      false);
        const uint64_t dsssDecisionTimeUs = static_cast<uint64_t>(
            ns3::Simulator::Now().GetMicroSeconds());
        const uint16_t dsssNodeId = static_cast<uint16_t>(uavIndex + 1);
        const double appliedRateMbps =
            DsssSpreading::ApplyInformationRatePenalty(
                rateLimitedMbps,
                true,
                dsssDecisionTimeUs,
                bandId,
                channelId,
                dsssNodeId);
        const uint64_t rateBps = ToRateBps(appliedRateMbps);
        const bool dsssProtected = DsssSpreading::ShouldProtect(
            dsssDecisionTimeUs,
            bandId,
            channelId,
            dsssNodeId);
        ns3::Ptr<ns3::NetDevice> sourceDevice = centerToUav
            ? lane.centerDevice
            : radio.dataDevice;
        ns3::Ptr<ns3::NetDevice> targetDevice = centerToUav
            ? radio.dataDevice
            : lane.centerDevice;
        ns3::Ptr<ns3::HalfDuplexIdealPhy> sourcePhy = centerToUav
            ? lane.centerPhy
            : radio.dataPhy;
        const ns3::Address targetAddress = targetDevice->GetAddress();
        auto bytes = std::make_shared<std::vector<uint8_t>>(data, data + len);
        ns3::Ptr<ns3::Packet> packet =
            ns3::Create<ns3::Packet>(data, len);

        QueueDataTransmission(
            lane,
            radio,
            tuningNeeded,
            link.propagationGuardUs,
            len,
            rateBps,
            dsssProtected,
            centerToUav,
            [this,
             uavIndex,
             bandId,
             channelId,
             powerLevel,
             centerToUav,
             sourceDevice,
             sourcePhy,
             packet,
             bytes,
             targetAddress,
             rateBps,
             len,
             rateMbps,
             appliedRateMbps,
             reliableRateLimitMbps,
             distanceMeters = link.distanceMeters]() {
                if (!TuneUavDataRadio(uavIndex,
                                      bandId,
                                      channelId,
                                      powerLevel)) {
                    ++m_sendFailures;
                    return;
                }

                if (m_propagationMode == PropagationMode::TARGETED) {
                    RecordSuccessfulSend(bandId,
                                         channelId,
                                         len,
                                         rateMbps,
                                         appliedRateMbps,
                                         reliableRateLimitMbps,
                                         false);
                    ++m_targetedDataFrames;
                    const uint32_t activeReceivers =
                        m_dataLanes[bandId][channelId].activeUavCount + 1;
                    if (activeReceivers > 1) {
                        m_targetedAvoidedPhyCandidates +=
                            static_cast<uint64_t>(activeReceivers - 1);
                    }
                    const uint64_t propagationUs = static_cast<uint64_t>(
                        std::ceil(std::max(1.0, distanceMeters) /
                                  UtcThresholds::SPEED_OF_LIGHT_MPS * 1e6));
                    const uint64_t processingUs = centerToUav
                        ? UtcThresholds::DEFAULT_UAV_PROCESSING_DELAY_US
                        : UtcThresholds::DEFAULT_CENTER_PROCESSING_DELAY_US;
                    const ns3::Time deliveryDelay =
                        CalculateTxDuration(len, rateBps) +
                        ns3::MicroSeconds(propagationUs + processingUs);
                    const uint32_t receiverEndpoint = centerToUav
                        ? uavIndex
                        : CENTER_ENDPOINT;
                    ns3::Simulator::Schedule(
                        deliveryDelay,
                        [this,
                         bytes,
                         receiverEndpoint,
                         bandId,
                         channelId,
                         len]() {
                            ++m_receiveSuccess;
                            ++m_bandRxFrames[bandId];
                            ++m_bandChannelRxFrames[bandId][channelId];
                            m_bandRxBytes[bandId] += len;
                            if (m_deliveryCallback) {
                                m_deliveryCallback(bytes,
                                                   receiverEndpoint,
                                                   bandId,
                                                   channelId);
                            }
                        });
                    return;
                }

                sourcePhy->SetRate(ns3::DataRate(rateBps));
                sourcePhy->SetTxPowerSpectralDensity(
                    m_txPsd[bandId][channelId][powerLevel]);
                const bool sent = sourceDevice->Send(
                    packet,
                    targetAddress,
                    UtcThresholds::SPECTRUM_PROTOCOL_NUMBER);
                if (!sent) {
                    ++m_sendFailures;
                    return;
                }
                ++m_fullDataFrames;
                RecordSuccessfulSend(bandId,
                                     channelId,
                                     len,
                                     rateMbps,
                                     appliedRateMbps,
                                     reliableRateLimitMbps,
                                     false);
            });
        return true;
    }

    void RecordSuccessfulSend(uint8_t bandId,
                              uint8_t channelId,
                              uint32_t len,
                              double requestedRateMbps,
                              double appliedRateMbps,
                              double reliableRateLimitMbps,
                              bool controlPlane)
    {
        ++m_sendSuccess;
        m_requestedRateSumMbps += requestedRateMbps;
        m_appliedRateSumMbps += appliedRateMbps;
        m_reliableRateSumMbps += reliableRateLimitMbps;
        ++m_bandTxFrames[bandId];
        ++m_bandChannelTxFrames[bandId][channelId];
        m_bandTxBytes[bandId] += len;
        if (controlPlane) {
            ++m_controlSuccessfulFrames;
        }
        else {
            ++m_dataSuccessfulFrames;
        }
    }

    uint32_t CountActiveUavsInBand(uint8_t bandId) const
    {
        uint32_t count = 0;
        for (uint8_t channelId = 0;
             channelId < UtcThresholds::MULTI_CHANNEL_COUNT;
             ++channelId) {
            count += m_dataLanes[bandId][channelId].activeUavCount;
        }
        return count;
    }

    bool m_initialized = false;
    PropagationMode m_propagationMode = PropagationMode::TARGETED;
    ns3::Ptr<ns3::Node> m_centerNode;
    ns3::NodeContainer m_uavNodes;
    DeliveryCallback m_deliveryCallback;
    std::vector<std::array<LinkBudget, BAND_COUNT>> m_links;
    ControlLane m_controlLane;
    std::deque<PendingControlTx> m_foregroundControl;
    std::deque<PendingControlTx> m_backgroundControl;
    bool m_controlServiceScheduled = false;
    AckServiceMode m_ackServiceMode = AckServiceMode::Original;
    size_t m_protectedControlCount = 0;
    bool m_reportOwed = false;
    uint64_t m_ackAdvances = 0;
    std::array<uint64_t, 3> m_ackStudyServed{}, m_ackStudyWaitUs{},
                            m_ackStudyMaxWaitUs{}, m_ackStudyAirtimeNs{};
    std::array<std::array<DataLane,
                          UtcThresholds::MULTI_CHANNEL_COUNT>,
               BAND_COUNT>
        m_dataLanes;
    std::vector<UavRadio> m_uavRadios;
    std::map<const ns3::NetDevice*, DeviceEndpoint> m_deviceEndpoints;

    ns3::Ptr<ns3::SpectrumModel> m_spectrumModel;
    ns3::Ptr<ns3::SpectrumValue> m_noisePsd;
    std::array<std::array<std::array<ns3::Ptr<ns3::SpectrumValue>, 4>,
                          UtcThresholds::MULTI_CHANNEL_COUNT>,
               BAND_COUNT>
        m_txPsd;
    std::array<std::array<std::array<ns3::Ptr<ns3::SpectrumValue>, 4>,
                          UtcThresholds::MULTI_CHANNEL_COUNT>,
               BAND_COUNT>
        m_controlTxPsd;

    uint64_t m_sendCalls = 0;
    uint64_t m_sendSuccess = 0;
    uint64_t m_sendFailures = 0;
    uint64_t m_pendingDataTransmissions = 0;
    uint64_t m_receiveSuccess = 0;
    uint64_t m_phyRxErrors = 0;
    uint64_t m_broadcastFrames = 0;
    uint64_t m_controlSendCalls = 0;
    uint64_t m_dataSendCalls = 0;
    uint64_t m_controlSuccessfulFrames = 0;
    uint64_t m_dataSuccessfulFrames = 0;
    uint64_t m_rateClamped = 0;
    uint64_t m_capacityRateClamped = 0;
    uint64_t m_maxPropagationGuardUs = 0;
    double m_maxDistanceMeters = 1.0;
    std::array<uint64_t, BAND_COUNT> m_maxPropagationGuardUsByBand{};
    uint64_t m_controlQueuedFrames = 0;
    uint64_t m_controlQueueDelayUs = 0;
    uint64_t m_controlMaxQueueDelayUs = 0;
    uint64_t m_dataQueuedFrames = 0;
    uint64_t m_dataQueueDelayUs = 0;
    uint64_t m_dataMaxQueueDelayUs = 0;
    uint64_t m_dataQueueWarnings = 0;
    uint64_t m_dataTuneCount = 0;
    uint64_t m_dataTuneDelayUs = 0;
    uint64_t m_targetedDataFrames = 0;
    uint64_t m_fullDataFrames = 0;
    uint64_t m_targetedAvoidedPhyCandidates = 0;
    uint64_t m_nomaPairTransmissions = 0;
    uint64_t m_nomaPairedUserFrames = 0;
    uint64_t m_nomaAirtimeSavedUs = 0;
    uint64_t m_mimoPairTransmissions = 0;
    uint64_t m_mimoSpatialUserFrames = 0;
    uint64_t m_mimoAirtimeSavedUs = 0;
    double m_requestedRateSumMbps = 0.0;
    double m_appliedRateSumMbps = 0.0;
    double m_reliableRateSumMbps = 0.0;
    std::array<uint64_t, BAND_COUNT> m_bandTxFrames{};
    std::array<uint64_t, BAND_COUNT> m_bandRxFrames{};
    std::array<uint64_t, BAND_COUNT> m_bandPhyErrors{};
    std::array<uint64_t, BAND_COUNT> m_bandTxBytes{};
    std::array<uint64_t, BAND_COUNT> m_bandRxBytes{};
    std::array<std::array<uint64_t, UtcThresholds::MULTI_CHANNEL_COUNT>,
               BAND_COUNT>
        m_bandChannelTxFrames{};
    std::array<std::array<uint64_t, UtcThresholds::MULTI_CHANNEL_COUNT>,
               BAND_COUNT>
        m_bandChannelRxFrames{};
};

} // namespace utc

#else
#define UTC_HAS_NS3_SPECTRUM 0
#endif

#endif // UTC_SPECTRUM_RADIO_H
