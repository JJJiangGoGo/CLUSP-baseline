#ifndef UTC_SIMULATION_METRICS_H
#define UTC_SIMULATION_METRICS_H

#include <cstdint>
#include <map>
#include <vector>
#include "uav-common.h"

namespace utc {

class SimulationMetrics {
public:
    struct SummarySnapshot {
        uint64_t joinedUavs = 0;
        double deploymentFromStartMs = 0.0;
        double e2eAverageMs = 0.0;
        double e2eP95Ms = 0.0;
        double e2eP99Ms = 0.0;
        double e2eP9999Ms = 0.0;
        double e2eMaxMs = 0.0;
        uint64_t e2eOverTarget = 0;
        double taskExecutionMaxMs = 0.0;
        double taskConfirmationMaxMs = 0.0;
        double loadExecutionMaxMs = 0.0;
        double loadConfirmationMaxMs = 0.0;
        uint64_t generatedPackets = 0;
        uint64_t scheduledPackets = 0;
        uint64_t deliveredPackets = 0;
        uint64_t finalPendingPackets = 0;
        uint64_t queueDrops = 0;
        uint64_t taskSwitchDrops = 0;
        uint64_t generatedBytes = 0;
        uint64_t deliveredBytes = 0;
    };

    static void Reset();

    static void RecordAccessRequest(uint32_t serialNum, uint64_t timeUs);
    static void RecordAccessComplete(uint32_t serialNum, uint64_t timeUs);

    static void RecordBusinessGenerated(TaskType task,
                                        bool directToCenter,
                                        uint32_t payloadBytes);
    static void RecordBusinessScheduled(TaskType task,
                                        uint64_t generationTimeUs,
                                        uint64_t scheduledTxTimeUs);
    static void RecordBusinessDelivered(TaskType task,
                                        uint64_t txTimeUs,
                                        uint64_t rxTimeUs,
                                        bool directToCenter,
                                        uint32_t payloadBytes);
    static void RecordQueueDrop(TaskType task, uint32_t count);
    static void RecordTaskSwitchDrop(TaskType task, uint32_t count);
    static void SetFinalPendingPackets(TaskType task, uint64_t count);

    static void RecordSchedulingRequest(uint16_t nodeId,
                                        uint8_t version,
                                        uint64_t timeUs);
    static void RecordSchedulingExecuted(uint16_t nodeId,
                                         uint8_t version,
                                         uint64_t timeUs);
    static void RecordSchedulingConfirmed(uint16_t nodeId,
                                          uint8_t version,
                                          uint64_t timeUs);

    static void RecordLoadChangeRequested(uint16_t nodeId,
                                          uint64_t timeUs);
    static void RecordLoadSchedulingExecuted(uint16_t nodeId,
                                             uint64_t timeUs,
                                             bool grantIncreased);
    static void RecordLoadSchedulingConfirmed(uint16_t nodeId,
                                              uint64_t timeUs);

    static void Print(double configuredSimTimeSeconds,
                      uint32_t expectedUavs);
    static SummarySnapshot GetSummarySnapshot();
    static double GetLiveP9999LatencyMs();
    static double GetLiveMaximumLatencyMs();
    static uint64_t GetLiveLatencySampleCount();
    static double GetLiveMaximumReallocationMs();
    static uint64_t GetLiveReallocationSampleCount();

private:
    struct SchedulingRecord {
        uint64_t requestTimeUs = 0;
        uint64_t executionTimeUs = 0;
        uint64_t confirmationTimeUs = 0;
        bool executed = false;
        bool confirmed = false;
    };

    struct LoadSchedulingRecord {
        uint64_t requestTimeUs = 0;
        uint64_t executionTimeUs = 0;
        uint64_t confirmationTimeUs = 0;
        bool executed = false;
        bool confirmed = false;
        bool grantIncreased = false;
    };

    static uint32_t MakeSchedulingKey(uint16_t nodeId, uint8_t version);
    static double Percentile(std::vector<double> samples, double percentile);
    static double Average(const std::vector<double>& samples);
    static void PrintLatencyLine(const char* label,
                                 const std::vector<double>& samples,
                                 double thresholdMs);
    static void PrintTaskTrafficLine(const char* label,
                                     TaskType task,
                                     double simTimeSeconds);

    static std::map<uint32_t, uint64_t> m_accessFirstRequestUs;
    static std::map<uint32_t, uint64_t> m_accessCompleteUs;
    static uint64_t m_firstAccessRequestUs;
    static uint64_t m_lastAccessCompleteUs;

    static uint64_t m_businessGeneratedDirect;
    static uint64_t m_businessGeneratedRelay;
    static uint64_t m_businessDeliveredDirect;
    static uint64_t m_businessDeliveredRelay;

    static uint64_t m_taskGeneratedPackets[4];
    static uint64_t m_taskScheduledPackets[4];
    static uint64_t m_taskDeliveredPackets[4];
    static uint64_t m_taskFinalPendingPackets[4];
    static uint64_t m_taskGeneratedBytes[4];
    static uint64_t m_taskDeliveredBytes[4];
    static uint64_t m_taskQueueDrops[4];
    static uint64_t m_taskSwitchDrops[4];

    static std::vector<double> m_allLatencyMs;
    static std::vector<uint64_t> m_liveLatencyHistogram;
    static double m_liveMaximumLatencyMs;
    static double m_liveMaximumReallocationMs;
    static std::vector<double> m_directLatencyMs;
    static std::vector<double> m_relayLatencyMs;
    static std::vector<double> m_taskLatencyMs[4];
    static std::vector<double> m_allSchedulingWaitMs;
    static std::vector<double> m_taskSchedulingWaitMs[4];

    static std::map<uint32_t, SchedulingRecord> m_schedulingRecords;
    static std::vector<double> m_schedulingExecutionDelayMs;
    static std::vector<double> m_schedulingConfirmationDelayMs;

    static std::map<uint16_t, LoadSchedulingRecord> m_loadSchedulingRecords;
    static std::vector<double> m_loadExecutionDelayMs;
    static std::vector<double> m_loadConfirmationDelayMs;
    static uint64_t m_loadGrantIncreaseCount;
};

} // namespace utc

#endif // UTC_SIMULATION_METRICS_H
