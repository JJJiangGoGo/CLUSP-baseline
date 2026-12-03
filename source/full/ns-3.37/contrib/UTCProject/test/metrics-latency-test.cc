#include "../model/simulation-metrics.h"
#include "../model/crypto-manager.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace utc;
static void Require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
int main() {
    try {
        SimulationMetrics::Reset();
        uint8_t payload[CryptoManager::PLAINTEXT_PAYLOAD_SIZE]{};
        Require(BuildBusinessPayload(payload, sizeof(payload), 100000, 1, TASK_RECONNAISSANCE, 1, 7),
                "failed to build timestamped payload");
        uint64_t generation = 0;
        Require(ValidateBusinessPayload(payload, sizeof(payload), 1, TASK_RECONNAISSANCE, 1, 7, &generation)
                && generation == 100000, "generation time did not survive payload round trip");
        // These are independent known samples in milliseconds, including source
        // waiting and any retransmission delay before final receive validation.
        for (const uint64_t delay : {1000ULL, 2000ULL, 3000ULL, 100000ULL})
            SimulationMetrics::RecordBusinessDelivered(TASK_RECONNAISSANCE, generation,
                                                       generation + delay, true, sizeof(payload));
        SimulationMetrics::RecordBusinessDelivered(TASK_RECONNAISSANCE, generation,
                                                   generation - 1, true, sizeof(payload));
        SimulationMetrics::RecordBusinessScheduled(TASK_RECONNAISSANCE, generation, generation + 10000);
        const auto result = SimulationMetrics::GetSummarySnapshot();
        Require(result.deliveredPackets == 4 && result.scheduledPackets == 1, "wrong sample population");
        Require(std::abs(result.e2eAverageMs - 26.5) < 1e-9, "microseconds-to-milliseconds conversion or mean incorrect");
        Require(std::abs(result.e2eP95Ms - 85.45) < 1e-9, "P95 interpolation incorrect");
        Require(std::abs(result.e2eP99Ms - 97.09) < 1e-9, "P99 interpolation incorrect");
        Require(std::abs(result.e2eP9999Ms - 99.9709) < 1e-9, "P99.99 interpolation incorrect");
        Require(result.e2eMaxMs == 100 && result.e2eOverTarget == 0, "100 ms boundary incorrect");
        Require(std::abs(SimulationMetrics::GetLiveP9999LatencyMs() - 100.01) < 1e-9,
                "live histogram conservative bin boundary changed");
        std::cout << "PASS: original generation clock, units, delivered population, mean, P95, P99.99, and live histogram\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
