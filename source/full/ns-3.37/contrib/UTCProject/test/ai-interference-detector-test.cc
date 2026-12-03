#include "../model/ai-interference-detector.h"

#include <cassert>
#include <cstdio>
#include <string>

using namespace utc;

static NodeChannelHistory MakeConstant(double snr, double rssi, double fer)
{
    NodeChannelHistory history;
    for (uint64_t i = 0; i < 10; ++i) {
        history.AddSample(ChannelSample(i * 10000, snr, rssi, fer, 0, 0, 1));
    }
    return history;
}

static NodeChannelHistory MakePulse()
{
    NodeChannelHistory history;
    for (uint64_t i = 0; i < 9; ++i) {
        history.AddSample(ChannelSample(i * 10000, 21.0, 91.0, 3.0, 0, 0, 1));
    }
    history.AddSample(ChannelSample(90000, 4.0, 96.0, 62.0, 0, 0, 1));
    return history;
}

static NodeChannelHistory MakeSweep()
{
    NodeChannelHistory history;
    for (uint64_t i = 0; i < 10; ++i) {
        const double alpha = static_cast<double>(i) / 9.0;
        const double snr = 24.0 + (5.0 - 24.0) * alpha;
        const double rssi = 89.0 + (76.0 - 89.0) * alpha;
        const double fer = 3.0 + (42.0 - 3.0) * alpha;
        history.AddSample(ChannelSample(i * 10000, snr, rssi, fer, 0, 0, 1));
    }
    return history;
}

int main(int argc, char** argv)
{
    assert(argc == 2);
    AiInterferenceDetector detector;
    AiInterferenceDetector::Config config;
    config.enabled = true;
    config.allowRuleFallback = true;
    config.confidenceThreshold = 0.60;
    config.modelPath = argv[1];
    detector.Configure(config);
    assert(detector.IsModelLoaded());

    struct Case {
        const char* name;
        NodeChannelHistory history;
        InterferenceType expected;
    };

    const Case cases[] = {
        {"normal", MakeConstant(21.0, 91.0, 3.0), INTERFERENCE_NONE},
        {"narrowband", MakeConstant(9.0, 91.0, 17.0), INTERFERENCE_NARROWBAND},
        {"wideband", MakeConstant(4.0, 70.0, 32.0), INTERFERENCE_WIDEBAND},
        {"pulse", MakePulse(), INTERFERENCE_PULSE},
        {"sweep", MakeSweep(), INTERFERENCE_SWEEP},
    };

    uint16_t nodeId = 1;
    for (const auto& testCase : cases) {
        const InterferenceResult result = detector.Detect(nodeId++, testCase.history);
        std::printf("%-10s -> %-12s confidence=%.4f ai=%d fallback=%d score=%.2f\n",
                    testCase.name,
                    AiInterferenceDetector::TypeName(result.type),
                    result.confidence,
                    result.usedAi ? 1 : 0,
                    result.usedRuleFallback ? 1 : 0,
                    result.score);
        assert(result.usedAi);
        assert(!result.usedRuleFallback);
        assert(result.type == testCase.expected);
        assert(result.confidence >= config.confidenceThreshold);
    }

    detector.PrintStatistics();
    std::puts("AI_INTERFERENCE_DETECTOR_TEST_PASS");
    return 0;
}
