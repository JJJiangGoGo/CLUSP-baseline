#include "simulation-runtime.h"
#include <queue>
#include <utility>
#include <vector>
#if __has_include("ns3/core-module.h") && __has_include("ns3/network-module.h")
#define UTC_HAS_NS3_RUNTIME 1
#include "ns3/core-module.h"
#else
#define UTC_HAS_NS3_RUNTIME 0
#endif

namespace SimRuntime {

static uint64_t g_scheduleCount = 0;

#if UTC_HAS_NS3_RUNTIME

uint64_t NowUs()
{
    return static_cast<uint64_t>(ns3::Simulator::Now().GetMicroSeconds());
}

void ScheduleAtUs(uint64_t timeUs, Event event)
{
    ++g_scheduleCount;
    const uint64_t nowUs = NowUs();
    const uint64_t delayUs = timeUs > nowUs ? timeUs - nowUs : 0;
    ns3::Simulator::Schedule(ns3::MicroSeconds(delayUs), std::move(event));
}

void RunUntilUs(uint64_t stopTimeUs)
{
    ns3::Simulator::Stop(ns3::MicroSeconds(stopTimeUs));
    ns3::Simulator::Run();
}

void Run()
{
    ns3::Simulator::Run();
}

void RequestStop()
{
    ns3::Simulator::Stop();
}

void Destroy()
{
    ns3::Simulator::Destroy();
    g_scheduleCount = 0;
}

#else

struct ScheduledEvent {
    uint64_t timeUs;
    uint64_t sequence;
    Event event;
};

struct EventLater {
    bool operator()(const ScheduledEvent& left,
                    const ScheduledEvent& right) const
    {
        if (left.timeUs != right.timeUs) {
            return left.timeUs > right.timeUs;
        }
        return left.sequence > right.sequence;
    }
};

static uint64_t g_nowUs = 0;
static uint64_t g_sequence = 0;
static bool g_stopRequested = false;
static std::priority_queue<ScheduledEvent,
                           std::vector<ScheduledEvent>,
                           EventLater> g_events;

uint64_t NowUs()
{
    return g_nowUs;
}

void ScheduleAtUs(uint64_t timeUs, Event event)
{
    ++g_scheduleCount;
    g_events.push({timeUs, g_sequence++, std::move(event)});
}

void RunUntilUs(uint64_t stopTimeUs)
{
    g_stopRequested = false;
    while (!g_events.empty() && !g_stopRequested) {
        ScheduledEvent next = g_events.top();
        if (next.timeUs > stopTimeUs) {
            break;
        }
        g_events.pop();
        g_nowUs = next.timeUs;
        next.event();
    }
    g_nowUs = stopTimeUs;
}


void Run()
{
    g_stopRequested = false;
    while (!g_events.empty() && !g_stopRequested) {
        ScheduledEvent next = g_events.top();
        g_events.pop();
        g_nowUs = next.timeUs;
        next.event();
    }
}

void RequestStop()
{
    g_stopRequested = true;
}

void Destroy()
{
    while (!g_events.empty()) {
        g_events.pop();
    }
    g_nowUs = 0;
    g_sequence = 0;
    g_scheduleCount = 0;
    g_stopRequested = false;
}

#endif

uint64_t GetScheduledEventCount()
{
    return g_scheduleCount;
}

} // namespace SimRuntime
