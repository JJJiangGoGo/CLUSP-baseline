#ifndef UTC_SIMULATION_RUNTIME_H
#define UTC_SIMULATION_RUNTIME_H
#include <cstdint>
#include <functional>
namespace SimRuntime {
using Event = std::function<void()>;
uint64_t NowUs();
void ScheduleAtUs(uint64_t timeUs, Event event);
void RunUntilUs(uint64_t stopTimeUs);
void Run();
void RequestStop();
void Destroy();
uint64_t GetScheduledEventCount();
}
#endif
