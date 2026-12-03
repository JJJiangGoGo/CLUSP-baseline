#include "../model/ack-service-policy.h"
#include <cstdlib>

using utc::AckServiceMode;
using utc::SelectBackgroundAck;
static void Check(bool pass) { if (!pass) std::abort(); }

int main()
{
    Check(SelectBackgroundAck(AckServiceMode::Bounded, {false,true,false,0,0,500,false}));
    Check(!SelectBackgroundAck(AckServiceMode::Bounded, {true,true,true,0,50000,500,false}));
    Check(!SelectBackgroundAck(AckServiceMode::Bounded, {true,true,false,0,4999,500,false}));
    Check(SelectBackgroundAck(AckServiceMode::Bounded, {true,true,false,0,5000,2000,false}));
    Check(!SelectBackgroundAck(AckServiceMode::Bounded, {true,true,false,0,5000,2001,false}));
    Check(!SelectBackgroundAck(AckServiceMode::Bounded, {true,true,false,0,5000,500,true}));
    Check(!SelectBackgroundAck(AckServiceMode::Bounded, {true,true,false,10000,50000,500,false}));
    Check(!SelectBackgroundAck(AckServiceMode::Original, {true,true,false,0,50000,500,false}));
    Check(!SelectBackgroundAck(AckServiceMode::SpdQueue, {true,true,false,0,5000,500,false}));
    Check(SelectBackgroundAck(AckServiceMode::SpdQueue, {true,true,false,0,30000,500,false}));
    Check(!SelectBackgroundAck(AckServiceMode::SpdQueue, {true,true,false,40000,39000,500,false}));
}
