#pragma once
#include <stdint.h>
namespace StarboundHealth {
// Timed Schmitt trigger: 1s to warn, 3s below 80% to clear.
struct Warning {
    bool active=false, pending=false; uint32_t since=0;
    void update(float level, bool valid, float threshold, uint32_t now) {
        if (!valid || threshold<=0) {active=false;pending=false;return;}
        const bool crossed=active ? level<threshold*0.8f : level>threshold;
        if(!crossed){pending=false;return;}
        if(!pending){pending=true;since=now;}
        if(uint32_t(now-since)>=(active?3000U:1000U)){active=!active;pending=false;}
    }
};
}
