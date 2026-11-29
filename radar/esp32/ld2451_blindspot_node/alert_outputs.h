#pragma once

#include <stdint.h>
#include "blindspot_logic.h"

class AlertOutputController {
public:
    void begin();
    void applyDecision(const BlindSpotDecision& decision, uint32_t now_ms);
    const char* currentBuzzerPattern() const;

private:
    WarningType last_warning_ = WarningType::NONE;
    void setBuzzerTone(uint32_t freq_hz);
    void updateBuzzerPattern(WarningType wtype, uint32_t now_ms);
};
