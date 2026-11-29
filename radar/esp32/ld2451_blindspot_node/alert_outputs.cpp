#include "alert_outputs.h"

#include <Arduino.h>
#include "config.h"

static constexpr uint8_t BUZZER_LEDC_CHANNEL = 0;
static constexpr uint8_t BUZZER_LEDC_RES_BITS = 8;

void AlertOutputController::begin() {
    pinMode(PIN_LED_STATUS, OUTPUT);
    pinMode(PIN_LED_WARNING, OUTPUT);
    pinMode(PIN_LED_FAULT, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LOW);
    digitalWrite(PIN_LED_WARNING, LOW);
    digitalWrite(PIN_LED_FAULT, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(PIN_BUZZER_PWM, 2000, BUZZER_LEDC_RES_BITS);
    ledcWriteTone(PIN_BUZZER_PWM, 0);
#else
    ledcSetup(BUZZER_LEDC_CHANNEL, 2000, BUZZER_LEDC_RES_BITS);
    ledcAttachPin(PIN_BUZZER_PWM, BUZZER_LEDC_CHANNEL);
    ledcWriteTone(BUZZER_LEDC_CHANNEL, 0);
#endif
}

void AlertOutputController::setBuzzerTone(uint32_t freq_hz) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteTone(PIN_BUZZER_PWM, freq_hz);
#else
    ledcWriteTone(BUZZER_LEDC_CHANNEL, freq_hz);
#endif
}

void AlertOutputController::updateBuzzerPattern(WarningType wtype, uint32_t now_ms) {
    uint32_t phase = now_ms % 1000UL;
    switch (wtype) {
        case WarningType::NONE:
            setBuzzerTone(0);
            break;
        case WarningType::LOW_ADVISORY:
            setBuzzerTone((phase < 120UL) ? 1800U : 0U);
            break;
        case WarningType::MEDIUM_CAUTION:
            setBuzzerTone((phase < 250UL) ? 2200U : 0U);
            break;
        case WarningType::HIGH_WARNING:
            setBuzzerTone(((now_ms % 300UL) < 150UL) ? 2600U : 0U);
            break;
        case WarningType::EMERGENCY:
            setBuzzerTone(3100U); // Continuous tone
            break;
        case WarningType::STALE_DATA:
        case WarningType::SENSOR_FAULT:
            setBuzzerTone((phase < 100UL || (phase >= 200UL && phase < 300UL)) ? 1200U : 0U);
            break;
    }
}

void AlertOutputController::applyDecision(const BlindSpotDecision& decision, uint32_t now_ms) {
    last_warning_ = decision.warning_type;

    // Status LED blinks slowly when healthy, solid off on fault
    if (decision.frame_valid && !decision.is_stale) {
        digitalWrite(PIN_LED_STATUS, ((now_ms / 500UL) % 2UL) ? HIGH : LOW);
    } else {
        digitalWrite(PIN_LED_STATUS, LOW);
    }

    bool fault_led = decision.stale_data_warning || decision.sensor_fault_warning;
    digitalWrite(PIN_LED_FAULT, fault_led ? HIGH : LOW);

    bool hazard_led = decision.warning_active && !fault_led;
    digitalWrite(PIN_LED_WARNING, hazard_led ? HIGH : LOW);

    updateBuzzerPattern(decision.warning_type, now_ms);
}

const char* AlertOutputController::currentBuzzerPattern() const {
    switch (last_warning_) {
        case WarningType::NONE:           return "OFF";
        case WarningType::LOW_ADVISORY:   return "SINGLE_CHIME";
        case WarningType::MEDIUM_CAUTION: return "INTERMITTENT_BEEP";
        case WarningType::HIGH_WARNING:   return "FAST_PULSE";
        case WarningType::EMERGENCY:      return "CONTINUOUS_EMERGENCY";
        case WarningType::STALE_DATA:
        case WarningType::SENSOR_FAULT:   return "FAULT_TONE";
        default:                          return "OFF";
    }
}
