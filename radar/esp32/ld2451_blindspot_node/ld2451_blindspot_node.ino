#include <Arduino.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

#include "alert_outputs.h"
#include "blindspot_logic.h"
#include "config.h"
#include "ld2451_protocol.h"

#if defined(CONFIG_IDF_TARGET_ESP32C3)
HardwareSerial RadarSerial(1);
#else
HardwareSerial RadarSerial(2);
#endif

static LD2451Decoder g_decoder;
static BlindSpotProcessor g_processor;
static AlertOutputController g_alerts;
static uint32_t g_last_heartbeat_ms = 0;

static void initWatchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {};
    wdt_cfg.timeout_ms = TASK_WDT_TIMEOUT_S * 1000U;
    wdt_cfg.idle_core_mask = 0;
    wdt_cfg.trigger_panic = true;
    esp_task_wdt_init(&wdt_cfg);
    esp_task_wdt_add(NULL);
#else
    esp_task_wdt_init(TASK_WDT_TIMEOUT_S, true);
    esp_task_wdt_add(NULL);
#endif
}

static void sendStartupConfiguration() {
#if LD2451_SEND_STARTUP_CONFIG
    uint8_t cmd[32];
    size_t n = 0;

    n = buildEnableConfigCmd(cmd, sizeof(cmd));
    if (n > 0) RadarSerial.write(cmd, n);
    delay(150);

    n = buildDetectParamsCmd(
        cmd,
        sizeof(cmd),
        LD2451_CFG_MAX_RANGE_M,
        LD2451_CFG_DIR_MODE,
        LD2451_CFG_MIN_SPEED_KMH,
        LD2451_CFG_ALARM_DELAY_S
    );
    if (n > 0) RadarSerial.write(cmd, n);
    delay(150);

    n = buildSensitivityCmd(
        cmd,
        sizeof(cmd),
        LD2451_CFG_TRIGGER_COUNT,
        LD2451_CFG_SNR_THRESHOLD
    );
    if (n > 0) RadarSerial.write(cmd, n);
    delay(150);

    n = buildEndConfigCmd(cmd, sizeof(cmd));
    if (n > 0) RadarSerial.write(cmd, n);
    delay(150);

    while (RadarSerial.available() > 0) {
        RadarSerial.read();
    }
#endif
}

static void emitJsonTelemetry(const BlindSpotDecision& d, const LD2451Frame* raw_frame, bool ot1_state) {
    Serial.print("{\"source_mode\":\"HARDWARE\",\"bridge\":\"ESP32\",\"hardware_verified\":false");
    Serial.print(",\"timestamp_ms\":"); Serial.print(d.timestamp_ms);
    Serial.print(",\"frame_id\":"); Serial.print(d.frame_id);
    Serial.print(",\"frame_valid\":"); Serial.print(d.frame_valid ? "true" : "false");
    Serial.print(",\"is_stale\":"); Serial.print(d.is_stale ? "true" : "false");
    Serial.print(",\"ot1_approaching\":"); Serial.print(ot1_state ? "true" : "false");
    Serial.print(",\"risk_level\":\""); Serial.print(riskLevelName(d.risk_level)); Serial.print("\"");
    Serial.print(",\"warning_type\":\""); Serial.print(warningTypeName(d.warning_type)); Serial.print("\"");
    Serial.print(",\"warning_active\":"); Serial.print(d.warning_active ? "true" : "false");
    Serial.print(",\"buzzer\":\""); Serial.print(g_alerts.currentBuzzerPattern()); Serial.print("\"");
    Serial.print(",\"any_zone_occupied\":"); Serial.print(d.any_zone_occupied ? "true" : "false");

    Serial.print(",\"nearest_distance_m\":");
    if (d.nearest_distance_m >= 0.0f) Serial.print(d.nearest_distance_m, 2);
    else Serial.print("null");

    Serial.print(",\"min_ttc_s\":");
    if (d.min_ttc_valid) Serial.print(d.min_ttc_s, 2);
    else Serial.print("null");

    Serial.print(",\"fault_reason\":\""); Serial.print(d.status_reason); Serial.print("\"");

    Serial.print(",\"tracks\":[");
    for (uint8_t i = 0; i < d.active_track_count; ++i) {
        const TrackedTargetState& t = d.tracks[i];
        if (i > 0) Serial.print(",");
        Serial.print("{\"track_id\":"); Serial.print(t.track_id);
        Serial.print(",\"status\":\""); Serial.print(trackStatusName(t.status)); Serial.print("\"");
        Serial.print(",\"distance_m\":"); Serial.print(t.distance_m, 2);
        Serial.print(",\"closing_speed_mps\":"); Serial.print(t.closing_speed_mps, 2);
        Serial.print(",\"angle_deg\":");
        if (t.has_angle) Serial.print(t.angle_deg, 1);
        else Serial.print("null");
        Serial.print(",\"in_zone\":"); Serial.print(t.in_zone ? "true" : "false");
        Serial.print(",\"snr\":"); Serial.print(t.snr);
        Serial.print("}");
    }
    Serial.print("]");

    if (raw_frame != nullptr) {
        Serial.print(",\"raw_target_count\":");
        Serial.print(raw_frame->target_count);
    }
    Serial.println("}");
}

void setup() {
    Serial.begin(USB_BAUDRATE);
    RadarSerial.setRxBufferSize(1024);
    RadarSerial.begin(RADAR_UART_BAUDRATE, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    pinMode(PIN_RADAR_OT1, INPUT);

    g_alerts.begin();
    initWatchdog();
    sendStartupConfiguration();

    g_last_heartbeat_ms = millis();
#if ESP32_OUTPUT_MODE == ESP32_OUTPUT_MODE_JSON
    Serial.println("{\"event\":\"ESP32_BLINDSPOT_BOOT\",\"hardware_verified\":false}");
#endif
}

void loop() {
    esp_task_wdt_reset();
    uint32_t now_ms = millis();
    bool ot1_state = (digitalRead(PIN_RADAR_OT1) == HIGH);

    LD2451Frame frame;
    while (RadarSerial.available() > 0) {
        uint8_t b = static_cast<uint8_t>(RadarSerial.read());

#if ESP32_OUTPUT_MODE == ESP32_OUTPUT_MODE_BINARY
        // Transparent pass-through so Python HLKLD2451SerialDriver can decode directly
        Serial.write(b);
#endif

        if (g_decoder.feedByte(b, now_ms, frame)) {
            BlindSpotDecision decision = g_processor.processFrame(frame, now_ms);
            g_alerts.applyDecision(decision, now_ms);
            g_last_heartbeat_ms = now_ms;
#if ESP32_OUTPUT_MODE == ESP32_OUTPUT_MODE_JSON
            emitJsonTelemetry(decision, &frame, ot1_state);
#endif
        }
    }

    if (g_decoder.checkPartialTimeout(now_ms, PARTIAL_FRAME_TIMEOUT_MS, frame)) {
        BlindSpotDecision decision = g_processor.processFrame(frame, now_ms);
        g_alerts.applyDecision(decision, now_ms);
        g_last_heartbeat_ms = now_ms;
#if ESP32_OUTPUT_MODE == ESP32_OUTPUT_MODE_JSON
        emitJsonTelemetry(decision, &frame, ot1_state);
#endif
    }

    // Stale UART detection: HLK-LD2451 sends every ~1s even when idle
    bool stream_stale = g_processor.hasReceivedValidFrame()
        ? ((now_ms - g_processor.lastValidFrameMs()) > STALE_MEASUREMENT_MS)
        : (now_ms > STALE_MEASUREMENT_MS);

    if (stream_stale && (now_ms - g_last_heartbeat_ms) >= TELEMETRY_HEARTBEAT_MS) {
        BlindSpotDecision stale_dec = g_processor.evaluateStaleTimeout(now_ms);
        g_alerts.applyDecision(stale_dec, now_ms);
        g_last_heartbeat_ms = now_ms;
#if ESP32_OUTPUT_MODE == ESP32_OUTPUT_MODE_JSON
        emitJsonTelemetry(stale_dec, nullptr, ot1_state);
#endif
    }
}
