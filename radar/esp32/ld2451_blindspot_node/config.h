#pragma once

#include <stdint.h>

// ============================================================================
// BLINDSPOT AI — ESP32 + HLK-LD2451 Node Configuration
// NOTE: All risk/zone thresholds below are PROTOTYPE PARAMETERS requiring
// empirical validation. Hardware link is HARDWARE-UNVERIFIED until bench-tested.
// Driver-assistance alerts ONLY — NEVER connect to braking/steering/throttle.
// ============================================================================

// --- USB Host Bridge Mode ---
// 0 = JSON_TELEMETRY (structured JSON lines for esp32_bridge.py / serial monitor)
// 1 = BINARY_BRIDGE  (raw HLK-LD2451 F4F3F2F1...F8F7F6F5 pass-through to radar_serial.py)
#define ESP32_OUTPUT_MODE_JSON   0
#define ESP32_OUTPUT_MODE_BINARY 1
#ifndef ESP32_OUTPUT_MODE
#define ESP32_OUTPUT_MODE ESP32_OUTPUT_MODE_JSON
#endif

// --- Serial Ports & Pins (3.3 V TTL Logic) ---
#define USB_BAUDRATE 115200
#define RADAR_UART_BAUDRATE 115200

#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define RADAR_RX_PIN 18  // Connect to HLK-LD2451 TX (3.3V)
  #define RADAR_TX_PIN 17  // Connect to HLK-LD2451 RX (3.3V)
  #define PIN_RADAR_OT1 4
  #define PIN_LED_STATUS 2
  #define PIN_LED_WARNING 5
  #define PIN_LED_FAULT 6
  #define PIN_BUZZER_PWM 7
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  #define RADAR_RX_PIN 20
  #define RADAR_TX_PIN 21
  #define PIN_RADAR_OT1 4
  #define PIN_LED_STATUS 8
  #define PIN_LED_WARNING 5
  #define PIN_LED_FAULT 6
  #define PIN_BUZZER_PWM 7
#else
  // Classic ESP32 (e.g. ESP32-WROOM-32 DevKit)
  #define RADAR_RX_PIN 16  // Connect to HLK-LD2451 TX (3.3V)
  #define RADAR_TX_PIN 17  // Connect to HLK-LD2451 RX (3.3V)
  #define PIN_RADAR_OT1 4  // Optional HLK-LD2451 OT1 GPIO1 approach pin
  #define PIN_LED_STATUS 2 // Onboard status LED
  #define PIN_LED_WARNING 25
  #define PIN_LED_FAULT 26
  #define PIN_BUZZER_PWM 27
#endif

// --- Optional HLK-LD2451 Startup Configuration ---
// Set to 1 only after verifying physical module responds as expected.
#define LD2451_SEND_STARTUP_CONFIG 0
#define LD2451_CFG_MAX_RANGE_M     60   // 0..100 m (V1.03 manual)
#define LD2451_CFG_DIR_MODE        0x02 // 0x00=away, 0x01=approach, 0x02=both (verify on unit)
#define LD2451_CFG_MIN_SPEED_KMH   2    // 0..120 km/h
#define LD2451_CFG_ALARM_DELAY_S   1    // 1..30 s
#define LD2451_CFG_TRIGGER_COUNT   2    // 1..10
#define LD2451_CFG_SNR_THRESHOLD   4    // 1..255 (manual default = 4)

// --- Timing, Watchdog & Fault Detection ---
#define PARTIAL_FRAME_TIMEOUT_MS 200UL
#define STALE_MEASUREMENT_MS     1500UL // > 1.0 s idle cadence of LD2451
#define TASK_WDT_TIMEOUT_S       5U
#define TELEMETRY_HEARTBEAT_MS   500UL

// --- Sensor Mounting & Heavy-Vehicle Blind-Spot Zone (SI Units) ---
// Vehicle frame: Origin at rear-axle center; +X forward, +Y left, -Y right.
#define SENSOR_ANGLE_SUPPORTED   true
#define SENSOR_ANGLE_SIGN        1
#define SENSOR_MOUNT_X_M         7.5f
#define SENSOR_MOUNT_Y_M        -1.25f
#define SENSOR_MOUNT_YAW_DEG    -168.0f
#define SENSOR_FOV_HALF_DEG      15.0f

#define MIN_VALID_RANGE_M        0.5f
#define MAX_VALID_RANGE_M        60.0f
#define MAX_ABS_RADIAL_VEL_MPS   70.0f
#define MAX_ABS_ANGLE_DEG        20.0f
#define MIN_SNR_THRESHOLD        0.0f

// Right-side heavy-vehicle blind-spot + rear-right approach corridor
#define ZONE_X_MIN_M            -25.0f
#define ZONE_X_MAX_M             7.0f
#define ZONE_Y_MIN_M            -6.5f
#define ZONE_Y_MAX_M            -1.25f
#define ZONE_MIN_RANGE_M         1.0f
#define ZONE_MAX_RANGE_M         38.0f

// --- Alpha-Beta Filter & Tracker ---
#define FILTER_ALPHA             0.45f
#define FILTER_BETA              0.15f
#define FILTER_ANGLE_ALPHA       0.40f
#define MAX_TRACKS               8
#define MAX_ASSOC_DIST_M         4.0f
#define MIN_HITS_TO_CONFIRM      2
#define MAX_MISSED_FRAMES        5
#define TRACK_TIMEOUT_MS         1500UL

// --- Risk & Warning Prototype Thresholds ---
#define MIN_CLOSING_SPEED_MPS    0.15f
#define CRITICAL_DISTANCE_M      4.0f
#define CRITICAL_TTC_S           1.5f
#define HIGH_DISTANCE_M          8.0f
#define HIGH_TTC_S               3.0f
#define MEDIUM_DISTANCE_M        15.0f
#define MEDIUM_TTC_S             5.0f

#define WARNING_PERSISTENCE_MS   300UL
#define WARNING_RELEASE_MS       800UL
#define EMERGENCY_IMMEDIATE      true
