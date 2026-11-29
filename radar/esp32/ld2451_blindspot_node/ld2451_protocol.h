#pragma once

#include <stddef.h>
#include <stdint.h>

// HLK-LD2451 V1.03 binary protocol definitions (HARDWARE-UNVERIFIED on physical unit)
static constexpr uint8_t LD2451_REPORT_HEADER[4] = {0xF4, 0xF3, 0xF2, 0xF1};
static constexpr uint8_t LD2451_REPORT_TAIL[4]   = {0xF8, 0xF7, 0xF6, 0xF5};
static constexpr uint8_t LD2451_CMD_HEADER[4]    = {0xFD, 0xFC, 0xFB, 0xFA};
static constexpr uint8_t LD2451_CMD_TAIL[4]      = {0x04, 0x03, 0x02, 0x01};

static constexpr size_t LD2451_MIN_FRAME_BYTES   = 10; // 4 hdr + 2 len + 4 tail
static constexpr size_t LD2451_MAX_PAYLOAD_BYTES = 128;
static constexpr size_t LD2451_MAX_TARGETS       = 16;
static constexpr uint8_t LD2451_ANGLE_OFFSET     = 0x80;
static constexpr uint8_t LD2451_DIR_APPROACHING  = 0x01;
static constexpr uint8_t LD2451_DIR_RECEDING     = 0x00;

enum class LD2451FrameStatus : uint8_t {
    VALID = 0,
    INVALID_PACKET = 1,
    PARTIAL_FRAME = 2
};

enum class LD2451Direction : uint8_t {
    RECEDING = 0,
    APPROACHING = 1,
    STATIONARY = 2
};

struct LD2451Target {
    int8_t angle_deg;
    float distance_m;
    LD2451Direction direction;
    float radial_velocity_mps; // + approaching, - receding
    uint8_t speed_kmh;
    uint8_t snr;
};

struct LD2451Frame {
    uint32_t frame_id;
    uint32_t timestamp_ms;
    LD2451FrameStatus status;
    bool is_valid;
    bool alarm_active;
    uint8_t target_count;
    LD2451Target targets[LD2451_MAX_TARGETS];
    size_t raw_length;
    uint8_t raw_bytes[144];
    char fault_reason[96];
};

class LD2451Decoder {
public:
    LD2451Decoder();

    void reset();
    bool feedByte(uint8_t byte_in, uint32_t now_ms, LD2451Frame& out_frame);
    bool checkPartialTimeout(uint32_t now_ms, uint32_t timeout_ms, LD2451Frame& out_frame);

    size_t bufferedBytes() const { return len_; }
    uint32_t droppedGarbageBytes() const { return dropped_garbage_; }
    uint32_t invalidFrameCount() const { return invalid_frames_; }
    uint32_t partialFrameCount() const { return partial_frames_; }

private:
    static constexpr size_t BUF_CAP = 256;
    uint8_t buf_[BUF_CAP];
    size_t len_;
    uint32_t next_frame_id_;
    uint32_t last_byte_ms_;
    uint32_t dropped_garbage_;
    uint32_t invalid_frames_;
    uint32_t partial_frames_;

    void consumePrefix(size_t n);
    void syncToHeader();
    void fillFaultFrame(
        LD2451Frame& out_frame,
        LD2451FrameStatus status,
        uint32_t now_ms,
        const char* reason,
        size_t copy_len
    );
    bool decodePayload(
        const uint8_t* payload,
        uint16_t payload_len,
        uint32_t now_ms,
        size_t total_len,
        LD2451Frame& out_frame
    );
};

// Command frame helpers (FD FC FB FA ... 04 03 02 01)
size_t buildEnableConfigCmd(uint8_t* out_buf, size_t max_len);
size_t buildEndConfigCmd(uint8_t* out_buf, size_t max_len);
size_t buildDetectParamsCmd(
    uint8_t* out_buf,
    size_t max_len,
    uint8_t max_dist_m,
    uint8_t dir_mode,
    uint8_t min_speed_kmh,
    uint8_t delay_s
);
size_t buildSensitivityCmd(
    uint8_t* out_buf,
    size_t max_len,
    uint8_t trigger_count,
    uint8_t snr_thresh
);
