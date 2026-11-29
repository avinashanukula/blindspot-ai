#include "ld2451_protocol.h"

#include <stdio.h>
#include <string.h>

LD2451Decoder::LD2451Decoder()
    : len_(0),
      next_frame_id_(0),
      last_byte_ms_(0),
      dropped_garbage_(0),
      invalid_frames_(0),
      partial_frames_(0) {
    memset(buf_, 0, sizeof(buf_));
}

void LD2451Decoder::reset() {
    len_ = 0;
    last_byte_ms_ = 0;
}

void LD2451Decoder::consumePrefix(size_t n) {
    if (n == 0) {
        return;
    }
    if (n >= len_) {
        len_ = 0;
        return;
    }
    memmove(buf_, buf_ + n, len_ - n);
    len_ -= n;
}

void LD2451Decoder::syncToHeader() {
    if (len_ < 4) {
        return;
    }
    for (size_t i = 0; i + 4 <= len_; ++i) {
        if (memcmp(buf_ + i, LD2451_REPORT_HEADER, 4) == 0) {
            if (i > 0) {
                dropped_garbage_ += static_cast<uint32_t>(i);
                consumePrefix(i);
            }
            return;
        }
    }
    // Keep up to 3 trailing bytes in case a header spans reads
    size_t discard = len_ - 3;
    dropped_garbage_ += static_cast<uint32_t>(discard);
    consumePrefix(discard);
}

void LD2451Decoder::fillFaultFrame(
    LD2451Frame& out_frame,
    LD2451FrameStatus status,
    uint32_t now_ms,
    const char* reason,
    size_t copy_len
) {
    memset(&out_frame, 0, sizeof(out_frame));
    out_frame.frame_id = next_frame_id_++;
    out_frame.timestamp_ms = now_ms;
    out_frame.status = status;
    out_frame.is_valid = false;
    size_t n = copy_len < sizeof(out_frame.raw_bytes) ? copy_len : sizeof(out_frame.raw_bytes);
    out_frame.raw_length = n;
    if (n > 0) {
        memcpy(out_frame.raw_bytes, buf_, n);
    }
    snprintf(out_frame.fault_reason, sizeof(out_frame.fault_reason), "%s", reason);
}

bool LD2451Decoder::decodePayload(
    const uint8_t* payload,
    uint16_t payload_len,
    uint32_t now_ms,
    size_t total_len,
    LD2451Frame& out_frame
) {
    memset(&out_frame, 0, sizeof(out_frame));
    out_frame.frame_id = next_frame_id_++;
    out_frame.timestamp_ms = now_ms;
    size_t copy_n = total_len < sizeof(out_frame.raw_bytes) ? total_len : sizeof(out_frame.raw_bytes);
    out_frame.raw_length = copy_n;
    memcpy(out_frame.raw_bytes, buf_, copy_n);

    if (payload_len == 0) {
        out_frame.status = LD2451FrameStatus::VALID;
        out_frame.is_valid = true;
        out_frame.alarm_active = false;
        out_frame.target_count = 0;
        return true;
    }

    if (payload_len < 2) {
        invalid_frames_++;
        fillFaultFrame(out_frame, LD2451FrameStatus::INVALID_PACKET, now_ms, "Payload < 2 bytes", total_len);
        return true;
    }

    uint8_t target_count = payload[0];
    uint8_t alarm_byte = payload[1];
    if (alarm_byte > 1) {
        invalid_frames_++;
        fillFaultFrame(out_frame, LD2451FrameStatus::INVALID_PACKET, now_ms, "Invalid alarm byte", total_len);
        return true;
    }

    uint16_t expected_len = static_cast<uint16_t>(2 + target_count * 5);
    if (payload_len != expected_len) {
        invalid_frames_++;
        fillFaultFrame(out_frame, LD2451FrameStatus::INVALID_PACKET, now_ms, "Payload length mismatch", total_len);
        return true;
    }

    size_t out_count = 0;
    for (uint8_t i = 0; i < target_count; ++i) {
        const uint8_t* rec = payload + 2 + i * 5;
        uint8_t angle_raw = rec[0];
        uint8_t dist_m = rec[1];
        uint8_t dir_byte = rec[2];
        uint8_t speed_kmh = rec[3];
        uint8_t snr = rec[4];

        if (dir_byte != LD2451_DIR_APPROACHING && dir_byte != LD2451_DIR_RECEDING) {
            invalid_frames_++;
            fillFaultFrame(out_frame, LD2451FrameStatus::INVALID_PACKET, now_ms, "Invalid direction byte", total_len);
            return true;
        }

        if (out_count < LD2451_MAX_TARGETS) {
            LD2451Target& tgt = out_frame.targets[out_count++];
            tgt.angle_deg = static_cast<int8_t>(static_cast<int16_t>(angle_raw) - LD2451_ANGLE_OFFSET);
            tgt.distance_m = static_cast<float>(dist_m);
            tgt.speed_kmh = speed_kmh;
            tgt.snr = snr;
            float speed_mps = static_cast<float>(speed_kmh) / 3.6f;
            if (dir_byte == LD2451_DIR_APPROACHING) {
                tgt.direction = LD2451Direction::APPROACHING;
                tgt.radial_velocity_mps = speed_mps;
            } else {
                tgt.direction = LD2451Direction::RECEDING;
                tgt.radial_velocity_mps = -speed_mps;
            }
        }
    }

    out_frame.status = LD2451FrameStatus::VALID;
    out_frame.is_valid = true;
    out_frame.alarm_active = (alarm_byte == 1);
    out_frame.target_count = static_cast<uint8_t>(out_count);
    return true;
}

bool LD2451Decoder::feedByte(uint8_t byte_in, uint32_t now_ms, LD2451Frame& out_frame) {
    last_byte_ms_ = now_ms;
    if (len_ >= BUF_CAP) {
        dropped_garbage_ += static_cast<uint32_t>(len_ / 2);
        consumePrefix(len_ / 2);
    }
    buf_[len_++] = byte_in;

    syncToHeader();
    if (len_ < 6 || memcmp(buf_, LD2451_REPORT_HEADER, 4) != 0) {
        return false;
    }

    uint16_t payload_len = static_cast<uint16_t>(buf_[4]) | (static_cast<uint16_t>(buf_[5]) << 8);
    if (payload_len > LD2451_MAX_PAYLOAD_BYTES) {
        invalid_frames_++;
        fillFaultFrame(out_frame, LD2451FrameStatus::INVALID_PACKET, now_ms, "Implausible payload length", 6);
        consumePrefix(4);
        return true;
    }

    size_t total_len = 4 + 2 + static_cast<size_t>(payload_len) + 4;
    if (len_ < total_len) {
        return false;
    }

    if (memcmp(buf_ + 6 + payload_len, LD2451_REPORT_TAIL, 4) != 0) {
        invalid_frames_++;
        fillFaultFrame(out_frame, LD2451FrameStatus::INVALID_PACKET, now_ms, "Invalid frame tail", total_len);
        consumePrefix(4);
        return true;
    }

    bool emitted = decodePayload(buf_ + 6, payload_len, now_ms, total_len, out_frame);
    consumePrefix(total_len);
    return emitted;
}

bool LD2451Decoder::checkPartialTimeout(uint32_t now_ms, uint32_t timeout_ms, LD2451Frame& out_frame) {
    if (len_ == 0 || last_byte_ms_ == 0) {
        return false;
    }
    if ((now_ms - last_byte_ms_) < timeout_ms) {
        return false;
    }
    if (len_ >= 4 && memcmp(buf_, LD2451_REPORT_HEADER, 4) == 0) {
        partial_frames_++;
        fillFaultFrame(out_frame, LD2451FrameStatus::PARTIAL_FRAME, now_ms, "Partial UART frame timeout", len_);
        reset();
        return true;
    }
    dropped_garbage_ += static_cast<uint32_t>(len_);
    reset();
    return false;
}

static size_t assembleCommand(uint8_t* out_buf, size_t max_len, const uint8_t* inner, uint16_t inner_len) {
    size_t total = 4 + 2 + inner_len + 4;
    if (max_len < total) {
        return 0;
    }
    memcpy(out_buf, LD2451_CMD_HEADER, 4);
    out_buf[4] = static_cast<uint8_t>(inner_len & 0xFF);
    out_buf[5] = static_cast<uint8_t>((inner_len >> 8) & 0xFF);
    memcpy(out_buf + 6, inner, inner_len);
    memcpy(out_buf + 6 + inner_len, LD2451_CMD_TAIL, 4);
    return total;
}

size_t buildEnableConfigCmd(uint8_t* out_buf, size_t max_len) {
    const uint8_t inner[4] = {0xFF, 0x00, 0x01, 0x00};
    return assembleCommand(out_buf, max_len, inner, sizeof(inner));
}

size_t buildEndConfigCmd(uint8_t* out_buf, size_t max_len) {
    const uint8_t inner[2] = {0xFE, 0x00};
    return assembleCommand(out_buf, max_len, inner, sizeof(inner));
}

size_t buildDetectParamsCmd(
    uint8_t* out_buf,
    size_t max_len,
    uint8_t max_dist_m,
    uint8_t dir_mode,
    uint8_t min_speed_kmh,
    uint8_t delay_s
) {
    const uint8_t inner[6] = {0x02, 0x00, max_dist_m, dir_mode, min_speed_kmh, delay_s};
    return assembleCommand(out_buf, max_len, inner, sizeof(inner));
}

size_t buildSensitivityCmd(
    uint8_t* out_buf,
    size_t max_len,
    uint8_t trigger_count,
    uint8_t snr_thresh
) {
    const uint8_t inner[6] = {0x03, 0x00, trigger_count, snr_thresh, 0x00, 0x00};
    return assembleCommand(out_buf, max_len, inner, sizeof(inner));
}
