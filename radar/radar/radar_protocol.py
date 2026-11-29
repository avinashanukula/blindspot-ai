"""HLK-LD2451 V1.03 binary protocol definitions and frame builders.

Primary hardware manual verified:
- Document: HLK-LD2451 车辆状态检测模组说明书 V1.03 (2024-08-21)
- URL: https://h.hlktech.com/download/HLK-LD2451-24G/1/HLK-LD2451使用手册_V1.03%20.pdf
- Verified electrical/RF/UART parameters:
  * Operating frequency: 24.00 GHz - 24.25 GHz (FMCW)
  * Power: DC 5 V (>200 mA), average current 107 mA, 3.3 V TTL IO
  * UART: 115200 bps, 8 data bits, no parity, 1 stop bit, little-endian
  * Update period: ~100 ms with targets, ~1 s without targets
  * Max range: 100 m; FOV: horizontal +/-15 deg, vertical +/-7 deg
  * Sweep bandwidth: < 200 MHz (exact B and chirp slope S NOT DOCUMENTED)
  * Raw ADC / chirp / point-cloud data: NOT EXPOSED

Companion V1.03 Serial Communication Protocol (2024-07-01) constants:
- Report frame header: F4 F3 F2 F1 (4 bytes)
- Report payload length: 2 bytes little-endian uint16
- Report payload (empty): 0 bytes (total frame 10 bytes: F4 F3 F2 F1 00 00 F8 F7 F6 F5)
- Report payload (targets): [target_count (1B), alarm_flag (1B)] + N * 5B target records
- Per-target 5-byte record:
  [0] angle_raw (uint8, angle_deg = angle_raw - 0x80)
  [1] distance_m (uint8, metres)
  [2] direction (uint8: 0x01 = approaching, 0x00 = receding)
  [3] speed_kmh (uint8, km/h)
  [4] snr (uint8, 0..255)
- Report frame tail: F8 F7 F6 F5 (4 bytes)
- Checksum: NOT PRESENT in HLK-LD2451 V1.03 report frames (HAS_CHECKSUM = False).
- Physical sensor verification status: HARDWARE-UNVERIFIED until tested with
  an actual HLK-LD2451 hardware module on a live UART link.
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Sequence

from radar.radar_models import MotionDirection


REPORT_HEADER = b"\xf4\xf3\xf2\xf1"
REPORT_TAIL = b"\xf8\xf7\xf6\xf5"
COMMAND_HEADER = b"\xfd\xfc\xfb\xfa"
COMMAND_TAIL = b"\x04\x03\x02\x01"

LENGTH_FIELD_BYTES = 2
INTRA_HEADER_BYTES = 2
TARGET_RECORD_BYTES = 5
MIN_REPORT_FRAME_BYTES = len(REPORT_HEADER) + LENGTH_FIELD_BYTES + len(REPORT_TAIL)
MAX_ALLOWED_PAYLOAD_BYTES = 128

ANGLE_OFFSET = 0x80
DEFAULT_BAUDRATE = 115200
HAS_CHECKSUM = False

# Verified from HLK-LD2451 V1.03 User Manual (2024-08-21)
CARRIER_FREQ_HZ = 24.125e9
MIN_FREQ_HZ = 24.00e9
MAX_FREQ_HZ = 24.25e9
MAX_SWEEP_BANDWIDTH_HZ = 200.0e6  # Manual states "<200MHz"; exact B unknown
HORIZONTAL_FOV_HALF_DEG = 15.0
VERTICAL_FOV_HALF_DEG = 7.0
MAX_RANGE_M = 100.0


@dataclass
class HLKLD2451ProtocolConfig:
    """Configurable protocol rules matching the HLK-LD2451 V1.03 frame spec."""

    direction_approaching_byte: int = 0x01
    direction_receding_byte: int = 0x00
    max_payload_bytes: int = MAX_ALLOWED_PAYLOAD_BYTES
    allow_empty_payload: bool = True


@dataclass
class DecodedRawTarget:
    """Raw fields decoded from a single 5-byte HLK-LD2451 target block."""

    angle_raw: int
    angle_deg: float
    distance_m: float
    direction_raw: int
    direction: MotionDirection
    speed_kmh: float
    radial_velocity_mps: float
    snr: float


@dataclass
class DecodedRawPacket:
    """Parsed binary report frame before conversion into RadarFrame."""

    raw_bytes: bytes
    payload_length: int
    target_count: int
    alarm_active: OptionalBool
    targets: list[DecodedRawTarget]


OptionalBool = bool | None


def validate_payload_structure(
    payload: bytes,
    config: HLKLD2451ProtocolConfig | None = None,
) -> tuple[bool, str | None]:
    """Validate HLK-LD2451 report payload layout and byte counts."""
    cfg = config if config is not None else HLKLD2451ProtocolConfig()

    if len(payload) == 0:
        if cfg.allow_empty_payload:
            return True, None
        return False, "Empty payload disallowed by protocol config"

    if len(payload) < INTRA_HEADER_BYTES:
        return False, f"Payload too short ({len(payload)} bytes < {INTRA_HEADER_BYTES})"

    target_count = payload[0]
    alarm_byte = payload[1]
    if alarm_byte not in (0x00, 0x01):
        return False, f"Invalid alarm flag byte: 0x{alarm_byte:02X}"

    expected_len = INTRA_HEADER_BYTES + target_count * TARGET_RECORD_BYTES
    if len(payload) != expected_len:
        return (
            False,
            f"Payload length mismatch: got {len(payload)} bytes, "
            f"expected {expected_len} for target_count={target_count}",
        )

    for idx in range(target_count):
        offset = INTRA_HEADER_BYTES + idx * TARGET_RECORD_BYTES
        direction_byte = payload[offset + 2]
        if direction_byte not in (
            cfg.direction_approaching_byte,
            cfg.direction_receding_byte,
        ):
            return False, f"Invalid direction byte 0x{direction_byte:02X} in target {idx}"

    return True, None


def build_report_frame(
    targets: Sequence[tuple[int, int, int, int, int]],
    alarm_active: bool = False,
) -> bytes:
    """Construct a valid HLK-LD2451 binary report frame for testing/replay.

    Args:
        targets: Sequence of (angle_deg_signed, distance_m, direction_byte,
                 speed_kmh, snr) tuples.
        alarm_active: Whether the alarm byte is set to 0x01.
    """
    if not targets:
        return REPORT_HEADER + struct.pack("<H", 0) + REPORT_TAIL

    payload = bytearray([len(targets) & 0xFF, 0x01 if alarm_active else 0x00])
    for angle_deg, distance_m, direction_byte, speed_kmh, snr in targets:
        angle_byte = (int(angle_deg) + ANGLE_OFFSET) & 0xFF
        payload.extend(
            [
                angle_byte,
                int(distance_m) & 0xFF,
                int(direction_byte) & 0xFF,
                int(speed_kmh) & 0xFF,
                int(snr) & 0xFF,
            ]
        )

    length_le = struct.pack("<H", len(payload))
    return REPORT_HEADER + length_le + bytes(payload) + REPORT_TAIL


def build_command_frame(command_word: int, command_value: bytes = b"") -> bytes:
    """Build an HLK-LD2451 configuration command frame (FD FC FB FA ... 04 03 02 01)."""
    inner = struct.pack("<H", command_word) + command_value
    length_le = struct.pack("<H", len(inner))
    return COMMAND_HEADER + length_le + inner + COMMAND_TAIL


def build_enable_config_command() -> bytes:
    """Build documented enter-configuration command frame."""
    return build_command_frame(0x00FF, struct.pack("<H", 0x0001))


def build_end_config_command() -> bytes:
    """Build documented exit-configuration command frame."""
    return build_command_frame(0x00FE)

