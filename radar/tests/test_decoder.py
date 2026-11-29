"""Unit tests for HLK-LD2451 stream decoder using documented and recorded packets (Phase 4)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from radar.radar_decoder import HLKLD2451Decoder  # noqa: E402
from radar.radar_models import FrameStatus, MotionDirection, SourceMode  # noqa: E402
from radar.radar_protocol import build_report_frame  # noqa: E402


def test_decode_documented_three_target_packet() -> None:
    # Documented 3-target example from HLK-LD2451 V1.03 protocol
    pkt = bytes.fromhex(
        "F4 F3 F2 F1 11 00 03 01 8A 28 00 3C 15 8A 1E 01 3C 0F 76 5F 00 3C 0F F8 F7 F6 F5"
    )
    decoder = HLKLD2451Decoder()
    frames = decoder.feed(pkt, timestamp_s=1.0)
    assert len(frames) == 1
    frame = frames[0]

    assert frame.is_valid is True
    assert frame.status == FrameStatus.VALID
    assert frame.source_mode == SourceMode.HARDWARE
    assert len(frame.targets) == 3

    t0, t1, t2 = frame.targets
    assert t0.target_id is None  # Hardware does not supply persistent track IDs
    assert t0.angle_deg == pytest.approx(10.0)
    assert t0.distance_m == pytest.approx(40.0)
    assert t0.direction == MotionDirection.RECEDING
    assert t0.radial_velocity_mps == pytest.approx(-60.0 / 3.6)
    assert t0.signal_quality == pytest.approx(21.0)

    assert t1.angle_deg == pytest.approx(10.0)
    assert t1.distance_m == pytest.approx(30.0)
    assert t1.direction == MotionDirection.APPROACHING
    assert t1.radial_velocity_mps == pytest.approx(60.0 / 3.6)
    assert t1.signal_quality == pytest.approx(15.0)

    assert t2.angle_deg == pytest.approx(-10.0)  # 0x76 (118) - 0x80 (128) = -10 deg
    assert t2.distance_m == pytest.approx(95.0)


def test_decode_recorded_capture_and_empty_frame() -> None:
    # Real captured payload from HLK-LD2451 V1.03 capture:
    # pktlen=7, num=1, alm=1, deg=123 (-5 deg), m=13, dir=1 (approaching), km/h=3, SNR=123
    rec_pkt = bytes.fromhex("F4 F3 F2 F1 07 00 01 01 7B 0D 01 03 7B F8 F7 F6 F5")
    empty_pkt = bytes.fromhex("F4 F3 F2 F1 00 00 F8 F7 F6 F5")

    decoder = HLKLD2451Decoder()
    frames = decoder.feed(rec_pkt + empty_pkt, timestamp_s=2.5)
    assert len(frames) == 2

    f0 = frames[0]
    assert f0.is_valid is True
    assert len(f0.targets) == 1
    assert f0.targets[0].angle_deg == pytest.approx(-5.0)
    assert f0.targets[0].distance_m == pytest.approx(13.0)
    assert f0.targets[0].direction == MotionDirection.APPROACHING
    assert f0.targets[0].radial_velocity_mps == pytest.approx(3.0 / 3.6)
    assert f0.targets[0].signal_quality == pytest.approx(123.0)

    f1 = frames[1]
    assert f1.is_valid is True
    assert len(f1.targets) == 0


def test_decode_split_chunks_and_leading_garbage() -> None:
    pkt = build_report_frame([(5, 22, 0x01, 36, 180)], alarm_active=True)
    stream = b"\xaa\xbb\xcc\xdd" + pkt

    decoder = HLKLD2451Decoder()
    all_frames = []
    # Feed 2 bytes at a time to test header/payload/tail split across reads
    for idx in range(0, len(stream), 2):
        all_frames.extend(decoder.feed(stream[idx : idx + 2], timestamp_s=0.5))

    assert len(all_frames) == 1
    assert decoder.dropped_garbage_bytes == 4
    assert all_frames[0].is_valid is True
    assert all_frames[0].targets[0].distance_m == pytest.approx(22.0)


def test_decode_malformed_and_partial_packets() -> None:
    decoder = HLKLD2451Decoder()

    # 1. Corrupt tail followed by a valid packet
    bad_tail = bytes.fromhex("F4 F3 F2 F1 00 00 DE AD BE EF")
    good_pkt = bytes.fromhex("F4 F3 F2 F1 00 00 F8 F7 F6 F5")
    frames = decoder.feed(bad_tail + good_pkt, timestamp_s=1.0)
    assert len(frames) == 2
    assert frames[0].is_valid is False
    assert frames[0].status == FrameStatus.INVALID_PACKET
    assert frames[1].is_valid is True

    # 2. Implausible payload length
    bad_len = bytes.fromhex("F4 F3 F2 F1 FF FF 00 00")
    frames2 = decoder.feed(bad_len, timestamp_s=2.0)
    assert len(frames2) == 1
    assert frames2[0].status == FrameStatus.INVALID_PACKET

    # 3. Partial frame flushed on timeout
    decoder.reset()
    assert decoder.feed(bytes.fromhex("F4 F3 F2 F1 07 00 01"), timestamp_s=3.0) == []
    partial = decoder.flush_partial(timestamp_s=3.3)
    assert partial is not None
    assert partial.is_valid is False
    assert partial.status == FrameStatus.PARTIAL_FRAME

