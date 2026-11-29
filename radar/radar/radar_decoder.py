"""Stateful stream synchronizer and decoder for HLK-LD2451 UART packets.

Separated cleanly from serial I/O so protocol decoding, frame synchronization,
partial-frame buffering, and malformed-packet handling can be tested
deterministically without hardware.
"""

from __future__ import annotations

import logging
import struct
from typing import Optional

from processing.velocity_analysis import kmh_to_mps
from radar.radar_models import (
    FrameStatus,
    MotionDirection,
    RadarFrame,
    RadarTargetMeasurement,
    SourceMode,
)
from radar.radar_protocol import (
    ANGLE_OFFSET,
    INTRA_HEADER_BYTES,
    LENGTH_FIELD_BYTES,
    MIN_REPORT_FRAME_BYTES,
    REPORT_HEADER,
    REPORT_TAIL,
    TARGET_RECORD_BYTES,
    HLKLD2451ProtocolConfig,
    validate_payload_structure,
)


logger = logging.getLogger("blindspot_ai.decoder")


class HLKLD2451Decoder:
    """Incremental byte-stream decoder producing internal SI-unit RadarFrame objects."""

    def __init__(
        self,
        protocol_config: Optional[HLKLD2451ProtocolConfig] = None,
        max_buffer_bytes: int = 4096,
    ) -> None:
        self.config = (
            protocol_config if protocol_config is not None else HLKLD2451ProtocolConfig()
        )
        self.max_buffer_bytes = max_buffer_bytes
        self._buffer = bytearray()
        self._next_frame_id = 0
        self.dropped_garbage_bytes = 0
        self.invalid_frame_count = 0
        self.partial_frame_count = 0

    @property
    def buffered_bytes(self) -> int:
        """Number of unparsed bytes currently waiting in the stream buffer."""
        return len(self._buffer)

    def reset(self) -> None:
        """Clear internal byte buffer and reset frame counter."""
        self._buffer.clear()
        self._next_frame_id = 0

    def feed(self, data: bytes, timestamp_s: float) -> list[RadarFrame]:
        """Append incoming UART bytes and decode all complete or faulted frames."""
        if data:
            self._buffer.extend(data)
            if len(self._buffer) > self.max_buffer_bytes:
                excess = len(self._buffer) - self.max_buffer_bytes
                del self._buffer[:excess]
                self.dropped_garbage_bytes += excess
                logger.warning("Decoder buffer overflow; discarded %d oldest bytes", excess)

        frames: list[RadarFrame] = []
        while True:
            header_idx = self._buffer.find(REPORT_HEADER)
            if header_idx == -1:
                # Keep at most 3 trailing bytes in case a header spans chunks
                if len(self._buffer) > 3:
                    discard = len(self._buffer) - 3
                    del self._buffer[:discard]
                    self.dropped_garbage_bytes += discard
                break

            if header_idx > 0:
                del self._buffer[:header_idx]
                self.dropped_garbage_bytes += header_idx

            len_start = len(REPORT_HEADER)
            min_header_and_len = len_start + LENGTH_FIELD_BYTES
            if len(self._buffer) < min_header_and_len:
                # Wait for header + 2-byte length field
                break

            payload_len = struct.unpack_from("<H", self._buffer, len_start)[0]

            if payload_len > self.config.max_payload_bytes:
                # Corrupt length field: advance past header to resynchronize
                bad_prefix = bytes(self._buffer[:min_header_and_len])
                del self._buffer[:len_start]
                self.invalid_frame_count += 1
                frames.append(
                    self._make_fault_frame(
                        timestamp_s=timestamp_s,
                        status=FrameStatus.INVALID_PACKET,
                        reason=(
                            f"Implausible HLK-LD2451 payload length={payload_len} "
                            f"(max={self.config.max_payload_bytes})"
                        ),
                        raw_bytes=bad_prefix,
                    )
                )
                continue

            if len(self._buffer) < MIN_REPORT_FRAME_BYTES:
                # Wait for remaining bytes of the frame
                break

            total_frame_len = (
                len(REPORT_HEADER) + LENGTH_FIELD_BYTES + payload_len + len(REPORT_TAIL)
            )
            if len(self._buffer) < total_frame_len:
                # Partial frame currently buffered; wait for rest of packet
                break

            frame_bytes = bytes(self._buffer[:total_frame_len])
            tail_offset = len(REPORT_HEADER) + LENGTH_FIELD_BYTES + payload_len
            actual_tail = frame_bytes[tail_offset:]

            if actual_tail != REPORT_TAIL:
                # Missing/corrupt tail: advance past this false header and emit fault
                del self._buffer[: len(REPORT_HEADER)]
                self.invalid_frame_count += 1
                frames.append(
                    self._make_fault_frame(
                        timestamp_s=timestamp_s,
                        status=FrameStatus.INVALID_PACKET,
                        reason=(
                            f"Invalid frame tail {actual_tail.hex(' ').upper()}, "
                            f"expected {REPORT_TAIL.hex(' ').upper()}"
                        ),
                        raw_bytes=frame_bytes,
                    )
                )
                continue

            # Consume complete framed packet
            del self._buffer[:total_frame_len]
            payload = frame_bytes[len(REPORT_HEADER) + LENGTH_FIELD_BYTES : tail_offset]
            frames.append(self._decode_payload(payload, frame_bytes, timestamp_s))

        return frames

    def flush_partial(self, timestamp_s: float) -> Optional[RadarFrame]:
        """Emit a PARTIAL_FRAME fault if an incomplete header-aligned frame timed out."""
        header_idx = self._buffer.find(REPORT_HEADER)
        if header_idx == -1:
            return None
        partial_bytes = bytes(self._buffer[header_idx:])
        self._buffer.clear()
        self.partial_frame_count += 1
        logger.warning("Incomplete HLK-LD2451 frame timed out (%d bytes)", len(partial_bytes))
        return self._make_fault_frame(
            timestamp_s=timestamp_s,
            status=FrameStatus.PARTIAL_FRAME,
            reason=f"Partial HLK-LD2451 frame timeout ({len(partial_bytes)} bytes received)",
            raw_bytes=partial_bytes,
        )

    def _make_fault_frame(
        self,
        timestamp_s: float,
        status: FrameStatus,
        reason: str,
        raw_bytes: bytes,
    ) -> RadarFrame:
        fid = self._next_frame_id
        self._next_frame_id += 1
        logger.warning("Decoder fault frame_id=%d status=%s: %s", fid, status.value, reason)
        return RadarFrame(
            frame_id=fid,
            timestamp=timestamp_s,
            source_mode=SourceMode.HARDWARE,
            targets=[],
            status=status,
            is_valid=False,
            fault_reason=reason,
            raw_packet_reference=f"HW_HEX:{raw_bytes.hex()}",
        )

    def _decode_payload(
        self,
        payload: bytes,
        raw_frame: bytes,
        timestamp_s: float,
    ) -> RadarFrame:
        ok, err = validate_payload_structure(payload, self.config)
        if not ok:
            self.invalid_frame_count += 1
            return self._make_fault_frame(
                timestamp_s=timestamp_s,
                status=FrameStatus.INVALID_PACKET,
                reason=err or "Malformed payload",
                raw_bytes=raw_frame,
            )

        fid = self._next_frame_id
        self._next_frame_id += 1
        raw_ref = f"HW_HEX:{raw_frame.hex()}"

        if len(payload) == 0:
            return RadarFrame(
                frame_id=fid,
                timestamp=timestamp_s,
                source_mode=SourceMode.HARDWARE,
                targets=[],
                status=FrameStatus.VALID,
                is_valid=True,
                raw_packet_reference=raw_ref,
            )

        target_count = payload[0]
        targets: list[RadarTargetMeasurement] = []
        for idx in range(target_count):
            offset = INTRA_HEADER_BYTES + idx * TARGET_RECORD_BYTES
            angle_raw = payload[offset]
            distance_byte = payload[offset + 1]
            direction_byte = payload[offset + 2]
            speed_kmh_byte = payload[offset + 3]
            snr_byte = payload[offset + 4]

            angle_deg = float(angle_raw - ANGLE_OFFSET)
            distance_m = float(distance_byte)
            speed_mps = kmh_to_mps(float(speed_kmh_byte))

            if direction_byte == self.config.direction_approaching_byte:
                direction = MotionDirection.APPROACHING
                signed_radial_vel = speed_mps
            else:
                direction = MotionDirection.RECEDING
                signed_radial_vel = -speed_mps

            targets.append(
                RadarTargetMeasurement(
                    timestamp=timestamp_s,
                    target_id=None,  # HLK-LD2451 protocol provides no persistent target ID
                    distance_m=distance_m,
                    radial_velocity_mps=signed_radial_vel,
                    direction=direction,
                    angle_deg=angle_deg,
                    signal_quality=float(snr_byte),
                    measurement_valid=True,
                    source_mode=SourceMode.HARDWARE,
                    raw_packet_reference=raw_ref,
                )
            )

        return RadarFrame(
            frame_id=fid,
            timestamp=timestamp_s,
            source_mode=SourceMode.HARDWARE,
            targets=targets,
            status=FrameStatus.VALID,
            is_valid=True,
            raw_packet_reference=raw_ref,
        )
