"""Standalone BNO085 reader over Linux i2c-dev (stdlib only). It reads sensor reports; the only writes are the
SH-2 messages listed below, one of which (clear DCD) changes the chip's flash.

Used by ../imu_test.py (bno mode), which first checks that no robot stack or driver has the chip. Nothing in this
file checks that.

Talks to the BNO085 at /dev/i2c-1, address 0x4B, the same bus/address the
control_board_hardware_interface driver uses (imu_manager.hpp
IMU_I2C_DEVICE_NUMBER=1, rt_bno055.h I2C_ADDR=0x4B). It never opens SPI, so the
motor board is never addressed: motors stay unpowered/unhomed.

Writes go only to the BNO and only these documented SH-2 messages (CEVA SH-2
reference manual 1000-3625; command ids match ceva-dsp/sh2 sh2.c). Every write
is appended to BNOReader.sent as (t, channel, hex bytes) so a run logs exactly
what reached the chip:
  - soft reset (channel 1, value 1)            the driver does this on every start
  - product ID request (0xF9)                  identity, read-only
  - set feature (0xFD) for sensor reports      what the driver does for 0x05/0x02
  - get ME calibration (0xF2 cmd 0x07, P3=1)   read-only query
  - configure ME calibration (0xF2 cmd 0x07, P3=0, P0/P1/P2 = accel/gyro/mag
    dynamic calibration enable)                RAM state; a reset restores the
                                               chip's boot default (imu_test resets, re-reads
                                               and records the answer; it does not compare it)
  - clear DCD and reset (0xF2 cmd 0x0B)        FLASH: erases the saved dynamic
                                               calibration; only via clear_dcd_and_reset()
It never sends tare, save DCD (0x06), DCD auto-save config (0x09), initialize,
FRS writes or anything on SPI.

Packet reads follow the SHTP continuation rule (reference: Tej's bno_protocol.hpp, git tag
archive/tej-u6-vendor): a 4-byte header read (does not consume the packet) followed by continuation reads of at
most 28 payload bytes, each with its own 4-byte continuation header.
"""
from __future__ import annotations

import fcntl
import os
import struct
import time

I2C_SLAVE = 0x0703
BNO_ADDR = 0x4B
CH_EXECUTABLE, CH_CONTROL, CH_REPORTS = 1, 2, 3

# SH-2 input report id -> (record length in bytes, Q point, number of int16 values, name)
REPORTS = {
    0x01: (10, 8, 3, "accel"),            # m/s^2, calibrated, includes gravity
    0x02: (10, 9, 3, "gyro"),             # rad/s, calibrated (= uncal - bias)
    0x03: (10, 4, 3, "mag"),
    0x04: (10, 8, 3, "linacc"),
    0x05: (14, 14, 4, "rv"),              # rotation vector quaternion i,j,k,real (+accuracy)
    0x06: (10, 8, 3, "gravity"),
    0x07: (16, 9, 6, "gyro_uncal"),       # rad/s: raw x,y,z then the chip's bias estimate x,y,z
    0x08: (12, 14, 4, "grv"),             # game rotation vector (no magnetometer)
    0x09: (14, 14, 4, "geomag_rv"),
    0x13: (6, 0, 0, "stability"),
    0x14: (16, 0, 3, "accel_raw"),        # ADC counts (+temperature, timestamp)
    0x15: (16, 0, 4, "gyro_raw"),         # ADC counts x,y,z + temperature (sensor units)
    0x16: (14, 0, 3, "mag_raw"),
}
NAME_TO_ID = {v[3]: k for k, v in REPORTS.items()}
TIMEBASE = {0xFB: 5, 0xFA: 5}

# SH-2 command ids (0xF2 request / 0xF1 response, channel 2)
CMD_ME_CAL, CMD_CLEAR_DCD_AND_RESET = 0x07, 0x0B
ME_CAL_CONFIGURE, ME_CAL_GET = 0x00, 0x01


def parse_input_batch(payload: bytes):
    """Parse one channel-3 payload into [(id, seq, status, values tuple)].

    Unknown ids stop parsing (their length is unknown) and are returned as
    ('unknown', id) so the caller can count them.
    """
    out, i = [], 0
    while i < len(payload):
        rid = payload[i]
        if rid in TIMEBASE:
            i += TIMEBASE[rid]
            continue
        spec = REPORTS.get(rid)
        if spec is None:
            out.append(("unknown", rid))
            break
        size, q, nvals, _name = spec
        if i + size > len(payload):
            out.append(("truncated", rid))
            break
        rec = payload[i:i + size]
        seq, status = rec[1], rec[2] & 3
        raw = struct.unpack_from("<%dh" % nvals, rec, 4) if nvals else ()
        scale = 2.0 ** -q if q else 1.0
        vals = tuple(v * scale for v in raw)
        out.append((rid, seq, status, vals))
        i += size
    return out


class BNOReader:
    """One i2c-dev handle to the BNO: packet reads, the few SH-2 writes of the module docstring, and the lists
    `sent` (every packet written) and `events` (control-channel answers). Single-threaded use."""

    def __init__(self, bus: int = 1, addr: int = BNO_ADDR, opener=None):
        """opener (tests): a callable returning a ready file descriptor, used instead of opening /dev/i2c-<bus>;
        such a descriptor is not closed by close()."""
        self.path = "/dev/i2c-%d" % bus
        self.addr = addr
        self._opener = opener
        self.fd = None
        self.seq = [0] * 6
        self.events = []          # (t, kind, detail) for control-channel responses
        self.sent = []            # (t, channel, hex) for every packet written to the chip
        self.cmd_seq = 0
        self.invalid_reads = 0

    # -- low level ---------------------------------------------------------
    def open(self):
        """Open the bus device read/write and select the chip's address on it."""
        if self._opener:
            self.fd = self._opener()
            return
        self.fd = os.open(self.path, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, self.addr)

    def close(self):
        """Close the descriptor (one from `opener` is only forgotten). Sends nothing to the chip."""
        if self.fd is not None and not self._opener:
            os.close(self.fd)
        self.fd = None

    def _read(self, n: int) -> bytes:
        """One I2C read of up to n bytes; b"" on an I/O error."""
        try:
            return os.read(self.fd, n)
        except OSError:
            return b""

    def _write_packet(self, channel: int, data: bytes) -> None:
        """Send one SHTP packet (header: length, channel, that channel's sequence number) and record it in
        self.sent first. The only place this class writes to the chip."""
        n = len(data) + 4
        pkt = bytes([n & 0xFF, n >> 8, channel, self.seq[channel] & 0xFF]) + data
        self.seq[channel] = (self.seq[channel] + 1) & 0xFF
        self.sent.append((time.monotonic(), channel, pkt.hex()))
        os.write(self.fd, pkt)

    def read_packet(self, budget_s: float = 0.025):
        """Return (channel, payload) or None. SHTP continuation reads (module docstring)."""
        start = time.monotonic()
        first = self._read(4)
        if len(first) != 4:
            self.invalid_reads += 1
            return None
        length = (first[0] | first[1] << 8) & 0x7FFF
        if length == 0:
            return None
        if length < 4 or length - 4 > 4096 or first[2] > 5:
            self.invalid_reads += 1
            return None
        orphan = bool(first[1] & 0x80)
        remaining, last_seq, payload = length - 4, first[3], bytearray()
        while remaining:
            if time.monotonic() - start > budget_s:
                self.invalid_reads += 1
                return None
            count = min(remaining, 28)
            chunk = self._read(count + 4)
            if len(chunk) != count + 4:
                self.invalid_reads += 1
                return None
            clen = (chunk[0] | chunk[1] << 8) & 0x7FFF
            if clen == 0:
                time.sleep(0.001)
                continue  # wait for the continuation, like the driver
            if clen != remaining + 4 or chunk[2] != first[2] or not (chunk[1] & 0x80) \
                    or chunk[3] != ((last_seq + 1) & 0xFF):
                self.invalid_reads += 1
                return None
            last_seq = chunk[3]
            payload += chunk[4:4 + count]
            remaining -= count
        if orphan:
            self.invalid_reads += 1
            return None
        return first[2], bytes(payload)

    # -- SH-2 operations ---------------------------------------------------
    def drain(self, seconds: float) -> None:
        """Read packets for `seconds` and drop them, except control-channel answers, which become events."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            got = self.read_packet()
            if got is None:
                time.sleep(0.002)
            elif got[0] == CH_CONTROL:
                self.handle_control(time.monotonic(), got[1])

    def soft_reset(self) -> None:
        """Write the reset command (executable channel, value 1), then wait and drain for about 0.6 s."""
        self._write_packet(CH_EXECUTABLE, bytes([1]))
        time.sleep(0.2)
        self.drain(0.1)
        time.sleep(0.2)
        self.drain(0.1)

    def request_product_id(self) -> None:
        """Send the product id request (0xF9); the answer shows up as a "product_id" event."""
        self._write_packet(CH_CONTROL, bytes([0xF9, 0]))

    def set_feature(self, report_id: int, interval_us: int) -> None:
        """Ask the chip to send report_id every interval_us (set feature, 0xFD). An id not in REPORTS is refused
        with ValueError before anything is written."""
        if report_id not in REPORTS:
            raise ValueError("refusing to enable unknown report 0x%02X" % report_id)
        d = bytearray(17)
        d[0], d[1] = 0xFD, report_id
        struct.pack_into("<I", d, 5, interval_us)
        self._write_packet(CH_CONTROL, bytes(d))

    def send_command(self, command: int, params=()) -> None:
        """SH-2 command request: 0xF2, command seq, command, P0..P8 (12 bytes)."""
        if command not in (CMD_ME_CAL, CMD_CLEAR_DCD_AND_RESET):
            raise ValueError("refusing undocumented/unsupported command 0x%02X" % command)
        p = list(params) + [0] * (9 - len(params))
        d = bytes([0xF2, self.cmd_seq & 0xFF, command] + p[:9])
        self.cmd_seq = (self.cmd_seq + 1) & 0xFF
        self._write_packet(CH_CONTROL, d)

    def query_me_calibration(self) -> None:
        """Get ME calibration config: response R1..R4 = accel/gyro/mag/planar enabled."""
        self.send_command(CMD_ME_CAL, [0, 0, 0, ME_CAL_GET])

    def configure_me_calibration(self, accel: bool, gyro: bool, mag: bool) -> None:
        """Enable/disable the chip's dynamic calibrations (RAM). Planar/on-table stay 0
        (their default; sh2_setCalConfig leaves them 0 unless asked)."""
        self.send_command(CMD_ME_CAL, [int(bool(accel)), int(bool(gyro)), int(bool(mag)), ME_CAL_CONFIGURE])

    def clear_dcd_and_reset(self) -> None:
        """FLASH-AFFECTING: erase the saved dynamic calibration data and reset the
        chip. There is no command response; the chip reboots (re-enable reports after)."""
        self.send_command(CMD_CLEAR_DCD_AND_RESET)
        time.sleep(0.5)
        self.drain(0.3)
        time.sleep(0.3)
        self.drain(0.3)

    def wait_event(self, kind: str, timeout_s: float = 0.5, after: float = 0.0):
        """Drain until an event of `kind` newer than `after` arrives; return its detail or None."""
        end = time.monotonic() + timeout_s
        while True:
            for t, k, d in reversed(self.events):
                if k == kind and t > after:
                    return d
            if time.monotonic() >= end:
                return None
            got = self.read_packet()
            if got is None:
                time.sleep(0.002)
            elif got[0] == CH_CONTROL:
                self.handle_control(time.monotonic(), got[1])

    def handle_control(self, t: float, payload: bytes) -> None:
        """Turn one control-channel payload into events: product id (0xF8), command response (0xF1; the ME
        calibration answer is decoded), feature response (0xFC). Anything else is ignored."""
        if not payload:
            return
        rid = payload[0]
        if rid == 0xF8:
            for k in range(0, len(payload) - 15, 16):
                r = payload[k:k + 16]
                part, build = struct.unpack_from("<II", r, 4)
                self.events.append((t, "product_id", {
                    "reset_cause": r[1], "sw": "%d.%d.%d" % (r[2], r[3], struct.unpack_from("<H", r, 12)[0]),
                    "part": part, "build": build}))
        elif rid == 0xF1 and len(payload) >= 16:
            # Response: 0xF1, seq, command, command seq, response seq, R0..R10.
            r = payload[5:16]
            if payload[2] == CMD_ME_CAL:
                self.events.append((t, "me_calibration", {
                    "status": r[0], "accel_dcal": r[1], "gyro_dcal": r[2], "mag_dcal": r[3],
                    "planar_dcal": r[4], "raw": payload[:16].hex()}))
            else:
                self.events.append((t, "command_response", {
                    "command": "0x%02X" % payload[2], "raw": payload[:16].hex()}))
        elif rid == 0xFC and len(payload) >= 17:
            interval = struct.unpack_from("<I", payload, 5)[0]
            self.events.append((t, "feature", {"report": "0x%02X" % payload[1], "interval_us": interval}))

    def poll(self):
        """Read one packet. Returns list of (t, rid, seq, status, values) sensor reports."""
        got = self.read_packet()
        if got is None:
            return None
        t = time.monotonic()
        channel, payload = got
        if channel == CH_CONTROL:
            self.handle_control(t, payload)
            return []
        if channel != CH_REPORTS:
            return []
        # Entries are (t, rid, seq, status, values) or (t, "unknown"|"truncated", rid).
        return [(t,) + r for r in parse_input_batch(payload)]
