"""RTK Base (ZED-F9P) protocol & streaming manager (no internet required).

- Verifies RTCM3 CRC-24Q checksums; drops and counts broken frames.
- Splits valid RTCM3 frames into <= 180 byte MAVLink GPS_RTCM_DATA fragments
  with correct 5-bit sequence ID and fragment flags.
- Builds UBX configuration packets for ZED-F9P (SURVEY-IN / FIXED, RTCM 1005/
  1074/1084/1094/1124 @ 1 s and 1230 @ 10 s).
- Works normally with NO BASE (status 'NO BASE', never an error).
- Auto-reconnects if unplugged ('CORRECTIONS LOST' while drones keep flying).
"""
import collections
import math
import struct
import threading
import time

RTCM_PREAMBLE = 0xD3
MAX_FRAG_BYTES = 180
MAX_RTCM_BYTES = 4 * MAX_FRAG_BYTES  # 720 bytes max for 2-bit fragment index (0..3)

# RTCM message IDs required for ZED-F9P base output
RTCM_1HZ_IDS = (1005, 1074, 1084, 1094, 1124)
RTCM_10S_IDS = (1230,)


# ---------------------------------------------------------------------------
# RTCM3 CRC-24Q & Frame Extractor
# ---------------------------------------------------------------------------
def rtcm3_crc24q(data: bytes) -> int:
    """Compute standard RTCM3 24-bit CRC-24Q (polynomial 0x1864CFB)."""
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def make_rtcm3_frame(msg_id: int, payload_extra: bytes = b"") -> bytes:
    """Build a valid RTCM3 frame (used by tests and fake F9P streams)."""
    # First 12 bits of payload are msg_id
    p0 = (msg_id >> 4) & 0xFF
    p1 = ((msg_id & 0x0F) << 4)
    body = bytes([p0, p1]) + payload_extra
    length = len(body)
    if length > 1023:
        raise ValueError("RTCM3 payload > 1023 bytes")
    hdr = bytes([RTCM_PREAMBLE, (length >> 8) & 0x03, length & 0xFF])
    crc = rtcm3_crc24q(hdr + body)
    return hdr + body + bytes([(crc >> 16) & 0xFF, (crc >> 8) & 0xFF, crc & 0xFF])


def extract_rtcm3_frames(buf: bytes) -> tuple:
    """Scan `buf` for valid RTCM3 frames, verifying CRC-24Q on every frame.

    Returns (valid_frames: list[bytes], remaining: bytes, bad_count: int).
    """
    frames = []
    bad_count = 0
    i = 0
    n = len(buf)
    while i < n:
        if buf[i] != RTCM_PREAMBLE:
            i += 1
            continue
        if i + 3 > n:
            break
        if (buf[i + 1] & 0xFC) != 0:
            # Reserved bits must be 0 in RTCM3
            bad_count += 1
            i += 1
            continue
        length = ((buf[i + 1] & 0x03) << 8) | buf[i + 2]
        total = 3 + length + 3
        if length == 0 or total > MAX_RTCM_BYTES + 64:
            bad_count += 1
            i += 1
            continue
        if i + total > n:
            break
        cand = buf[i:i + total]
        expected_crc = (cand[-3] << 16) | (cand[-2] << 8) | cand[-1]
        if rtcm3_crc24q(cand[:-3]) == expected_crc:
            frames.append(cand)
            i += total
        else:
            bad_count += 1
            i += 1
    return frames, buf[i:], bad_count


# ---------------------------------------------------------------------------
# MAVLink GPS_RTCM_DATA Fragmentation (<= 180 bytes per packet)
# ---------------------------------------------------------------------------
def fragment_rtcm_for_mavlink(frame: bytes, seq_id: int) -> list:
    """Split a valid RTCM3 frame into <= 180 byte GPS_RTCM_DATA parts.

    Returns list of (flags: int, length: int, data_180: bytes).
    Drops frames > 720 bytes (returns []).
    """
    n = len(frame)
    if n == 0 or n > MAX_RTCM_BYTES:
        return []
    seq_bits = (int(seq_id) & 0x1F) << 3
    if n <= MAX_FRAG_BYTES:
        padded = frame + b"\x00" * (MAX_FRAG_BYTES - n)
        return [(seq_bits, n, padded)]
    parts = []
    num_chunks = (n + MAX_FRAG_BYTES - 1) // MAX_FRAG_BYTES
    for idx in range(num_chunks):
        chunk = frame[idx * MAX_FRAG_BYTES:(idx + 1) * MAX_FRAG_BYTES]
        flags = seq_bits | ((idx & 0x03) << 1) | 0x01
        padded = chunk + b"\x00" * (MAX_FRAG_BYTES - len(chunk))
        parts.append((flags, len(chunk), padded))
    return parts


def reassemble_rtcm_fragments(parts: list) -> bytes:
    """Reassemble a list of (flags, length, data_180) tuples back into original bytes."""
    if not parts:
        return b""
    if len(parts) == 1 and not (parts[0][0] & 0x01):
        _, ln, data = parts[0]
        return bytes(data[:ln])
    ordered = sorted(parts, key=lambda p: (p[0] >> 1) & 0x03)
    return b"".join(bytes(d[:ln]) for _, ln, d in ordered)


# ---------------------------------------------------------------------------
# UBX Binary Configuration Builders (ZED-F9P)
# ---------------------------------------------------------------------------
def ubx_packet(cls_id: int, msg_id: int, payload: bytes) -> bytes:
    hdr = struct.pack("<BBBBH", 0xB5, 0x62, cls_id, msg_id, len(payload))
    body = hdr[2:] + payload
    ck_a = ck_b = 0
    for b in body:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return hdr + payload + bytes([ck_a, ck_b])


def build_f9p_rtcm_rates_ubx() -> list:
    """UBX CFG-MSG packets enabling RTCM 1005/1074/1084/1094/1124 @ 1s and 1230 @ 10s on USB."""
    # UBX RTCM3 class = 0xF5; message IDs: 1005->0x05, 1074->0x4A, 1084->0x54, 1094->0x5E, 1124->0x7C, 1230->0xE6
    rtcm_sub_ids = {
        1005: (0x05, 1),
        1074: (0x4A, 1),
        1084: (0x54, 1),
        1094: (0x5E, 1),
        1124: (0x7C, 1),
        1230: (0xE6, 10),
    }
    pkts = []
    for _rid, (sub, rate) in rtcm_sub_ids.items():
        # CFG-MSG (0x06 0x01): msgClass, msgID, I2C, UART1, UART2, USB, SPI, reserved
        payload = struct.pack("<BBBBBBBB", 0xF5, sub, 0, 0, 0, rate, 0, 0)
        pkts.append(ubx_packet(0x06, 0x01, payload))
    # Enable UBX-NAV-SVIN (0x01 0x3B) @ 1 Hz on USB for survey progress
    pkts.append(ubx_packet(0x06, 0x01, struct.pack("<BBBBBBBB", 0x01, 0x3B, 0, 0, 0, 1, 0, 0)))
    return pkts


# CFG-TMODE3, 40 bytes: version, reserved, flags, lat/lon/alt, 3 high-precision parts, reserved,
# fixedPosAcc, svinMinDur, svinAccLimit, 8 reserved. A wrong length is refused by the base.
TMODE3 = "<BBHiiibbbBIII8x"


def extract_ubx_messages(buf: bytes) -> tuple:
    """(list of (class, id, payload) with a good checksum, bytes to keep for the next call)."""
    out, i = [], 0
    while True:
        i = buf.find(b"\xB5\x62", i)
        if i < 0:
            return out, buf[-1:] if buf[-1:] == b"\xB5" else b""
        if len(buf) - i < 6:
            return out, buf[i:]
        n = struct.unpack_from("<H", buf, i + 4)[0]
        if n > 1024:
            i += 2
            continue
        if len(buf) - i < n + 8:
            return out, buf[i:]
        pkt = buf[i:i + n + 8]
        if ubx_packet(pkt[2], pkt[3], pkt[6:-2]) == pkt:
            out.append((pkt[2], pkt[3], pkt[6:-2]))
            i += n + 8
        else:
            i += 2


def build_f9p_survey_in_ubx(min_dur_s: int = 60, acc_limit_m: float = 2.0) -> bytes:
    """UBX CFG-TMODE3 (0x06 0x71) Survey-In mode."""
    acc_01mm = max(1, int(round(acc_limit_m * 10000.0)))
    payload = struct.pack(TMODE3, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, int(min_dur_s), acc_01mm)
    return ubx_packet(0x06, 0x71, payload)


def build_f9p_fixed_ubx(lat_deg: float, lon_deg: float, alt_m: float,
                        acc_m: float = 0.05) -> bytes:
    """UBX CFG-TMODE3 (0x06 0x71) Fixed LLH mode."""
    lat_1e7 = int(round(lat_deg * 1e7))
    lon_1e7 = int(round(lon_deg * 1e7))
    alt_cm = int(round(alt_m * 100.0))
    acc_01mm = max(1, int(round(acc_m * 10000.0)))
    # flags = 2 (Fixed) | 0x100 (LLA mode) = 0x0102
    payload = struct.pack(TMODE3, 0, 0, 0x0102, lat_1e7, lon_1e7, alt_cm, 0, 0, 0, 0, acc_01mm, 0, 0)
    return ubx_packet(0x06, 0x71, payload)


# ---------------------------------------------------------------------------
# RTK Base Manager
# ---------------------------------------------------------------------------
class RtkBaseManager:
    """Manages ZED-F9P USB base (or fake F9P stream) and forwards valid RTCM3 to hub."""

    def __init__(self, hub, stream_factory=None):
        self.hub = hub
        self._stream_factory = stream_factory
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._seq_id = 0
        self._byte_window = collections.deque()

        self.port = ""
        self.baud = 115200
        self.mode = "SURVEY-IN"         # "SURVEY-IN" or "FIXED"
        self.survey_dur_s = 60
        self.survey_acc_m = 2.0
        self.fixed_llh = (0.0, 0.0, 0.0)

        self.connected_requested = False
        self.status = "NO BASE"         # NO BASE | SURVEYING | READY | CORRECTIONS LOST
        self.base_sats = None
        self.base_acc_m = None
        self.survey_valid = False       # the base itself says that its survey is finished (NAV-SVIN)
        self.survey_s = None
        self.refused = False            # the base refused our mode command
        self._ubx_buf = b""
        self.last_corr_mono = None
        self.bytes_per_sec = 0.0
        self.frames_ok = 0
        self.bad_crc_count = 0

    def connect(self, port: str, baud: int = 115200, mode: str = "SURVEY-IN",
                survey_dur_s: int = 60, survey_acc_m: float = 2.0,
                fixed_llh: tuple = (0.0, 0.0, 0.0)):
        self.disconnect()
        if not port:
            return
        with self._lock:
            self.port = port.strip()
            self.baud = int(baud)
            self.mode = mode
            self.survey_dur_s = int(survey_dur_s)
            self.survey_acc_m = float(survey_acc_m)
            self.fixed_llh = tuple(fixed_llh)
            self.connected_requested = True
            self.status = "SURVEYING" if mode == "SURVEY-IN" else "NO DATA YET"
            self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True, name="RtkBase")
        self._thread.start()

    def disconnect(self):
        with self._lock:
            self._running = False
            self.connected_requested = False
            self.status = "NO BASE"
            self.bytes_per_sec = 0.0
            self.last_corr_mono = None
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        self._sync_check_states()

    def set_base_telemetry(self, sats: int = None, acc_m: float = None, ready: bool = None):
        with self._lock:
            if sats is not None:
                self.base_sats = int(sats)
            if acc_m is not None:
                self.base_acc_m = float(acc_m)
            if ready is True and self.connected_requested:
                self.status = "READY"
            elif ready is False and self.connected_requested and self.mode == "SURVEY-IN":
                self.status = "SURVEYING"

    def _new_stream(self):
        """Opened (again): the survey starts again and nothing the base said before counts."""
        with self._lock:
            self.survey_valid, self.survey_s, self.refused, self._ubx_buf = False, None, False, b""
            self.base_acc_m = None
            if self.connected_requested:
                self.status = "SURVEYING" if self.mode == "SURVEY-IN" else "NO DATA YET"

    def _read_ubx(self, raw: bytes):
        """Call with the lock held."""
        msgs, self._ubx_buf = extract_ubx_messages(self._ubx_buf + bytes(raw))
        for cls_id, msg_id, p in msgs:
            if (cls_id, msg_id) == (0x01, 0x3B) and len(p) >= 40 and self.mode == "SURVEY-IN":
                self.survey_s = struct.unpack_from("<I", p, 8)[0]
                self.base_acc_m = struct.unpack_from("<I", p, 28)[0] / 10000.0
                self.survey_valid = p[36] == 1 and p[37] == 0
                if not self.survey_valid and self.status == "READY":
                    self.status = "SURVEYING"
            elif cls_id == 0x05 and p[:2] == b"\x06\x71":
                self.refused = msg_id == 0

    def process_incoming_bytes(self, raw: bytes, buf: bytearray = None) -> bytearray:
        """Feed raw stream bytes: check CRC-24Q, drop bad frames, forward valid to hub."""
        if buf is None:
            buf = bytearray()
        buf.extend(raw)
        frames, rem, bad = extract_rtcm3_frames(bytes(buf))
        now = time.monotonic()
        with self._lock:
            self.bad_crc_count += bad
            self._read_ubx(raw)
            for fr in frames:
                self.frames_ok += 1
                self.last_corr_mono = now
                self._byte_window.append((now, len(fr)))
                # Corrections before the survey is finished have no base position: not READY yet
                if not self.refused and (self.mode == "FIXED" or self.survey_valid):
                    self.status = "READY"
            # Prune 2 s rolling window for bytes/s
            while self._byte_window and (now - self._byte_window[0][0]) > 2.0:
                self._byte_window.popleft()
            self.bytes_per_sec = sum(sz for _, sz in self._byte_window) / 2.0
            seq = self._seq_id
            self._seq_id = (self._seq_id + len(frames)) & 0x1F
        for idx, fr in enumerate(frames):
            if self.hub is not None:
                self.hub.send_rtcm_frame(fr, (seq + idx) & 0x1F)
        self._sync_check_states()
        return bytearray(rem)

    def _sync_check_states(self):
        if self.hub is None:
            return
        snap = self.snapshot()
        ready = (snap["status"] == "READY")
        with self._lock:
            last_m = self.last_corr_mono
        for did in (1, 2):
            cst = self.hub.check_states[did]
            with cst.lock:
                cst.rtk_base_connected = snap["connected_requested"]
                cst.rtk_base_ready = ready
                cst.rtk_last_corr_mono = last_m
                cst.rtk_status_text = snap["status"]

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            # Prune old B/s
            while self._byte_window and (now - self._byte_window[0][0]) > 2.0:
                self._byte_window.popleft()
            bps = sum(sz for _, sz in self._byte_window) / 2.0
            age = (now - self.last_corr_mono) if self.last_corr_mono is not None else None
            st = self.status
            if self.connected_requested and self.last_corr_mono is not None and age > 3.0:
                st = "CORRECTIONS LOST"
            return {
                "connected_requested": self.connected_requested,
                "port": self.port,
                "baud": self.baud,
                "mode": self.mode,
                "status": st if self.connected_requested else "NO BASE",
                "base_sats": self.base_sats,
                "base_acc_m": self.base_acc_m,
                "survey_s": self.survey_s,
                "refused": self.refused,
                "corr_age_s": age,
                "bytes_per_sec": bps,
                "frames_ok": self.frames_ok,
                "bad_crc_count": self.bad_crc_count,
            }

    def _open_stream(self):
        if self._stream_factory is not None:
            return self._stream_factory(self.port, self.baud)
        import serial
        return serial.Serial(self.port, self.baud, timeout=0.2)

    def _run(self):
        buf = bytearray()
        while True:
            with self._lock:
                if not self._running:
                    break
            stream = None
            try:
                stream = self._open_stream()
                self._new_stream()
                # Configure ZED-F9P RTCM rates and mode
                for pkt in build_f9p_rtcm_rates_ubx():
                    stream.write(pkt)
                if self.mode == "SURVEY-IN":
                    stream.write(build_f9p_survey_in_ubx(self.survey_dur_s, self.survey_acc_m))
                else:
                    stream.write(build_f9p_fixed_ubx(*self.fixed_llh))
                buf.clear()
                while True:
                    with self._lock:
                        if not self._running:
                            break
                    chunk = stream.read(512)
                    if chunk:
                        buf = self.process_incoming_bytes(chunk, buf)
                    else:
                        self._sync_check_states()
                        time.sleep(0.05)
            except Exception:
                with self._lock:
                    if self.connected_requested:
                        self.status = "CORRECTIONS LOST"
                self._sync_check_states()
                time.sleep(1.0)
            finally:
                if stream is not None:
                    try:
                        stream.close()
                    except Exception:
                        pass
