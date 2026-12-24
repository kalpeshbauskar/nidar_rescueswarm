"""Video recording and snapshots for one drone.

The H.264 the drone sent is saved as it arrives. It is NOT decoded or encoded again: it is only wrapped in
MPEG-TS (.ts), which keeps the picture times and stays playable when the program or the computer stops in
the middle of a file. VLC plays it.

The recorder has its own thread and its own branch of the video pipeline. A slow, full or broken disk stops
only the recording, never the live picture or the flight data.
"""
import os
import shutil
import threading
import time

import cv2

import control_centre as cc

SEGMENT_S = 60.0                      # one file per minute
AFTER_DISARM_S = 30.0
MIN_FREE_BYTES = 300 * 1024 * 1024    # video stops here, so the flight data can still be written
RETRY_S = 5.0
FSYNC_S = 5.0
SAVING_WINDOW_S = 1.5                 # "VIDEO REC" is shown only if bytes reached the file this recently
MAX_PREROLL_BYTES = 8 * 1024 * 1024


class _Segment:
    """One .ts file. Wraps H.264 pictures without changing them and writes every byte at once."""

    def __init__(self, Gst, path: str, caps):
        self.Gst, self.path, self.caps = Gst, path, caps
        self.bytes, self.base_pts, self.last_pts = 0, None, -1
        self.fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        self.pipe = Gst.parse_launch(
            "appsrc name=src format=time is-live=false block=false max-bytes=0 ! mpegtsmux alignment=7 "
            "! appsink name=out sync=false async=false emit-signals=false max-buffers=0")
        self.src, self.out = self.pipe.get_by_name("src"), self.pipe.get_by_name("out")
        self.src.set_property("caps", caps)
        self.pipe.set_state(Gst.State.PLAYING)

    def push(self, buf, pts: int):
        if self.base_pts is None:
            self.base_pts = pts
        b = buf.copy()                          # shares the picture data, only the time is new
        b.pts = max(pts - self.base_pts, self.last_pts + 1)
        b.dts = b.pts
        self.last_pts = b.pts
        self.src.emit("push-buffer", b)
        return self.drain(0)

    def drain(self, wait_ns: int) -> int:
        n = 0
        while True:
            s = self.out.emit("try-pull-sample", wait_ns)
            if s is None:
                return n
            buf = s.get_buffer()
            data = buf.extract_dup(0, buf.get_size())
            view = memoryview(data)
            while view:                         # a nearly full disk may take only a part
                k = os.write(self.fd, view)
                n += k
                self.bytes += k
                view = view[k:]

    def check(self):
        """The file must still exist (disk pulled out, folder deleted)."""
        if os.fstat(self.fd).st_nlink == 0 or not os.path.exists(self.path):
            raise OSError("file was deleted")

    def sync(self):
        os.fsync(self.fd)

    def close(self, finish: bool = True):
        try:
            if finish:
                self.src.emit("end-of-stream")
                end = time.monotonic() + 0.5
                while time.monotonic() < end and not self.out.get_property("eos"):
                    self.drain(20_000_000)
                self.drain(0)
                self.sync()
        finally:
            self.pipe.set_state(self.Gst.State.NULL)
            os.close(self.fd)
            if self.bytes == 0:
                try:
                    os.unlink(self.path)        # our own empty file
                except OSError:
                    pass


class VideoRecorder:
    def __init__(self, did: int, reader, out_dir: str, armed_fn, event_cb=None, *,
                 segment_s: float = SEGMENT_S, after_disarm_s: float = AFTER_DISARM_S,
                 min_free: int = MIN_FREE_BYTES):
        self.did, self.reader, self.out_dir = did, reader, str(out_dir)
        self.armed_fn, self.event_cb = armed_fn, event_cb or (lambda *_: None)
        self.segment_s, self.after_disarm_s, self.min_free = float(segment_s), float(after_disarm_s), int(min_free)
        self.lock = threading.Lock()
        self.manual = self._suppress = self._armed = False
        self._off_at = None
        self.wanted = False
        self.error = ""
        self.bytes, self.saved_s, self.files = 0, 0.0, []
        self.last_write = self.last_au = None
        self.free = None
        self._blocked_until = 0.0
        self._seg = None
        self._stop = threading.Event()
        self._thread = None

    # ---- buttons (UI thread)
    def record(self):
        with self.lock:
            self.manual, self._suppress = True, False
            self._blocked_until = 0.0

    def stop_recording(self):
        """STOP by a person: stays off until RECORD or the next arming."""
        with self.lock:
            self.manual, self._suppress = False, True

    def start(self):
        if self.reader is None or self.reader.port <= 0 or self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, daemon=True, name=f"VideoRecD{self.did}")
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)

    # ---- what the signs may say
    def status(self) -> dict:
        now = time.monotonic()
        r = self.reader
        with self.lock:
            enabled = r is not None and r.port > 0
            picture = bool(enabled and r.frame_ts is not None and now - r.frame_ts <= cc.VIDEO_STALE_S)
            saving = bool(self.wanted and not self.error and self.last_write is not None
                          and now - self.last_write <= SAVING_WINDOW_S)
            why = self.error
            if self.wanted and not saving and not why:
                late = self.last_au is None or now - self.last_au > SAVING_WINDOW_S
                why = "NO PICTURE" if late else "WAITING FOR FULL PICTURE"
            return {"enabled": enabled, "wanted": self.wanted, "saving": saving, "picture": picture, "why": why,
                    "elapsed_s": self.saved_s, "bytes": self.total_bytes(), "free": self.free, "files": list(self.files)}

    # ---- recorder thread
    def _update_wanted(self, now: float):
        armed = self.armed_fn()
        with self.lock:
            if armed is True:
                if not self._armed:
                    self._armed, self._suppress = True, False
                self._off_at = None
            elif armed is False and self._armed:
                self._armed, self._off_at = False, now + self.after_disarm_s
            if self._off_at is not None and now >= self._off_at:
                self._off_at = None
            auto = (self._armed or self._off_at is not None) and not self._suppress
            was, self.wanted = self.wanted, self.manual or auto
            if self.wanted and not was:
                self.bytes, self.saved_s, self.files, self.error = 0, 0.0, [], ""
                self.last_write, self._blocked_until = None, 0.0
            return was, self.wanted

    def _fail(self, e: Exception):
        txt = "DISK FULL" if getattr(e, "errno", None) == 28 else str(e)[:80]
        with self.lock:
            new, self.error = txt != self.error, txt
            self._blocked_until = time.monotonic() + RETRY_S
        if new:
            self.event_cb(f"VIDEO{self.did}_ERR", f"VIDEO NOT SAVED: {txt} (trying again)")
        self._close_segment(finish=False)

    def _close_segment(self, finish: bool = True):
        seg = self._seg
        if seg is None:
            return
        try:
            seg.close(finish)
        except OSError as e:
            with self.lock:
                self.error = "DISK FULL" if e.errno == 28 else str(e)[:80]
                self._blocked_until = time.monotonic() + RETRY_S
        with self.lock:
            self._seg = None
            self.bytes += seg.bytes
        if seg.bytes == 0 and seg.path in self.files:
            self.files.remove(seg.path)

    def _open_segment(self, Gst, caps):
        self.free = shutil.disk_usage(self.out_dir).free
        if self.free < self.min_free:
            raise OSError(28, "no space")
        name = f"D{self.did}_video_{time.strftime('%Y%m%d-%H%M%S')}"
        for n in range(100):
            path = os.path.join(self.out_dir, name + (f"_{n}" if n else "") + ".ts")
            try:
                self._seg = _Segment(Gst, path, caps)
                break
            except FileExistsError:
                continue
        else:
            raise OSError("no free file name")
        self.files.append(path)

    def _run(self):
        try:
            import gi
            gi.require_version("Gst", "1.0")
            from gi.repository import Gst
            Gst.init(None)
        except Exception as e:
            with self.lock:
                self.error = f"GStreamer missing ({e})"
            return
        gop, gop_bytes = [], 0            # pictures since the last full picture: a recording can start at once
        seg_t0 = last_sync = last_check = last_free = 0.0
        prev_t = None
        try:
            while not self._stop.is_set():
                sink = self.reader.rec_sink
                sample = None
                if sink is None:
                    self._stop.wait(0.1)
                else:
                    sample = sink.emit("try-pull-sample", 100_000_000)
                now = time.monotonic()
                was, wanted = self._update_wanted(now)
                if wanted != was:
                    self.event_cb(f"VIDEO{self.did}", "Recording started" if wanted
                                  else f"Recording stopped ({len(self.files)} files)")
                if now - last_free >= 1.0:
                    last_free = now
                    try:
                        self.free = shutil.disk_usage(self.out_dir).free
                    except OSError as e:
                        self.free = None
                        if wanted:
                            self._fail(e)
                if not wanted:
                    self._close_segment()

                new = []
                if sample is not None:
                    buf, caps = sample.get_buffer(), sample.get_caps()
                    pts = buf.pts if buf.pts != Gst.CLOCK_TIME_NONE else int(now * 1e9)
                    key = not buf.has_flags(Gst.BufferFlags.DELTA_UNIT)
                    if prev_t is not None and now - prev_t > SAVING_WINDOW_S:
                        gop, gop_bytes = [], 0            # old picture data from before a loss is not used
                    self.last_au, prev_t = now, now
                    item = (buf, caps, pts, key, now)
                    if key:
                        gop, gop_bytes = [], 0
                    if key or gop:
                        gop.append(item)
                        gop_bytes += buf.get_size()
                        if gop_bytes > MAX_PREROLL_BYTES:
                            gop, gop_bytes = [], 0
                    new = [item]
                elif self._seg is not None and prev_t is not None and now - prev_t > SAVING_WINDOW_S:
                    self._close_segment()                 # stream lost: finish this file, start a new one later

                if not wanted or now < self._blocked_until:
                    continue
                try:
                    if self._seg is None and new:
                        new = list(gop)                   # begins with a full picture, or is empty
                    for buf, caps, pts, key, t in new:
                        seg = self._seg
                        if seg is not None and key and (now - seg_t0 >= self.segment_s or not caps.is_equal(seg.caps)
                                                        or pts - (seg.base_pts or 0) < (seg.last_pts or 0)):
                            self._close_segment()
                            seg = None
                        if seg is None:
                            self._open_segment(Gst, caps)
                            seg_t0, last_t = now, t
                        n = self._seg.push(buf, pts)
                        with self.lock:
                            self.saved_s += max(0.0, t - last_t)
                            if n:
                                self.last_write, self.error = time.monotonic(), ""
                        last_t = t
                    if self._seg is not None:
                        if now - last_check >= 1.0:
                            last_check = now
                            self._seg.check()
                            if self.free is not None and self.free < self.min_free:
                                raise OSError(28, "no space")
                        if now - last_sync >= FSYNC_S:
                            last_sync = now
                            self._seg.sync()
                except Exception as e:
                    self._fail(e)
        finally:
            self._close_segment()
            with self.lock:
                self.wanted = False

    def total_bytes(self) -> int:
        seg = self._seg
        return self.bytes + (seg.bytes if seg is not None else 0)


def save_snapshot(did: int, reader, out_dir: str, position) -> str:
    """Save the live picture as .jpg. position = (lat, lon, height above home) or None if not live.
    Returns the path. Raises RuntimeError with a plain reason."""
    now = time.monotonic()
    img = ts = None
    if reader is not None:
        with reader.lock:
            img, ts = reader.frame, reader.frame_ts
    if img is None or ts is None or now - ts > cc.VIDEO_STALE_S:
        raise RuntimeError("NO PICTURE")
    wall = time.time() - (now - ts)
    stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(wall)) + f"-{int(wall % 1 * 1000):03d}"
    where = "lat{:.7f}_lon{:.7f}_h{:.1f}m".format(*position) if position else "NO-LIVE-POSITION"
    ok, data = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    if not ok:
        raise RuntimeError("picture could not be encoded")
    path = os.path.join(str(out_dir), f"D{did}_{stamp}_{where}.jpg")
    try:
        with open(path, "xb") as fh:
            try:
                fh.write(data.tobytes())
                fh.flush()
                os.fsync(fh.fileno())
            except OSError:
                os.unlink(path)                 # half a picture is no picture
                raise
    except FileExistsError:
        pass                                    # the same picture is already saved
    except OSError as e:
        raise RuntimeError("DISK FULL" if e.errno == 28 else str(e)) from e
    return path
