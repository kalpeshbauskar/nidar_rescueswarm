#!/usr/bin/env python3
"""Video recording, snapshots, signs and GPS1/GPS2, with fake drones and fake H.264 streams on 127.0.0.1.
The streams use the same encoder settings as nidar_ardupilot/run_onboard.sh. No serial port, no camera.
Usage: python3 tests/test_video_rec.py [streams|lost|full|close]     (no name = all four, about 2.5 minutes)
SHOTS=<folder> saves screenshots."""
import glob
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

os.environ["MAVLINK20"] = "1"
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "tests"))
GROUPS = {"streams": 21000, "lost": 21100, "full": 21200, "close": 21300}
SHOTS = os.environ.get("SHOTS")


def gst():
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
    return Gst


class FakeStream:
    """1280x720, 30 pictures/s, 2 Mbit/s. Keeps a copy of every byte the 'camera' encoded."""

    def __init__(self, port, pattern, dump):
        self.Gst = gst()
        self.p = self.Gst.parse_launch(
            f"videotestsrc is-live=true pattern={pattern} ! video/x-raw,format=I420,width=1280,height=720,framerate=30/1 "
            "! x264enc tune=zerolatency speed-preset=ultrafast bitrate=2000 key-int-max=30 ! h264parse ! tee name=t "
            f"t. ! queue ! video/x-h264,stream-format=byte-stream ! filesink location={dump} buffer-mode=unbuffered "
            f"t. ! queue ! rtph264pay config-interval=1 ! udpsink host=127.0.0.1 port={port} sync=false")
        self.p.set_state(self.Gst.State.PLAYING)

    def stop(self):
        self.p.set_state(self.Gst.State.NULL)


def pictures(data: bytes) -> list:
    """The coded pictures (slice NAL units) in an H.264 byte stream."""
    out = []
    for nal in re.split(b"\x00\x00\x01", data)[1:]:
        if nal and nal[0] & 31 in (1, 5):
            out.append(nal.rstrip(b"\x00"))
    return out


def h264_of(ts_path: str) -> bytes:
    Gst = gst()
    out = tempfile.mktemp(suffix=".h264")
    p = Gst.parse_launch(f"filesrc location={ts_path} ! tsdemux ! video/x-h264 ! filesink location={out}")
    p.set_state(Gst.State.PLAYING)
    m = p.get_bus().timed_pop_filtered(20 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
    p.set_state(Gst.State.NULL)
    assert m is not None and m.type == Gst.MessageType.EOS, f"cannot read {ts_path}"
    with open(out, "rb") as fh:
        return fh.read()


def play(path: str) -> tuple:
    """(pictures, seconds) after really decoding the whole file."""
    import cv2
    v = cv2.VideoCapture(path)
    n, first, last, bad = 0, None, 0.0, 0
    while bad < 15:                     # one damaged picture is not the end of the file
        ok, _img = v.read()
        if not ok:
            bad += 1
            continue
        bad = 0
        t = v.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        first = t if first is None else first
        last, n = t, n + 1
    return n, last - (first or 0.0)


class Rig:
    """The real main window with two fake drones and two fake streams."""

    def __init__(self, base, log_dir=None, streams=True):
        from PyQt5.QtWidgets import QApplication
        from fake_copter import FakeCopter
        from gcs import main as gm
        self.app = QApplication.instance() or QApplication(sys.argv)
        self.base, self.td = base, log_dir or tempfile.mkdtemp(prefix="vrec_")
        self.dump = tempfile.mkdtemp(prefix="vsent_")
        self.d = {x: FakeCopter(base + x, x, simulator=True, volts=12.6) for x in (1, 2)}
        self.d[1].sats, self.d[1].sats2 = 14, 12
        self.s = {x: self.stream(x) for x in (1, 2)} if streams else {}
        self.win = gm.GcsMainWindow(gm.parse_args([
            "--simulator", "--drone1", f"udpin:127.0.0.1:{base + 1}", "--drone2", f"udpin:127.0.0.1:{base + 2}",
            "--video1", str(base + 11), "--video2", str(base + 12), "--log-dir", self.td, "--out", self.dump]))
        self.win.force_close = True
        self.win.resize(1366, 768)
        self.win.show()
        self.win.tabs.setCurrentWidget(self.win.fly_page)
        self.dir = str(self.win.logger.dir)
        self.rec, self.rd = self.win.fly_page.recorders, self.win.fly_page.video_readers
        assert self.pump(10, lambda: all(self.win.hub.is_proven_sim(x) for x in (1, 2)))
        if streams:
            assert self.pump(8, lambda: all(self.rec[x].status()["picture"] for x in (1, 2))), "no live picture"

    def stream(self, x, n=0):
        return FakeStream(self.base + 10 + x, ("smpte", "ball")[x - 1], f"{self.dump}/{x}_{n}.h264")

    def pump(self, s, until=None):
        end = time.monotonic() + s
        while time.monotonic() < end:
            self.app.processEvents()
            if until and until():
                return True
            time.sleep(0.005)
        return bool(until and until())

    def sign(self, x):
        return self.win.lbl_video_rec[x].text()

    def files(self, x):
        return sorted(glob.glob(f"{self.dir}/D{x}_video_*.ts"))

    def fps(self, x, s=3.0):
        r = self.rd[x]
        with r.lock:
            r.frame_times = type(r.frame_times)(maxlen=2000)
        self.pump(s)
        with r.lock:
            t = list(r.frame_times)
        return len(t) / s, max((b - a for a, b in zip(t, t[1:])), default=9.0)

    def shot(self, name):
        if SHOTS:
            self.win._refresh_all()
            self.app.processEvents()
            self.win.grab().save(os.path.join(SHOTS, name + ".png"))

    def close(self):
        self.win.close()
        for o in list(self.s.values()) + list(self.d.values()):
            o.stop()


def sent_pictures(r, x):
    out = []
    for f in sorted(glob.glob(f"{r.dump}/{x}_*.h264")):
        with open(f, "rb") as fh:
            out += pictures(fh.read())
    return out


# ------------------------------------------------------------------------------------------------ groups
def g_streams(base):
    from gcs import video_rec as vr
    assert vr.SEGMENT_S == 60.0 and vr.AFTER_DISARM_S == 30.0
    r = Rig(base)
    for x in (1, 2):
        r.rec[x].segment_s, r.rec[x].after_disarm_s = 5.0, 3.0         # shorter only for this group
    assert r.pump(1, lambda: r.win.mode_badge.text() == "SIMULATOR  D1 + D2  -  NOT REAL"), r.win.mode_badge.text()
    assert all("REC" not in r.sign(x) for x in (1, 2)) and not r.files(1), "recording before arming"
    assert r.pump(6, lambda: "GPS1 14 | GPS2 12" in r.win.fly_page.tel_panels[1].nvals["gps"].text())
    assert "GPS1 14 | GPS2 --" in r.win.fly_page.tel_panels[2].nvals["gps"].text(), "no second GPS on drone 2"
    r.pump(0.5)
    assert "GPS1 14 | GPS2 12" in r.win.connect_page.cards[1].vals["rtk"].text()
    r.d[1].sats2 = None                                                # GPS2 stops: its number must go
    assert r.pump(7, lambda: "GPS2 --" in r.win.fly_page.tel_panels[1].nvals["gps"].text()), "old GPS2 number kept"
    r.d[1].sats2 = 12
    print("PASS GPS1 and GPS2 satellites, an old number disappears", flush=True)
    assert "idle" in r.win.fly_page.lbl_launch_step.text(), r.win.fly_page.lbl_launch_step.text()
    r.shot("1_sim_not_recording")

    before = [r.fps(x) for x in (1, 2)]
    r.d[1].armed = r.d[2].armed = True
    t0 = time.monotonic()
    assert r.pump(3, lambda: all("VIDEO REC" in r.sign(x) for x in (1, 2))), (r.sign(1), r.sign(2))
    print(f"PASS both recordings start by themselves {time.monotonic() - t0:.1f} s after arming", flush=True)
    during = [r.fps(x) for x in (1, 2)]
    print(f"     live picture (pictures/s, longest gap s): before {before}, while recording {during}", flush=True)
    for b, a in zip(before, during):
        assert a[0] > 27 and a[0] > b[0] - 2 and a[1] < 0.25, "recording slows the live picture"
    r.pump(6)
    assert re.search(r"VIDEO REC 1 00:\d\d \d+\.\d MB", r.sign(1)) and "DATA REC" in r.win.lbl_data_rec.text()
    assert "FREE" in r.win.lbl_free.text()
    r.shot("2_recording")

    fp = r.win.fly_page
    fp.btn_snap[1].click()
    assert r.pump(3, lambda: "Saved" in fp.lbl_snap[1].text()), fp.lbl_snap[1].text()
    snap = glob.glob(f"{r.dir}/D1_*.jpg")
    assert len(snap) == 1 and re.search(r"D1_\d{8}-\d{6}-\d{3}_lat-?\d+\.\d{7}_lon-?\d+\.\d{7}_h-?\d+\.\dm\.jpg$", snap[0]), snap
    import cv2
    assert cv2.imread(snap[0]).shape == (720, 1280, 3)
    r.shot("3_snapshot")
    r.d[2].mute = True
    r.pump(3)
    fp.btn_snap[2].click()
    assert r.pump(3, lambda: "NO-LIVE-POSITION" in fp.lbl_snap[2].text()), "old position written into the name"
    assert "VIDEO REC 2" in r.sign(2), "a lost data link stopped the video"
    r.d[2].mute = False
    print(f"PASS SNAPSHOT: {os.path.basename(snap[0])}; without live position the name says so", flush=True)

    r.pump(2)
    r.d[1].armed = r.d[2].armed = False
    t0 = time.monotonic()
    assert not r.pump(2, lambda: "VIDEO REC 1" not in r.sign(1)), "stopped too early after disarm"
    assert r.pump(4, lambda: all("VIDEO REC" not in r.sign(x) for x in (1, 2)))
    print(f"PASS stops by itself after disarm ({time.monotonic() - t0:.1f} s, set to 3 s here)", flush=True)
    r.pump(0.8)
    for x in (1, 2):
        fs = r.files(x)
        assert len(fs) >= 3, fs
        sent, saved = sent_pictures(r, x), []
        for f in fs:
            n, sec = play(f)
            assert n > 10 and sec < 7.0, (f, n, sec)
            saved += pictures(h264_of(f))
        same = any(sent[i:i + len(saved)] == saved for i, p in enumerate(sent) if p == saved[0])
        known, kept = set(sent), set(saved)
        assert same, (f"saved H.264 differs: {sum(p not in known for p in saved)} slices were never sent; "
                      f"{len(saved)} saved, {len(kept)} different")
        print(f"PASS drone {x}: {len(fs)} files, {len(saved)} coded slices identical to the sent ones, none missing", flush=True)
    n_old = len(r.files(1))
    fp.btn_rec[1].click()
    assert r.pump(3, lambda: "VIDEO REC 1" in r.sign(1)) and fp.btn_rec[1].text() == "STOP 1" and "REC" not in r.sign(2)
    r.pump(1.5)
    fp.btn_rec[1].click()
    assert r.pump(2, lambda: "VIDEO REC 1" not in r.sign(1)) and len(r.files(1)) == n_old + 1
    r.d[1].armed = True
    assert r.pump(3, lambda: "VIDEO REC 1" in r.sign(1))
    fp.btn_rec[1].click()                                              # STOP in flight stays stopped
    r.pump(3)
    assert "VIDEO REC 1" not in r.sign(1), "STOP was overruled"
    print("PASS RECORD / STOP buttons, each drone alone", flush=True)
    r.d[1].armed = False
    # A very slow disk must not hold up the live picture
    real_write = os.write
    vr.os = type("SlowOs", (), {"__getattr__": lambda s, n: getattr(os, n)})()
    vr.os.write = lambda fd, b: (time.sleep(0.2), real_write(fd, b))[1]
    fp.btn_rec[1].click()
    r.pump(1)
    slow = r.fps(1, 5.0)
    vr.os = os
    assert slow[0] > 27 and slow[1] < 0.25, slow
    print(f"PASS disk 6 times too slow: live picture still {slow[0]:.0f} pictures/s", flush=True)

    # Real drone / no proof / nothing connected
    hub = r.win.hub
    proof = hub.is_proven_sim
    hub.is_proven_sim = lambda x: x == 2
    r.pump(0.5)
    assert "TREAT AS REAL DRONE D1" in r.win.mode_badge.text()
    ports, hub.ports = hub.ports, {1: "/dev/ttyFAKE1", 2: hub.ports[2]}      # only the name is read for the sign
    r.pump(0.5)
    assert "REAL DRONE D1" in r.win.mode_badge.text() and r.win.mode_badge.property("t_tone") == "real"
    r.shot("4_real_drone")
    hub.ports, hub.is_proven_sim = ports, proof
    r.close()
    print("PASS SIMULATOR / REAL DRONE sign", flush=True)


def g_lost(base):
    r = Rig(base)
    r.d[1].armed = r.d[2].armed = True
    assert r.pump(4, lambda: all("VIDEO REC" in r.sign(x) for x in (1, 2)))
    r.pump(4)
    r.s[1].stop()
    t0 = time.monotonic()
    assert r.pump(4, lambda: "VIDEO REC" not in r.sign(1)), r.sign(1)
    dt = time.monotonic() - t0
    r.pump(2.5)
    assert r.sign(1) == "VIDEO 1 NOT SAVED: NO PICTURE" and r.win.lbl_video_rec[1].property("t_tone") == "alarm", r.sign(1)
    assert "VIDEO REC 2" in r.sign(2), "drone 2 disturbed"
    r.shot("5_lost_stream")
    f1 = r.files(1)
    assert len(f1) == 1 and play(f1[0])[0] > 90, "file from before the loss is not playable"
    size = os.path.getsize(f1[0])
    r.win.fly_page._on_snapshot_clicked(1)
    assert r.pump(2, lambda: "NO PICTURE" in r.win.fly_page.lbl_snap[1].text()), "old picture saved as snapshot"
    r.s[1] = r.stream(1, 1)
    assert r.pump(8, lambda: "VIDEO REC 1" in r.sign(1)), r.sign(1)
    r.pump(4)
    r.rec[1].stop_recording()
    r.pump(1)
    assert len(r.files(1)) == 2 and os.path.getsize(f1[0]) == size and play(r.files(1)[1])[0] > 60
    r.close()
    print(f"PASS lost stream: sign red after {dt:.1f} s, first file kept and playable, new file when the picture returns", flush=True)


def g_full(base):
    """A real 6 MB disk (tmpfs in a private namespace) that really gets full."""
    if os.environ.get("VREC_DISK") is None:
        mnt = tempfile.mkdtemp(prefix="vdisk_")
        env = dict(os.environ, VREC_DISK=mnt)
        rc = subprocess.run(["unshare", "-rm", "bash", "-c", 'mount -t tmpfs -o size=6m t "$VREC_DISK" && exec "$@"', "x",
                             sys.executable, os.path.abspath(__file__), "full"], env=env).returncode
        assert rc == 0, "disk-full group failed"
        return
    disk = os.environ["VREC_DISK"]
    r = Rig(base, log_dir=disk)
    r.d[1].armed = True
    r.pump(2)
    assert "NOT SAVED: DISK FULL" in r.sign(1) and not r.files(1), "default reserve for the flight data ignored"
    r.rec[1].min_free = r.rec[2].min_free = 0                         # now run into the real end of the disk
    assert r.pump(8, lambda: "VIDEO REC 1" in r.sign(1)), r.sign(1)
    assert r.pump(40, lambda: "DISK FULL" in r.sign(1)), r.sign(1)
    ends = os.path.getsize(r.files(1)[0])
    live = r.fps(1)
    assert live[0] > 27 and live[1] < 0.25, f"full disk stopped the live picture: {live}"
    for _ in range(20):
        r.pump(0.1)
        assert "VIDEO REC" not in r.sign(1) or os.path.getsize(r.files(1)[-1]) > 0
    assert r.win.lbl_free.property("t_tone") == r.win.lbl_video_rec[1].property("t_tone") == "alarm"
    r.win.fly_page._on_snapshot_clicked(1)
    r.pump(1.5)
    txt = r.win.fly_page.lbl_snap[1].text()
    assert "DISK FULL" in txt and not glob.glob(f"{r.dir}/*.jpg"), (txt, os.listdir(r.dir))
    with open(disk + "/filler", "wb", buffering=0) as fh:            # not one byte left, also not for the flight data
        try:
            while True:
                fh.write(b"x" * 512)
        except OSError:
            pass
    assert r.pump(8, lambda: "DATA NOT SAVED" in r.win.lbl_data_rec.text()), r.win.lbl_data_rec.text()
    for _ in range(20):
        r.pump(0.1)
        assert "DATA REC" not in r.win.lbl_data_rec.text(), "DATA REC shown on a full disk"
    r.shot("6_disk_full")
    os.unlink(disk + "/filler")
    f = r.files(1)[0]
    assert play(f)[0] > 100, "file cut by the full disk is not playable"
    os.unlink(f)                                                      # room again (our own test file)
    assert r.pump(12, lambda: "VIDEO REC 1" in r.sign(1)), f"did not start again: {r.sign(1)}"
    assert r.pump(8, lambda: "DATA REC" in r.win.lbl_data_rec.text()), r.win.lbl_data_rec.text()
    r.close()
    print(f"PASS full disk after {ends / 1e6:.1f} MB: DISK FULL shown, live picture {live[0]:.0f}/s, file playable, "
          "recording returns when there is room", flush=True)


def g_close(base):
    """The real program, real 1-minute files, killed without warning."""
    from fake_copter import FakeCopter
    td = tempfile.mkdtemp(prefix="vkill_")
    d = {x: FakeCopter(base + x, x, simulator=True, volts=12.6) for x in (1, 2)}
    s = [FakeStream(base + 10 + x, ("smpte", "ball")[x - 1], f"{td}/{x}.h264") for x in (1, 2)]
    env = dict(os.environ, NIDAR_GCS_LOCK_PATH=td + "/lock", HOME=td)
    env.setdefault("PYTHONUSERBASE", os.path.expanduser("~/.local"))
    d[1].armed = d[2].armed = True
    p = subprocess.Popen([sys.executable, os.path.join(REPO_ROOT, "gcs/main.py"), "--simulator",
                          "--drone1", f"udpin:127.0.0.1:{base + 1}", "--drone2", f"udpin:127.0.0.1:{base + 2}",
                          "--video1", str(base + 11), "--video2", str(base + 12), "--log-dir", td + "/logs", "--out", td],
                         env=env, stdout=open(td + "/app.txt", "w"), stderr=subprocess.STDOUT)
    try:
        files = lambda x: sorted(glob.glob(f"{td}/logs/*/D{x}_video_*.ts"))
        end = time.monotonic() + 15
        while time.monotonic() < end and not (files(1) and files(2)):
            time.sleep(0.05)
        assert files(1) and files(2), f"no recording: {os.listdir(td)} {open(td + '/app.txt').read()[-1500:]}"
        t0 = time.monotonic()
        time.sleep(8)
        d[2].armed = False
        time.sleep(70 - (time.monotonic() - t0))
        p.send_signal(signal.SIGKILL)
        p.wait(5)
        ran = time.monotonic() - t0
    finally:
        p.kill()
        for o in s + list(d.values()):
            o.stop()
    f = files(1)
    assert len(f) == 2 and os.path.dirname(f[0]) == os.path.dirname(glob.glob(f"{td}/logs/*/telemetry.jsonl")[0]), f
    (n1, s1), (_n2, s2) = play(f[0]), play(f[1])
    assert 59 <= s1 <= 62.5 and n1 > 1750, (n1, s1)
    assert s1 + s2 >= ran - 2.0, f"lost {ran - s1 - s2:.1f} s"
    m, sec2 = play(files(2)[0])
    assert 36 <= sec2 <= 41 and len(files(2)) == 1, f"30 s after disarm: {[play(q) for q in files(2)]}"
    print(f"PASS killed after {ran:.0f} s: files of {s1:.1f} s and {s2:.1f} s, both playable, "
          f"lost {max(0.0, ran - s1 - s2):.1f} s; same folder as the flight data", flush=True)
    print(f"PASS drone 2 disarmed at 8 s: its video ends at {sec2:.0f} s (real 30 s rule)", flush=True)


if __name__ == "__main__":
    if len(sys.argv) > 1:
        if "VREC_DISK" not in os.environ and not os.environ.get("VREC_CHILD"):
            os.environ.setdefault("PYTHONUSERBASE", os.path.expanduser("~/.local"))
            os.environ["HOME"] = tempfile.mkdtemp(prefix="vhome_")
        rc = 0
        try:
            globals()["g_" + sys.argv[1]](GROUPS[sys.argv[1]])
        except Exception as e:
            import traceback
            traceback.print_exc()
            print(f"FAIL {sys.argv[1]}: {e}", flush=True)
            rc = 1
        sys.stdout.flush()
        os._exit(rc)
    bad = []
    for batch in (("streams",), ("lost", "full", "close")):       # "streams" measures speed, so it runs alone
        ps = {g: subprocess.Popen([sys.executable, os.path.abspath(__file__), g]) for g in batch}
        bad += [g for g, p in ps.items() if p.wait() != 0]
    print("VIDEO TESTS FAILED: " + ", ".join(bad) if bad else "ALL VIDEO TESTS PASSED", flush=True)
    sys.exit(bool(bad))
