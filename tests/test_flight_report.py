#!/usr/bin/env python3
"""The PDF flight report: automatic after a landing, by button, and what it finds. Fake drones only."""
import datetime
import json
import os
import shutil
import sys
import tempfile
import time

os.environ["HOME"] = tempfile.mkdtemp(prefix="report_")
os.environ.pop("NIDAR_REPORT_DIR", None)
os.environ.setdefault("RF_PORT", "19300")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_review_findings as rf
from test_review_findings import Rig, pump
from gcs import flight_report as fr
from gcs import report_page as rp
from gcs import theme

theme.apply(rf.APP)
DOWN = os.path.join(os.environ["HOME"], "Downloads")


def health(d, vib=6.0, motors=(1500, 1510, 1490, 1505)):
    mv = d.conn.mav
    d._send(mv.vibration_encode(0, vib, 4.0, 5.0, 0, 0, 0))
    d._send(mv.servo_output_raw_encode(0, 0, *motors, 0, 0, 0, 0))


def pages(page, r, seconds, until=None, **kw):
    """Fly and refresh the page like the main window does."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if kw:
            health(r.d, **kw)
        page.refresh_ui(r.hub.drones[1].snapshot(), r.hub.drones[2].snapshot(), [], [], None,
                        extra={"flights": r.hub.flight_log.recent()})
        if until and until():
            return True
        pump(0.2)
    return until is None


def telemetry(r):
    r.logger._f_tel.flush()
    return list(fr.read_lines(os.path.join(r.logger.dir, "telemetry.jsonl")))


def test_flight_and_auto():
    assert fr.download_folders() == [DOWN], "a test must never write to the real Downloads folder"
    r = Rig()
    try:
        d, said = r.d, []
        page = rp.ReportPage(r.logger, event_cb=lambda s, m: said.append(m))
        pages(page, r, 1.0)
        page.save_now()                                                  # nothing flown yet: say so, no file
        assert pages(page, r, 15, lambda: not page._pdf_busy) and "no flight" in page.lbl_saved.text(), page.lbl_saved.text()
        assert not os.path.isdir(DOWN)
        d.armed = True
        pages(page, r, 1.5, vib=6.0)
        d.landed, d.alt, d.amps, d.volts = False, 6.0, 18.0, 23.5
        pages(page, r, 5, vib=6.0)
        assert page._landed_at is None and not page._pdf_busy, "a report was started in the air"
        pages(page, r, 1.5, vib=45.0, motors=(1700, 1500, 1500, 1500))
        d.alt, d.landed, d.armed, d.amps = 0.0, True, False, 0.4
        assert pages(page, r, 25, lambda: os.path.isdir(DOWN) and not page._pdf_busy), page.lbl_saved.text()
        files = os.listdir(DOWN)
        assert len(files) == 1 and files[0].startswith("NIDAR_report_D1_") and "SIMULATOR" not in files[0], files
        assert open(os.path.join(DOWN, files[0]), "rb").read(5) == b"%PDF-" and files[0] in page.lbl_saved.text()
        # the health values are in the log now, the map trail is not
        rows = telemetry(r)
        up = [x for x in rows if x["armed"] and (x["rel_alt_m"] or 0) > 1]
        assert not any("trail" in x for x in rows) and r.hub.drones[1].snapshot()["trail"] is not None
        assert max(x["vib"][0] for x in up if x["vib"]) == 45.0 and up[-1]["motors"] == [1700, 1500, 1500, 1500], up[-1]
        assert up[-1]["ekf"] and up[-1]["rc"][4] == 1800
        info = fr.build(str(r.logger.dir), os.path.join(DOWN, "x"), os.path.expanduser("~/.nidar_gcs/flights"),
                        os.path.expanduser("~/.nidar_gcs/backups"))
        os.remove(os.path.join(DOWN, "x"))
        txt = " ".join(t for _l, _w, t in info["found"])
        assert info["flights"] == 1 and info["problems"] == 0 and "Vibration 45" in txt, info
        assert "NOT RECORDED" not in txt and "BATT_CAPACITY" not in txt, txt
        assert len(info["periods"][1]) == 1
        # the button again: the same file is replaced, not a second one
        page.save_now()
        page.save_now()                                                  # pressed twice: still one PDF at a time
        assert pages(page, r, 25, lambda: not page._pdf_busy) and os.listdir(DOWN) == files
        # old values are never logged as new
        assert r.hub._health_row(1, time.monotonic())["vib"]
        d.link_up = False
        pump(3.5)
        assert r.hub._health_row(1, time.monotonic())["vib"] is None
        d.link_up = True
        assert pump(6, lambda: r.hub.drones[1].is_link_ok())
        # the data ends in the air: never called a landing
        d.landed, d.alt, d.armed = False, 6.0, True
        d.volts = 18.0
        pages(page, r, 3)
        r.logger._f_tel.flush()
        info = fr.build(str(r.logger.dir), os.path.join(DOWN, "x"), "/nowhere", "/nowhere")
        txt = " ".join(t for _l, _w, t in info["found"])
        assert info["problems"] >= 1 and "still ARMED" in txt and "Settings NOT RECORDED" in txt, info
    finally:
        r.close()


def test_simulator_stays_out_of_downloads():
    shutil.rmtree(DOWN, ignore_errors=True)
    r = Rig(real=False, ready=False)
    try:
        page = rp.ReportPage(r.logger)
        pages(page, r, 0.5)
        r.d.armed, r.d.landed, r.d.alt = True, False, 5.0
        pages(page, r, 3)
        r.d.alt, r.d.landed, r.d.armed = 0.0, True, False
        pdf = os.path.join(str(r.logger.dir), "flight_report.pdf")
        assert pages(page, r, 25, lambda: os.path.exists(pdf) and not page._pdf_busy), page.lbl_saved.text()
        assert not os.path.isdir(DOWN), os.listdir(DOWN)
        page.save_now()                                                  # the button does give the file, with its name
        assert pages(page, r, 25, lambda: not page._pdf_busy) and "SIMULATOR" in os.listdir(DOWN)[0]
    finally:
        r.close()


def test_periods_and_capacity():
    """A flight that the GCS did not see: the report says which times it knows. A wrong battery setting is found."""
    d, bk = tempfile.mkdtemp(), tempfile.mkdtemp()
    t0 = datetime.datetime(2026, 12, 25, 6, 0, tzinfo=datetime.timezone.utc)
    with open(os.path.join(d, "telemetry.jsonl"), "w") as f:
        for s in list(range(0, 60)) + list(range(600, 660)):             # nine minutes without the drone
            armed = 10 <= s < 50
            f.write(json.dumps({"ts_utc": (t0 + datetime.timedelta(seconds=s)).isoformat(), "drone_id": 2, "link_ok": True,
                                "mode": "RTL" if s >= 30 else "LOITER", "armed": armed, "rel_alt_m": 15.0 if armed else 0.0,
                                "battery_v": 24.0, "battery_a": 18.0}) + "\n")
    day = (t0 - datetime.timedelta(minutes=5)).astimezone()
    with open(os.path.join(bk, f"drone2_backup_{day:%Y%m%d_%H%M%S}.json"), "w") as f:
        json.dump({"params": {"BATT_CAPACITY": 3300.0, "BATT_LOW_VOLT": 21.6}}, f)
    info = fr.build(d, os.path.join(d, "x.pdf"), "/nowhere", bk)
    assert len(info["periods"][2]) == 2 and info["flights"] == 1, info
    assert any("BATT_CAPACITY = 3300 should be 22000" in t for _l, _w, t in info["found"]), info
    f = fr.load_flights(d)[0]
    fr.measure(f)
    assert f["max_alt"][1] == 15.0 and [m for _r, m in f["modes"]] == ["LOITER", "RTL"]


def test_locked_file():
    """Windows refuses to replace a PDF that is open in a reader."""
    folder, src = tempfile.mkdtemp(), os.path.join(tempfile.mkdtemp(), "a.pdf")
    with open(src, "w") as f:
        f.write("new")
    real, calls = os.replace, []

    def locked(a, b):
        calls.append(b)
        if len(calls) == 1:
            raise PermissionError("open in a reader")
        real(a, b)
    os.replace = locked
    try:
        got = fr.deliver(src, folder, "NIDAR_report.pdf")
    finally:
        os.replace = real
    assert os.listdir(folder) == [os.path.basename(got)] and got != os.path.join(folder, "NIDAR_report.pdf")


def test_folders():
    """Normal Linux: its own Downloads, also in another language and also with a Windows disk mounted. WSL: both."""
    home, me, wsl, gl, acc = "/home/pilot", fr.pwd.getpwuid, fr.is_wsl, fr.glob.glob, os.access
    old = os.environ["HOME"]
    os.environ["HOME"] = home
    fr.pwd.getpwuid = lambda _u: type("P", (), {"pw_dir": home, "pw_name": "pilot"})
    fr.glob.glob = lambda _p: ["/mnt/c/Users/Public/Downloads", "/mnt/c/Users/Pilot/Downloads"]
    os.access = lambda *_a: True
    try:
        fr.is_wsl = lambda: False
        assert fr.download_folders() == ["/home/pilot/Downloads"]
        fr.is_wsl = lambda: True
        assert fr.download_folders() == ["/mnt/c/Users/Pilot/Downloads", "/home/pilot/Downloads"]
    finally:
        fr.pwd.getpwuid, fr.is_wsl, fr.glob.glob, os.access = me, wsl, gl, acc
        os.environ["HOME"] = old
    h = tempfile.mkdtemp()
    os.makedirs(os.path.join(h, ".config"))
    with open(os.path.join(h, ".config", "user-dirs.dirs"), "w") as f:
        f.write('# comment\nXDG_DOWNLOAD_DIR="$HOME/Descargas"\n')
    assert fr.linux_downloads(h) == os.path.join(h, "Descargas")


if __name__ == "__main__":
    for f in (test_folders, test_periods_and_capacity, test_locked_file, test_flight_and_auto, test_simulator_stays_out_of_downloads):
        f()
        print("PASS", f.__name__, flush=True)
    os._exit(0)
