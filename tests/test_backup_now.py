#!/usr/bin/env python3
"""BACKUP NOW on the SERVICE page: real pages, real backup files, fake drone. No serial port."""
import json
import os
import struct
import sys
import tempfile
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["HOME"] = tempfile.mkdtemp(prefix="backup_home_")       # never the operator's own files
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [REPO_ROOT, os.path.join(REPO_ROOT, "tests")]

from PyQt5.QtWidgets import QApplication

import control_centre as cc
from fake_copter import FakeCopter
from gcs.drone_hub import SharedDroneHub
from gcs.service_page import ServicePage
from gcs.single_flight_page import SingleFlightPage

app = QApplication.instance() or QApplication(sys.argv)
_port = [22400]


class Rig:
    def __init__(self):
        _port[0] += 1
        self.dir = tempfile.mkdtemp(prefix="backups_")
        self.d = FakeCopter(_port[0], simulator=False, hb_hz=5.0)
        handle = self.d._handle

        def with_param_set(m):                    # like ArduCopter: store the value, then report it
            if m.get_type() != "PARAM_SET":
                return handle(m)
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            self.d.params[name.strip("\x00")] = float(m.param_value)
            self.d._param(name.strip("\x00"))
        self.d._handle = with_param_set
        for i in range(60):
            self.d.params[f"TST_P{i:02d}"] = float(i)
        self.hub = SharedDroneHub({1: f"udpin:127.0.0.1:{_port[0]}", 2: ""}, logger=cc.SessionLogger(tempfile.mkdtemp(), {}),
                                  event_cb=lambda *_: None, on_first_takeoff=lambda *_: None)
        self.hub.start()
        self.svc, self.page = ServicePage(self.hub, backup_dir=self.dir), SingleFlightPage(self.hub, backup_dir=self.dir)
        self.asked = []
        self.answer = True
        self.svc._confirm_long_preview = lambda title, head, body: self.asked.append(body) or self.answer
        assert self.wait(lambda: self.svc.btn_backup_now.isEnabled()), "button never enabled"

    def wait(self, pred, t=10.0):
        end = time.monotonic() + t
        while time.monotonic() < end and not pred():
            app.processEvents()
            time.sleep(0.01)
        return bool(pred())

    def files(self):
        return sorted(os.listdir(self.dir))

    def newest(self):
        with open(os.path.join(self.dir, self.files()[-1])) as fh:
            return json.load(fh)

    def press(self, t=20.0):
        assert self.wait(lambda: self.svc.btn_backup_now.isEnabled()), "button stayed off"
        self.svc.btn_backup_now.click()
        assert self.svc._backup_busy[1], "the click did nothing"
        assert self.wait(lambda: not self.svc._backup_busy[1], t), "backup never ended"
        return self.svc.lbl_reply.text()

    def lock(self):
        self.page.refresh_ui()
        return "\n".join(self.page._checks_for(1)[1])       # backup lines are warnings (EXPERT MODE)

    def close(self):
        self.page.timer.stop(); self.svc.timer.stop(); self.hub.stop(); self.d.stop()


def test_saves_everything_and_clears_the_lock():
    r = Rig()
    try:
        assert "No full parameter backup" in r.lock()
        n0 = len(r.d.flight_cmds())
        assert "BACKUP SAVED" in r.press(), r.svc.lbl_reply.text()
        assert r.newest()["params"] == {k: struct.unpack("f", struct.pack("f", v))[0]      # MAVLink sends 32-bit floats
                                         for k, v in r.d.params.items()} and not r.asked
        assert "backup" not in r.lock().lower(), r.lock()
        assert len(r.d.flight_cmds()) == n0
        # Edit in the same session (no restart): the change is reported, a second press accepts it
        time.sleep(1.1)
        assert r.hub.set_param_verified(1, "TST_P05", 77.0)[0]
        assert "Parameters changed since the backup: TST_P05" in r.lock(), r.lock()
        assert "BACKUP SAVED" in r.press()
        assert len(r.asked) == 1 and "TST_P05" in r.asked[0]
        assert len(r.files()) == 2 and r.newest()["params"]["TST_P05"] == 77.0
        assert "backup" not in r.lock().lower() and "Parameters changed" not in r.lock(), r.lock()
    finally:
        r.close()


def test_old_values_in_memory_are_not_saved():
    r = Rig()
    try:
        r.press()
        time.sleep(1.1)
        r.d.params["TST_P07"] = 555.0            # changed by another program: this GCS was not told
        assert r.hub.service_snapshot(1)["params"]["TST_P07"] == 7.0
        r.answer = False
        assert "NO BACKUP MADE" in r.press() and len(r.files()) == 1 and "TST_P07" in r.asked[0]
        r.answer = True
        assert "BACKUP SAVED" in r.press() and r.newest()["params"]["TST_P07"] == 555.0
    finally:
        r.close()


def test_lost_replies_are_asked_again_and_a_partial_read_is_never_saved():
    r = Rig()
    try:
        real, seen = r.d._param, {}

        def lossy(name):                          # the first answer for every 7th name is lost
            seen[name] = seen.get(name, 0) + 1
            if name.startswith("TST_") and int(name[5:]) % 7 == 0 and seen[name] == 1:
                return
            real(name)
        r.d._param = lossy
        assert "BACKUP SAVED" in r.press() and len(r.newest()["params"]) == len(r.d.params)
        # One value never arrives again, although an old one is in memory
        fresh = r.hub.read_all_params_fresh
        r.hub.read_all_params_fresh = lambda did: fresh(did, timeout=3.0, stall_s=0.5)
        r.d._param = lambda name: None if name == "TST_P09" else real(name)
        t = r.press()
        assert "NO BACKUP MADE" in t and "Only" in t and len(r.files()) == 1, t
        assert r.wait(lambda: r.svc.btn_backup_now.isEnabled())
    finally:
        r.close()


def test_refused_when_armed_or_disconnected():
    r = Rig()
    try:
        r.d.armed = True
        assert r.wait(lambda: not r.svc.btn_backup_now.isEnabled()), "button active on an armed drone"
        r.svc._on_backup_now()
        assert "NO BACKUP MADE" in r.svc.lbl_reply.text() and "ARMED" in r.svc.lbl_reply.text()
        r.d.stop()
        assert r.wait(lambda: "DISCONNECTED" in (r.svc._on_backup_now(), r.svc.lbl_reply.text())[1]
                      or not r.hub.drones[1].is_link_ok())
        assert not r.files()
    finally:
        r.close()


if __name__ == "__main__":
    rc = 0
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            try:
                f(); print("PASS", n, flush=True)
            except Exception:
                import traceback
                traceback.print_exc(); print("FAIL", n, flush=True); rc = 1
    sys.stdout.flush()
    os._exit(rc)
