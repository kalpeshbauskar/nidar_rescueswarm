#!/usr/bin/env python3
"""NIDAR rules 8.4 / 8.17: the GCS works with ONLY the drone link. No internet, no DNS, no other network.

Runs in its own network (unshare) where only 127.0.0.1 and the HM30 addresses exist. A small UDP bridge on
192.168.144.50:14555 plays the Jetson. It refuses to run anywhere else, so it can never reach the real drone."""
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time

HM30, PC = "192.168.144.50", "192.168.144.158"
if "--inside" not in sys.argv:
    env = dict(os.environ, HOME=tempfile.mkdtemp(prefix="offline_"),
               PYTHONUSERBASE=os.environ.get("PYTHONUSERBASE") or os.path.expanduser("~/.local"))
    sys.exit(subprocess.call(["unshare", "-rn", "sh", "-c",
                              f"ip link set lo up && ip addr add {HM30}/32 dev lo && ip addr add {PC}/32 dev lo && exec \"$@\"",
                              "x", sys.executable, os.path.abspath(__file__), "--inside"], env=env))

nets = [ln.split(":")[0].strip() for ln in open("/proc/self/net/dev").readlines()[2:]]
routes = open("/proc/self/net/route").readlines()[1:]
if [n for n in nets if n not in ("lo", "tunl0", "sit0")] or routes:
    sys.exit(f"REFUSED: this network can reach other machines ({nets}, {len(routes)} routes)")

used, lookups = set(), []


def _audit(event, args):
    if event in ("socket.connect", "socket.sendto") and isinstance(args[1], tuple):
        used.add(args[1][0])
    elif event in ("socket.getaddrinfo", "socket.gethostbyname"):
        name = args[0].decode() if isinstance(args[0], bytes) else args[0]
        if name and not str(name).replace(".", "").isdigit():
            lookups.append(name)


sys.addaudithook(_audit)
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "tests"), ROOT]
import fake_copter
from PyQt5.QtWidgets import QApplication
from pymavlink import mavutil

mavutil.mavlink_connection = fake_copter._real_factory       # safe: nothing real exists in this network
import gcs.main as gm
from gcs import single_flight_logic as sfl

app = QApplication([])
sfl.play_alarm_sound_async = lambda *a, **k: None


def pump(seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        if until is not None and until():
            return True
        time.sleep(0.01)
    return until is None


def bridge(inner_port):
    """Jetson: drone side on 127.0.0.1, GCS side on the HM30 network."""
    inner, outer = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
    inner.bind(("127.0.0.1", inner_port))
    outer.bind((HM30, 14555))
    peer = {}

    def move(src, me, dst, other):
        while True:
            data, peer[me] = src.recvfrom(4096)
            if other in peer:
                dst.sendto(data, peer[other])
    threading.Thread(target=move, args=(inner, "drone", outer, "gcs"), daemon=True).start()
    threading.Thread(target=move, args=(outer, "gcs", inner, "drone"), daemon=True).start()


def main():
    for host in ("8.8.8.8", "1.1.1.1"):
        try:
            socket.create_connection((host, 53), 1).close()
            sys.exit("FAIL: internet is reachable")
        except OSError:
            pass
    used.clear()
    bridge(16601)
    d = fake_copter.FakeCopter(16601, 1, hb_hz=5.0)
    tmp = tempfile.mkdtemp()
    win = gm.GcsMainWindow(gm.parse_args(["--drone1", f"udpout:{HM30}:14555", "--drone2", "udpin:127.0.0.1:16602",
                                          "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
    win.show()
    hub, page = win.hub, win.single_flight_page
    assert pump(12, lambda: hub.drones[1].is_link_ok()), "no data over the HM30 network"
    for i in range(win.tabs.count()):
        win.tabs.setCurrentIndex(i)
        pump(0.4)
    win.connect_page.cards[1].chk_hm30.setChecked(True)
    page._ask_fly_anyway = lambda *a, **k: True
    page.sp_alt.setValue(5.0)
    assert pump(10, lambda: page._checks_for(1)[0] == []), page._checks_for(1)[0]
    page._on_takeoff_clicked()
    assert pump(20, lambda: d.armed and d.alt > 3.0), ("no take-off", d.cmds[-4:])
    page._on_land_clicked()
    assert pump(25, lambda: not d.armed), "no landing"
    assert win.report_page.save_now(), "report not saved"
    win.force_close = True
    win.close()
    d.stop()
    bad = {a for a in used if not (a.startswith("127.") or a.startswith("192.168.144."))}
    assert not bad, f"the GCS tried to reach {bad}"
    assert not lookups, f"the GCS asked DNS for {lookups}"
    print("PASS test_offline: link, all pages, take-off, landing and report with only the HM30 network; "
          f"addresses used: {sorted(used)}, DNS questions: 0", flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
