#!/usr/bin/env python3
"""Readability of every page at 1366x768 and 1920x1080, with the real theme and two fake drones.

Checks: text at least 14 px, buttons at least 36 px high, no text cut off, no white areas, ABORT / HOLD / LAND / RETURN HOME
always visible, no style sheet outside gcs/theme.py. SHOTS=folder also saves a picture of every page."""
import glob
import os
import re
import sys
import tempfile
import time

os.environ["MAVLINK20"] = "1"
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["HOME"] = tempfile.mkdtemp(prefix="theme_home_")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "tests")]
from fake_copter import FakeCopter
from PyQt5.QtCore import QPoint, QRect, QTimer
from PyQt5.QtGui import QFont, QFontMetrics
from PyQt5.QtWidgets import (QAbstractSpinBox, QApplication, QCheckBox, QComboBox, QLabel, QLineEdit, QMessageBox, QPushButton,
                             QScrollArea, QSplitter, QTabBar, QTableWidget, QWidget)

from gcs import main as gm
from gcs import motor_test as mt
from gcs import theme

SIZES = ((1366, 768), (1920, 1080))
SHOTS = os.environ.get("SHOTS")
app = QApplication.instance() or QApplication(sys.argv)
theme.apply(app)


def pump(s, until=None):
    end = time.monotonic() + s
    while time.monotonic() < end:
        app.processEvents()
        if until and until():
            return True
        time.sleep(0.01)
    return bool(until and until())


def name(w):
    t = w.text() if hasattr(w, "text") else ""
    return f"{type(w).__name__} {t[:60]!r} {w.width()}x{w.height()}"


def audit(root) -> list:
    bad = []
    for w in root.findChildren(QWidget):
        if not w.isVisible():
            continue
        px = w.fontInfo().pixelSize()
        if isinstance(w, (QLabel, QPushButton, QCheckBox, QLineEdit, QComboBox, QAbstractSpinBox, QTableWidget)) and px < theme.TEXT_PX:
            bad.append(f"text {px} px: {name(w)}")
        if isinstance(w, QPushButton) and w.height() < theme.BUTTON_PX:
            bad.append(f"button too low: {name(w)}")
        if isinstance(w, QLabel) and w.text() and w.pixmap() is None:
            if w.wordWrap():
                if w.height() + 2 < w.heightForWidth(w.width()):
                    bad.append(f"text cut off (needs {w.heightForWidth(w.width())} high): {name(w)}")
            elif w.height() + 1 < w.sizeHint().height():
                bad.append(f"text cut off (needs {w.sizeHint().height()} high): {name(w)}")
            elif not w.text().startswith(("Saved ", "SNAPSHOT NOT")) and w.width() + 2 < w.sizeHint().width():
                bad.append(f"text cut off (needs {w.sizeHint().width()} wide): {name(w)}")
        elif isinstance(w, (QPushButton, QCheckBox)) and w.width() + 2 < w.minimumSizeHint().width():
            bad.append(f"text cut off (needs {w.minimumSizeHint().width()} wide): {name(w)}")
        if isinstance(w, QTabBar):
            f = QFont(w.font())
            f.setBold(True)
            for i in range(w.count()):
                need = QFontMetrics(f).horizontalAdvance(w.tabText(i).replace("&&", "&")) + 32
                if w.tabRect(i).width() < need:
                    bad.append(f"tab name cut off (needs {need}, has {w.tabRect(i).width()}): {w.tabText(i)}")
        if isinstance(w, (QPushButton, QTabBar)):
            texts = [w.text()] if isinstance(w, QPushButton) else [w.tabText(i) for i in range(w.count())]
            bad += [f"single & becomes an underline: {t}" for t in texts if "&" in t.replace("&&", "").replace("&Yes", "").replace("&No", "")]
        if isinstance(w, QSplitter):
            for i in range(w.count() - 1):
                if w.widget(i).geometry().intersects(w.widget(i + 1).geometry()):
                    bad.append(f"parts of a splitter overlap: {name(w.widget(i))}")
        if w.property("t_kind") == "badge" and isinstance(w, QLabel) and not w.wordWrap() and w.width() < QFontMetrics(
                w.font()).horizontalAdvance(w.text()) + 16:
            bad.append(f"no space beside the text: {name(w)}")
        if isinstance(w, QScrollArea) and w.horizontalScrollBar().maximum() > 0:
            bad.append(f"content wider than its page by {w.horizontalScrollBar().maximum()} px: {name(w.widget())}")
        if isinstance(w, QScrollArea) and w.widget() and w.widget().minimumSizeHint().width() > w.viewport().width() + 2:
            bad.append(f"content cut off at the right, needs {w.widget().minimumSizeHint().width()}, has {w.viewport().width()}")
    return bad


def white_part(w) -> float:
    img = w.grab().toImage()
    n = white = 0
    for y in range(0, img.height(), 4):
        for x in range(0, img.width(), 4):
            c = img.pixelColor(x, y)
            n += 1
            white += min(c.red(), c.green(), c.blue()) > 205
    return white / max(1, n)


def test_styles_live_in_one_file():
    for f in glob.glob(os.path.join(ROOT, "gcs", "*.py")):
        if not f.endswith("theme.py"):
            with open(f, encoding="utf-8") as fh:
                assert "setStyleSheet" not in fh.read(), f"style sheet in {f}"


def test_every_page():
    tmp = tempfile.mkdtemp()
    drones = [FakeCopter(15890 + i, i, simulator=True, volts=12.6, hb_hz=5.0) for i in (1, 2)]
    frame = mt.frame_from_params({"FRAME_CLASS": 1, "FRAME_TYPE": 1})
    rec = mt.new_record(1, frame, frame.motors, {"throttle_pct": 15.0, "seconds": 2.0, "pause_s": 3.0})
    for row, amps in zip(rec["motors"], (0.6, 0.7, 2.9, 0.6)):
        mt.start_row(row, rec["settings"])
        row.update(amps=amps, vibration=4.0)
        for k, _q, good, _bad in mt.QUESTIONS:
            mt.answer(row, k, good if row["order"] != 2 else not good)
    mt.save(rec)
    win = gm.GcsMainWindow(gm.parse_args(["--simulator", "--drone1", "udpin:127.0.0.1:15891", "--drone2", "udpin:127.0.0.1:15892",
                                          "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
    bad = []
    try:
        win.show()
        assert pump(10, lambda: all(win.hub.drones[x].is_link_ok() for x in (1, 2)))
        for lat, lon, did in ((18.123456, 73.654321, 1), (18.123556, 73.654421, 2)):
            win._post_event(f"D{did}", "Example event text for the log")
        views = [(win.tabs.tabText(i), i, None) for i in range(win.tabs.count()) if win.tabs.tabText(i) != "SERVICE"]
        svc = win.tabs.indexOf(win.service_page)
        views += [(f"SERVICE {j + 1}", svc, j) for j in range(win.service_page.subtabs.count())]
        for size in SIZES:
            win.resize(*size)
            for label, i, j in views:
                win.tabs.setCurrentIndex(i)
                if j is not None:
                    win.service_page.subtabs.setCurrentIndex(j)
                pump(1.0)
                assert (win.width(), win.height()) == size, f"window grew to {win.width()}x{win.height()} on {label}"
                where = f"{label} {size[0]}x{size[1]}"
                bad += [f"{where}: {b}" for b in audit(win)]
                wp = white_part(win)
                if wp > 0.03:
                    bad.append(f"{where}: {wp:.0%} of the window is white")
                area = win.rect()
                for b in [win.btn_abort] + win.cmd_buttons[1] + win.cmd_buttons[2]:
                    r = QRect(b.mapTo(win, QPoint(0, 0)), b.size())
                    if not b.isVisible() or not b.isEnabled() or not area.contains(r):
                        bad.append(f"{where}: {b.text()} is not visible")
                if SHOTS:
                    fn = re.sub(r"\W+", "_", label).lower()
                    win.grab().save(os.path.join(SHOTS, f"{size[0]}_{fn}.png"))
                    for sc in win.tabs.currentWidget().findChildren(QScrollArea):
                        if sc.isVisible() and sc.verticalScrollBar().maximum() > 40:
                            sc.verticalScrollBar().setValue(sc.verticalScrollBar().maximum())
                            pump(0.2)
                            win.grab().save(os.path.join(SHOTS, f"{size[0]}_{fn}_down.png"))
                            sc.verticalScrollBar().setValue(0)
                            break
        # A popup uses the same theme
        seen = []

        def look():
            box = app.activeModalWidget()
            seen.append((audit(box), white_part(box)))
            if SHOTS:
                box.grab().save(os.path.join(SHOTS, "popup.png"))
            box.button(QMessageBox.No).click()
        QTimer.singleShot(500, look)
        win.btn_abort.click()
        assert seen and seen[0][0] == [] and seen[0][1] < 0.1, seen
        assert not [c for d in drones for c in d.flight_cmds()], "a command was sent"
    finally:
        win.force_close = True
        win.close()
        for d in drones:
            d.stop()
    uniq = sorted(set(bad))
    assert not uniq, f"{len(uniq)} problems:\n" + "\n".join(uniq[:70])


def test_blocked_and_aborting():
    """The longest texts: every blocker, all warnings, ABORT without an answer."""
    good = [FakeCopter(15870 + i, i, simulator=False, volts=22.0, pct=30, sats=5, fix=2, hb_hz=5.0,
                       params={"FENCE_ENABLE": 0.0, "FS_THR_ENABLE": 0.0, "FS_GCS_ENABLE": 0.0, "ARMING_CHECK": 0.0,
                               "SYSID_MYGCS": 255.0, "BATT_FS_LOW_ACT": 0.0}) for i in (1, 2)]
    tmp = tempfile.mkdtemp()
    win = gm.GcsMainWindow(gm.parse_args(["--drone1", "udpin:127.0.0.1:15871", "--drone2", "udpin:127.0.0.1:15872",
                                          "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
    bad = []
    try:
        win.resize(1366, 768)
        win.show()
        assert pump(10, lambda: all(win.hub.drones[x].is_link_ok() for x in (1, 2)))
        good[0].text("PreArm: Compass not calibrated")
        for d in good:
            d.armed, d.landed, d.alt, d.ignore_mode_change = True, False, 12.0, True
        pump(1.5)
        win.hub.trigger_abort_rtl()
        pump(5.0)
        assert win.lbl_abort_state.isVisible() and "NOT CONFIRMED" in win.lbl_abort_state.text(), win.lbl_abort_state.text()
        for page in (win.fly_page, win.check_page, win.connect_page, win.service_page, win.single_flight_page):
            win.tabs.setCurrentWidget(page)
            pump(1.0)
            label = win.tabs.tabText(win.tabs.currentIndex())
            bad += [f"{label}: {b}" for b in audit(win)]
            if (win.width(), win.height()) != (1366, 768):
                bad.append(f"{label}: window grew to {win.width()}x{win.height()}")
            for b in [win.btn_abort] + win.cmd_buttons[1] + win.cmd_buttons[2]:
                if not win.rect().contains(QRect(b.mapTo(win, QPoint(0, 0)), b.size())):
                    bad.append(f"{label}: {b.text()} is not visible")
            if SHOTS:
                win.grab().save(os.path.join(SHOTS, f"bad_{label.lower().replace(' ', '_')}.png"))
        sc = win.single_flight_page.findChild(QScrollArea)
        sc.verticalScrollBar().setValue(520)
        pump(0.3)
        if SHOTS:
            win.grab().save(os.path.join(SHOTS, "bad_single_flight_down.png"))
    finally:
        win.force_close = True
        win.close()
        for d in good:
            d.stop()
    assert not bad, "\n".join(sorted(set(bad))[:60])


def test_command_bar_names_its_drone():
    """The bar works from every page and only for the drone on the button."""
    drones = [FakeCopter(15880 + i, i, simulator=True, volts=12.6, hb_hz=5.0) for i in (1, 2)]
    tmp = tempfile.mkdtemp()
    win = gm.GcsMainWindow(gm.parse_args(["--simulator", "--drone1", "udpin:127.0.0.1:15881", "--drone2", "udpin:127.0.0.1:15882",
                                          "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
    old = QMessageBox.warning
    QMessageBox.warning = staticmethod(lambda *a, **k: QMessageBox.Yes)
    try:
        assert pump(10, lambda: all(win.hub.drones[x].is_link_ok() for x in (1, 2)))
        for d in drones:
            d.armed, d.landed, d.alt, d.mode = True, False, 10.0, 5
        pump(1.5)
        for page in (win.report_page, win.connect_page):
            win.tabs.setCurrentWidget(page)
        win.cmd_buttons[2][2].click()                              # RETURN HOME D2 while CONNECT is open
        assert pump(6, lambda: drones[1].mode == 6), "D2 did not get RTL"
        assert drones[0].flight_cmds() == [], "D1 got a command for D2"
        assert pump(4, lambda: "D2" in win.lbl_abort_state.text()), win.lbl_abort_state.text()
        win.cmd_buttons[1][1].click()
        assert pump(6, lambda: drones[0].mode == 9), "D1 did not get LAND"
        assert drones[1].mode == 6
    finally:
        QMessageBox.warning = old
        win.force_close = True
        win.close()
        for d in drones:
            d.stop()


if __name__ == "__main__":
    rc = 0
    for n, f in list(globals().items()):
        if n.startswith("test_") and callable(f) and (len(sys.argv) < 2 or any(a in n for a in sys.argv[1:])):
            try:
                f()
                print("PASS", n, flush=True)
            except Exception as e:
                rc = 1
                print(f"FAIL {n}: {type(e).__name__}: {e}", flush=True)
    sys.stdout.flush()
    os._exit(rc)
