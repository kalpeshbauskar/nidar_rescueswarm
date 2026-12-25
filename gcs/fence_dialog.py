"""EDIT FENCE: height limit, radius and return height in metres. Written only while disarmed, and read back.

The window is not modal, so ABORT, LAND and RETURN HOME of the other drone stay usable."""
import threading

from PyQt5.QtCore import QTimer, pyqtSignal
from PyQt5.QtWidgets import QDialog, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout

from gcs import single_flight_logic as sfl
from gcs import theme

# name: (label, lowest m, highest m, drone units per metre); limits from ArduCopter 4.4.4 (AC_Fence.cpp, Parameters.cpp)
FIELDS = {
    "FENCE_ALT_MAX": ("Height limit (FENCE_ALT_MAX)", 10.0, 1000.0, 1.0),
    "FENCE_RADIUS": ("Distance from home (FENCE_RADIUS)", 30.0, 10000.0, 1.0),
    "RTL_ALT": ("Return height (RTL_ALT)", 1.0, 1000.0, 100.0),
}


def fence_warnings(m: dict, params: dict) -> list:
    """m: the three values in metres."""
    out = []
    if m["RTL_ALT"] > m["FENCE_ALT_MAX"] - 2.0:
        out.append(f"RTL_ALT {m['RTL_ALT']:.0f} m is not 2 m below FENCE_ALT_MAX {m['FENCE_ALT_MAX']:.0f} m: "
                   "RETURN HOME may trigger the fence")
    if m["RTL_ALT"] < 8.0:
        out.append("RTL_ALT below 8 m: the drone may hit trees on its way home")
    if m["FENCE_ALT_MAX"] > sfl.HIGH_FLIGHT_M:
        out.append(f"FENCE_ALT_MAX above {sfl.HIGH_FLIGHT_M:.0f} m: check that you are allowed to fly so high")
    kind = int(params.get("FENCE_TYPE") or 0)
    if not params.get("FENCE_ENABLE"):
        out.append("FENCE_ENABLE is 0: the fence is OFF")
    for bit, name in ((1, "FENCE_ALT_MAX"), (2, "FENCE_RADIUS")):
        if "FENCE_TYPE" in params and not kind & bit:
            out.append(f"FENCE_TYPE does not use {name}: this limit does nothing")
    return out


class FenceDialog(QDialog):
    _result = pyqtSignal(bool, str)

    def __init__(self, hub, did: int, parent=None):
        super().__init__(parent)
        self.hub, self.did, self._busy = hub, did, False
        self._old, self._shown = {}, {}
        self.setWindowTitle(f"EDIT FENCE — DRONE {did}")
        self.setModal(False)
        self.setMinimumSize(640, 420)          # room for every warning
        lay = QVBoxLayout(self)
        head = QLabel(f"DRONE {did}: written only while the drone is disarmed, then read back.")
        head.setWordWrap(True)
        lay.addWidget(head)
        grid = QGridLayout()
        self.boxes, self.now = {}, {}
        for r, (name, (label, lo, hi, _k)) in enumerate(FIELDS.items()):
            box = QDoubleSpinBox()
            box.setRange(lo, hi)
            box.setDecimals(1)
            box.setSuffix(" m")
            box.valueChanged.connect(self._refresh)
            self.boxes[name], self.now[name] = box, QLabel("--")
            theme.style(self.now[name], tone="muted")
            grid.addWidget(QLabel(label), r, 0)
            grid.addWidget(box, r, 1)
            grid.addWidget(self.now[name], r, 2)
        lay.addLayout(grid)
        self.lbl_warn, self.lbl_result = QLabel(), QLabel()
        for lbl, tone in ((self.lbl_warn, "check"), (self.lbl_result, "text")):
            lbl.setWordWrap(True)
            theme.style(lbl, tone=tone)
            lay.addWidget(lbl)
        lay.addStretch(1)
        row = QHBoxLayout()
        self.btn_write = QPushButton("WRITE AND READ BACK")
        theme.style(self.btn_write, "button", "check")
        self.btn_write.clicked.connect(self._on_write)
        close = QPushButton("CLOSE")
        theme.style(close, "button", "text")
        close.clicked.connect(self.close)
        row.addWidget(self.btn_write)
        row.addWidget(close)
        lay.addLayout(row)
        self._result.connect(self._on_result)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(300)
        self._refresh()

    def _params(self) -> dict:
        return self.hub.service_snapshot(self.did)["params"]

    def _refresh(self, *_):
        p = self._params()
        for name, (_l, _lo, _hi, k) in FIELDS.items():
            v = p.get(name)
            self.now[name].setText("not read yet" if v is None else f"now {v / k:g} m")
            if v is not None and v != self._old.get(name):      # first value, or changed on the drone
                self._old[name] = v
                self.boxes[name].blockSignals(True)
                self.boxes[name].setValue(v / k)
                self.boxes[name].blockSignals(False)
                self._shown[name] = self.boxes[name].value()    # differs from v when v is outside the box limits
        warn = fence_warnings({n: b.value() for n, b in self.boxes.items()}, p)
        self.lbl_warn.setText("\n".join(f"WARNING: {w}" for w in warn))
        self.lbl_warn.setVisible(bool(warn))
        d = self.hub.drones[self.did]
        why = "the drone is DISCONNECTED" if not d.is_link_ok() else "the drone is ARMED" if d.armed is not False else \
            "the present values are not read yet" if any(n not in p for n in FIELDS) else ""
        self.btn_write.setEnabled(not why and not self._busy)
        self.btn_write.setText(f"BLOCKED: {why}" if why else "WRITE AND READ BACK")

    def _on_write(self):
        want = {n: b.value() for n, b in self.boxes.items() if abs(b.value() - self._shown[n]) > 0.049}
        if not want:
            return self._on_result(True, "Nothing changed.")
        self._busy = True
        self.lbl_result.setText("Writing...")
        self._refresh()
        threading.Thread(target=lambda: self._result.emit(*self.write_values(self.did, want)), daemon=True).start()

    def write_values(self, did: int, metres: dict) -> tuple:
        """(all confirmed, text). Checks before EVERY value that the drone is still disarmed."""
        out, good = [], True
        for name, m in metres.items():
            if self.hub.drones[did].armed is not False:
                return False, "\n".join(out + [f"{name} NOT WRITTEN: the drone is ARMED"])
            ok, got, msg = self.hub.set_param_verified(did, name, round(m * FIELDS[name][3], 1))
            good = good and ok
            out.append(f"{name} CONFIRMED: the drone now has {got / FIELDS[name][3]:g} m" if ok
                       else f"{name} NOT CONFIRMED: {msg}")
        return good, "\n".join(out)

    def _on_result(self, ok: bool, txt: str):
        self._busy = False
        self.lbl_result.setText(txt)
        theme.style(self.lbl_result, tone="ready" if ok else "blocked")
        self._refresh()

    def closeEvent(self, ev):
        self.timer.stop()
        super().closeEvent(ev)
