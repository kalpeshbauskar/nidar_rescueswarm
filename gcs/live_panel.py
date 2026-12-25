"""Reusable LiveTelemetryPanel shared by FLY and SINGLE FLIGHT pages.
Shows Large primary flight data, Normal telemetry, and all 9 required live items
with per-message staleness ('--' in grey when old/missing), colour+word+units,
and a folding details section so 2 drones + video + map fit cleanly at 1366x768."""
import time

from PyQt5.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from gcs import theme
from gcs import flight_logic as fl
from gcs import single_flight_logic as sfl


def _compass_cardinal(deg: float) -> str:
    dirs = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
    return dirs[int((float(deg) + 22.5) // 45) % 8]


class LiveTelemetryPanel(QFrame):
    """Unified live flight telemetry panel for one drone (used on FLY & SINGLE FLIGHT)."""

    def __init__(self, did: int, accent_hex: str = "info", collapsible: bool = True, parent=None):
        super().__init__(parent)
        self.did = did
        self.accent_hex = accent_hex
        self._collapsible = collapsible
        self._details_open = not collapsible
        self.setObjectName("LivePanel")
        theme.style(self, "card")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(7, 5, 7, 5)
        lay.setSpacing(3)

        # Header + Large KPI strip
        hdr_row = QHBoxLayout()
        hdr_row.setSpacing(6)
        self.lbl_title = QLabel(f"D{did}")
        theme.style(self.lbl_title, None, accent_hex, size="title")
        self.lbl_link = QLabel("NO LINK")
        theme.style(self.lbl_link, tone="muted")
        self.lbl_mode = QLabel("--")
        theme.style(self.lbl_mode, tone="text", size="value")
        self.lbl_armed = QLabel("--")
        theme.style(self.lbl_armed, tone="muted")
        self.lbl_air = QLabel("--")
        theme.style(self.lbl_air, tone="muted")
        for w in (self.lbl_title, self.lbl_mode, self.lbl_armed, self.lbl_air):
            hdr_row.addWidget(w)
        hdr_row.addStretch(1)
        hdr_row.addWidget(self.lbl_link)
        lay.addLayout(hdr_row)

        # Large numeric row: Height, Speed, Battery % & V
        big_row = QHBoxLayout()
        big_row.setSpacing(8)
        self.lbl_alt = QLabel("Alt: --")
        self.lbl_spd = QLabel("Spd: --")
        self.lbl_batt = QLabel("Batt: --")
        for lbl in (self.lbl_alt, self.lbl_spd, self.lbl_batt):
            theme.style(lbl, tone="text", size="value")
            big_row.addWidget(lbl, 1 if lbl is self.lbl_batt else 0)
        self.lbl_batt.setWordWrap(True)
        lay.addLayout(big_row)

        # Normal row (grid)
        ng = QGridLayout()
        ng.setHorizontalSpacing(8)
        ng.setVerticalSpacing(2)
        self.nvals = {}
        normal_keys = (
            ("hdg", "Hdg"), ("thr", "Thr"), ("gps", "GPS"),
            ("hdop_ekf", "HDOP/EKF"), ("rc", "RC"), ("flt", "Flight"),
            ("home", "Home"), ("left", "Left (est)"),
            ("vmin", "Volt/Min"), ("climb", "Climb"),
            ("fs", "Failsafe"), ("kits", "Kits/State"),
        )
        for idx, (k, title) in enumerate(normal_keys):
            r, c = idx // 2, (idx % 2) * 2
            kl = QLabel(f"{title}:")
            theme.style(kl, tone="muted")
            vl = QLabel("--")
            vl.setWordWrap(True)
            theme.style(vl, tone="muted")
            ng.addWidget(kl, r, c)
            ng.addWidget(vl, r, c + 1)
            self.nvals[k] = vl
        ng.setColumnStretch(1, 1)
        ng.setColumnStretch(3, 1)
        lay.addLayout(ng)

        # Folding Details section (Vib, Fence, Motors, Wind)
        self.btn_more = QPushButton("▶ Details (Vib, Fence, Motors, Wind)")
        theme.style(self.btn_more, kind="link")
        self.btn_more.clicked.connect(self._toggle_details)
        lay.addWidget(self.btn_more)

        self.details_box = QWidget()
        dl = QGridLayout(self.details_box)
        dl.setContentsMargins(2, 2, 2, 2)
        dl.setHorizontalSpacing(6)
        dl.setVerticalSpacing(2)
        self.dvals = {}
        for r, (k, title) in enumerate((
            ("vib", "Vibration"),
            ("fence", "Fence Side/Alt"),
            ("motors", "Motor Balance"),
            ("wind", "Wind (est)"),
        )):
            kl = QLabel(f"{title}:")
            theme.style(kl, tone="muted")
            vl = QLabel("--")
            vl.setWordWrap(True)
            theme.style(vl, tone="muted")
            dl.addWidget(kl, r, 0)
            dl.addWidget(vl, r, 1)
            self.dvals[k] = vl
        dl.setColumnStretch(1, 1)
        self.details_box.setVisible(self._details_open)
        lay.addWidget(self.details_box)
        if not collapsible:
            self.btn_more.setVisible(False)

    def set_drone(self, did: int):
        self.did = did
        self.lbl_title.setText(f"D{did}")

    def _toggle_details(self):
        self._details_open = not self._details_open
        self.details_box.setVisible(self._details_open)
        self.btn_more.setText(("▼ " if self._details_open else "▶ ") + "Details (Vib, Fence, Motors, Wind)")

    def _set_val(self, lbl: QLabel, text: str, status_word: str):
        if status_word in (fl.STATUS_WATCH, fl.STATUS_ACT) and status_word not in text:
            text = f"{status_word}: {text}"
        lbl.setText(text)
        good_word = status_word != fl.STATUS_GOOD or status_word in text
        theme.style(lbl, None, fl.STATUS_HEX.get(status_word, "muted") if good_word else "text")

    def update_from_hub(self, hub, did: int = None, *, cells: int = 6, kits_left=None,
                        fence_poly: list = None, cruise_speed_ms: float = 5.0, failsafe_active: dict = None):
        x = did or self.did
        now = time.monotonic()
        ss = hub.service_snapshot(x)
        tel = ss["telemetry"]
        params = ss.get("params") or {}
        msg_ts = ss.get("msg_ts") or {}
        link_ok = bool(tel.get("link_ok"))
        armed = bool(tel.get("armed"))

        # Link
        if link_ok:
            self.lbl_link.setText("GOOD: LINK OK")
            theme.style(self.lbl_link, tone="ready")
        else:
            self.lbl_link.setText("ACT NOW: NO LINK" if hub.get_conn_snapshot(x).get("connected_requested") else "NO DATA: --")
            theme.style(self.lbl_link, None, "blocked" if hub.get_conn_snapshot(x).get('connected_requested') else "muted")

        hb_ok = fl.is_msg_fresh(msg_ts, "heartbeat", now, link_ok)
        self.lbl_mode.setText(tel.get("mode") or "--" if hb_ok else "--")
        if hb_ok:
            self.lbl_armed.setText("ARMED" if armed else "DISARMED")
            theme.style(self.lbl_armed, None, "blocked" if armed else "ready")
        else:
            self.lbl_armed.setText("--")
            theme.style(self.lbl_armed, tone="muted")

        ls_ok = fl.is_msg_fresh(msg_ts, "landed_state", now, link_ok)
        ls = ss.get("landed_state")
        if ls_ok and ls in (1, 2, 3, 4):
            self.lbl_air.setText("ON GROUND" if ls == 1 else "IN AIR")
            theme.style(self.lbl_air, None, "muted" if ls == 1 else "info")
        elif hb_ok and not armed:
            self.lbl_air.setText("ON GROUND")
            theme.style(self.lbl_air, tone="muted")
        elif hb_ok and fl.is_msg_fresh(msg_ts, "position", now, link_ok) and tel.get("rel_alt_m") is not None:
            in_air = armed and float(tel["rel_alt_m"]) > 0.5
            self.lbl_air.setText("IN AIR" if in_air else "ON GROUND")
            theme.style(self.lbl_air, None, "info" if in_air else "muted")
        else:
            self.lbl_air.setText("--")
            theme.style(self.lbl_air, tone="muted")

        pos_ok = fl.is_msg_fresh(msg_ts, "position", now, link_ok)
        vfr_ok = fl.is_msg_fresh(msg_ts, "vfr_hud", now, link_ok)
        att_ok = fl.is_msg_fresh(msg_ts, "attitude", now, link_ok)
        gps_ok = fl.is_msg_fresh(msg_ts, "gps_raw", now, link_ok)
        ekf_ok = fl.is_msg_fresh(msg_ts, "ekf", now, link_ok)
        rc_ok = fl.is_msg_fresh(msg_ts, "rc", now, link_ok)
        batt_ok = fl.is_msg_fresh(msg_ts, "battery", now, link_ok)

        # Large Alt / Speed / Battery
        alt_v = tel.get("rel_alt_m")
        self.lbl_alt.setText(f"Alt: {alt_v:.1f} m" if (pos_ok and alt_v is not None) else "Alt: --")
        theme.style(self.lbl_alt, None, "text" if pos_ok else "muted", size="value")

        spd_v = tel.get("speed_h")
        self.lbl_spd.setText(f"Spd: {spd_v:.1f} m/s" if ((pos_ok or vfr_ok) and spd_v is not None) else "Spd: --")
        theme.style(self.lbl_spd, None, "text" if pos_ok or vfr_ok else "muted", size="value")

        batt_ev = fl.evaluate_battery_safety(
            voltage_v=tel.get("battery_v"), pct=tel.get("battery_pct"),
            cells=cells, armed=armed, min_voltage_v=ss.get("min_voltage_v"),
            batt_low_volt_param=params.get("BATT_LOW_VOLT"), batt_ok_fresh=batt_ok,
        )
        self.lbl_batt.setText(f"Batt: {batt_ev['detail']}")
        theme.style(self.lbl_batt, None, fl.STATUS_HEX.get(batt_ev['status'], "muted"), size="value")

        # Normal telemetry
        hdg = tel.get("heading_deg")
        if (att_ok or vfr_ok) and hdg is not None:
            self._set_val(self.nvals["hdg"], f"{hdg:03.0f}° {_compass_cardinal(hdg)}", fl.STATUS_GOOD)
        else:
            self._set_val(self.nvals["hdg"], "--", fl.STATUS_NODATA)

        thr = ss.get("throttle_pct")
        self._set_val(self.nvals["thr"], f"{thr}%" if (vfr_ok and thr is not None) else "--",
                      fl.STATUS_GOOD if (vfr_ok and thr is not None) else fl.STATUS_NODATA)

        if gps_ok:
            gf = tel.get("gps_fix") or "--"
            g_st = fl.STATUS_GOOD if gf.upper() in sfl.GOOD_GPS_FIXES else fl.STATUS_ACT
            self._set_val(self.nvals["gps"], "\n".join(x for x in (f"{gf}  {fl.gps_used_text(ss)}".strip(), fl.gps_sats_text(ss, now)) if x), g_st)
        else:
            self._set_val(self.nvals["gps"], "--", fl.STATUS_NODATA)

        hdop = ss.get("hdop")
        ev = max(float(ss.get("ekf_vel_var") or 0.0), float(ss.get("ekf_pos_var") or 0.0), float(ss.get("ekf_compass_var") or 0.0)) if ekf_ok else None
        h_str = f"{hdop:.1f}" if (gps_ok and hdop is not None) else "--"
        e_str = f"{ev:.2f}" if ekf_ok else "--"
        he_st = fl.STATUS_NODATA if (not gps_ok and not ekf_ok) else fl.STATUS_GOOD
        if gps_ok and hdop is not None and float(hdop) > (float(params.get("GPS_HDOP_GOOD") or 140.0) / 100.0):
            he_st = fl.STATUS_ACT
        if ekf_ok and ev >= float(params.get("FS_EKF_THRESH") or 0.8):
            he_st = fl.STATUS_ACT
        self._set_val(self.nvals["hdop_ekf"], f"{h_str} / {e_str}", he_st)

        chans = ss.get("rc_channels") or []
        rc_live = rc_ok and len(chans) >= 4 and all(800 <= int(c or 0) <= 2200 for c in chans[:4])
        self._set_val(self.nvals["rc"], "GOOD: OK" if rc_live else ("ACT NOW: NONE" if link_ok else "--"),
                      fl.STATUS_GOOD if rc_live else (fl.STATUS_ACT if link_ok else fl.STATUS_NODATA))

        flt_s = tel.get("flight_time_s")
        if flt_s is not None and hb_ok:
            fm, fs_t = divmod(int(flt_s), 60)
            self._set_val(self.nvals["flt"], f"{fm:02d}:{fs_t:02d}", fl.STATUS_GOOD)
        else:
            self._set_val(self.nvals["flt"], "--", fl.STATUS_NODATA)

        # Item 1: Distance & direction to home with arrow
        h_lat, h_lon = ss.get("home_lat"), ss.get("home_lon")
        d_lat, d_lon = tel.get("lat"), tel.get("lon")
        dist_home = 0.0
        if pos_ok and h_lat is not None and h_lon is not None and d_lat is not None and d_lon is not None:
            dist_home, brg, arr = fl.bearing_and_arrow(d_lat, d_lon, h_lat, h_lon)
            self._set_val(self.nvals["home"], f"{dist_home:.0f} m {arr} ({brg:03.0f}°)", fl.STATUS_GOOD)
        else:
            self._set_val(self.nvals["home"], "--", fl.STATUS_NODATA)

        # Item 2: Flight time left (estimate)
        air_s = float(flt_s or 0.0)
        est_s, est_lbl = fl.estimate_flight_time_left_s(
            armed=armed, had_flight=bool(tel.get("had_flight")), airborne_s=air_s,
            battery_v=tel.get("battery_v"), avg_current_a=ss.get("avg_current_a"),
            batt_pct=tel.get("battery_pct"), batt_capacity_mah=params.get("BATT_CAPACITY"),
            mah_used=ss.get("mah_used"), dist_home_m=dist_home, cruise_speed_ms=cruise_speed_ms,
            flight_elapsed_s=air_s,
        )
        self._set_val(
            self.nvals["left"], est_lbl,
            fl.STATUS_NODATA if est_s is None else (fl.STATUS_WATCH if est_s < 180.0 else fl.STATUS_GOOD),
        )

        # Item 3: Lowest voltage in flight + current
        self._set_val(self.nvals["vmin"], batt_ev["label"], batt_ev["status"])

        # Item 6: Climb / descent speed
        cl = tel.get("climb_rate")
        if (pos_ok or vfr_ok) and cl is not None:
            self._set_val(self.nvals["climb"], f"{cl:+.1f} m/s", fl.STATUS_GOOD)
        else:
            self._set_val(self.nvals["climb"], "--", fl.STATUS_NODATA)

        # Item 9: Failsafe status
        ctrl = hub.ctrl[x].label()
        if failsafe_active:
            self._set_val(self.nvals["fs"], f"ACT NOW: {failsafe_active['what']}", fl.STATUS_ACT)
        elif ss.get("fence_breach"):
            self._set_val(self.nvals["fs"], "ACT NOW: OUTSIDE FENCE", fl.STATUS_ACT)
        elif ctrl.startswith("FAILSAFE"):
            self._set_val(self.nvals["fs"], f"ACT NOW: {ctrl}", fl.STATUS_ACT)
        elif hb_ok:
            self._set_val(self.nvals["fs"], "GOOD: NONE", fl.STATUS_GOOD)
        else:
            self._set_val(self.nvals["fs"], "--", fl.STATUS_NODATA)

        k_s = f"Kits:{kits_left}" if kits_left is not None else "Kits:--"
        self._set_val(self.nvals["kits"], f"{k_s} | {tel.get('mission_status') or '--'}",
                      fl.STATUS_GOOD if hb_ok else fl.STATUS_NODATA)

        # Details (Items 4, 5, 7, 8)
        vib_ev = fl.evaluate_vibration(ss.get("vibration"), ss.get("baseline_clips"),
                                       fl.is_msg_fresh(msg_ts, "vibration", now, link_ok))
        self._set_val(self.dvals["vib"], vib_ev["text"], vib_ev["status"])

        side_m, alt_left = fl.compute_fence_clearances(d_lat, d_lon, alt_v, h_lat, h_lon, params, fence_poly)
        if not pos_ok or (side_m is None and alt_left is None):
            self._set_val(self.dvals["fence"], "--", fl.STATUS_NODATA)
        else:
            s_t = f"Side {side_m:.1f} m" if side_m is not None else "Side --"
            a_t = f"AltLeft {alt_left:.1f} m" if alt_left is not None else "AltLeft --"
            f_st = fl.STATUS_GOOD
            if (side_m is not None and side_m < 3.0) or (alt_left is not None and alt_left < 3.0):
                f_st = fl.STATUS_ACT
            elif (side_m is not None and side_m < 6.0) or (alt_left is not None and alt_left < 6.0):
                f_st = fl.STATUS_WATCH
            self._set_val(self.dvals["fence"], f"{f_st}: {s_t} | {a_t}", f_st)

        mchs = fl.find_motor_channels(params)
        mb_ev = fl.evaluate_motor_balance(
            ss.get("servo_outputs"), mchs, ss.get("avg_motor_spread_us"),
            float(ss.get("imbalance_dur_s") or 0.0),
            fl.is_msg_fresh(msg_ts, "servo", now, link_ok),
        )
        self._set_val(self.dvals["motors"], mb_ev["text"], mb_ev["status"])

        wind_ok = fl.is_msg_fresh(msg_ts, "wind", now, link_ok)
        ws, wd = ss.get("wind_speed_ms"), ss.get("wind_dir_deg")
        if wind_ok and ws is not None and wd is not None:
            self._set_val(self.dvals["wind"], f"{ws:.1f} m/s {_compass_cardinal(wd)} ({wd:.0f}°) estimate", fl.STATUS_GOOD)
        elif link_ok:
            self._set_val(self.dvals["wind"], "not available", fl.STATUS_NODATA)
        else:
            self._set_val(self.dvals["wind"], "--", fl.STATUS_NODATA)
