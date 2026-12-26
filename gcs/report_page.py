"""REPORT page for NIDAR GCS: live and final mission report reusing control_centre.py helpers.

Always reconciles kits from repeated status (k=), DELIVERED survivors, and live KIT events
via control_centre.reconcile_kits(). Missed drop times display 'time not received'.
"""
import json
import os
import subprocess
import sys
import threading
import time

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from gcs import flight_log
from gcs import mission_record as mr
from gcs import motor_test as mt
from gcs import theme
import control_centre as cc

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AUTO_WAIT_S = 5.0       # after the last landing, so that the last log lines are in the files


def build_report_data(s1: dict, s2: dict, surv_rows: list, kit_events: list, first_takeoff_wall, extra: dict = None):
    """extra: areas {drone: ha}, search_pct {drone: %} and events (rows of MissionRecord)."""
    extra = extra or {}
    areas, pcts, events = extra.get("areas") or {}, extra.get("search_pct") or {}, extra.get("events") or []
    known = [(areas[d], pcts[d]) for d in (1, 2) if areas.get(d) and pcts.get(d) is not None]
    planned = sum(a for a in areas.values() if a)
    searched_pct = round(sum(a * p for a, p in known) / planned, 1) if known else None
    # G2: Wall clock ONLY for mission timer and reports (matches ts_utc / onboard time.time())
    now = time.time()
    d1_kits, d1_entries = cc.reconcile_kits(1, s1, surv_rows, kit_events)
    d2_kits, d2_entries = cc.reconcile_kits(2, s2, surv_rows, kit_events)
    kits_by_drone = {1: d1_kits or 0, 2: d2_kits or 0}
    all_kits = d1_entries + d2_entries

    end_candidates = [s["finished_at"] for s in (s1, s2) if s["finished_at"] is not None]
    end_t = max(end_candidates) if end_candidates else now
    total_s = max(0.0, end_t - first_takeoff_wall) if first_takeoff_wall else 0.0

    def drone_summary(did: int, snap: dict):
        ft = (snap["finished_at"] or now) - snap["took_off_at"] if snap["took_off_at"] else None
        return {
            "drone": f"D{did}",
            "status": snap["mission_status"],
            "flight_time_s": round(ft, 1) if ft is not None else None,
            "max_alt_m": round(snap["max_alt_m"], 1) if snap["max_alt_m"] is not None else None,
            "plan_ok": snap["plan_ok"],
            "bays_closed": snap["bays_closed"],
            "area_ha": round(areas[did], 2) if areas.get(did) else None,
            "searched_pct": round(pcts[did], 1) if pcts.get(did) is not None else None,
            "min_battery_pct": snap["min_battery_pct"],
            "kits_dropped": kits_by_drone[did],
            "survivors_listed": sum(1 for r in surv_rows if r["drone_id"] == did),
        }

    ds1, ds2 = drone_summary(1, s1), drone_summary(2, s2)
    report = {
        "generated_utc": cc.utc_iso(),
        "total_time_s": round(total_s, 1),
        "within_15m_bonus": total_s <= 15 * 60,
        "within_30m_limit": total_s <= 30 * 60,
        "total_kits_dropped": len(all_kits),
        "people_found": cc.count_people(surv_rows),
        "drones": [ds1, ds2],
        "survivors": surv_rows,
        "kits_delivered": all_kits,
        "planned_area_ha": round(planned, 2) if planned else None,
        "searched_pct": searched_pct,
        "manual_interventions": sum(1 for e in events if e["kind"] == mr.MANUAL),
        "failsafe_events": sum(1 for e in events if e["kind"] == mr.FAILSAFE),
        "abort_events": sum(1 for e in events if e["kind"] == mr.ABORT),
        "link_losses": sum(1 for e in events if e["kind"] == mr.LINK_LOST),
        "events": events,
    }

    lines = [
        "=== NIDAR FINAL MISSION REPORT ===",
        f"Generated (UTC): {report['generated_utc']}",
        f"Total time (first take-off to last finish): {cc.fmt_hms(total_s)}",
        f"15 min bonus: {'YES' if report['within_15m_bonus'] else 'NO'} | "
        f"30 min limit: {'OK' if report['within_30m_limit'] else 'EXCEEDED'}",
        f"Area searched: {cc.fmt_num(searched_pct, '.0f', '%')} of {cc.fmt_num(report['planned_area_ha'], '.2f', ' ha')} "
        "(from the search waypoints reached)",
        f"Manual interventions: {report['manual_interventions']} | Failsafes: {report['failsafe_events']} | "
        f"Aborts / recalls: {report['abort_events']} | Link losses: {report['link_losses']}",
        "",
        "--- PER-DRONE SUMMARY ---",
    ]
    for ds in (ds1, ds2):
        ft_str = cc.fmt_hms(ds["flight_time_s"]) if ds["flight_time_s"] is not None else "--"
        lines.append(
            f"{ds['drone']}: status={ds['status'] or '--'}, flight={ft_str}, "
            f"max_alt={cc.fmt_num(ds['max_alt_m'], '.1f', ' m')}, "
            f"min_batt={cc.fmt_num(ds['min_battery_pct'], 'd', '%')}, "
            f"area={cc.fmt_num(ds['area_ha'], '.2f', ' ha')}, searched={cc.fmt_num(ds['searched_pct'], '.0f', '%')}, "
            f"survivors={ds['survivors_listed']}, kits={ds['kits_dropped']}"
        )
    lines += ["", f"--- SURVIVORS: {cc.people_text(surv_rows)} ---"]
    for r in surv_rows:
        dup = f"  [DUP? {', '.join(r['dup_with'])}]" if r["dup_with"] else ""
        lines.append(f"  {r['label']:6s}  {r['lat']:.6f}, {r['lon']:.6f}  {cc.served_text(r)}  {r['status']}{dup}")
    lines += ["", f"--- KITS DELIVERED ({len(all_kits)}) ---"]
    for k in all_kits:
        ktag = f"D{k['drone_id']} kit #{k['kit_num']}" if k.get("kit_num") is not None else f"D{k['drone_id']} kit"
        lines.append(f"  {ktag} -> {k['label']} ({k['time_text']})")
    lines += ["", f"--- MANUAL INTERVENTIONS, FAILSAFES, ABORTS, LINK LOSSES ({len(events)}) ---"]
    lines += [f"  {e['ts_utc']}  {_who(e['drone'])}  {e['kind']}: {e['what']}" for e in events]
    report["flights"] = extra.get("flights") or []
    lines += ["", "--- FLIGHTS, FROM ARM TO DISARM (values received by the GCS) ---"] + (
        flight_log.report_lines(report["flights"]) or ["  none recorded"])
    tests = extra.get("motor_tests") or {}
    report["motor_tests"] = [t for t in tests.values() if t]
    lines += ["", "--- MOTOR TESTS (BENCH, NO PROPELLERS) ---"] + (mt.report_lines(tests) or ["  none saved"])
    return report, "\n".join(lines) + "\n"


def _who(did) -> str:
    return f"D{did}" if did else "D1+D2"


class ReportPage(QWidget):
    """Live + final report page. It saves by itself after every landing, when no drone is armed."""
    pdf_done = pyqtSignal(bool, str)

    def __init__(self, logger: cc.SessionLogger, event_cb=None, parent=None):
        super().__init__(parent)
        self.logger = logger
        self.event_cb = event_cb
        self.saved_path = None
        self._auto_saved = False
        self._last_snapshot = None
        self._seen_flights, self._landed_at = None, None     # flights already reported; when a new one ended
        self._pdf_busy, self._pdf_again = False, None
        self.pdf_done.connect(self._on_pdf_done)
        self._shown_events = []
        self._shown_motors = []
        self._shown_flights = []
        self._build_ui()

    def _build_ui(self):
        root = theme.scroll_layout(self)

        # Header + Save button
        bar = QFrame()
        theme.style(bar, "card")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(12, 8, 12, 8)
        bl.setSpacing(12)

        self.lbl_summary = QLabel("MISSION SUMMARY  —  No flight recorded yet")
        theme.style(self.lbl_summary, tone="text")
        bl.addWidget(self.lbl_summary, stretch=1)

        self.lbl_saved = QLabel("Not saved yet")
        theme.style(self.lbl_saved, tone="muted")
        bl.addWidget(self.lbl_saved)

        self.btn_save = QPushButton("SAVE REPORT")
        theme.style(self.btn_save, "button", "info")
        self.btn_save.clicked.connect(self.save_now)
        bl.addWidget(self.btn_save)
        root.addWidget(bar)

        # Per-drone summary table
        d_hdr = QLabel("PER-DRONE FLIGHT SUMMARY")
        theme.style(d_hdr, tone="info")
        root.addWidget(d_hdr)
        self.drone_table = self._make_table(
            ["DRONE", "STATUS", "FLIGHT TIME", "MAX ALT", "MIN BATT", "PLAN OK", "BAYS CLOSED", "AREA", "SEARCHED", "SURVIVORS", "KITS"]
        )
        self.drone_table.setRowCount(2)
        self.drone_table.setFixedHeight(120)
        root.addWidget(self.drone_table)

        # Survivors + Kits side by side
        mid = QHBoxLayout()
        mid.setSpacing(10)

        sc = QVBoxLayout()
        sh = QLabel("SURVIVORS")
        theme.style(sh, tone="check")
        sc.addWidget(sh)
        self.surv_table = self._make_table(["ID", "DRONE", "STATUS", "LAT, LON", "DUP?"])
        sc.addWidget(self.surv_table)
        mid.addLayout(sc, stretch=54)

        kc = QVBoxLayout()
        kh = QLabel("KITS DELIVERED (reconciled)")
        theme.style(kh, tone="hold")
        kc.addWidget(kh)
        self.kit_table = self._make_table(["DRONE", "KIT #", "SURVIVOR", "DROP TIME (UTC)"])
        kc.addWidget(self.kit_table)
        mid.addLayout(kc, stretch=46)
        root.addLayout(mid, stretch=1)

        eh = QLabel("MANUAL INTERVENTIONS, FAILSAFES, ABORTS AND LINK LOSSES")
        theme.style(eh, tone="info")
        root.addWidget(eh)
        self.event_table = self._make_table(["TIME (UTC)", "DRONE", "TYPE", "WHAT"])
        self.event_table.setMinimumHeight(120)
        root.addWidget(self.event_table, stretch=1)

        fh = QLabel("FLIGHTS, FROM ARM TO DISARM (last 20)")
        theme.style(fh, tone="info")
        root.addWidget(fh)
        self.flight_table = self._make_table(["DRONE", "START", "TIME", "HIGHEST", "LOWEST V", "HIGHEST A", "MODES", "END AND WARNINGS"])
        self.flight_table.setMinimumHeight(190)
        root.addWidget(self.flight_table)

        mh = QLabel("MOTOR TESTS (BENCH, NO PROPELLERS)")
        theme.style(mh, tone="info")
        root.addWidget(mh)
        self.motor_table = self._make_table(["DRONE", "DATE", "MOTOR", "RESULT", "CURRENT", "VIBRATION", "SETTING", "NOTE"])
        self.motor_table.setMinimumHeight(190)
        root.addWidget(self.motor_table)

    @staticmethod
    def _make_table(headers: list) -> QTableWidget:
        tbl = QTableWidget(0, len(headers))
        tbl.setHorizontalHeaderLabels(headers)
        tbl.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        tbl.horizontalHeader().setStretchLastSection(True)
        tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        tbl.setSelectionBehavior(QTableWidget.SelectRows)
        tbl.verticalHeader().setVisible(False)
        return tbl

    def reset_for_new_flight(self):
        """G6: Reset report auto-save state when a new flight starts."""
        self.saved_path = None
        self._auto_saved = False
        self.lbl_saved.setText("Not saved yet")
        theme.style(self.lbl_saved, tone="muted")

    def refresh_ui(self, s1: dict, s2: dict, surv_rows: list, kit_events: list,
                   first_takeoff_wall, mission_started_wall=None, mission_stopped_wall=None, extra: dict = None):
        self._last_snapshot = (s1, s2, surv_rows, kit_events, first_takeoff_wall, extra)
        report, _text = build_report_data(*self._last_snapshot)
        if mission_started_wall is not None:
            end_w = mission_stopped_wall if mission_stopped_wall is not None else time.time()
            m_el = max(0.0, end_w - mission_started_wall)
            mm, ss = divmod(int(m_el), 60)
            to_s = "--:--"
            if first_takeoff_wall is not None:
                tm, ts = divmod(int(max(0.0, end_w - first_takeoff_wall)), 60)
                to_s = f"{tm:02d}:{ts:02d}"
            report["mission_elapsed_s"] = round(m_el, 1)
            self.lbl_summary.setText(
                f"Mission (from START): {mm:02d}:{ss:02d}  |  From First Take-Off: {to_s}  |  "
                f"Survivors: {report.get('survivors_total', 0)}  |  Kits: {report.get('kits_total', 0)}"
            )

        if first_takeoff_wall is not None:
            bonus = "YES" if report["within_15m_bonus"] else "NO"
            lim = "OK" if report["within_30m_limit"] else "EXCEEDED"
            self.lbl_summary.setText(
                f"TOTAL TIME: {cc.fmt_hms(report['total_time_s'])}   |   "
                f"15m bonus: {bonus}   |   30m limit: {lim}   |   "
                f"SURVIVORS: {cc.people_text(surv_rows)}   |   KITS: {report['total_kits_dropped']}"
            )
        else:
            self.lbl_summary.setText(
                f"NO FLIGHT RECORDED YET   |   SURVIVORS: {cc.people_text(surv_rows)}   |   KITS: {report['total_kits_dropped']}"
            )

        for row, ds in enumerate(report["drones"]):
            vals = [
                ds["drone"],
                ds["status"] or "--",
                cc.fmt_hms(ds["flight_time_s"]) if ds["flight_time_s"] is not None else "--",
                cc.fmt_num(ds["max_alt_m"], ".1f", " m"),
                cc.fmt_num(ds["min_battery_pct"], "d", "%"),
                "--" if ds["plan_ok"] is None else ("YES" if ds["plan_ok"] else "NO"),
                "--" if ds["bays_closed"] is None else ("YES" if ds["bays_closed"] else "NO"),
                cc.fmt_num(ds["area_ha"], ".2f", " ha"),
                cc.fmt_num(ds["searched_pct"], ".0f", "%"),
                str(ds["survivors_listed"]),
                str(ds["kits_dropped"]),
            ]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c == 0:
                    it.setForeground(QColor(theme.INFO))
                    it.setFont(QFont("DejaVu Sans", 11, QFont.Bold))
                self.drone_table.setItem(row, c, it)

        self.surv_table.setRowCount(len(surv_rows))
        for row, r in enumerate(surv_rows):
            col = QColor(cc.SURV_COLORS.get(r["status"], theme.TEXT))
            vals = [
                r["label"],
                cc.served_text(r),
                r["status"],
                f"{r['lat']:.6f}, {r['lon']:.6f}",
                ", ".join(r["dup_with"]) if r["dup_with"] else "",
            ]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c in (0, 2):
                    it.setForeground(col)
                    it.setFont(QFont("DejaVu Sans", 11, QFont.Bold))
                self.surv_table.setItem(row, c, it)

        kits = report["kits_delivered"]
        self.kit_table.setRowCount(len(kits))
        for row, k in enumerate(kits):
            vals = [
                f"D{k['drone_id']}",
                f"#{k['kit_num']}" if k.get("kit_num") is not None else "--",
                k["label"],
                k["time_text"],
            ]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c == 3 and v == "time not received":
                    it.setForeground(QColor(theme.CHECK))
                self.kit_table.setItem(row, c, it)

        self.lbl_summary.setText(self.lbl_summary.text() + f"   |   SEARCHED: {cc.fmt_num(report['searched_pct'], '.0f', '%')}"
                                 f"   |   MANUAL: {report['manual_interventions']}")
        if self.event_table.rowCount() != len(report["events"]) or report["events"] != self._shown_events:
            self._shown_events = report["events"]
            self.event_table.setRowCount(len(report["events"]))
            for row, e in enumerate(report["events"]):
                for c, v in enumerate((e["ts_utc"][11:19], _who(e["drone"]), e["kind"], e["what"])):
                    it = QTableWidgetItem(v)
                    if c == 2:
                        it.setForeground(QColor(theme.BLOCKED if e["kind"] == mr.MANUAL else theme.CHECK))
                    self.event_table.setItem(row, c, it)

        rows = flight_log.table_rows((extra or {}).get("flights"))
        if rows != self._shown_flights:
            self._shown_flights = rows
            self.flight_table.setRowCount(len(rows))
            for row, vals in enumerate(rows):
                for c, v in enumerate(vals):
                    it = QTableWidgetItem(v)
                    it.setToolTip(v)
                    if c == 7 and not v.startswith(("DISARMED", "STILL ARMED")):
                        it.setForeground(QColor(theme.BLOCKED))
                    elif c == 7 and ";" in v:
                        it.setForeground(QColor(theme.CHECK))
                    self.flight_table.setItem(row, c, it)

        rows = mt.report_rows((extra or {}).get("motor_tests"))
        if rows != self._shown_motors:
            self._shown_motors = rows
            self.motor_table.setRowCount(len(rows))
            for row, (*vals, note, setting) in enumerate(rows):
                for c, v in enumerate(vals + [setting, note]):
                    it = QTableWidgetItem(v)
                    if c == 3:
                        it.setForeground(QColor({mt.OK: theme.READY, mt.NOT_OK: theme.BLOCKED}.get(v, theme.CHECK)))
                    elif c == 7 and "hint:" in v:
                        it.setForeground(QColor(theme.CHECK))
                    self.motor_table.setItem(row, c, it)

        self._auto_report((extra or {}).get("flights") or [])

        # Auto-save once both drones finish (actually landed/disarmed) after flying
        d1_fin = s1.get("mission_status") in ("LANDED", "ABORTED, LANDED") or (
            s1.get("had_flight") and s1.get("armed") is False and s1.get("finished_at") is not None
        )
        d2_fin = s2.get("mission_status") in ("LANDED", "ABORTED, LANDED") or (
            s2.get("had_flight") and s2.get("armed") is False and s2.get("finished_at") is not None
        )
        if (
            not self._auto_saved
            and s1.get("had_flight")
            and s2.get("had_flight")
            and d1_fin
            and d2_fin
        ):
            self._auto_saved = True
            self.save_now()

    def _auto_report(self, flights: list):
        """One drone is enough: report after a landing, but never while a drone is armed."""
        ended = {f["file"] for f in flights if f["ended"]}
        if self._seen_flights is None:
            self._seen_flights = ended              # flights from before this GCS was started
        new = {f["file"] for f in flights if f["ended"] and f["took_off"]} - self._seen_flights
        self._seen_flights |= ended
        now = time.monotonic()
        if new:
            self._landed_at = now
        if any(not f["ended"] for f in flights):
            return
        if self._landed_at is not None and now - self._landed_at >= AUTO_WAIT_S:
            self._landed_at = None
            self.save_now(auto=True)

    def save_now(self, _checked=False, auto=False):
        if self._last_snapshot is None:
            return None
        report, text = build_report_data(*self._last_snapshot)
        try:
            path = self.logger.save_final_report(report, text)
        except OSError as e:
            self._show_saved(f"REPORT NOT SAVED: {e}", "blocked")
            return None
        self.saved_path = path
        self._show_saved("Making the PDF...", "info", str(path))
        if self.event_cb:
            self.event_cb("REPORT", f"Final report saved to {path}")
        self._make_pdf(auto)
        return path

    def _show_saved(self, text: str, tone: str, tip: str = ""):
        self.lbl_saved.setText(text)
        self.lbl_saved.setToolTip(tip or text)
        theme.style(self.lbl_saved, tone=tone)

    def _make_pdf(self, auto: bool):
        """In its own low-priority process: it can never slow down the radio, the video or the pages."""
        if self._pdf_busy:
            self._pdf_again = auto if self._pdf_again is None else (self._pdf_again and auto)
            return
        self._pdf_busy = True
        cmd = ["nice", "-n", "15", sys.executable, "-m", "gcs.flight_report", os.path.abspath(str(self.logger.dir))]
        if auto:
            cmd.append("--keep-sim")                # simulator runs do not fill the Downloads folder

        def work():
            try:
                res = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=180)
                out = json.loads((res.stdout.strip().splitlines() or ["{}"])[-1])
                if out.get("error"):
                    ok, msg = False, "NO PDF: this GCS session has no flight (no arming was recorded)"
                elif not out.get("path"):
                    ok, msg = False, "PDF FAILED: " + ((res.stderr.strip().splitlines() or ["no answer"])[-1])
                elif out.get("copy_error"):
                    ok, msg = False, f"PDF is only in {out['path']} (not copied to Downloads: {out['copy_error']})"
                else:
                    ok, msg = True, f"PDF of {out['day']} saved in {out['path']}"
            except Exception as e:                  # shown to the operator, never raised in the GCS
                ok, msg = False, f"PDF FAILED: {e}"
            try:
                self.pdf_done.emit(ok, msg)
            except RuntimeError:
                pass                                # the window was closed meanwhile
        threading.Thread(target=work, daemon=True, name="FlightReportPDF").start()

    def _on_pdf_done(self, ok: bool, msg: str):
        self._pdf_busy = False
        folder, name = os.path.split(msg.partition(" saved in ")[2])
        short = f"PDF SAVED in {os.path.basename(folder)}: {name}" if ok else msg[:90]
        self._show_saved(short, "ready" if ok else "check", msg)     # the whole path is in the tooltip
        if self.event_cb:
            self.event_cb("REPORT", msg)
        if self._pdf_again is not None:
            again, self._pdf_again = self._pdf_again, None
            self._make_pdf(again)
