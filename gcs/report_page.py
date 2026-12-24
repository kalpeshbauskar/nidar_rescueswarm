"""REPORT page for NIDAR GCS: live and final mission report reusing control_centre.py helpers.

Always reconciles kits from repeated status (k=), DELIVERED survivors, and live KIT events
via control_centre.reconcile_kits(). Missed drop times display 'time not received'.
"""
import time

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

import control_centre as cc


def build_report_data(s1: dict, s2: dict, surv_rows: list, kit_events: list, first_takeoff_wall):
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
        "drones": [ds1, ds2],
        "survivors": surv_rows,
        "kits_delivered": all_kits,
    }

    lines = [
        "=== NIDAR FINAL MISSION REPORT ===",
        f"Generated (UTC): {report['generated_utc']}",
        f"Total time (first take-off to last finish): {cc.fmt_hms(total_s)}",
        f"15 min bonus: {'YES' if report['within_15m_bonus'] else 'NO'} | "
        f"30 min limit: {'OK' if report['within_30m_limit'] else 'EXCEEDED'}",
        "",
        "--- PER-DRONE SUMMARY ---",
    ]
    for ds in (ds1, ds2):
        ft_str = cc.fmt_hms(ds["flight_time_s"]) if ds["flight_time_s"] is not None else "--"
        lines.append(
            f"{ds['drone']}: status={ds['status'] or '--'}, flight={ft_str}, "
            f"max_alt={cc.fmt_num(ds['max_alt_m'], '.1f', ' m')}, "
            f"min_batt={cc.fmt_num(ds['min_battery_pct'], 'd', '%')}, "
            f"survivors={ds['survivors_listed']}, kits={ds['kits_dropped']}"
        )
    lines += ["", f"--- SURVIVORS ({len(surv_rows)}) ---"]
    for r in surv_rows:
        dup = f"  [DUP? {', '.join(r['dup_with'])}]" if r["dup_with"] else ""
        lines.append(f"  {r['label']:6s}  {r['lat']:.6f}, {r['lon']:.6f}  {r['drone']}  {r['status']}{dup}")
    lines += ["", f"--- KITS DELIVERED ({len(all_kits)}) ---"]
    for k in all_kits:
        ktag = f"D{k['drone_id']} kit #{k['kit_num']}" if k.get("kit_num") is not None else f"D{k['drone_id']} kit"
        lines.append(f"  {ktag} -> {k['label']} ({k['time_text']})")
    return report, "\n".join(lines) + "\n"


class ReportPage(QWidget):
    """Read-only live + final report page with automatic save when both drones finish."""

    def __init__(self, logger: cc.SessionLogger, event_cb=None, parent=None):
        super().__init__(parent)
        self.logger = logger
        self.event_cb = event_cb
        self.saved_path = None
        self._auto_saved = False
        self._last_snapshot = None
        self._build_ui()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        # Header + Save button
        bar = QFrame()
        bar.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(12, 8, 12, 8)
        bl.setSpacing(12)

        self.lbl_summary = QLabel("MISSION SUMMARY  —  No flight recorded yet")
        self.lbl_summary.setStyleSheet(
            "color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 12px; font-weight: bold;"
        )
        bl.addWidget(self.lbl_summary, stretch=1)

        self.lbl_saved = QLabel("Not saved yet")
        self.lbl_saved.setStyleSheet("color: #64748b; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        bl.addWidget(self.lbl_saved)

        self.btn_save = QPushButton("SAVE REPORT")
        self.btn_save.setStyleSheet(
            "QPushButton { background-color: #0284c7; color: #ffffff; border-radius: 5px; "
            "padding: 6px 14px; font-weight: bold; font-size: 11px; }"
            "QPushButton:hover { background-color: #0ea5e9; }"
        )
        self.btn_save.clicked.connect(self.save_now)
        bl.addWidget(self.btn_save)
        root.addWidget(bar)

        # Per-drone summary table
        d_hdr = QLabel("PER-DRONE FLIGHT SUMMARY")
        d_hdr.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 11px;")
        root.addWidget(d_hdr)
        self.drone_table = self._make_table(
            ["DRONE", "STATUS", "FLIGHT TIME", "MAX ALT", "MIN BATT", "PLAN OK", "BAYS CLOSED", "SURVIVORS", "KITS"]
        )
        self.drone_table.setRowCount(2)
        self.drone_table.setFixedHeight(92)
        root.addWidget(self.drone_table)

        # Survivors + Kits side by side
        mid = QHBoxLayout()
        mid.setSpacing(10)

        sc = QVBoxLayout()
        sh = QLabel("SURVIVORS")
        sh.setStyleSheet("color: #f59e0b; font-weight: bold; font-size: 11px;")
        sc.addWidget(sh)
        self.surv_table = self._make_table(["ID", "DRONE", "STATUS", "LAT, LON", "DUP?"])
        sc.addWidget(self.surv_table)
        mid.addLayout(sc, stretch=54)

        kc = QVBoxLayout()
        kh = QLabel("KITS DELIVERED (reconciled)")
        kh.setStyleSheet("color: #a78bfa; font-weight: bold; font-size: 11px;")
        kc.addWidget(kh)
        self.kit_table = self._make_table(["DRONE", "KIT #", "SURVIVOR", "DROP TIME (UTC)"])
        kc.addWidget(self.kit_table)
        mid.addLayout(kc, stretch=46)
        root.addLayout(mid, stretch=1)

    @staticmethod
    def _make_table(headers: list) -> QTableWidget:
        tbl = QTableWidget(0, len(headers))
        tbl.setHorizontalHeaderLabels(headers)
        tbl.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        tbl.horizontalHeader().setStretchLastSection(True)
        tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        tbl.setSelectionBehavior(QTableWidget.SelectRows)
        tbl.verticalHeader().setVisible(False)
        tbl.setStyleSheet(
            "QTableWidget { background-color: #090d16; color: #e2e8f0; border: 1px solid #1f2937; "
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; gridline-color: #1e293b; }"
            "QHeaderView::section { background-color: #1e293b; color: #94a3b8; font-weight: bold; "
            "font-size: 10px; border: 1px solid #0f172a; padding: 4px; }"
        )
        return tbl

    def reset_for_new_flight(self):
        """G6: Reset report auto-save state when a new flight starts."""
        self.saved_path = None
        self._auto_saved = False
        self.lbl_saved.setText("Not saved yet")
        self.lbl_saved.setStyleSheet("color: #64748b; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")

    def refresh_ui(self, s1: dict, s2: dict, surv_rows: list, kit_events: list,
                   first_takeoff_wall, mission_started_wall=None, mission_stopped_wall=None):
        self._last_snapshot = (s1, s2, surv_rows, kit_events, first_takeoff_wall)
        report, _text = build_report_data(s1, s2, surv_rows, kit_events, first_takeoff_wall)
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
                f"SURVIVORS: {len(surv_rows)}   |   KITS: {report['total_kits_dropped']}"
            )
        else:
            self.lbl_summary.setText(
                f"NO FLIGHT RECORDED YET   |   SURVIVORS: {len(surv_rows)}   |   KITS: {report['total_kits_dropped']}"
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
                str(ds["survivors_listed"]),
                str(ds["kits_dropped"]),
            ]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c == 0:
                    it.setForeground(QColor("#38bdf8" if row == 0 else "#34d399"))
                    it.setFont(QFont("DejaVu Sans Mono", 10, QFont.Bold))
                self.drone_table.setItem(row, c, it)

        self.surv_table.setRowCount(len(surv_rows))
        for row, r in enumerate(surv_rows):
            col = QColor(cc.SURV_COLORS.get(r["status"], "#e2e8f0"))
            vals = [
                r["label"],
                r["drone"],
                r["status"],
                f"{r['lat']:.6f}, {r['lon']:.6f}",
                ", ".join(r["dup_with"]) if r["dup_with"] else "",
            ]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c in (0, 2):
                    it.setForeground(col)
                    it.setFont(QFont("DejaVu Sans Mono", 10, QFont.Bold))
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
                    it.setForeground(QColor("#fbbf24"))
                self.kit_table.setItem(row, c, it)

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

    def save_now(self):
        if self._last_snapshot is None:
            return None
        s1, s2, surv_rows, kit_events, first_takeoff_mono = self._last_snapshot
        report, text = build_report_data(s1, s2, surv_rows, kit_events, first_takeoff_mono)
        path = self.logger.save_final_report(report, text)
        self.saved_path = path
        self.lbl_saved.setText(f"Saved: {path}")
        self.lbl_saved.setStyleSheet(
            "color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
        )
        if self.event_cb:
            self.event_cb("REPORT", f"Final report saved to {path}")
        return path
