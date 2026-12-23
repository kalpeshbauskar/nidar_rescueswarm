#!/usr/bin/env python3
"""Standalone launcher for the NIDAR GCS Plan and Check pages (no ROS needed).

  python3 gcs/main.py
"""
import argparse
import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

if os.environ.get("QT_QPA_PLATFORM") is None and os.environ.get("DISPLAY"):
    os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
_QT_PLUGIN_DIR = "/usr/lib/x86_64-linux-gnu/qt5/plugins"
if os.path.isdir(_QT_PLUGIN_DIR):
    os.environ.setdefault("QT_QPA_PLATFORM_PLUGIN_PATH", _QT_PLUGIN_DIR)
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
os.environ.setdefault("LIBGL_DRI3_DISABLE", "1")

from PyQt5.QtWidgets import QApplication, QMainWindow, QTabWidget

from gcs.check_page import CheckPage
from gcs.plan_page import PlanPage


class GcsMainWindow(QMainWindow):
    def __init__(self, out_dir: str, port1: str, port2: str):
        super().__init__()
        self.setWindowTitle("NIDAR Ground Station // Plan & Check")
        self.resize(1380, 860)
        self.setMinimumSize(1024, 680)
        self.setStyleSheet("""
            QMainWindow { background-color: #0b101b; }
            QLabel { color: #e2e8f0; font-family: 'DejaVu Sans', 'Ubuntu', sans-serif; }
            QTabWidget::pane { border: 1px solid #1f2937; background-color: #0b101b; }
            QTabBar::tab {
                background-color: #111827; color: #94a3b8;
                padding: 9px 26px; font-weight: bold; font-size: 12px;
                border: 1px solid #1f2937; border-bottom: none; margin-right: 3px;
            }
            QTabBar::tab:selected { background-color: #0284c7; color: #ffffff; }
        """)

        self.tabs = QTabWidget()
        self.plan_page = PlanPage(out_dir=out_dir, port1=port1, port2=port2)
        self.check_page = CheckPage(port1=port1, port2=port2)

        # Keep Check page planned reference in sync with Plan page settings
        self.plan_page.plans_updated.connect(
            lambda _plans, _infos, s: self.check_page.set_plan_targets(s.alt1, s.alt2, s.speed)
        )
        # Keep Plan page and Check page ports consistent when user switches tabs?
        # Do not auto-connect to drones until operator clicks CONNECT.

        self.tabs.addTab(self.plan_page, "PLAN")
        self.tabs.addTab(self.check_page, "CHECK")
        self.setCentralWidget(self.tabs)

    def closeEvent(self, event):
        self.check_page.shutdown()
        event.accept()


def main():
    ap = argparse.ArgumentParser(description="NIDAR Ground Station — Plan & Check")
    ap.add_argument("--out", default="~/sim_test", help="directory to save generated plans")
    ap.add_argument("--drone1", default="udpin:127.0.0.1:14600")
    ap.add_argument("--drone2", default="udpin:127.0.0.1:14610")
    a = ap.parse_args()

    app = QApplication(sys.argv)
    win = GcsMainWindow(os.path.expanduser(a.out), a.drone1, a.drone2)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
