"""The one place for colours, text sizes and widget styles of the ground station.

apply(app) styles the whole QApplication, popups included. Pages never write style sheets: they only say WHAT a widget
is with style(widget, kind, tone, size), and the rules below decide how it looks."""
import os

from PyQt5.QtCore import QCoreApplication, QEvent
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import QFrame, QScrollArea, QSizePolicy, QVBoxLayout, QWidget

BG, CARD, BORDER, TEXT, MUTED = "#0F1720", "#18232F", "#33475B", "#F1F5F9", "#B6C2CF"
SELECTED, FIELD = "#1E4E79", "#0B121A"
READY, CHECK, BLOCKED, INFO = "#4ADE80", "#FBBF24", "#FCA5A5", "#7DD3FC"
ICONS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "icons").replace(os.sep, "/")
TEXT_PX, TITLE_PX, VALUE_PX, BUTTON_PX = 14, 16, 18, 36

# tone -> (text colour, badge background, badge border, button background)
TONES = {
    "text": (TEXT, FIELD, BORDER, "#26384A"),
    "muted": (MUTED, "#223140", "#4B6075", "#26384A"),
    "ready": (READY, "#0B3B2A", "#22C55E", "#047857"),
    "check": (CHECK, "#4A2A06", "#F59E0B", "#B45309"),
    "blocked": (BLOCKED, "#5B1414", "#EF4444", "#B91C1C"),
    "info": (INFO, "#12324A", "#38BDF8", "#0369A1"),
    "hold": ("#C4B5FD", "#3B2470", "#A78BFA", "#6D28D9"),
    "alarm": ("#FFFFFF", "#B91C1C", "#FFFFFF", "#B91C1C"),
    "sim": ("#000000", "#FACC15", "#FACC15", "#B45309"),
    "real": ("#FFFFFF", "#7C3AED", "#A78BFA", "#6D28D9"),
}
# Colours that logic modules send with a message -> tone
_FROM_HEX = {"#34d399": "ready", "#6ee7b7": "ready", "#10b981": "ready", "#4ade80": "ready",
             "#fbbf24": "check", "#f59e0b": "check", "#facc15": "check", "#fde68a": "check",
             "#f87171": "blocked", "#fca5a5": "blocked", "#ef4444": "blocked", "#fecaca": "blocked",
             "#38bdf8": "info", "#7dd3fc": "info", "#a78bfa": "hold", "#c4b5fd": "hold", "#e879f9": "hold",
             "#94a3b8": "muted", "#64748b": "muted", "#cbd5e1": "muted", "#b6c2cf": "muted"}


def tone_of(colour: str) -> str:
    return colour if colour in TONES else _FROM_HEX.get((colour or "").lower(), "text")


def style(w, kind: str = None, tone: str = None, size: str = None):
    """kind: card, well, plain, badge, button, link. tone: a key of TONES. size: title, value or big.
    None keeps what the widget has. Repaints only when something changed."""
    changed = False
    for name, val in (("kind", kind), ("tone", tone_of(tone) if tone else None), ("size", size)):
        if val is not None and w.property("t_" + name) != val:
            w.setProperty("t_" + name, val)
            changed = True
    if changed:
        w.style().unpolish(w)
        w.style().polish(w)
        QCoreApplication.sendEvent(w, QEvent(QEvent.StyleChange))      # labels compute their padding again
        w.updateGeometry()
        w.update()
    return w


def tone(w) -> str:
    return w.property("t_tone") or "text"


def heading(lbl, tone_name: str = "info", size: str = None):
    """A card title: it never grows, so that no empty space opens around it."""
    lbl.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
    return style(lbl, tone=tone_name, size=size)


def scroll_layout(page: QWidget, margins: int = 8, spacing: int = 8) -> QVBoxLayout:
    """Layout for a page whose content scrolls when the window is small, so that nothing is cut off."""
    outer = QVBoxLayout(page)
    outer.setContentsMargins(0, 0, 0, 0)
    area = QScrollArea()
    area.setWidgetResizable(True)
    area.setFrameShape(QFrame.NoFrame)
    inner = QWidget()
    area.setWidget(inner)
    outer.addWidget(area)
    lay = QVBoxLayout(inner)
    lay.setContentsMargins(margins, margins, margins, margins)
    lay.setSpacing(spacing)
    page.scroll_area = area
    return lay


def _rules() -> str:
    q = f"""
    * {{ font-family: 'DejaVu Sans', 'Segoe UI', 'Ubuntu', sans-serif; font-size: {TEXT_PX}px; }}
    QWidget {{ color: {TEXT}; }}
    QMainWindow, QDialog, QMessageBox, QFileDialog, QMenu {{ background-color: {BG}; }}
    QLabel, QCheckBox, QRadioButton {{ background: transparent; border: none; }}
    QToolTip {{ background-color: {CARD}; color: {TEXT}; border: 1px solid {BORDER}; padding: 5px; }}
    QScrollArea, QScrollArea > QWidget > QWidget {{ background-color: transparent; border: none; }}
    QSplitter::handle {{ background-color: {BORDER}; }}
    QScrollBar:vertical {{ background: {BG}; width: 14px; margin: 0; }}
    QScrollBar:horizontal {{ background: {BG}; height: 14px; margin: 0; }}
    QScrollBar::handle {{ background: #4B6075; border-radius: 5px; min-height: 30px; min-width: 30px; margin: 2px; }}
    QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
    QScrollBar::add-page, QScrollBar::sub-page {{ background: {BG}; }}

    QTabWidget::pane {{ border: 1px solid {BORDER}; background-color: {BG}; }}
    QTabBar {{ background-color: {BG}; font-weight: bold; }}
    QTabBar::tab {{ background-color: {CARD}; color: {MUTED}; border: 1px solid {BORDER}; border-bottom: none;
        padding: 7px 16px; min-height: 20px; margin-right: 3px; }}
    QTabBar::tab:selected {{ background-color: {SELECTED}; color: #FFFFFF; }}

    QPushButton {{ background-color: #26384A; color: {TEXT}; border: 1px solid #4B6075; border-radius: 6px;
        padding: 5px 12px; min-height: {BUTTON_PX - 12}px; font-weight: bold; }}
    QPushButton:hover {{ border-color: #FFFFFF; }}
    QPushButton:focus {{ border: 1px solid {INFO}; }}
    QPushButton:checked {{ background-color: {SELECTED}; color: #FFFFFF; border-color: {INFO}; }}

    QLineEdit, QComboBox, QAbstractSpinBox, QPlainTextEdit, QTextEdit {{ background-color: {FIELD}; color: {TEXT};
        border: 1px solid {BORDER}; border-radius: 4px; selection-background-color: {SELECTED}; selection-color: #FFFFFF; }}
    QLineEdit, QComboBox, QAbstractSpinBox {{ min-height: 26px; padding: 2px 6px; }}
    QLineEdit:disabled, QComboBox:disabled, QAbstractSpinBox:disabled {{ color: {MUTED}; background-color: {CARD}; }}
    QComboBox::drop-down {{ background-color: #26384A; border-left: 1px solid {BORDER}; width: 24px; }}
    QComboBox::down-arrow {{ image: url({ICONS}/down.png); width: 14px; height: 14px; }}
    QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ background-color: #26384A; border-left: 1px solid {BORDER}; width: 24px; }}
    QAbstractSpinBox::up-arrow {{ image: url({ICONS}/up.png); width: 11px; height: 11px; }}
    QAbstractSpinBox::down-arrow {{ image: url({ICONS}/down.png); width: 11px; height: 11px; }}
    QComboBox QAbstractItemView, QListView, QTreeView {{ background-color: {FIELD}; color: {TEXT}; border: 1px solid {BORDER};
        selection-background-color: {SELECTED}; selection-color: #FFFFFF; outline: 0; }}

    QTableView {{ background-color: {FIELD}; alternate-background-color: {CARD}; color: {TEXT}; gridline-color: {BORDER};
        border: 1px solid {BORDER}; selection-background-color: {SELECTED}; selection-color: #FFFFFF; }}
    QTableView::item:selected {{ background-color: {SELECTED}; color: #FFFFFF; }}
    QHeaderView {{ background-color: {CARD}; }}
    QHeaderView::section, QTableCornerButton::section {{ background-color: {CARD}; color: {MUTED}; border: 1px solid {BORDER};
        padding: 4px 6px; font-weight: bold; }}
    QCheckBox, QRadioButton {{ spacing: 8px; min-height: 24px; }}
    QCheckBox::indicator, QRadioButton::indicator {{ width: 18px; height: 18px; border: 2px solid {MUTED}; background: {FIELD}; }}
    QCheckBox::indicator {{ border-radius: 3px; }}
    QRadioButton::indicator {{ border-radius: 10px; }}
    QCheckBox::indicator:checked, QRadioButton::indicator:checked {{ background: {INFO}; border-color: #FFFFFF; }}
    QCheckBox::indicator:checked {{ image: url({ICONS}/check.png); }}
    QProgressBar {{ background-color: {FIELD}; color: {TEXT}; border: 1px solid {BORDER}; text-align: center; min-height: 20px; }}
    QProgressBar::chunk {{ background-color: {SELECTED}; }}

    QFrame[t_kind="card"] {{ background-color: {CARD}; border: 1px solid {BORDER}; border-radius: 8px; }}
    QFrame[t_kind="well"] {{ background-color: {FIELD}; border: 1px solid {BORDER}; border-radius: 6px; }}
    QFrame[t_kind="alarm"] {{ background-color: {TONES['blocked'][1]}; border: 2px solid {TONES['blocked'][2]}; border-radius: 6px; }}
    QLabel[t_size="title"], QCheckBox[t_size="title"] {{ font-size: {TITLE_PX}px; font-weight: bold; }}
    QLabel[t_size="value"] {{ font-size: {VALUE_PX}px; font-weight: bold; }}
    QPushButton[t_kind="link"] {{ background-color: transparent; border: 1px solid {BORDER}; color: {MUTED}; text-align: left; }}
    """
    for name, (fg, bg, bd, btn) in TONES.items():
        q += f"""
    QLabel[t_tone="{name}"], QCheckBox[t_tone="{name}"] {{ color: {fg}; }}
    QLabel[t_kind="badge"][t_tone="{name}"] {{ background-color: {bg}; color: {fg}; border: 1px solid {bd};
        border-radius: 5px; padding: 4px 9px; min-height: 18px; font-weight: bold; }}
    QPushButton[t_tone="{name}"] {{ background-color: {btn}; color: #FFFFFF; border: 1px solid {bd}; }}"""
    # Last, so that a disabled button of any tone looks disabled. The text stays readable.
    return q + f"""
    QPushButton:checked {{ background-color: {SELECTED}; color: #FFFFFF; border: 2px solid #FFFFFF; }}
    QWidget#Central[t_tone="real"] {{ border: 4px solid {TONES['real'][1]}; }}
    QWidget#Central[t_tone="sim"] {{ border: 4px solid {TONES['sim'][1]}; }}
    QWidget#Central[t_tone="muted"] {{ border: 4px solid {BORDER}; }}
    QPushButton:disabled {{ background-color: {CARD}; color: #8FA1B3; border: 1px dashed {BORDER}; }}
    """


def apply(app):
    app.setStyle("Fusion")
    p = QPalette()
    for role, col in ((QPalette.Window, BG), (QPalette.WindowText, TEXT), (QPalette.Base, FIELD), (QPalette.AlternateBase, CARD),
                      (QPalette.Text, TEXT), (QPalette.Button, CARD), (QPalette.ButtonText, TEXT), (QPalette.BrightText, "#FFFFFF"),
                      (QPalette.ToolTipBase, CARD), (QPalette.ToolTipText, TEXT), (QPalette.Highlight, SELECTED),
                      (QPalette.HighlightedText, "#FFFFFF"), (QPalette.Link, INFO), (QPalette.PlaceholderText, MUTED),
                      (QPalette.Light, BORDER), (QPalette.Mid, BORDER), (QPalette.Dark, FIELD)):
        p.setColor(role, QColor(col))
    for role in (QPalette.WindowText, QPalette.Text, QPalette.ButtonText):
        p.setColor(QPalette.Disabled, role, QColor("#8FA1B3"))
    app.setPalette(p)
    f = QFont("DejaVu Sans")
    f.setPixelSize(TEXT_PX)
    app.setFont(f)
    app.setStyleSheet(_rules())
