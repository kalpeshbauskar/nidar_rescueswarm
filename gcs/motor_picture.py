"""Top view of the drone: every motor with its number, the turning one highlighted."""
import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget

from gcs import theme
from gcs.motor_test import NOT_OK, OK


class MotorPicture(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(230, 230)
        self.motors, self.running, self.results = [], None, {}

    def show_motors(self, motors: list, running, results: dict):
        """running: test order of the turning motor or None. results: {test order: OK / NOT OK / NOT TESTED}."""
        new = ([(m.order, m.number, m.angle) for m in motors], running, results)
        if new != ([(m.order, m.number, m.angle) for m in self.motors], self.running, self.results):
            self.motors, self.running, self.results = motors, running, results
            self.update()

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        c, size = QPointF(self.width() / 2, self.height() / 2 + 8), 30 if len(self.motors) <= 6 else 24
        p.setPen(QPen(QColor(theme.INFO)))
        p.setBrush(QColor(theme.INFO))
        p.setFont(QFont("DejaVu Sans", 10, QFont.Bold))
        p.drawText(QRectF(0, 0, self.width(), 18), Qt.AlignCenter, "FRONT")
        p.drawPolygon(QPolygonF([QPointF(c.x(), c.y() - 26), QPointF(c.x() - 9, c.y() - 10), QPointF(c.x() + 9, c.y() - 10)]))
        if not self.motors or self.motors[0].angle is None:
            p.setPen(QColor(theme.CHECK))
            p.drawText(QRectF(10, c.y() + 5, self.width() - 20, 80), Qt.AlignCenter | Qt.TextWordWrap,
                       "UNKNOWN FRAME: watch which motor turns")
            return
        far, seen = self.height() / 2 - 32, {}
        spots = []
        for m in self.motors:
            n = seen[m.angle] = seen.get(m.angle, 0) + 1
            r, a = far - (n - 1) * (size + 4), math.radians(m.angle)
            spots.append((m, QPointF(c.x() + r * math.sin(a), c.y() - r * math.cos(a))))
        p.setPen(QPen(QColor(theme.BORDER), 5))
        for _m, q in spots:
            p.drawLine(c, q)
        for m, q in spots:
            turning = m.order == self.running
            res = self.results.get(m.order)
            line = theme.READY if res == OK else theme.BLOCKED if res == NOT_OK else theme.MUTED
            p.setPen(QPen(QColor(theme.CHECK if turning else line), 5 if turning else 3))
            p.setBrush(QColor(theme.CHECK if turning else theme.CARD))
            box = QRectF(q.x() - size / 2, q.y() - size / 2, size, size)
            p.drawEllipse(box)
            p.setPen(QColor(theme.BG if turning else theme.TEXT))
            p.drawText(box, Qt.AlignCenter, str(m.number))
