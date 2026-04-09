# custom_widgets.py
from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtGui import QPainter, QColor, QPen, QBrush, QFont
from PyQt6.QtWidgets import QWidget, QPushButton, QHBoxLayout
import math


# ---------------- LED Widget ----------------
class LedWidget(QWidget):
    def __init__(self, diameter=40, parent=None):
        super().__init__(parent)
        self._color = QColor("#222")  # couleur OFF par défaut
        self.diameter = diameter
        self.setMinimumSize(diameter + 10, diameter + 10)

    def setColor(self, color: str):
        self._color = QColor(color)
        self.update()
    
    def set_state(self, state: int):
        """0 = OFF, 1 = ON"""
        if state:
            self.setColor("#33CCFF")  # ON
        else:
            self.setColor("#222")      # OFF

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        size = min(self.width(), self.height())
        r = int(size * 0.40)
        cx = int(self.width() / 2)
        cy = int(self.height() / 2)

        # Outer glowing ring
        p.setPen(Qt.PenStyle.NoPen)
        glow_color = QColor(self._color)
        glow_color.setAlpha(70)
        p.setBrush(glow_color)
        p.drawEllipse(cx - r - 6, cy - r - 6, (r + 6) * 2, (r + 6) * 2)

        # Main LED body
        p.setBrush(QBrush(self._color))
        p.setPen(QPen(QColor("#111"), 2))
        p.drawEllipse(cx - r, cy - r, r * 2, r * 2)

        # Highlight
        highlight = QColor("white")
        highlight.setAlpha(80)
        p.setBrush(highlight)
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(int(cx - r * 0.6), int(cy - r * 0.7), int(r * 1.2), int(r * 1.2))

        p.end()


# -------------- CircularGauge --------------
class CircularGauge(QWidget):
    """Gauge: set_value(-1..1) or set_value(0..1) depending on range."""
    def __init__(self, diameter=150, minv=-1.0, maxv=1.0, title="", parent=None):
        super().__init__(parent)
        self._d = diameter
        self.setFixedSize(diameter, diameter)
        self._min = minv
        self._max = maxv
        self._value = 0.0
        self._title = title

    def set_title(self, t:str):
        self._title = t
        self.update()

    def set_value(self, v:float):
        self._value = max(self._min, min(self._max, v))
        self.update()

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        cx = int(self._d / 2)
        cy = int(self._d / 2)
        r = int(self._d * 0.38)

        # background ring
        p.setPen(QPen(QColor(60,60,60), 8))
        p.setBrush(QColor(45,45,45))
        p.drawEllipse(cx - r - 8, cy - r - 8, (r + 8) * 2, (r + 8) * 2)

        # inner face
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(32,32,34))
        p.drawEllipse(cx - r, cy - r, r * 2, r * 2)

        # ticks
        p.setPen(QPen(QColor(90,90,90), 2))
        steps = 8
        for i in range(steps + 1):
            ang = math.radians(-90 + (180 / steps) * i)
            x1 = int(cx + math.cos(ang) * (r - 6))
            y1 = int(cy + math.sin(ang) * (r - 6))
            x2 = int(cx + math.cos(ang) * (r - 18))
            y2 = int(cy + math.sin(ang) * (r - 18))
            p.drawLine(x1, y1, x2, y2)

        # value arc
        norm = (self._value - self._min) / (self._max - self._min) if self._max != self._min else 0
        angle_deg = -90 + norm * 180
        pen = QPen(QColor(51,204,255), 8)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(pen)
        rect = (cx - r, cy - r, r * 2, r * 2)
        start = int(90 * 16)
        span = int(-(angle_deg + 90) * 16)
        p.drawArc(*rect, start, span)

        # center knob
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(20,20,20))
        p.drawEllipse(cx - 8, cy - 8, 16, 16)

        # title & value text
        p.setPen(QColor(200,200,200))
        p.setFont(QFont("Arial", 9))
        p.drawText(0, int(self._d * 0.06), self._d, 20, Qt.AlignmentFlag.AlignCenter, self._title)
        p.setFont(QFont("Consolas", 11, QFont.Weight.Bold))
        p.drawText(0, int(self._d * 0.62), self._d, 30, Qt.AlignmentFlag.AlignCenter, f"{self._value:.2f}")

        p.end()

# -------------- ThreePositionSwitch --------------
class ThreePositionSwitch(QWidget):
    changed = pyqtSignal(int)  # 0 left / 1 middle / 2 right

    def __init__(self, labels=("L","C","R"), parent=None):
        super().__init__(parent)
        self._idx = 1
        self.layout = QHBoxLayout(self)
        self.layout.setSpacing(6)
        self.layout.setContentsMargins(2,2,2,2)
        self.buttons = []
        for i, lab in enumerate(labels):
            b = QPushButton(lab)
            b.setCheckable(True)
            b.setFixedHeight(30)
            b.clicked.connect(lambda checked, i=i: self._on_click(i))
            self.layout.addWidget(b)
            self.buttons.append(b)
        self._update_buttons()

    def _on_click(self, i):
        self._idx = i
        self._update_buttons()
        self.changed.emit(self._idx)

    def _update_buttons(self):
        for i, b in enumerate(self.buttons):
            b.setChecked(i == self._idx)
            if i == self._idx:
                b.setStyleSheet("background-color: #33CCFF; color: #111; font-weight: bold; border-radius:6px;")
            else:
                b.setStyleSheet("background-color: #3a3a3a; color: #ddd; border-radius:6px;")

    def set_index(self, i: int):
        self._idx = max(0, min(2, i))
        self._update_buttons()

    def index(self):
        return self._idx

# -------------- MaterialPushButton --------------
class MaterialPushButton(QPushButton):
    def __init__(self, text: str, parent=None):
        super().__init__(text, parent)
        self.setFixedSize(92, 36)
        self.setCheckable(True)  # <- important !
        self.setStyleSheet("""
            MaterialPushButton {
                background-color: #33CCFF;
                color: #eee;
                border: 1px solid #444;
                border-radius: 8px;
            }
            MaterialPushButton:hover {
                background-color: #404040;
            }
            MaterialPushButton:checked  {
                background-color: #33CCFF;
                color: #111;
            }
        """)

