#!/usr/bin/env python3
import math
import os
import json
import urllib.request
import urllib.error

from PySide6.QtCore import Qt, QObject, Signal, QThread
from PySide6.QtGui import QPainter, QPen, QBrush, QFont
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
    QLabel, QPushButton, QDoubleSpinBox, QGroupBox, QMessageBox, QFrame
)

LINK_MM = 150.0
MOONRAKER_URL = os.getenv("MOONRAKER_URL", "http://127.0.0.1:7125").rstrip("/")


def wrap_degrees(value):
    value = (value + 180.0) % 360.0 - 180.0
    return value


def point_for_angle(origin, length, angle_deg, scale):
    a = math.radians(angle_deg)
    return (
        origin[0] + length * scale * math.cos(a),
        origin[1] - length * scale * math.sin(a),
    )


class ScaraCanvas(QWidget):
    anglesChanged = Signal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(560, 440)
        self.theta1 = 0.0
        self.theta2 = 0.0
        self.drag_joint = 0
        self.scale = 1.0
        self.base = (0.0, 0.0)
        self.elbow = (0.0, 0.0)
        self.tip = (0.0, 0.0)

    def set_angles(self, theta1, theta2, emit=True):
        self.theta1 = wrap_degrees(float(theta1))
        self.theta2 = wrap_degrees(float(theta2))
        self.update()
        if emit:
            self.anglesChanged.emit(self.theta1, self.theta2)

    def geometry(self):
        w, h = self.width(), self.height()
        self.scale = min((w - 100) / (4 * LINK_MM), (h - 100) / (4 * LINK_MM))
        self.base = (w / 2.0, h / 2.0 + 35.0)
        self.elbow = point_for_angle(self.base, LINK_MM, self.theta1, self.scale)
        self.tip = point_for_angle(
            self.elbow, LINK_MM, self.theta1 + self.theta2, self.scale
        )
        return self.base, self.elbow, self.tip

    def to_angle(self, pos, origin):
        dx = pos.x() - origin[0]
        dy = origin[1] - pos.y()
        return math.degrees(math.atan2(dy, dx))

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#f7f8fa"))

        base, elbow, tip = self.geometry()

        # Workspace guide
        p.setPen(QPen(QColor("#d9dee7"), 1, Qt.PenStyle.DashLine))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(
            int(base[0] - LINK_MM * self.scale),
            int(base[1] - LINK_MM * self.scale),
            int(2 * LINK_MM * self.scale),
            int(2 * LINK_MM * self.scale),
        )
        p.drawEllipse(
            int(base[0] - 2 * LINK_MM * self.scale),
            int(base[1] - 2 * LINK_MM * self.scale),
            int(4 * LINK_MM * self.scale),
            int(4 * LINK_MM * self.scale),
        )

        # Axes
        p.setPen(QPen(QColor("#c5ccd6"), 1))
        p.drawLine(18, int(base[1]), self.width() - 18, int(base[1]))
        p.drawLine(int(base[0]), 18, int(base[0]), self.height() - 18)

        # Arms
        p.setPen(QPen(QColor("#3c6eaa"), 13, Qt.PenStyle.SolidLine,
                      Qt.PenCapStyle.RoundCap))
        p.drawLine(int(base[0]), int(base[1]), int(elbow[0]), int(elbow[1]))
        p.setPen(QPen(QColor("#d17b35"), 13, Qt.PenStyle.SolidLine,
                      Qt.PenCapStyle.RoundCap))
        p.drawLine(int(elbow[0]), int(elbow[1]), int(tip[0]), int(tip[1]))

        # Joints and draggable handles
        p.setPen(QPen(QColor("#ffffff"), 3))
        p.setBrush(QBrush(QColor("#283747")))
        p.drawEllipse(int(base[0] - 11), int(base[1] - 11), 22, 22)
        p.setBrush(QBrush(QColor("#3c6eaa")))
        p.drawEllipse(int(elbow[0] - 12), int(elbow[1] - 12), 24, 24)
        p.setBrush(QBrush(QColor("#d17b35")))
        p.drawEllipse(int(tip[0] - 12), int(tip[1] - 12), 24, 24)

        p.setPen(QColor("#263238"))
        p.setFont(QFont("Sans Serif", 10, QFont.Weight.DemiBold))
        p.drawText(int(base[0] + 14), int(base[1] + 22), "Base")
        p.drawText(int(elbow[0] + 15), int(elbow[1] - 12), "Joint 1")
        p.drawText(int(tip[0] + 15), int(tip[1] - 12), "End")
        p.setFont(QFont("Sans Serif", 9))
        p.setPen(QColor("#596575"))
        p.drawText(16, 26, "Drag the blue elbow for joint 1; drag the orange end for joint 2")
        p.drawText(16, self.height() - 16, "Each link: 150 mm   |   Angles are anticlockwise")

    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        base, elbow, tip = self.geometry()
        pos = event.position()
        d_tip = math.hypot(pos.x() - tip[0], pos.y() - tip[1])
        d_elbow = math.hypot(pos.x() - elbow[0], pos.y() - elbow[1])
        if d_tip <= 28:
            self.drag_joint = 2
        elif d_elbow <= 28:
            self.drag_joint = 1
        else:
            self.drag_joint = 0

    def mouseMoveEvent(self, event):
        if not (event.buttons() & Qt.MouseButton.LeftButton):
            return
        base, elbow, tip = self.geometry()
        pos = event.position()
        if self.drag_joint == 1:
            self.theta1 = wrap_degrees(self.to_angle(pos, base))
        elif self.drag_joint == 2:
            abs_angle = self.to_angle(pos, elbow)
            self.theta2 = wrap_degrees(abs_angle - self.theta1)
        else:
            return
        self.update()
        self.anglesChanged.emit(self.theta1, self.theta2)

    def mouseReleaseEvent(self, event):
        self.drag_joint = 0


class RequestWorker(QObject):
    finished = Signal(bool, str)

    def __init__(self, url, script_text):
        super().__init__()
        self.url = url
        self.script_text = script_text

    def run(self):
        try:
            data = json.dumps({"script": self.script_text}).encode("utf-8")
            req = urllib.request.Request(
                self.url + "/printer/gcode/script",
                data=data,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=10) as response:
                body = response.read().decode("utf-8", errors="replace")
            self.finished.emit(True, body or "Command accepted by Moonraker.")
        except urllib.error.HTTPError as exc:
            try:
                detail = exc.read().decode("utf-8", errors="replace")
            except Exception:
                detail = str(exc)
            self.finished.emit(False, f"HTTP {exc.code}: {detail}")
        except Exception as exc:
            self.finished.emit(False, str(exc))


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Mage Hand — SCARA Manual Controller")
        self.resize(940, 620)
        self.thread = None
        self.worker = None

        root = QWidget()
        self.setCentralWidget(root)
        main = QHBoxLayout(root)

        self.canvas = ScaraCanvas()
        main.addWidget(self.canvas, 1)

        panel = QVBoxLayout()
        main.addLayout(panel)

        host_box = QGroupBox("Connection")
        host_form = QFormLayout(host_box)
        self.url_label = QLabel(MOONRAKER_URL)
        self.url_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        host_form.addRow("Moonraker:", self.url_label)
        panel.addWidget(host_box)

        angle_box = QGroupBox("Joint targets")
        angle_form = QFormLayout(angle_box)
        self.j1 = QDoubleSpinBox()
        self.j1.setRange(-180.0, 180.0)
        self.j1.setDecimals(1)
        self.j1.setSuffix("°")
        self.j2 = QDoubleSpinBox()
        self.j2.setRange(-180.0, 180.0)
        self.j2.setDecimals(1)
        self.j2.setSuffix("°")
        angle_form.addRow("Joint 1 (base):", self.j1)
        angle_form.addRow("Joint 2 (relative):", self.j2)
        panel.addWidget(angle_box)

        motion_box = QGroupBox("Motion")
        motion_form = QFormLayout(motion_box)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(1.0, 360.0)
        self.speed.setValue(90.0)
        self.speed.setSuffix(" °/s")
        self.accel = QDoubleSpinBox()
        self.accel.setRange(1.0, 2000.0)
        self.accel.setValue(180.0)
        self.accel.setSuffix(" °/s²")
        motion_form.addRow("Max speed:", self.speed)
        motion_form.addRow("Acceleration:", self.accel)
        panel.addWidget(motion_box)

        self.status = QLabel("Drag the joints, then click Send to motors.")
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(48)
        panel.addWidget(self.status)

        self.send_button = QPushButton("Send to motors")
        self.send_button.setMinimumHeight(44)
        self.send_button.clicked.connect(self.send_to_motors)
        panel.addWidget(self.send_button)

        self.zero_button = QPushButton("Set current motor position as zero")
        self.zero_button.setToolTip(
            "Sets Klipper's reported positions to zero without physically moving the arms."
        )
        self.zero_button.clicked.connect(self.set_zero)
        panel.addWidget(self.zero_button)

        self.disable_button = QPushButton("Disable motors")
        self.disable_button.clicked.connect(self.disable_motors)
        panel.addWidget(self.disable_button)

        panel.addStretch(1)
        note = QLabel(
            "Joint 1 is measured from +X. Joint 2 is relative to link 1. "
            "The displayed pose assumes the motors' software zero matches the "
            "physical straight-right pose."
        )
        note.setWordWrap(True)
        note.setFrameStyle(QFrame.Shape.StyledPanel | QFrame.Shadow.Sunken)
        note.setMargin(8)
        panel.addWidget(note)

        self.canvas.anglesChanged.connect(self.update_spinboxes)
        self.j1.valueChanged.connect(self.update_canvas_from_spinboxes)
        self.j2.valueChanged.connect(self.update_canvas_from_spinboxes)

    def update_spinboxes(self, a1, a2):
        self.j1.blockSignals(True)
        self.j2.blockSignals(True)
        self.j1.setValue(a1)
        self.j2.setValue(a2)
        self.j1.blockSignals(False)
        self.j2.blockSignals(False)

    def update_canvas_from_spinboxes(self):
        self.canvas.set_angles(self.j1.value(), self.j2.value(), emit=False)

    def run_script(self, text, status_text):
        if self.thread is not None and self.thread.isRunning():
            QMessageBox.information(self, "Busy", "A Moonraker command is already running.")
            return
        self.send_button.setEnabled(False)
        self.zero_button.setEnabled(False)
        self.disable_button.setEnabled(False)
        self.status.setText(status_text)
        self.thread = QThread(self)
        self.worker = RequestWorker(MOONRAKER_URL, text)
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.run)
        self.worker.finished.connect(self.on_request_finished)
        self.worker.finished.connect(self.thread.quit)
        self.worker.finished.connect(self.worker.deleteLater)
        self.thread.start()

    def send_to_motors(self):
        a1 = self.j1.value()
        a2 = self.j2.value()
        speed = self.speed.value()
        accel = self.accel.value()
        # Queue both manual steppers without waiting between them so both start together.
        script_text = (
            "MANUAL_STEPPER STEPPER=arm1 ENABLE=1\n"
            "MANUAL_STEPPER STEPPER=arm2 ENABLE=1\n"
            f"MANUAL_STEPPER STEPPER=arm1 MOVE={a1:.3f} "
            f"SPEED={speed:.3f} ACCEL={accel:.3f} SYNC=0\n"
            f"MANUAL_STEPPER STEPPER=arm2 MOVE={a2:.3f} "
            f"SPEED={speed:.3f} ACCEL={accel:.3f} SYNC=0\n"
            "M400"
        )
        self.run_script(script_text, "Sending both joint targets to Moonraker…")

    def set_zero(self):
        answer = QMessageBox.warning(
            self,
            "Set motor zero",
            "This does not move the motors. It tells Klipper the current physical "
            "positions are 0° for both joints.\n\n"
            "Only do this when the arms are physically aligned with the UI's "
            "straight-right zero pose. Continue?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        script_text = (
            "MANUAL_STEPPER STEPPER=arm1 SET_POSITION=0\n"
            "MANUAL_STEPPER STEPPER=arm2 SET_POSITION=0"
        )
        self.run_script(script_text, "Setting both motor positions to zero…")
        self.canvas.set_angles(0.0, 0.0)

    def disable_motors(self):
        script_text = (
            "MANUAL_STEPPER STEPPER=arm1 ENABLE=0\n"
            "MANUAL_STEPPER STEPPER=arm2 ENABLE=0"
        )
        self.run_script(script_text, "Disabling both motors…")

    def on_request_finished(self, ok, message):
        self.status.setText(("Command accepted: " if ok else "Command failed: ") + message[:500])
        self.send_button.setEnabled(True)
        self.zero_button.setEnabled(True)
        self.disable_button.setEnabled(True)


if __name__ == "__main__":
    from PySide6.QtGui import QColor

    app = QApplication([])
    window = MainWindow()
    window.show()
    app.exec()
