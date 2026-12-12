#!/usr/bin/env python3
"""Simple two-motor angle controller for a Klipper/Moonraker SCARA test rig.

Requires:
    python3 -m pip install PySide6

Run:
    python3 scara_motor_controller.py

Moonraker defaults to http://127.0.0.1:7125.
"""

import json
import math
import os
import sys
import threading
import time
import urllib.error
import urllib.request

from PySide6.QtCore import Qt, QPointF, QTimer, Signal, QObject
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

MOONRAKER_URL = os.getenv(
    "MOONRAKER_URL",
    "http://127.0.0.1:7125"
)
ARM_LENGTH_MM = 150.0


class MoonrakerClient:
    def __init__(self, base_url, api_key=""):
        self.base_url = base_url.rstrip("/")
        self.api_key = api_key.strip()

    def _request(self, path, payload=None, timeout=10):
        data = None if payload is None else json.dumps(payload).encode("utf-8")
        request = urllib.request.Request(
            self.base_url + path,
            data=data,
            headers={"Content-Type": "application/json"},
            method="GET" if payload is None else "POST",
        )
        if self.api_key:
            request.add_header("X-Api-Key", self.api_key)

        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = response.read().decode("utf-8")
        return json.loads(body) if body else {}

    def test_connection(self):
        return self._request("/printer/info")

    def send_gcode(self, script):
        return self._request("/printer/gcode/script", {"script": script}, timeout=60)


class CommandWorker(QObject):
    result = Signal(str, bool, str)

    def __init__(self):
        super().__init__()
        self._condition = threading.Condition()
        self._pending = None
        self._busy = False
        self._stopping = False
        self._client = None
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set_client(self, client):
        with self._condition:
            self._client = client
            self._condition.notify_all()

    def submit_latest(self, motor, angle, speed, accel):
        with self._condition:
            self._pending = (motor, angle, speed, accel)
            self._condition.notify_all()

    def submit_gcode(self, motor, command):
        with self._condition:
            self._pending = (motor, command)
            self._condition.notify_all()

    def _run(self):
        while True:
            with self._condition:
                while not self._stopping and (self._pending is None or self._client is None):
                    self._condition.wait()
                if self._stopping:
                    return
                item = self._pending
                self._pending = None
                client = self._client
                self._busy = True

            motor = item[0]
            try:
                if len(item) == 4:
                    _, angle, speed, accel = item
                    # Re-enable before every move so a previously disabled driver
                    # can be used without a separate manual step.
                    gcode = (
                        f"MANUAL_STEPPER STEPPER={motor} ENABLE=1\n"
                        f"MANUAL_STEPPER STEPPER={motor} "
                        f"MOVE={angle:.3f} SPEED={speed:.3f} ACCEL={accel:.3f}"
                    )
                else:
                    _, gcode = item
                client.send_gcode(gcode)
                self.result.emit(motor, True, "Command completed")
            except Exception as exc:
                self.result.emit(motor, False, str(exc))
            finally:
                with self._condition:
                    self._busy = False

    def stop(self):
        with self._condition:
            self._stopping = True
            self._condition.notify_all()
        self._thread.join(timeout=1)


class ArmCanvas(QWidget):
    angle_dragged = Signal(float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 320)
        self.angle = 0.0
        self.arm_length = ARM_LENGTH_MM
        self._dragging = False

    def set_angle(self, angle):
        self.angle = float(angle)
        self.update()

    def _geometry(self):
        center = QPointF(self.width() / 2, self.height() / 2 + 15)
        radius = min(self.width(), self.height()) * 0.34
        return center, radius

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor("#171b22"))

        center, radius = self._geometry()

        # Subtle angle guide.
        guide_pen = QPen(QColor("#414955"), 1, Qt.PenStyle.DashLine)
        painter.setPen(guide_pen)
        painter.drawEllipse(center, radius, radius)
        painter.drawLine(QPointF(center.x() - radius - 18, center.y()),
                         QPointF(center.x() + radius + 18, center.y()))
        painter.drawLine(QPointF(center.x(), center.y() - radius - 18),
                         QPointF(center.x(), center.y() + radius + 18))

        painter.setPen(QPen(QColor("#9aa6b2"), 1))
        painter.setFont(QFont("Sans Serif", 9))
        painter.drawText(int(center.x() + radius + 7), int(center.y() + 4), "+X")
        painter.drawText(int(center.x() - 9), int(center.y() - radius - 8), "+Y")

        radians = math.radians(self.angle)
        end = QPointF(
            center.x() + radius * math.cos(radians),
            center.y() - radius * math.sin(radians),
        )

        painter.setPen(QPen(QColor("#56b4e9"), 8, Qt.PenStyle.SolidLine,
                            Qt.PenCapStyle.RoundCap))
        painter.drawLine(center, end)

        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#f0a44b"))
        painter.drawEllipse(center, 10, 10)
        painter.setBrush(QColor("#56b4e9"))
        painter.drawEllipse(end, 8, 8)

        painter.setPen(QColor("#e8edf2"))
        painter.setFont(QFont("Sans Serif", 12, QFont.Weight.Bold))
        painter.drawText(12, 24, f"{self.angle:.1f}°")
        painter.setFont(QFont("Sans Serif", 9))
        painter.setPen(QColor("#aab4bf"))
        painter.drawText(12, self.height() - 12,
                         "Drag the blue end of the arm to set an angle")

    def _angle_from_mouse(self, point):
        center, _ = self._geometry()
        dx = point.x() - center.x()
        dy = center.y() - point.y()
        if math.hypot(dx, dy) < 18:
            return None
        return math.degrees(math.atan2(dy, dx))

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self._dragging = True
            angle = self._angle_from_mouse(event.position())
            if angle is not None:
                self.angle_dragged.emit(angle)

    def mouseMoveEvent(self, event):
        if self._dragging and (event.buttons() & Qt.MouseButton.LeftButton):
            angle = self._angle_from_mouse(event.position())
            if angle is not None:
                self.angle_dragged.emit(angle)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self._dragging = False


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SCARA Motor Controller")
        self.resize(760, 590)

        self.worker = CommandWorker()
        self.worker.result.connect(self.on_command_result)

        self.client = MoonrakerClient(MOONRAKER_URL)
        self.worker.set_client(self.client)

        self.current_motor = "arm1"
        self.current_angle = 0.0
        self._suppress_updates = False
        self._last_status_time = 0.0

        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)

        connection_row = QHBoxLayout()
        self.url_input = QLineEdit(MOONRAKER_URL)
        self.url_input.setPlaceholderText("Moonraker URL")
        self.api_key_input = QLineEdit()
        self.api_key_input.setPlaceholderText("API key (optional)")
        self.api_key_input.setEchoMode(QLineEdit.EchoMode.Password)
        self.connect_button = QPushButton("Connect")
        self.connect_button.clicked.connect(self.connect_moonraker)
        connection_row.addWidget(QLabel("Moonraker:"))
        connection_row.addWidget(self.url_input, 2)
        connection_row.addWidget(self.api_key_input, 1)
        connection_row.addWidget(self.connect_button)
        layout.addLayout(connection_row)

        self.status_label = QLabel("Not yet connected")
        self.status_label.setStyleSheet("color: #b7c2ce; padding: 3px;")
        layout.addWidget(self.status_label)

        controls_row = QHBoxLayout()
        form = QFormLayout()

        self.motor_select = QComboBox()
        self.motor_select.addItems(["arm1", "arm2"])
        self.motor_select.currentTextChanged.connect(self.select_motor)
        form.addRow("Motor:", self.motor_select)

        self.angle_input = QDoubleSpinBox()
        self.angle_input.setRange(-3600.0, 3600.0)
        self.angle_input.setDecimals(1)
        self.angle_input.setSuffix("°")
        self.angle_input.setSingleStep(1.0)
        self.angle_input.valueChanged.connect(self.angle_input_changed)
        form.addRow("Target angle:", self.angle_input)

        self.speed_input = QDoubleSpinBox()
        self.speed_input.setRange(1.0, 360.0)
        self.speed_input.setValue(30.0)
        self.speed_input.setSuffix(" °/s")
        self.speed_input.setDecimals(1)
        form.addRow("Speed:", self.speed_input)

        self.accel_input = QDoubleSpinBox()
        self.accel_input.setRange(1.0, 720.0)
        self.accel_input.setValue(60.0)
        self.accel_input.setSuffix(" °/s²")
        self.accel_input.setDecimals(1)
        form.addRow("Acceleration:", self.accel_input)

        controls = QVBoxLayout()
        controls.addLayout(form)

        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(-3600, 3600)
        self.slider.setValue(0)
        self.slider.valueChanged.connect(self.slider_changed)
        controls.addWidget(QLabel("Angle slider:"))
        controls.addWidget(self.slider)

        button_row = QHBoxLayout()
        self.move_button = QPushButton("Move to angle")
        self.move_button.clicked.connect(self.send_current_angle)
        self.zero_button = QPushButton("Set current position as 0°")
        self.zero_button.clicked.connect(self.set_zero)
        button_row.addWidget(self.move_button)
        button_row.addWidget(self.zero_button)
        controls.addLayout(button_row)

        power_row = QHBoxLayout()
        self.enable_button = QPushButton("Enable motor")
        self.enable_button.clicked.connect(lambda: self.send_simple("ENABLE=1"))
        self.disable_button = QPushButton("Disable motor")
        self.disable_button.clicked.connect(lambda: self.send_simple("ENABLE=0"))
        power_row.addWidget(self.enable_button)
        power_row.addWidget(self.disable_button)
        controls.addLayout(power_row)

        controls_row.addLayout(controls, 1)

        self.canvas = ArmCanvas()
        self.canvas.angle_dragged.connect(self.canvas_angle_changed)
        controls_row.addWidget(self.canvas, 1)
        layout.addLayout(controls_row)

        note = QLabel(
            "The arm drawing is a visual guide, not a position sensor. "
            "Align the physical arm before setting zero. Dragging or changing "
            "the angle sends an absolute target to the selected motor."
        )
        note.setWordWrap(True)
        note.setStyleSheet("color: #aab4bf; padding: 6px;")
        layout.addWidget(note)

        self.drag_timer = QTimer(self)
        self.drag_timer.setSingleShot(True)
        self.drag_timer.setInterval(180)
        self.drag_timer.timeout.connect(self.send_current_angle)

        self.setStyleSheet("""
            QMainWindow, QWidget { background: #222831; color: #edf2f7; }
            QLineEdit, QComboBox, QDoubleSpinBox {
                background: #303944; color: #edf2f7;
                border: 1px solid #536170; border-radius: 4px; padding: 5px;
            }
            QPushButton {
                background: #394654; color: #ffffff;
                border: 1px solid #5c6b7a; border-radius: 5px;
                padding: 7px 10px;
            }
            QPushButton:hover { background: #4a5b6c; }
            QPushButton:pressed { background: #26313c; }
            QSlider::groove:horizontal { height: 6px; background: #536170; }
            QSlider::handle:horizontal {
                background: #56b4e9; width: 16px; margin: -6px 0;
                border-radius: 8px;
            }
        """)

    def connect_moonraker(self):
        url = self.url_input.text().strip()
        if not url.startswith(("http://", "https://")):
            QMessageBox.warning(self, "Invalid URL", "Enter a URL beginning with http:// or https://.")
            return
        self.client = MoonrakerClient(url, self.api_key_input.text())
        self.worker.set_client(self.client)
        self.connect_button.setEnabled(False)
        self.status_label.setText("Connecting…")

        def check():
            try:
                info = self.client.test_connection()
                state = info.get("result", {}).get("state", "connected")
                message = f"Connected to Moonraker ({state})"
                ok = True
            except Exception as exc:
                message = f"Connection failed: {exc}"
                ok = False
            self.connection_result.emit(ok, message)

        threading.Thread(target=check, daemon=True).start()

    connection_result = Signal(bool, str)

    def show_connection_result(self, ok, message):
        self.connect_button.setEnabled(True)
        self.status_label.setText(message)
        self.status_label.setStyleSheet(
            "color: #8bd49c; padding: 3px;" if ok else "color: #ff8c8c; padding: 3px;"
        )

    def select_motor(self, motor):
        self.current_motor = motor
        self.drag_timer.stop()
        # Each motor has its own last target in this UI session.
        self.current_angle = self.motor_angles.get(motor, 0.0)
        self.update_angle_controls(self.current_angle)

    def update_angle_controls(self, angle):
        self._suppress_updates = True
        self.current_angle = float(angle)
        self.angle_input.setValue(self.current_angle)
        self.slider.setValue(round(self.current_angle))
        self.canvas.set_angle(self.current_angle)
        self._suppress_updates = False

    def angle_input_changed(self, angle):
        if self._suppress_updates:
            return
        self.current_angle = float(angle)
        self.motor_angles[self.current_motor] = self.current_angle
        self.slider.blockSignals(True)
        self.slider.setValue(round(angle))
        self.slider.blockSignals(False)
        self.canvas.set_angle(angle)
        self.drag_timer.stop()
        self.send_current_angle()

    def slider_changed(self, angle):
        if self._suppress_updates:
            return
        self.current_angle = float(angle)
        self.motor_angles[self.current_motor] = self.current_angle
        self.angle_input.blockSignals(True)
        self.angle_input.setValue(angle)
        self.angle_input.blockSignals(False)
        self.canvas.set_angle(angle)
        self.drag_timer.stop()
        self.drag_timer.start()

    def canvas_angle_changed(self, angle):
        self.update_angle_controls(angle)
        self.motor_angles[self.current_motor] = self.current_angle
        self.drag_timer.stop()
        self.drag_timer.start()

    def send_current_angle(self):
        self.drag_timer.stop()
        speed = self.speed_input.value()
        accel = self.accel_input.value()
        self.worker.submit_latest(
            self.current_motor, self.current_angle, speed, accel
        )
        self.status_label.setText(
            f"Sending {self.current_motor} to {self.current_angle:.1f}°…"
        )

    def send_simple(self, suffix):
        self.worker.submit_gcode(
            self.current_motor,
            f"MANUAL_STEPPER STEPPER={self.current_motor} {suffix}"
        )
        self.status_label.setText(f"Sending {suffix} to {self.current_motor}…")

    def set_zero(self):
        motor = self.current_motor
        self.worker.submit_gcode(
            motor,
            f"MANUAL_STEPPER STEPPER={motor} SET_POSITION=0"
        )
        self.motor_angles[motor] = 0.0
        self.update_angle_controls(0.0)
        self.status_label.setText(f"Setting {motor} current position as 0°…")

    def on_command_result(self, motor, ok, message):
        if ok:
            self.status_label.setText(f"{motor}: {message}")
            self.status_label.setStyleSheet("color: #8bd49c; padding: 3px;")
        else:
            self.status_label.setText(f"{motor}: {message}")
            self.status_label.setStyleSheet("color: #ff8c8c; padding: 3px;")

    def closeEvent(self, event):
        self.worker.stop()
        event.accept()


def main():
    app = QApplication(sys.argv)
    window = MainWindow()
    window.motor_angles = {"arm1": 0.0, "arm2": 0.0}
    window.connection_result.connect(window.show_connection_result)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
