import re
import sys

from PySide6.QtCore import QEvent, QIODevice, QTimer, Qt
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)


DIRECTIONS = {"FWD": "前进", "REV": "后退", "LEFT": "左转", "RIGHT": "右转"}
WHEEL_SIGNS = {"FWD": (1, 1), "REV": (-1, -1), "LEFT": (1, -1), "RIGHT": (-1, 1)}
STOP_REPLY = re.compile(r"STP N([12]) (confirmed|unconfirmed)\.")


class ChassisControl(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("底盘串口控制")
        self.resize(580, 500)
        self.port = QSerialPort(self)
        self.port.readyRead.connect(self.read_replies)
        self.port.errorOccurred.connect(self.serial_error)
        self.received = bytearray()
        self.direction = None
        self.stop_pending = set()
        self.stop_failed = set()
        self.stop_confirmed = True

        self.keep_timer = QTimer(self, interval=100)
        self.keep_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.keep_timer.timeout.connect(lambda: self.send("KEEP", log=False))
        self.reply_timer = QTimer(self, interval=1500, singleShot=True)
        self.reply_timer.timeout.connect(self.reply_timeout)

        self.port_picker = QComboBox()
        self.port_picker.setMinimumWidth(112)
        self.refresh_button = QPushButton("刷新")
        self.refresh_button.clicked.connect(self.refresh_ports)
        self.connect_button = QPushButton("连接")
        self.connect_button.clicked.connect(self.toggle_connection)
        self.status_button = QPushButton("查状态")
        self.status_button.clicked.connect(lambda: self.send("STA"))

        self.speed = QSpinBox()
        self.speed.setRange(1, 300)
        self.speed.setValue(20)
        self.speed.setSuffix(" RPM")
        self.status = QLabel("串口未连接")
        self.status.setWordWrap(True)
        self.log = QPlainTextEdit(readOnly=True)
        self.log.setPlaceholderText("串口命令和回报")
        self.log.document().setMaximumBlockCount(200)

        connection = QHBoxLayout()
        connection.addWidget(QLabel("串口"))
        connection.addWidget(self.port_picker)
        connection.addWidget(self.refresh_button)
        connection.addWidget(self.connect_button)
        connection.addStretch(1)
        connection.addWidget(self.status_button)
        speed = QHBoxLayout()
        speed.addWidget(QLabel("轮速"))
        speed.addWidget(self.speed)
        speed.addStretch(1)
        speed.addWidget(QLabel("按住方向按钮移动，松开停车"))

        pad = QGridLayout()
        self.direction_buttons = {}
        for direction, row, column in (("FWD", 0, 1), ("LEFT", 1, 0), ("RIGHT", 1, 2), ("REV", 2, 1)):
            button = QPushButton(DIRECTIONS[direction])
            button.setMinimumHeight(44)
            button.pressed.connect(lambda action=direction: self.start_motion(action))
            button.released.connect(lambda action=direction: self.release(action))
            self.direction_buttons[direction] = button
            pad.addWidget(button, row, column)
        self.stop_button = QPushButton("停车")
        self.stop_button.setMinimumHeight(44)
        self.stop_button.setStyleSheet("QPushButton:enabled { background: #ae302b; color: white; }")
        self.stop_button.clicked.connect(self.stop)
        pad.addWidget(self.stop_button, 1, 1)

        layout = QVBoxLayout(self)
        layout.addLayout(connection)
        layout.addLayout(speed)
        layout.addLayout(pad)
        layout.addWidget(self.status)
        layout.addWidget(self.log, stretch=1)
        self.refresh_ports()
        self.update_controls()

    def refresh_ports(self):
        selected = self.port_picker.currentText()
        names = sorted({info.portName() for info in QSerialPortInfo.availablePorts()})
        self.port_picker.clear()
        self.port_picker.addItems(names)
        if selected in names:
            self.port_picker.setCurrentText(selected)
        elif "COM3" in names:
            self.port_picker.setCurrentText("COM3")
        self.update_controls()

    def update_controls(self):
        connected = self.port.isOpen()
        ready = connected and not self.stop_pending and self.stop_confirmed
        for direction, button in self.direction_buttons.items():
            button.setEnabled(ready and self.direction in (None, direction))
        self.speed.setEnabled(ready and self.direction is None)
        self.stop_button.setEnabled(connected and not self.stop_pending)
        self.status_button.setEnabled(connected and self.direction is None and not self.stop_pending)
        self.port_picker.setEnabled(not connected)
        self.refresh_button.setEnabled(not connected)
        self.connect_button.setText("断开" if connected else "连接")
        self.connect_button.setEnabled(connected or self.port_picker.count() != 0)

    def toggle_connection(self):
        if self.port.isOpen():
            self.disconnect()
            return
        self.port.setPortName(self.port_picker.currentText())
        self.port.setBaudRate(115200)
        self.port.setDataBits(QSerialPort.DataBits.Data8)
        self.port.setParity(QSerialPort.Parity.NoParity)
        self.port.setStopBits(QSerialPort.StopBits.OneStop)
        self.port.setFlowControl(QSerialPort.FlowControl.NoFlowControl)
        if not self.port.open(QIODevice.OpenModeFlag.ReadWrite):
            return
        self.status.setText(f"{self.port.portName()} 已连接")
        self.update_controls()
        self.send("STA")

    def disconnect(self):
        self.keep_timer.stop()
        if self.port.isOpen():
            if self.direction is not None or not self.stop_confirmed:
                self.send("STP")
                if self.port.isOpen() and self.port.bytesToWrite():
                    self.port.waitForBytesWritten(150)
            self.port.close()
        self.reset_connection("串口已断开")

    def reset_connection(self, message):
        self.keep_timer.stop()
        self.reply_timer.stop()
        self.direction = None
        self.stop_pending.clear()
        self.stop_failed.clear()
        self.stop_confirmed = True
        self.received.clear()
        self.status.setText(message)
        self.update_controls()

    def serial_error(self, error):
        if error == QSerialPort.SerialPortError.NoError:
            return
        message = f"串口错误：{self.port.errorString()}"
        self.log.appendPlainText(message)
        if self.port.isOpen():
            self.port.close()
        self.reset_connection(message)

    def send(self, command, *, log=True):
        if not self.port.isOpen():
            return
        payload = f"{command}\r\n".encode("ascii")
        if self.port.write(payload) != len(payload):
            if self.port.isOpen():
                self.log.appendPlainText("串口命令发送不完整")
                self.port.close()
                self.reset_connection("发送失败，串口已断开")
            return
        if log:
            self.log.appendPlainText(f"> {command}")

    def start_motion(self, direction):
        if not self.port.isOpen() or self.direction is not None or not self.stop_confirmed:
            return
        self.direction = direction
        self.status.setText(f"正在启动{DIRECTIONS[direction]}")
        self.reply_timer.start(1500)
        self.update_controls()
        left, right = (sign * self.speed.value() for sign in WHEEL_SIGNS[direction])
        self.drive_reply = f"DRV OK L={left} R={right} RPM"
        self.send(f"DRV {left} {right}")

    def release(self, direction):
        if direction == self.direction:
            self.stop()

    def stop(self):
        self.keep_timer.stop()
        if not self.port.isOpen() or self.stop_pending:
            return
        self.direction = None
        self.stop_confirmed = False
        self.stop_pending = {1, 2}
        self.stop_failed.clear()
        self.status.setText("制动中")
        self.reply_timer.start(2500)
        self.update_controls()
        self.send("STP")

    def reply_timeout(self):
        if self.stop_pending:
            self.stop_pending.clear()
            self.retry_brake("驱动器响应超时")
        elif not self.stop_confirmed and self.port.isOpen():
            self.stop()
        elif self.direction is not None:
            self.log.appendPlainText("启动确认超时")
            self.stop()

    def retry_brake(self, reason):
        self.status.setText(f"{reason}，自动重试制动")
        if self.port.isOpen():
            self.reply_timer.start(1200)
        self.update_controls()

    def read_replies(self):
        self.received.extend(bytes(self.port.readAll()))
        while b"\n" in self.received:
            line, _, remaining = self.received.partition(b"\n")
            self.received = remaining
            line = line.decode("ascii", errors="replace").strip()
            if line:
                self.log.appendPlainText(line)
                self.handle_reply(line)
        if len(self.received) > 4096:
            self.received.clear()

    def handle_reply(self, line):
        if self.direction is not None and line == self.drive_reply:
            self.reply_timer.stop()
            self.keep_timer.start()
            self.send("KEEP", log=False)
            if self.direction is not None:
                self.status.setText(f"{DIRECTIONS[self.direction]}中")
        elif self.direction is not None and line.startswith(("ERR", "BUSY")):
            self.stop()
        elif self.stop_pending and (match := STOP_REPLY.fullmatch(line)):
            node = int(match[1])
            if node not in self.stop_pending:
                return
            self.stop_pending.remove(node)
            if match[2] == "unconfirmed":
                self.stop_failed.add(node)
            if not self.stop_pending:
                self.reply_timer.stop()
                self.stop_confirmed = not self.stop_failed
                if self.stop_confirmed:
                    self.status.setText("已停车")
                else:
                    nodes = "、".join(f"N{item}" for item in sorted(self.stop_failed))
                    self.retry_brake(f"{nodes} 制动异常")
                self.update_controls()

    def changeEvent(self, event):
        if event.type() == QEvent.Type.ActivationChange and not self.isActiveWindow() and self.direction:
            self.stop()
        super().changeEvent(event)

    def closeEvent(self, event):
        self.disconnect()
        super().closeEvent(event)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = ChassisControl()
    window.show()
    sys.exit(app.exec())
