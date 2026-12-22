#!/usr/bin/python3
"""Local Isaac Sim software hold. Only the adapter can confirm a stop."""
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QKeySequence
from PyQt5.QtWidgets import (QApplication, QHBoxLayout, QLabel, QPushButton,
                             QShortcut, QVBoxLayout, QWidget)


class HoldPanel(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.client = node.create_client(SetBool, 'set_hold')
        self.sub = node.create_subscription(Bool, 'hold_state', self.receive, 1)
        self.held = None
        self.last_seen = 0.
        self.pending = None
        self.setWindowTitle('OpenArm  ·  雙臂停止')
        self.setWindowFlags(Qt.Window | Qt.WindowStaysOnTopHint |
                            Qt.WindowTitleHint | Qt.WindowMinimizeButtonHint |
                            Qt.CustomizeWindowHint)
        self.setFont(QFont('Noto Sans CJK TC', 10))
        self.setStyleSheet("""
            QWidget { background: #111b28; color: #e9eff7; }
            QLabel#title { font-size: 15px; font-weight: 700; }
            QLabel#tag { color: #9baec4; font-size: 12px; }
            QLabel#state { font-size: 17px; font-weight: 700; }
            QLabel#note { color: #bed0e0; font-size: 13px; }
            QPushButton { border: none; border-radius: 9px; font-weight: 700; }
            QPushButton#stop { color: white; background: #dc303c; font-size: 24px; }
            QPushButton#stop:hover { background: #f23c48; }
            QPushButton#stop:pressed { background: #a71e2d; }
            QPushButton#release { background: #d6e6f8; color: #12273f; font-size: 16px; }
            QPushButton#release:hover { background: #ffffff; }
            QPushButton#release:pressed { background: #a9c9e8; }
            QPushButton#release:disabled { background: #243244; color: #8fa2b8; }
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 15, 18, 16)
        layout.setSpacing(10)
        header = QHBoxLayout()
        header.addWidget(QLabel('OpenArm   /   雙臂', objectName='title'))
        header.addStretch()
        header.addWidget(QLabel('ISAAC SIM', objectName='tag'))
        layout.addLayout(header)
        self.status = QLabel(objectName='state')
        self.note = QLabel(objectName='note')
        self.stop = QPushButton('■   停止雙臂', objectName='stop')
        self.release = QPushButton('解除停止', objectName='release')
        self.stop.setFixedHeight(74)
        self.release.setFixedHeight(43)
        for button in (self.stop, self.release):
            button.setFocusPolicy(Qt.NoFocus)
        self.stop.pressed.connect(lambda: self.request(True))
        self.release.clicked.connect(lambda: self.request(False))
        self.shortcut = QShortcut(QKeySequence(Qt.Key_Space), self)
        self.shortcut.setAutoRepeat(False)
        self.shortcut.activated.connect(lambda: self.request(True))
        for item in (self.status, self.note, self.stop, self.release):
            layout.addWidget(item)
        layout.addWidget(QLabel('面板有焦點時，可按空白鍵停止', objectName='tag'),
                         alignment=Qt.AlignCenter)
        self.refresh()
        self.setFixedSize(320, self.sizeHint().height())
        screen = self.screen().availableGeometry()
        self.move(screen.right() - self.width() - 18, screen.top() + 45)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(15)

    def receive(self, msg):
        self.held = msg.data
        self.last_seen = time.monotonic()

    def request(self, hold):
        if not self.client.service_is_ready() or (not hold and not self.release.isEnabled()):
            self.refresh()
            return
        self.pending = self.client.call_async(SetBool.Request(data=hold))
        self.requested = hold
        self.sent = time.monotonic()
        self.refresh()

    def poll(self):
        if not rclpy.ok():
            QApplication.quit()
            return
        rclpy.spin_once(self.node, timeout_sec=0.)
        if self.pending and self.pending.done():
            result = self.pending.result()
            if result.success:
                self.held = self.requested
            self.pending = None
        self.refresh()

    def refresh(self):
        recent = time.monotonic() - self.last_seen < .75
        connected = recent and self.client.service_is_ready()
        self.release.setEnabled(connected and self.held is True and self.pending is None)
        if self.pending:
            late = time.monotonic() - self.sent > 1.
            state = '未收到確認' if late else ('停止中' if self.requested else '解除中')
            hint, color = '等待 Isaac Sim 回覆，請確認手臂狀態', '#ffcb78'
        elif not connected:
            state, color = '等待模擬連線', '#ffcb78'
            hint = '尚未確認雙臂狀態'
        elif self.held:
            state, color = '已停止 · 保持關節位置', '#ff9299'
            hint = '已取消原軌跡，解除後需重新下令'
        else:
            state, color = '可接收指令', '#62e1bd'
            hint = '停止後，兩臂會保持當下位置'
        self.status.setText(f'<span style="color:{color}">●　{state}</span>')
        self.note.setText(hint)

    def closeEvent(self, event):
        # Keep the stop control available from the taskbar throughout the demo.
        if rclpy.ok():
            event.ignore()
            self.showMinimized()
        else:
            event.accept()


def main():
    # Never let KeyboardInterrupt escape from a Qt timer callback.
    app = QApplication([])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: app.quit())
    node = Node('hold_panel')
    panel = HoldPanel(node)
    panel.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
