"""Run with python -m unittest discover -s tests -v."""

import os
import csv
import subprocess
import socket
import sys
import tempfile
import unittest
from pathlib import Path
from math import pi

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication
from PySide6.QtCore import QEvent, QPoint, Qt
from PySide6.QtGui import QFocusEvent
from PySide6.QtTest import QTest

from app import Panel, fonts
from station import Station, COLUMNS, Wire, mav


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.s = Station()

    def tearDown(self):
        self.s.close()

    def test_sitl_tcp_request_whitelist_and_recovery(self):
        s = self.s
        s.change_mode(5762)
        remote = Wire(1, 1)
        for cycle in range(2):
            s.tcp, server = socket.socketpair()
            s.connected = True
            s.attempt = s.t
            s.tcp.setblocking(False)
            server.settimeout(0.5)
            with server:
                # A GCS heartbeat must never trigger a subscription.
                server.sendall(remote.send(remote.tx.heartbeat_encode(6, 8, 0, 0, 4)))
                s.step(0.03)
                self.assertFalse(s.requests_sent)
                packet = remote.send(remote.tx.heartbeat_encode(2, 3, 81, 0, 3))
                server.sendall(packet[:8])
                s.step(0.03)
                self.assertFalse(s.requests_sent)
                server.sendall(
                    packet[8:] + remote.send(remote.tx.attitude_encode(1000, pi / 6, 0, 0, 0, 0, 0))
                )
                server.sendall(
                    remote.send(
                        remote.tx.servo_output_raw_encode(42, 0, 1000, 1250, 1570, 2000, 0, 0, 0, 0)
                    )
                )
                for _ in range(5):
                    s.step(0.03)
                self.assertEqual(s.link, "OK")
                self.assertEqual(s.get("armed"), 0)
                self.assertAlmostEqual(s.get("roll"), 30, 4)
                self.assertEqual([s.get("out%d" % i) for i in range(1, 5)], [1000, 1250, 1570, 2000])
                self.assertIsNone(s.get("m1"))
                messages = []
                while len(messages) < 6:
                    messages += remote.read(server.recv(4096))
                self.assertEqual([int(m.param1) for m in messages], [30, 32, 33, 1, 147, 36])
                self.assertTrue(
                    all(m.get_type() == "COMMAND_LONG" and m.command == 511 for m in messages)
                )
                s.inputs = (1, 1, 1, 1)
                server.sendall(packet)
                s.step(0.1)
                server.settimeout(0.05)
                with self.assertRaises(socket.timeout):
                    server.recv(256)
            s.step(0.05)
            self.assertEqual(s.link, "LOST")
            self.assertIsNone(s.get("roll"))
            s.retry_at = 0
            s.wire = Wire(254, 190)

    def test_udp_never_requests_stream(self):
        s = self.s
        s.change_mode(18550)
        remote = Wire(1, 1)
        s.ingest(remote.send(remote.tx.heartbeat_encode(2, 3, 81, 0, 3)))
        self.assertEqual(s.link, "OK")
        self.assertFalse(s.outbox)
        with self.assertRaises(ValueError):
            s.change_mode(5762, "0.0.0.0")
        self.assertEqual(s.transport, "UDP")

    def test_frame_integrity(self):
        s = self.s
        wire = Wire(1, 1)
        packet = wire.send(wire.tx.attitude_encode(100, pi / 4, -pi / 6, -pi / 2, 0, 0, 0))
        s.ingest(packet[:8])
        self.assertEqual(s.get("roll"), 0)
        s.ingest(packet[8:])
        self.assertAlmostEqual(s.get("roll"), 45, 4)
        self.assertAlmostEqual(s.get("pitch"), -30, 4)
        self.assertAlmostEqual(s.get("yaw"), 270, 4)
        s.ingest(packet[:-1] + bytes([packet[-1] ^ 1]))
        self.assertGreater(s.bad_count, 0)
        wire2 = Wire(2, 1)
        s.ingest(wire2.send(wire2.tx.attitude_encode(101, 0, 0, 0, 0, 0, 0)))
        self.assertAlmostEqual(s.get("roll"), 45, 4)

    def test_silent_sensor_with_live_heartbeat(self):
        s = self.s
        s.t = 2
        wire = Wire(1, 1)
        s.ingest(wire.send(wire.tx.heartbeat_encode(2, 3, 0, 0, 4)))
        self.assertEqual(s.link, "OK")
        self.assertIsNone(s.get("roll"))
        self.assertIsNotNone(s.get("amps"))

    def test_battery_unavailable(self):
        w = Wire(1, 1)
        self.s.ingest(w.send(w.tx.sys_status_encode(0, 0, 0, 0, 65535, -1, -1, 0, 0, 0, 0, 0, 0)))
        for k in ("volts", "amps", "pct"):
            self.assertIsNone(self.s.get(k))

    def test_udp_from_another_process(self):
        s = self.s
        s.change_mode(18550)
        self.assertEqual(s.link, "WAIT")
        sender = """
import socket,math
from pymavlink.dialects.v20 import common
m=common.MAVLink(None,srcSystem=7,srcComponent=1)
u=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
for msg in (m.heartbeat_encode(2,3,0,0,4),m.attitude_encode(300,math.pi/6,-math.pi/3,-math.pi/4,0,0,0),m.local_position_ned_encode(300,1,2,-15,3,4,-1)):
    u.sendto(msg.pack(m),('127.0.0.1',18550))
u.settimeout(.15)
try:
    u.recv(128)
except socket.timeout:
    pass
else:
    raise AssertionError('unexpected command')
u.close()
"""
        child = subprocess.Popen([sys.executable, "-c", sender])
        for _ in range(500):
            s.step(0.002)
            if child.poll() is not None:
                break
            import time

            time.sleep(0.005)
        self.assertEqual(child.wait(timeout=10), 0)
        s.step(0.02)
        self.assertEqual(s.source, (7, 1))
        self.assertEqual(s.link, "OK")
        self.assertAlmostEqual(s.get("roll"), 30, 4)
        self.assertAlmostEqual(s.get("yaw"), 315, 4)
        self.assertEqual(
            [s.get(k) for k in ("alt", "east", "north", "speed", "vz")], [15.0, 2.0, 1.0, 5.0, 1.0]
        )
        self.assertIsNone(s.get("volts"))
        s.step(3.3)
        self.assertEqual(s.link, "LOST")
        self.assertIsNone(s.get("alt"))
        s.change_mode(0)
        self.assertEqual(s.link, "OK")
        self.assertEqual(s.get("alt"), 12.0)

    def test_watchdog_and_csv(self):
        s = self.s
        s.inputs = (1, 1, 1, 1)
        for _ in range(25):
            s.step(0.05)
        self.assertLess(s.get("pitch"), -13)
        self.assertGreater(s.get("roll"), 15)
        self.assertGreater(s.get("alt"), 13)
        self.assertGreater(s.get("yaw"), 100)
        s.toggle_drop()
        self.assertEqual(s.link, "HOLD")
        for _ in range(8):
            s.step(0.05)
        self.assertEqual(s.fc.target, (0, 0, 0, 0))
        for _ in range(38):
            s.step(0.05)
        self.assertEqual(s.link, "LOST")
        self.assertIsNone(s.get("alt"))
        s.toggle_drop()
        for _ in range(13):
            s.step(0.05)
        self.assertEqual(s.link, "OK")
        self.assertLess(abs(s.get("roll")), 3)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "비행.csv"
            s.export(path)
            with path.open(encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                self.assertEqual(tuple(reader.fieldnames), COLUMNS)
                logs = list(reader)
            self.assertTrue(any(row["link"] == "LOST" and row["roll_deg"] == "" for row in logs))
            self.assertEqual(logs[-1]["link"], "OK")


class UITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        fonts()

    def setUp(self):
        self.w = Panel()
        self.w.timer.stop()
        self.w.resize(1340, 856)
        self.w.show()
        self.app.processEvents()

    def tearDown(self):
        self.w.close()

    def test_keyboard_focus_and_pause(self):
        w = self.w
        QTest.keyPress(w, Qt.Key.Key_W)
        for _ in range(30):
            w.advance(0.033)
        self.assertLess(w.s.get("pitch"), -15)
        QTest.keyRelease(w, Qt.Key.Key_W)
        for _ in range(35):
            w.advance(0.033)
        self.assertLess(abs(w.s.get("pitch")), 3)
        QTest.keyPress(w, Qt.Key.Key_A)
        w.advance(0.05)
        self.assertEqual(w.s.inputs[1], -1)
        self.app.sendEvent(w, QFocusEvent(QEvent.Type.FocusOut))
        w.advance(0.05)
        self.assertEqual(w.s.inputs, (0, 0, 0, 0))
        QTest.keyClick(w, Qt.Key.Key_Space)
        t = w.s.t
        w.advance(0.1)
        self.assertEqual(w.s.t, t)
        QTest.keyClick(w, Qt.Key.Key_Space)
        w.advance(0.1)
        self.assertGreater(w.s.t, t)

    def test_mouse_buttons_tabs_render(self):
        w = self.w
        QTest.mousePress(w, Qt.MouseButton.LeftButton, pos=QPoint(979, 692))
        for _ in range(25):
            w.advance(0.04)
        self.assertGreater(w.s.get("roll"), 13)
        QTest.mouseRelease(w, Qt.MouseButton.LeftButton, pos=QPoint(979, 692))
        self.assertFalse(w.held)
        QTest.mouseClick(w, Qt.MouseButton.LeftButton, pos=QPoint(744, 601))
        self.assertEqual(w.span, 30)
        for i in range(4):
            QTest.mouseClick(w, Qt.MouseButton.LeftButton, pos=QPoint(277 + 146 * i, 34))
            self.assertEqual(w.tab, i)
            self.assertFalse(w.grab().isNull())
        w.action("tab0")
        w.action("drop")
        for _ in range(48):
            w.advance(0.05)
        self.assertEqual(w.s.link, "LOST")
        self.assertFalse(w.grab().isNull())


if __name__ == "__main__":
    unittest.main()
