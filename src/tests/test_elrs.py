"""Radio monitor and controls, tested entirely against fake serial devices."""
import csv
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication, QMessageBox
from PySide6.QtTest import QTest
from PySide6.QtCore import Qt
from app import Panel, fonts, install_flight
from station import Station, Wire, mav
from test_usb import PORT, ROOT, UsbFixtures, heartbeat, info


class RadioTests(UsbFixtures):
    def setUp(self):
        super().setUp()
        self.s = Station()
        self.s.select_usb(elrs=True)
        self.addCleanup(self.s.close)
        self.u = self.s.usb
        self.radio = Wire(51, 68)

    def packet(self, rssi=160, remote=147, free=89):
        w = self.radio
        return w.send(w.tx.radio_status_encode(rssi, remote, free, 50, 49, 0, 0))

    def test_passive_start_and_identity(self):
        self.assertFalse(self.u.toggle_heartbeat())
        with self.assertRaises(ValueError):
            self.s.connect_usb(PORT, 115200)
        self.ports.return_value = [info(PORT._replace(hwid="other"))]
        with self.assertRaises(ValueError):
            self.s.connect_usb(PORT)
        self.factory.assert_not_called()
        self.ports.return_value = [info()]
        self.s.connect_usb(PORT)
        self.assertFalse(self.dev.dtr or self.dev.rts)
        self.assertEqual(self.factory.call_args.kwargs["baudrate"], 460800)
        self.s.step(60)
        self.assertTrue(self.u.active)
        self.assertEqual(self.s.transport, "ELRS")
        self.assertEqual(self.s.link, "WAIT")
        self.assertFalse(self.dev.tx or self.s.outbox or self.s.source)

    def test_only_explicit_gcs_heartbeat_once_per_second_no_bursts_or_echo(self):
        s, u = self.s, self.u
        s.connect_usb(PORT)
        self.assertTrue(u.toggle_heartbeat())
        s.step(.25)
        self.assertEqual(u.sent, 1)
        self.feed(bytes(self.dev.tx), .5)
        self.assertFalse(s.source or u.frames or s.rx_count)
        self.assertEqual(s.link, "WAIT")
        self.assertFalse(u.toggle_heartbeat())
        self.assertTrue(u.toggle_heartbeat())
        s.step(.25)
        self.assertEqual(u.sent, 1)
        s.step(.25)
        s.step(15)
        self.assertEqual(u.sent, 3)
        parsed = self.wire.read(bytes(self.dev.tx))
        self.assertEqual(len(parsed), 3)
        for i, msg in enumerate(parsed):
            self.assertEqual(msg.get_type(), "HEARTBEAT")
            self.assertEqual(msg.get_seq(), i)
            self.assertEqual(msg.type, mav.MAV_TYPE_GCS)
            self.assertEqual(msg.autopilot, mav.MAV_AUTOPILOT_INVALID)
            self.assertEqual((msg.base_mode, msg.custom_mode), (0, 0))
        self.assertFalse(u.toggle_heartbeat())
        s.step(10)
        self.assertEqual(u.sent, 3)
        s.disconnect_usb()
        self.assertFalse(u.active or u.sending)
        s.connect_usb(PORT)
        s.step(10)
        self.assertFalse(u.sent or u.sending)

    def test_raw_metrics_do_not_establish_fc_and_expire(self):
        s, u = self.s, self.u
        s.connect_usb(PORT)
        packet = self.packet()
        self.feed(packet[:7])
        self.assertFalse(u.frames)
        self.feed(packet[7:])
        self.assertEqual(u.values(s.t), (160, 147, 89))
        self.assertIsNone(s.source)
        self.assertEqual(s.link, "WAIT")
        self.assertFalse(s.ardu_quad or s.rx_count or s.map_position())
        self.feed(self.packet(255, 255, 101))
        self.assertEqual(u.values(s.t), (None, None, None))
        self.feed(self.packet(0, 0, 0))
        self.assertEqual(u.values(s.t), (0, 0, 0))
        self.feed(b'\xff\x01\x00')
        self.assertGreater(s.bad_count, 0)
        s.step(3.21)
        self.assertEqual(u.values(s.t), (None, None, None))
        self.assertTrue(u.active)
        self.assertEqual(u.frames, 3)

    def test_fc_timeout_does_not_close_usb_and_recovery_does_not_revive_old_data(self):
        s, u, w = self.s, self.u, self.wire
        s.connect_usb(PORT)
        voltage = w.send(w.tx.sys_status_encode(0, 0, 0, 0, 15840, 31, 76, 0, 0, 0, 0, 0, 0))
        self.feed(heartbeat(w) + voltage)
        self.assertEqual(s.link, "OK")
        self.assertEqual(s.get("volts"), 15.84)
        self.assertFalse(s.can_request_instruments() or s.request_instruments() or u.request_instruments(s.source))
        self.assertFalse(self.dev.tx or s.outbox)
        self.feed(self.packet(), 3.21)
        self.assertTrue(u.active)
        self.assertEqual(s.link, "LOST")
        self.assertEqual(u.values(s.t), (160, 147, 89))
        self.feed(heartbeat(Wire(23, 1)))
        self.assertEqual(s.link, "LOST")
        self.feed(heartbeat(w))
        self.assertEqual(s.link, "OK")
        self.assertIsNone(s.get("volts"))
        self.assertTrue(s.ardu_quad)
        s.disconnect_usb()
        self.assertEqual(u.values(s.t), (None, None, None))

    def test_io_faults_disable_tx_and_do_not_retry(self):
        for method, effect in (("read", {"side_effect": OSError("lost")}),
                               ("write", {"return_value": 1}),
                               ("write", {"side_effect": OSError("busy")})):
            self.s.connect_usb(PORT)
            self.u.toggle_heartbeat()
            with patch.object(self.dev, method, **effect):
                self.s.step(.1)
            self.assertFalse(self.u.active or self.u.sending or self.u.sent or self.dev.opened)
            self.assertEqual(self.s.link, "LOST")
            self.assertTrue(self.u.error)
            self.s.step(1)
            self.assertFalse(self.u.active)

    def test_sample_no_port_and_isolated_csv(self):
        s, u = self.s, self.u
        s.connect_usb(sample=True)
        s.step(.1)
        self.assertFalse(u.toggle_heartbeat())
        self.assertEqual(s.transport, "RFTEST")
        self.assertEqual(s.link, "WAIT")
        self.assertFalse(s.fc or s.source or s.map_position())
        s.reset()
        s.step(.1)
        self.assertEqual(u.frames, 1)
        self.factory.assert_not_called()
        self.ports.assert_not_called()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"data.csv"
            for source in ("RFTEST", "ELRS", "USB"):
                s.export(path)
                with path.open(encoding="utf-8-sig") as f:
                    rows = list(csv.DictReader(f))
                self.assertEqual({row["source"] for row in rows}, {source})
                if source == "RFTEST":
                    self.assertEqual(rows[0]["radio_rssi_raw"], "156")
                    self.assertEqual(rows[0]["gcs_hb_written"], "0")
                    s.disconnect_usb()
                    s.connect_usb(PORT)
                    u.toggle_heartbeat()
                    s.step(.1)
                elif source == "ELRS":
                    self.assertEqual(rows[0]["radio_rssi_raw"], "")
                    self.assertEqual(rows[0]["gcs_hb_written"], "1")
                    s.select_usb()
                    self.assertFalse(u.active or u.sending)
                    s.connect_usb(PORT)
                    s.step(.1)
                else:
                    self.assertNotIn("radio_rssi_raw", rows[0])

    def test_panel_uses_explicit_port_and_locks_real_control(self):
        app = QApplication.instance() or QApplication([])
        fonts()
        panel = Panel()
        panel.timer.stop()
        install_flight(panel)
        win = panel.sim_window
        win.timer.stop()
        win.drive_timer.stop()
        try:
            panel.action("usb_elrs")
            panel.show()
            app.processEvents()
            self.assertIsNone(panel.selected_com)
            self.assertNotIn("usb_start", dict(panel.zones))
            panel.action("usb_start")
            self.factory.assert_not_called()
            panel.selected_com = PORT
            panel.action("usb_start")
            panel.grab()
            self.assertIn("usb_heartbeat", dict(panel.zones))
            self.assertNotIn("usb_request", dict(panel.zones))
            self.dev.rx.extend(heartbeat(self.wire))
            panel.advance(.1)
            self.assertEqual(panel.s.link, "OK")
            panel.action("usb_request")
            for key in (Qt.Key.Key_F5, Qt.Key.Key_Up, Qt.Key.Key_W):
                QTest.keyClick(panel, key)
            for action in ("guide", "arm", "up", "land"):
                self.assertFalse(panel.s.flight_control.request(action))
            self.assertFalse(panel.s.outbox or self.dev.tx or win.isVisible())
            panel.action("usb_heartbeat")
            panel.advance(.1)
            self.assertEqual(panel.s.usb.sent, 1)
            for i in range(4):
                panel.action(f"tab{i}")
                self.assertFalse(panel.grab().isNull())
            with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes):
                panel.action("usb_select")
            self.assertEqual(panel.s.transport, "USB")
            self.assertFalse(self.dev.opened)
            self.assertEqual(panel.baud, 115200)
            self.assertIn("IEA-GCS.cmd --elrs", (ROOT/"Connect-ELRS.cmd").read_text())
        finally:
            panel.close()
            app.removeEventFilter(win)
            panel.deleteLater()
            app.processEvents()


if __name__ == "__main__":
    unittest.main()
