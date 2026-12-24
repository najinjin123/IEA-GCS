"""Two independent simulated COM connections. No physical port is ever opened."""
import csv
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication
from app import fonts
from fc_serial import ComPort
from flight import Wire
from rp3 import Rp3Check
from rp3_ui import Rp3Dialog
from test_usb import UsbFixtures, SerialDevice, ROOT, info, heartbeat


TX = ComPort("COM3", "Ranger", "serial1")
RX = ComPort("COM8", "UART adapter", "serial2")


class CheckTests(UsbFixtures):
    def setUp(self):
        super().setUp()
        self.ports.return_value = [info(TX), info(RX)]
        self.rx = SerialDevice()
        self.factory.side_effect = [self.rx, self.dev]
        self.clock = self.fake("rp3.time.monotonic", 100.)
        self.check = Rp3Check("RP3", TX, RX)
        self.addCleanup(self.check.stop)
        self.wire = Wire(254, 190)

    def step(self, elapsed, check=None):
        self.clock.return_value = 100. + elapsed
        (check or self.check).tick()

    def csv(self, check):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"trial.csv"
            check.export(path)
            with path.open(encoding="utf-8-sig") as f:
                return list(csv.DictReader(f))

    def ping(self, seq=None, stamp=None, origin=None, target=0):
        row = self.check.rows[-1]
        w = origin or self.wire
        return w.send(w.tx.ping_encode(row.stamp if stamp is None else stamp,
                                       row.seq if seq is None else seq, target, 0))

    def test_mandatory_distinct_ports_and_selected_identity(self):
        for mode, tx, rx in (("RP3", TX, None), ("RP3", TX, TX),
                             ("RP3", TX, TX._replace(hwid="other")), ("USB", None, None)):
            with self.assertRaises(ValueError):
                Rp3Check(mode, tx, rx)
        self.ports.return_value = [info(TX._replace(hwid="new")), info(RX)]
        self.check.start()
        self.assertEqual(self.check.status, "ERROR")
        self.assertFalse(self.rx.opened or self.dev.opened)
        self.assertEqual(self.factory.call_count, 1)
        self.assertFalse(self.rx.tx or self.dev.tx)

    def test_one_port_is_ten_heartbeats_only(self):
        self.factory.side_effect = [self.dev]
        t = Rp3Check("USB", TX, RX)
        t.start()
        self.assertFalse(self.dev.tx)
        for n in range(101):
            self.step(n/10, t)
        self.assertEqual(t.status, "DONE")
        sent = self.wire.read(bytes(self.dev.tx))
        self.assertEqual([m.get_type() for m in sent], ["HEARTBEAT"]*10)
        self.assertEqual((len(t.rows), t.tx.sent, t.count), (10, 10, 0))
        self.assertFalse(self.dev.opened or t.tx.sending)
        self.assertIsNone(t.rx_port)
        self.assertEqual(self.factory.call_count, 1)
        self.assertEqual({r["result"] for r in self.csv(t)}, {"USB_ONLY"})

    def test_compare_real_wire_bytes_two_ports_drop_duplicate_and_reorder(self):
        t = self.check
        t.base = 0xfffffffa
        t.start()
        self.assertEqual([self.dev.port, self.rx.port], ["COM3", "COM8"])
        self.assertFalse(self.dev.dtr or self.dev.rts or self.rx.dtr or self.rx.rts)
        self.assertEqual([c.kwargs["baudrate"] for c in self.factory.call_args_list], [460800]*2)
        sent_bytes, saved, types = 0, None, []
        for i in range(12):
            self.step(i)
            block = bytes(self.dev.tx[sent_bytes:])
            sent_bytes += len(block)
            for m in self.wire.read(block):
                types.append(m.get_type())
                raw = m.get_msgbuf()
                if m.get_type() != "PING":
                    self.rx.rx.extend(raw)
                elif i == 4:
                    saved = raw
                elif i != 7:
                    self.rx.rx.extend(raw)
                    if i == 5:
                        self.rx.rx.extend(saved)
                    if i == 9:
                        self.rx.rx.extend(raw)
            self.step(i+.10)
        self.step(12)
        self.step(14)
        self.assertEqual(t.status, "DONE")
        self.assertFalse(self.dev.opened or self.rx.opened or self.rx.tx or t.tx.sending)
        self.assertEqual(types, ["HEARTBEAT"]*2 + ["HEARTBEAT", "PING"]*10)
        self.assertEqual((t.count, t.duplicates, t.errors), (9, 1, 0))
        self.assertEqual(t.rows[6].seq, 0)
        self.assertEqual(t.rows[2].delay_ms, 1100.)
        self.assertIsNone(t.rows[5].delay_ms)
        self.assertEqual(t.average_ms, 211.1)
        rows = self.csv(t)
        self.assertEqual(len(rows), 10)
        self.assertEqual((rows[5]["result"], rows[5]["elapsed_ms"]), ("NOT_SEEN", ""))
        self.assertEqual(rows[6]["ping_seq"], "0")

    def test_reject_echo_old_data_bad_crc_wrong_source_and_ping_response(self):
        t = self.check
        t.start()
        for i in range(3):
            self.step(i)
        self.dev.rx.extend(self.ping())  # local echo, never RX evidence
        corrupt = bytearray(self.ping())
        corrupt[-1] ^= 1
        self.rx.rx.extend(corrupt + self.ping(stamp=1) + self.ping(seq=t.base ^ 1) +
                          self.ping(origin=Wire(253, 190)) + self.ping(target=254))
        self.step(2.1)
        self.assertGreater(t.errors, 0)
        self.assertEqual(t.count, 0)
        frame = self.ping()
        self.rx.rx.extend(frame[:8])
        self.step(2.2)
        self.assertEqual(t.count, 0)
        self.rx.rx.extend(frame[8:])
        self.step(2.3)
        self.assertEqual((t.count, t.rows[0].delay_ms), (1, 300.))

    def test_stop_on_fc_heartbeat_either_side(self):
        for which in (self.dev, self.rx):
            self.factory.side_effect = [self.rx, self.dev]
            t = Rp3Check("RP3", TX, RX)
            t.start()
            which.rx.extend(heartbeat(Wire(1, 1)))
            self.step(0, t)
            self.assertEqual(t.status, "ERROR")
            self.assertFalse(self.dev.opened or self.rx.opened or self.dev.tx or self.rx.tx)

    def test_read_failure_stops_both(self):
        t = self.check
        t.start()
        self.step(0)
        with patch.object(self.rx, "read", side_effect=OSError("unplugged")):
            self.step(1)
        self.assertEqual((t.status, t.tx.sent), ("ERROR", 1))
        self.assertFalse(self.dev.opened or self.rx.opened)
        self.step(2)
        self.assertEqual(self.factory.call_count, 2)

    def test_partial_write_and_suspension_are_terminal(self):
        t = self.check
        t.start()
        self.step(0)
        self.step(1)
        with patch.object(self.dev, "write", side_effect=[len(self.dev.tx)//2, 2]):
            self.step(2)
        self.assertFalse(t.rows or self.dev.opened or self.rx.opened)
        self.assertEqual(t.status, "ERROR")
        self.factory.side_effect = [self.dev]
        t = Rp3Check("USB", TX)
        t.start()
        self.step(6, t)
        self.assertEqual(t.status, "ERROR")
        self.assertFalse(t.tx.sent or self.dev.opened)

    def test_no_second_port_traffic_does_not_pass(self):
        t = self.check
        t.start()
        for i in range(15):
            self.step(i)
        self.assertEqual((t.status, t.count), ("DONE", 0))
        self.assertEqual({r["result"] for r in self.csv(t)}, {"NOT_SEEN"})
        self.assertIsNone(t.average_ms)

    def test_demo_has_no_port_access(self):
        t = Rp3Check("DEMO", TX, RX)
        t.start()
        for i in range(101):
            self.step(i/10, t)
        self.assertEqual((t.status, t.count), ("DONE", 10))
        self.assertFalse(t.tx.sent or self.factory.called or self.ports.called)
        self.assertEqual({r["mode"] for r in self.csv(t)}, {"DEMO"})

    def test_dialog_gates_and_close(self):
        app = QApplication.instance() or QApplication([])
        fonts()
        d = Rp3Dialog()
        d.show()
        app.processEvents()
        self.assertFalse(d.go.isEnabled())
        d.choose("RP3")
        d.boxes[0].setCurrentIndex(1)
        d.boxes[1].setCurrentIndex(1)
        d.confirm.setChecked(True)
        self.assertFalse(d.go.isEnabled())
        d.boxes[1].setCurrentIndex(2)
        self.assertTrue(d.go.isEnabled())
        self.factory.assert_not_called()
        d.go.click()
        d.timer.stop()
        self.assertTrue(d.trial.running)
        self.assertFalse(d.tabs["USB"].isEnabled() or d.go.isEnabled() or d.save.isEnabled())
        self.step(0, d.trial)
        self.step(1, d.trial)
        self.step(2, d.trial)
        d.reject()
        self.assertFalse(self.rx.opened or self.dev.opened or d.trial.running)
        self.assertEqual(self.csv(d.trial)[0]["result"], "INCOMPLETE")
        d.deleteLater()
        app.processEvents()
        self.assertIn("IEA-GCS.cmd --rp3", (ROOT/"Test-ELRS.cmd").read_text())


if __name__ == "__main__":
    unittest.main()
