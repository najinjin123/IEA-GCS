"""USB bench monitor tests. Never enumerate or open a physical port."""
import csv
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import Qt, QPoint
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMessageBox
import serial
from app import Panel, fonts, install_flight
from fc_serial import com_ports, ComPort
from station import Station, Wire, mav
from test_keyboard import Peer

PORT = ComPort("COM12", "USB Serial Device", "USB VID:PID=1234:5678")
ROOT = Path(__file__).resolve().parents[2]


def info(p=PORT):
    return SimpleNamespace(device=p.device, description=p.description, hwid=p.hwid)


def heartbeat(wire, armed=False, autopilot=3, vehicle=2):
    return wire.send(wire.tx.heartbeat_encode(vehicle, autopilot, 81+128*armed, 4, 4))


class SerialDevice:
    def __init__(self):
        self.rx = bytearray()
        self.tx = bytearray()
        self.opened = False

    def open(self):
        self.opened = True

    def read(self, count):
        data = bytes(self.rx[:count])
        del self.rx[:count]
        return data

    def write(self, data):
        self.tx.extend(data)
        return len(data)

    def close(self):
        self.opened = False


class UsbFixtures(unittest.TestCase):
    def setUp(self):
        self.dev = SerialDevice()
        self.wire = Wire(77, 1)
        self.ports = self.fake("fc_serial.list_ports.comports", [info()])
        self.factory = self.fake("fc_serial.serial.Serial", self.dev)

    def fake(self, name, value):
        p = patch(name, return_value=value)
        self.addCleanup(p.stop)
        return p.start()

    def feed(self, data, dt=.11):
        self.dev.rx.extend(data)
        self.s.step(dt)


class UsbTests(UsbFixtures):
    def setUp(self):
        super().setUp()
        self.s = Station()
        self.addCleanup(self.s.close)
        self.s.select_usb()

    def test_discovery_is_passive_and_checks_identity(self):
        self.ports.return_value += [info(PORT._replace(device=n)) for n in ('COM3','com1','COM0','loop://','COM12')]
        self.assertEqual([p.device for p in com_ports()], ["COM1", "COM3", "COM12"])
        self.assertEqual(self.s.link, "OFF")
        self.assertIsNone(self.s.fc)
        self.ports.return_value = [info(PORT._replace(hwid="changed"))]
        with self.assertRaises(ValueError):
            self.s.connect_usb(PORT)
        with self.assertRaises(ValueError):
            self.s.connect_usb(PORT, 99)
        self.factory.assert_not_called()

    def test_partial_frames_and_source_lock(self):
        s,w = self.s,self.wire
        self.assertTrue(s.connect_usb(PORT,460800))
        self.assertFalse(self.dev.dtr or self.dev.rts)
        self.assertEqual(self.factory.call_args.kwargs['baudrate'],460800)
        self.assertEqual(self.factory.call_args.kwargs['timeout'],0)
        self.assertEqual(s.link,"WAIT")
        self.feed(heartbeat(Wire(1,190))+heartbeat(Wire(0,1))+heartbeat(Wire(4,1),vehicle=6)
                  +heartbeat(Wire(3,1),autopilot=8))
        self.assertIsNone(s.source)
        packet=heartbeat(w)
        self.feed(packet[:5])
        self.assertIsNone(s.source)
        attitude=w.send(w.tx.attitude_encode(111,0.1,-0.2,.3,0,0,0))
        self.feed(packet[5:]+attitude+heartbeat(Wire(1,1),armed=True))
        self.assertEqual(s.source, (77,1))
        self.assertEqual(s.link,"OK")
        self.assertAlmostEqual(s.get("roll"),5.72958,places=4)
        self.assertEqual(s.get("armed"),0)
        self.assertEqual(self.dev.tx,b"")
        self.assertFalse(s.outbox)
        self.feed(heartbeat(w),1.6)
        self.assertIsNone(s.get("roll"))
        self.assertEqual(s.link,"OK")

    def test_request_only_explicit_disarmed_verified_quad(self):
        s,w=self.s,self.wire
        s.connect_usb(PORT)
        self.assertFalse(s.request_instruments())
        for hb in (heartbeat(w,True),heartbeat(w,autopilot=12),heartbeat(w,vehicle=1)):
            self.feed(hb)
            self.assertFalse(s.request_instruments())
        self.feed(heartbeat(w))
        s.step(1.8)
        self.assertFalse(s.request_instruments())
        self.assertEqual(self.dev.tx,b"")
        self.feed(heartbeat(w))
        self.assertTrue(s.request_instruments())
        self.assertFalse(s.request_instruments())
        frames=w.read(bytes(self.dev.tx))
        self.assertEqual([(f.get_type(),f.target_system,f.target_component,f.req_stream_id,
                           f.req_message_rate,f.start_stop) for f in frames],
                         [("REQUEST_DATA_STREAM",77,1,key,rate,1)
                          for key,rate in ((10,10),(2,2),(6,5),(12,2),(3,2))])
        s._subscribe((77,1))
        self.assertEqual(s.outbox,b"")

    def test_missing_heartbeat_stop_and_manual_reconnect(self):
        s=self.s
        s.connect_usb(PORT)
        self.feed(heartbeat(self.wire))
        self.assertEqual(s.get("mode"),4)
        s.step(3.21)
        self.assertEqual(s.link,"LOST")
        self.assertEqual(s.history[-1]["link"],"LOST")
        self.assertIsNone(s.history[-1]["mode"])
        self.assertIsNone(s.get("mode"))
        self.assertIsNone(s.source)
        self.assertFalse(self.dev.opened)
        s.step(10)
        self.assertEqual(self.factory.call_count,1)
        self.assertTrue(s.history)
        self.assertTrue(s.connect_usb(PORT))
        self.assertFalse(s.history)
        self.feed(heartbeat(Wire(12,1)))
        self.assertEqual(s.source,(12,1))
        s.disconnect_usb()
        self.assertEqual(s.link,"OFF")
        self.assertIsNone(s.get("armed"))
        self.assertTrue(s.history)
        self.assertFalse(self.dev.opened)

    def test_unplug_busy_and_bad_write(self):
        s=self.s
        s.connect_usb(PORT)
        self.feed(heartbeat(self.wire))
        with patch.object(self.dev,'read',side_effect=serial.SerialException("disconnected")):
            s.step(.2)
        self.assertEqual(s.link,"LOST")
        self.assertFalse(self.dev.opened)
        previous=list(s.history)
        with patch.object(self.dev,'open',side_effect=PermissionError):
            with self.assertRaises(OSError):
                s.connect_usb(PORT)
        self.assertEqual(previous,list(s.history))
        s.connect_usb(PORT)
        self.feed(heartbeat(self.wire))
        with patch.object(self.dev,'write',return_value=1):
            self.assertFalse(s.request_instruments())
        self.assertEqual(s.link,"LOST")
        self.assertFalse(self.dev.opened)
        self.assertFalse(s.outbox)

    def test_sample_then_real_log_never_mix(self):
        s=self.s
        s.connect_usb(sample=True)
        for i in range(60):
            s.step(.05)
        self.assertEqual(s.transport,"TEST")
        self.assertEqual(s.source,(42,1))
        self.assertFalse(s.request_instruments())
        self.assertAlmostEqual(s.get('volts'),15.84)
        self.assertFalse(self.factory.called)
        self.assertFalse(self.ports.called)
        s.reset()
        s.step(.1)
        self.assertEqual(s.link,"OK")
        s.disconnect_usb()
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"usb.csv"
            for label in ("TEST","USB"):
                s.export(path)
                with path.open(encoding='utf-8-sig') as f:
                    rows=list(csv.DictReader(f))
                self.assertEqual({r['source'] for r in rows},{label})
                if label=="TEST":
                    s.connect_usb(PORT)
                    self.feed(heartbeat(self.wire))
                    self.assertIsNone(s.get("volts"))
        s.change_mode(5762)
        self.assertFalse(self.dev.opened)
        self.assertIsNone(s.usb)
        self.assertEqual(s.transport,"TCP")
        self.assertIsNone(s.source)

    def test_pyserial_memory_loop(self):
        s,w=self.s,self.wire
        # The URL is a test-only pySerial buffer. The UI accepts Windows COM names only.
        loop=serial.serial_for_url("loop://",timeout=0)
        self.addCleanup(loop.close)
        with patch.object(loop,"open"),patch.object(type(loop),"port",new="COM12"):
            self.factory.return_value=loop
            s.connect_usb(PORT)
            loop.write(heartbeat(w)+w.send(w.tx.sys_status_encode(0,0,0,0,16600,90,98,0,0,0,0,0,0)))
            s.step(.1)
            self.assertEqual(s.link,'OK')
            self.assertEqual(s.get("volts"),16.6)
            self.assertEqual(loop.in_waiting,0)
            self.assertTrue(s.request_instruments())
            self.assertEqual(len(w.read(loop.read(512))),5)
            s.disconnect_usb()

    def test_gps_requires_fix_and_recent_position(self):
        s,w=self.s,self.wire
        s.connect_usb(PORT)
        coords=w.send(w.tx.global_position_int_encode(10,374494100,1266534300,21500,1500,0,0,-10,0))
        self.feed(heartbeat(w)+coords)
        self.assertEqual(s.site_readout()[1],"")
        self.feed(w.send(w.tx.gps_raw_int_encode(0,3,0,0,0,0,0,0,0,12)))
        self.assertIn("37.449410",s.site_readout()[1])
        self.assertEqual(s.get("satellites"),12)
        self.assertEqual(s.get("alt"),1.5)
        self.feed(heartbeat(w),1.6)
        self.assertEqual(s.site_readout()[1],"")


class UsbUiTests(UsbFixtures):
    @classmethod
    def setUpClass(cls):
        cls.app=QApplication.instance() or QApplication([])
        fonts()

    def setUp(self):
        super().setUp()
        p=self.p=Panel()
        p.resize(1340,856)
        p.timer.stop()
        install_flight(p)
        p.sim_window.timer.stop()
        p.sim_window.drive_timer.stop()
        self.s=p.s
        p.show()
        self.app.processEvents()

    def tearDown(self):
        self.p.close()
        self.app.removeEventFilter(self.p.sim_window)
        self.p.deleteLater()
        self.app.processEvents()

    def test_switch_from_sitl_even_if_frames_claim_simulator(self):
        p,s=self.p,self.s
        s.change_mode(5762)
        peer=s.tcp=Peer()
        s.connected=True
        s.outbox.extend(b"pending")
        p.action("tab3")
        self.app.processEvents()
        QTest.mouseClick(p,Qt.MouseButton.LeftButton,pos=QPoint(248,230))
        self.assertTrue(peer.closed)
        self.assertEqual(s.transport,'USB')
        self.assertFalse(s.outbox)
        self.assertEqual(p.selected_com,PORT)
        p.action('usb_start')
        w=self.wire=Wire(1,1)
        self.feed(heartbeat(w)+w.send(w.tx.simstate_encode(*([0]*11)))+
                  w.send(w.tx.param_value_encode(b"SIM_SPEEDUP",1.,9,1,0)))
        p.sim_window.redraw()
        self.assertFalse(p.sim_window.launch.isVisible())
        self.assertFalse(s.flight_control.valid())
        for key in ('guide','arm','up','land'):
            self.assertFalse(s.flight_control.request(key))
        for key in (Qt.Key.Key_F5,Qt.Key.Key_W,Qt.Key.Key_Up,Qt.Key.Key_Space):
            QTest.keyClick(p,key)
        p.advance(.1)
        self.assertFalse(p.sim_window.isVisible())
        self.assertEqual(s.inputs,(0,0,0,0))
        self.assertEqual(self.dev.tx,b"")
        self.assertFalse(s.outbox)
        for tab in range(4):
            p.action('tab'+str(tab))
            self.assertFalse(p.grab().isNull())
        p.action("usb_request")
        self.assertEqual(len(w.read(bytes(self.dev.tx))),5)
        p.action("usb_stop")
        self.assertFalse(self.dev.opened)
        with patch.object(QMessageBox,"question",return_value=QMessageBox.StandardButton.No):
            p.action('source1')
        self.assertTrue(s.usb)
        with patch.object(QMessageBox,"question",return_value=QMessageBox.StandardButton.Yes):
            p.action('source1')
        self.assertEqual(s.transport,"DEMO")
        self.assertIsNotNone(s.fc)

    def test_no_device_path_and_launcher(self):
        self.ports.return_value=[]
        p,s=self.p,self.s
        p.action('usb_select')
        self.assertEqual(p.tab,3)
        p.grab()
        self.assertNotIn('usb_start',dict(p.zones))
        p.action('usb_sample')
        p.advance(.1)
        self.assertEqual(s.link,'OK')
        self.assertIn("TEST",p.windowTitle())
        p.grab()
        self.assertNotIn('usb_request',dict(p.zones))
        self.factory.assert_not_called()
        p.action('usb_stop')
        self.assertEqual(s.link,'OFF')
        self.assertIn('IEA-GCS.cmd --fc',(ROOT/'Connect-FC.cmd').read_text())
        self.assertNotIn('wsl',(ROOT/'Connect-FC.cmd').read_text().lower())
        self.assertIn('pyserial==3.5',(ROOT/'src/requirements.txt').read_text())


if __name__ == "__main__":
    unittest.main()
