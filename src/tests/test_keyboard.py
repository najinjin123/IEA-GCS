"""Qt events and full MAVLink frames, with no open network or real vehicle."""
import math
import os
import unittest
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import Qt, QEvent
from PySide6.QtGui import QKeyEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from app import Panel, fonts
from station import Wire
from sitl_control import install_flight, FlightKeys

K = Qt.Key


class Peer:
    def __init__(self):
        self.mav = Wire(1, 1)
        self.frames = []
        self.endpoint = ("127.0.0.1", 5762)
        self.closed = False

    def getpeername(self):
        return self.endpoint

    def send(self, data):
        if self.closed:
            raise OSError("peer unavailable")
        self.frames.extend(self.mav.read(data))
        return len(data)

    def close(self):
        self.closed = True

    @property
    def targets(self):
        return [(m.vx, m.vy, m.vz, m.yaw_rate) for m in self.frames
                if m.get_type() == "SET_POSITION_TARGET_LOCAL_NED"]


class KeyboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        fonts()

    def setUp(self):
        self.panel = Panel()
        self.panel.timer.stop()
        self.panel.resize(1340, 856)
        self.station = self.panel.s
        self.station.change_mode(5762)
        install_flight(self.panel)
        self.win = self.panel.sim_window
        self.win.timer.stop()
        self.win.drive_timer.stop()
        self.ctrl = self.win.motion
        self.assertTrue(self.win.motion_ok)
        self.t = self.win.f.now()
        self.win.f.now = lambda: self.t
        self.panel.show()
        self.app.processEvents()
        QTest.keyClick(self.panel, K.Key_F5)
        self.app.processEvents()
        self.assertTrue(self.win._focused())
        self.station.tcp = self.peer = Peer()
        self.station.connected = True

    def tearDown(self):
        self.panel.close()
        self.app.removeEventFilter(self.win)
        self.panel.deleteLater()
        self.app.processEvents()

    def telemetry(self, mode=4, armed=True, landed=2, h=3., prove=True, dt=.1):
        self.t += dt
        self.station.t += dt
        wire = self.peer.mav
        tx = wire.tx
        msgs = [tx.heartbeat_encode(2, 3, 81 | (128 if armed else 0), mode, 4)]
        if prove:
            msgs += [tx.simstate_encode(*([0]*11)), tx.param_value_encode(b'SIM_SPEEDUP',1.,9,1,0)]
        msgs += [tx.extended_sys_state_encode(0,landed),
                 tx.global_position_int_encode(0,0,0,584000,round(h*1000),0,0,0,0),
                 tx.local_position_ned_encode(0,0,0,-h,0,0,0),
                 tx.attitude_encode(0,0,0,0,0,0,0)]
        self.station.ingest(b''.join(wire.send(m) for m in msgs))
        self.peer.send(self.station.outbox)
        self.station.outbox.clear()
        self.win.redraw()
        self.win._drive()

    def test_verified_takeoff_flight_and_land(self):
        w = self.win
        self.telemetry(0,False,1,0)
        QTest.keyClick(w, K.Key_W)
        self.assertFalse(self.peer.targets)
        w.buttons["guide"].click()
        self.assertEqual(self.peer.frames[-1].command, 176)
        self.telemetry(4,False,1,0)
        w.buttons["arm"].click()
        self.assertEqual(w.buttons["arm"].text(), "시동 확인")
        self.telemetry(4,False,1,0,dt=.6)
        w.buttons["arm"].click()
        self.assertEqual(self.peer.frames[-1].command,400)
        self.telemetry(4,True,1,0)
        w.buttons["up"].click()
        self.assertEqual(self.peer.frames[-1].command,22)
        self.telemetry(4,True,3,1.)
        QTest.keyClick(w,K.Key_W)
        self.assertFalse(self.peer.targets)
        for i in range(13):
            self.telemetry()
        self.assertTrue(self.ctrl.ready())
        QTest.keyPress(w,K.Key_W)
        self.assertEqual(self.peer.targets[-1],(1.,0.,0.,0.))
        w.buttons["land"].click()
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)
        self.assertEqual(self.peer.frames[-1].command,176)
        self.assertEqual(self.peer.frames[-1].param2,9)
        self.telemetry(9,True,4,1.)
        self.telemetry(9,False,1,0.)
        self.assertFalse(self.ctrl.ready())
        self.assertFalse(self.ctrl.held)
        self.assertIn("DISARMED",w.reading.text())

    def test_all_eight_directions(self):
        self.telemetry()
        for key, vec in [(K.Key_W,(1,0,0,0)),(K.Key_S,(-1,0,0,0)),
                         (K.Key_A,(0,-1,0,0)),(K.Key_D,(0,1,0,0)),
                         (K.Key_Up,(0,0,-.5,0)),(K.Key_Down,(0,0,.5,0)),
                         (K.Key_Left,(0,0,0,-math.pi/6)),(K.Key_Right,(0,0,0,math.pi/6))]:
            QTest.keyPress(self.win, key)
            m = self.peer.frames[-1]
            self.assertEqual((m.coordinate_frame,m.type_mask),(9,1479))
            for actual, val in zip(self.peer.targets[-1],vec):
                self.assertAlmostEqual(actual,val,6)
            QTest.keyRelease(self.win,key)
            self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)

    def test_hold_diagonal_turn_climb_stop(self):
        self.telemetry()
        w = self.win
        QTest.keyClick(w, K.Key_2)
        self.assertEqual(self.panel.tab,1)
        for k in (K.Key_W,K.Key_D,K.Key_Right,K.Key_Up):
            QTest.keyPress(w,k)
        n = len(self.peer.targets)
        for _ in range(120):
            self.telemetry(dt=.025)
        self.assertGreaterEqual(len(self.peer.targets)-n,23)
        for x,y,z,r in self.peer.targets[n:]:
            self.assertAlmostEqual(math.hypot(x,y),1.,6)
            self.assertAlmostEqual(x,y)
            self.assertAlmostEqual(r,math.pi/6,6)
            self.assertEqual(z,-.5)
        QTest.keyRelease(w, K.Key_D)
        self.assertEqual(self.peer.targets[-1][:2],(1.,0.))
        QTest.keyPress(w,K.Key_Space)
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)
        QTest.keyClick(w,K.Key_A)
        QTest.keyRelease(w,K.Key_Space)
        self.telemetry(dt=.12)
        self.telemetry(dt=.12)
        self.assertEqual(self.peer.targets[-3:],[FlightKeys.ZERO]*3)
        self.assertFalse(self.ctrl.held)
        self.assertIn("키보드 준비",w.key_info.text())

    def test_deactivate_close_and_repeat(self):
        self.telemetry()
        QTest.keyPress(self.win, K.Key_W)
        self.app.sendEvent(self.win, QEvent(QEvent.Type.WindowDeactivate))
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)
        self.app.sendEvent(self.win,QKeyEvent(QEvent.Type.KeyPress,K.Key_W,Qt.KeyboardModifier.NoModifier,"w",True,2))
        self.assertFalse(self.ctrl.held)
        QTest.keyPress(self.win,K.Key_D)
        self.assertEqual(self.peer.targets[-1],(0.,1.,0.,0.))
        self.win.close()
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)
        self.assertFalse(self.ctrl.held)

    def test_disconnected_no_replay(self):
        self.telemetry()
        QTest.keyPress(self.win,K.Key_W)
        self.station._close_tcp()
        self.station.tcp = self.peer = Peer()
        self.station.connected = True
        self.telemetry()
        self.assertFalse(self.ctrl.held)
        self.assertFalse(self.peer.targets)
        self.peer.closed = True
        QTest.keyPress(self.win,K.Key_A)
        self.assertFalse(self.ctrl.held)
        self.assertIsNone(self.station.tcp)

    def test_stale_telemetry_and_control_gap(self):
        self.telemetry()
        QTest.keyPress(self.win,K.Key_D)
        self.win.f.pos_at = self.t-1.2
        self.win._drive()
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)
        self.telemetry()
        QTest.keyPress(self.win,K.Key_S)
        self.telemetry(dt=.51)
        self.assertFalse(self.ctrl.held)
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)

    def test_missing_sitl_proof_wrong_peer_or_mode(self):
        self.telemetry(prove=False)
        QTest.keyClick(self.win,K.Key_W)
        self.assertFalse(self.peer.targets)
        self.telemetry(mode=0)
        QTest.keyClick(self.win,K.Key_W)
        self.assertFalse(self.peer.targets)
        self.telemetry()
        self.peer.endpoint = ("127.0.0.1",5760)
        QTest.keyClick(self.win,K.Key_W)
        self.assertFalse(self.peer.targets)

    def test_descent_cutoff_and_settings(self):
        self.telemetry(h=1.1)
        QTest.keyPress(self.win,K.Key_Down)
        self.assertEqual(self.peer.targets[-1][2],.5)
        self.telemetry(h=1.)
        self.assertEqual(self.peer.targets[-1][2],0.)
        QTest.keyClick(self.win,K.Key_4)
        self.assertEqual(self.panel.tab,3)
        QTest.keyPress(self.win,K.Key_A)
        self.assertFalse(self.ctrl.held)
        self.assertEqual(self.peer.targets[-1],FlightKeys.ZERO)
