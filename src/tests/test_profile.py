"""IEA Quad X and the local simulator readback. No network, real FC or radio."""
import importlib.util
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication
from airframe import IEA_EXPECTED, IEA_MODEL, iea_files, iea_model
from app import Panel, fonts
from sitl_control import install_flight
from station import Wire
from test_keyboard import Peer

ROOT = Path(__file__).resolve().parents[2]
SITL = ROOT / "sitl"
stage_spec = importlib.util.spec_from_file_location("stage", SITL / "stage.py")
stage = importlib.util.module_from_spec(stage_spec)
stage_spec.loader.exec_module(stage)


class ModelTests(unittest.TestCase):
    def test_quad_x_physics(self):
        model = json.loads((SITL / "iea-x.json").read_text(encoding="ascii"))
        self.assertEqual(model, IEA_MODEL)
        self.assertEqual((model["mass"], model["num_motors"], model["diagonal_size"]), (1.0, 4, 0.4))
        self.assertAlmostEqual(model["disc_area"], math.pi * .254 ** 2)
        self.assertAlmostEqual(model["diagonal_size"] / math.sqrt(2) - .254, .0288427)
        self.assertEqual((model["maxVoltage"], model["battCapacityAh"]), (16.8, 4))
        self.assertAlmostEqual(model["refVoltage"] * model["refCurrent"], 106.56)
        self.assertAlmostEqual(model["hoverThrOut"], 250 / 1650 * (14.8 / 16.8) ** 2)
        self.assertAlmostEqual(iea_model(1.5)["refCurrent"], 12.5)
        for mass, diagonal in [(0, .4), (1, .35), (1, math.nan), (math.inf, .4), (3.0, .4)]:
            with self.assertRaises(ValueError):
                iea_model(mass, diagonal)

    def test_launch_and_defaults(self):
        cmd = (ROOT / "Start-IEA.cmd").read_text(encoding="ascii")
        self.assertIn('pgrep -x arducopter', cmd)
        self.assertIn('simdir=$(python3 -B ./sitl/stage.py)', cmd)
        self.assertIn('-f X --model X:iea-x.json', cmd)
        self.assertIn('--use-dir=$simdir --add-param-file=$simdir/iea.parm', cmd)
        self.assertNotRegex(cmd, r'(--wipe|\s-w\s|--out=)')
        params = dict(line.split() for line in (SITL / "iea.parm").read_text().splitlines())
        self.assertEqual({k: float(v) for k, v in params.items()}, {
            "FRAME_CLASS": 1, "FRAME_TYPE": 1, "BATT_CAPACITY": 4000,
            "SIM_BATT_VOLTAGE": 16.8, "SIM_BATT_CAP_AH": 4.0})
        self.assertTrue(all(len(k.encode("ascii")) <= 16 for k in IEA_EXPECTED))

    def test_isolated_relaunch_preserves_state(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            previous = root / "eeprom.bin"
            previous.write_bytes(b"previous")
            dest = stage.stage(root)
            self.assertEqual(dest.parent, root)
            self.assertTrue(dest.name.startswith("quad-x-"))
            for name, data in iea_files().items():
                self.assertEqual((dest / name).read_bytes(), data.encode("ascii"))
            settings = dest / "eeprom.bin"
            settings.write_bytes(b"custom")
            self.assertEqual(stage.stage(root), dest)
            self.assertEqual(settings.read_bytes(), b"custom")
            self.assertEqual(previous.read_bytes(), b"previous")
            (dest / "iea.parm").write_text("FRAME_TYPE 0\n")
            with self.assertRaises(ValueError):
                stage.stage(root)
            with self.assertRaises(ValueError):
                stage.stage(root, source=dest)


class ReadbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        fonts()

    def setUp(self):
        self.panel = Panel()
        self.panel.timer.stop()
        self.panel.resize(1340, 856)
        self.s = self.panel.s
        self.s.change_mode(5762)
        install_flight(self.panel)
        self.panel.sim_window.timer.stop()
        self.panel.sim_window.drive_timer.stop()
        self.f = self.s.flight_control
        self.t = self.f.now()
        self.f.now = lambda: self.t
        self.s.tcp = self.peer = Peer()
        self.s.connected = True
        self.panel.tab = 3

    def tearDown(self):
        self.panel.close()
        self.app.removeEventFilter(self.panel.sim_window)
        self.panel.deleteLater()
        self.app.processEvents()

    def send_param(self, key, value, wire=None):
        wire = wire or self.peer.mav
        self.s.ingest(wire.send(wire.tx.param_value_encode(key.encode("ascii"), value, 9, 1, 0)))

    def tick(self, prove=True, armed=False, reply=True):
        self.t += 1
        self.s.t += 1
        w = self.peer.mav
        self.s.ingest(w.send(w.tx.heartbeat_encode(2, 3, 81 | (128 if armed else 0), 0, 4)))
        if prove:
            self.s.ingest(w.send(w.tx.simstate_encode(*([0]*11))))
            self.send_param("SIM_SPEEDUP", 1)
        self.peer.frames.clear()
        self.peer.send(self.s.outbox)
        self.s.outbox.clear()
        requested = []
        for m in self.peer.frames:
            self.assertNotIn(m.get_type(), ("PARAM_SET", "PARAM_EXT_SET"))
            if m.get_type() == "PARAM_REQUEST_READ" and m.param_id != "SIM_SPEEDUP":
                requested.append(m.param_id)
                if reply:
                    self.send_param(m.param_id, IEA_EXPECTED[m.param_id])
        self.assertLessEqual(len(requested), 4)
        return requested

    def test_no_read_on_unverified_or_armed_peer(self):
        for _ in range(3):
            self.assertFalse(self.tick(prove=False))
        for _ in range(4):
            self.assertFalse(self.tick(armed=True))
        self.assertEqual(self.f.profile_params, {})
        self.assertIsNone(self.f.profile_status()[1])

    def test_profile_round_trip_and_mismatch(self):
        for _ in range(6):
            self.tick()
        self.assertEqual(set(self.f.profile_params), set(IEA_EXPECTED))
        self.assertEqual(self.f.profile_status(), ("사양 일치", True))
        self.assertFalse(self.panel.grab().isNull())
        self.send_param("SIM_FRM_MASS", 3, Wire(2, 1))
        self.assertTrue(self.f.profile_status()[1])
        self.send_param("SIM_FRM_MASS", 3)
        self.assertEqual(self.f.profile_status(), ("설정 다름", False))
        self.send_param("SIM_FRM_MASS", float("nan"))
        self.assertIsNone(self.f.profile_status()[1])
        self.s.reset()
        self.assertFalse(self.f.profile_params)
        self.assertEqual(self.f.profile_status(), ("연결 대기", None))

    def test_partial_support_never_confirms_model(self):
        for _ in range(14):
            self.tick(reply=False)
        self.send_param("FRAME_TYPE", 1)
        self.assertEqual(self.f.profile_status(), ("일부 미확인", None))
        self.assertFalse(self.panel.grab().isNull())
