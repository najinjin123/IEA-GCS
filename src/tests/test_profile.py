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
from airframe import IEA_EXPECTED, IEA_MODEL, IEA_TUNE, iea_files, iea_model, motor_protocol_name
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
        base = {
            "FRAME_CLASS": 1, "FRAME_TYPE": 1, "MOT_PWM_TYPE": 6, "BATT_CAPACITY": 4000,
            "SIM_BATT_VOLTAGE": 16.8, "SIM_BATT_CAP_AH": 4.0}
        self.assertEqual({k: float(v) for k, v in params.items()}, {**base, **IEA_TUNE})
        previous = iea_files(baseline=True)
        self.assertEqual(previous['iea-x.json'], iea_files()['iea-x.json'])
        self.assertEqual({k:float(v) for k,v in (line.split() for line in previous['iea.parm'].splitlines())}, base)
        self.assertTrue(all(len(k.encode("ascii")) <= 16 for k in IEA_EXPECTED))

    def test_sitl_tuning(self):
        self.assertEqual(IEA_TUNE, {
            "MOT_THST_HOVER": .117, "MOT_BAT_VOLT_MIN": 13.2, "MOT_BAT_VOLT_MAX": 16.8,
            "PSC_D_ACC_P": .0117, "PSC_D_ACC_I": .0234,
            "ATC_RAT_RLL_P": .03375, "ATC_RAT_RLL_I": .03375, "ATC_RAT_RLL_D": .0009,
            "ATC_RAT_PIT_P": .03375, "ATC_RAT_PIT_I": .03375, "ATC_RAT_PIT_D": .0009})

    def test_dshot_startup_and_protocol_labels(self):
        self.assertEqual(len(IEA_EXPECTED), 26)
        self.assertEqual(IEA_EXPECTED["MOT_PWM_TYPE"], 6)
        choices = [motor_protocol_name(i) for i in (0, 4, 5, 6, 7, 99, None)]
        self.assertEqual(choices, ["PWM", "DShot150", "DShot300", "DShot600",
                                   "DShot1200", "#99", "—"])
        with TemporaryDirectory() as temp:
            folder = stage.stage(Path(temp))
            params = (folder / "iea.parm").read_text(encoding="ascii").splitlines()
            self.assertEqual([s for s in params if s.startswith("MOT_PWM_TYPE")], ["MOT_PWM_TYPE 6"])
            self.assertNotIn("MOT_PWM_TYPE", IEA_MODEL)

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
        for _ in range(9):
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

    def test_tune_page_and_learned_hover(self):
        for _ in range(9):
            self.tick()
        self.panel.action("profile_gains")
        self.assertTrue(self.panel.show_gains)
        self.send_param("MOT_THST_HOVER", .123)
        self.assertTrue(self.f.profile_status()[1])
        self.assertFalse(self.panel.grab().isNull())
        for name, other in [("MOT_THST_HOVER", .39), ("ATC_RAT_RLL_D", .0036),
                            ("PSC_D_ACC_I", .1), ("MOT_BAT_VOLT_MIN", 9.6)]:
            self.send_param(name, other)
            self.assertFalse(self.f.profile_status()[1])
            self.send_param(name, IEA_EXPECTED[name])
        self.panel.action("profile_model")
        self.assertFalse(self.panel.show_gains)
        self.assertTrue(self.f.profile_status()[1])

    def test_partial_support_never_confirms_model(self):
        for _ in range(14):
            self.tick(reply=False)
        self.send_param("FRAME_TYPE", 1)
        self.assertEqual(self.f.profile_status(), ("일부 미확인", None))
        self.assertFalse(self.panel.grab().isNull())

    def test_dshot_readback_matches_only_current_peer(self):
        self.assertNotIn("DShot", self.panel.channel_caption()[0])
        for _ in range(9):
            self.tick()
        self.assertEqual(self.f.profile_status(), ("사양 일치", True))
        self.assertIn("DShot600", self.panel.channel_caption()[0])
        self.send_param("MOT_PWM_TYPE", 0, Wire(2, 1))
        self.assertIn("DShot600", self.panel.channel_caption()[0])
        for value, label in ((0, "PWM"), (5, "DShot300"), (7, "DShot1200")):
            self.send_param("MOT_PWM_TYPE", value)
            self.assertEqual(self.f.profile_status(), ("설정 다름", False))
            self.assertIn(label, self.panel.channel_caption()[0])
        self.send_param("MOT_PWM_TYPE", 6)
        self.assertTrue(self.f.profile_status()[1])
        self.t += 3
        self.assertNotIn("DShot", self.panel.channel_caption()[0])
        self.s.reset()
        self.assertNotIn("DShot", self.panel.channel_caption()[0])

    def test_missing_protocol_and_channel_units(self):
        queries = []
        for _ in range(14):
            for name in self.tick(reply=False):
                queries.append(name)
                if name != "MOT_PWM_TYPE":
                    self.send_param(name, IEA_EXPECTED[name])
        self.assertGreaterEqual(queries.count("MOT_PWM_TYPE"), 2)
        self.assertEqual(len(self.f.profile_params), len(IEA_EXPECTED)-1)
        self.assertEqual(self.f.profile_status(), ("일부 미확인", None))
        self.assertNotIn("DShot", self.panel.channel_caption()[0])
        w = self.peer.mav
        raw = [1000, 1314, 1678, 2000]
        self.s.ingest(w.send(w.tx.servo_output_raw_encode(42, 0, *raw, 0, 0, 0, 0)))
        self.assertNotIn("DShot", self.panel.channel_caption()[0])
        self.send_param("MOT_PWM_TYPE", 6)
        self.assertTrue(self.f.profile_status()[1])
        self.assertIn("µs", self.panel.channel_caption()[0])
        self.assertEqual([self.s.get(f"out{i}") for i in range(1, 5)], raw)
        for self.panel.tab in [0, 2, 3]:
            self.assertFalse(self.panel.grab().isNull())
