"""Exercise the SITL trial over synthetic MAVLink frames, with no real socket."""
import math
from pathlib import Path
import socket
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"sitl"))
from compare import Trial, mav, metrics, owns_peer, IEA_EXPECTED


class Buffer:
    def __init__(self):
        self.data = bytearray()

    def write(self, data):
        self.data.extend(data)


class SimulatedPeer:
    def __init__(self, case):
        self.case = case
        self.params = {**IEA_EXPECTED, "SIM_SPEEDUP": 2}
        self.writer = Buffer()
        self.m = mav.MAVLink(self.writer, srcSystem=1, srcComponent=1)
        self.commands = []
        self.ms = 13000
        self.beat(0, False)

    def beat(self, mode, armed):
        self.m.heartbeat_send(2, 3, 81 + 128*armed, mode, 4)

    def sample(self, mm, angle=0):
        self.ms += 50
        self.m.attitude_send(self.ms, math.radians(angle), 0, 0, 0, 0, 0)
        self.m.servo_output_raw_send(self.ms*1000, 0, 1350, 1350, 1350, 1350, 0, 0, 0, 0)
        self.m.global_position_int_send(self.ms, 374494100, 1266534300, 20000+mm, mm, 0, 0, 0, 0)

    def sendall(self, data):
        for msg in self.m.parse_buffer(data):
            if msg.get_type() == "PARAM_REQUEST_READ":
                self.m.param_value_send(msg.param_id.encode(), self.params[msg.param_id], 9, 27, 0)
            elif msg.get_type() == "COMMAND_LONG":
                self.commands.append(msg)
                if msg.command == 511:
                    self.sample(0)
                elif msg.command == 176:
                    if msg.param2 == 9:
                        self.writer.data.clear()
                        self.sample(0)
                    self.beat(int(msg.param2), False)
                elif msg.command == 400:
                    self.beat(4, True)
                elif msg.command == 22:
                    if self.case == "reject":
                        self.m.command_ack_send(22, 2)
                        continue
                    for i in range(1, 301):
                        self.sample(4600 if self.case == "overshoot" else min(3000, i*50),
                                    {"tilt": 26, "wobble": 3}.get(self.case, .2))
                else:
                    raise AssertionError(msg)
            elif msg.get_type() != "HEARTBEAT":
                raise AssertionError(msg)

    def recv(self, count):
        if not self.writer.data:
            raise socket.timeout()
        data = self.writer.data[:count]
        del self.writer.data[:count]
        return bytes(data)


class RunnerTests(unittest.TestCase):
    def check_case(self, case, baseline=False):
        peer = SimulatedPeer(case)
        if baseline:
            peer.params["MOT_THST_HOVER"] = .39
        trial = Trial(peer, {})
        with patch("compare.time.monotonic", side_effect=(i*.1 for i in range(2000))), patch("builtins.print"):
            trial.configure(baseline)
            trial.fly()
        cmds = [m for m in peer.commands if m.command != 511]
        self.assertEqual([m.command for m in cmds], [176, 400, 22, 176])
        self.assertEqual([cmds[0].param2, cmds[1].param1, cmds[1].param2, cmds[2].param7, cmds[3].param2],
                         [4, 1, 0, 3, 9])
        return trial

    def test_success(self):
        trial = self.check_case("stable")
        self.assertTrue(trial.report["passed"], trial.report)
        self.assertEqual(trial.report["samples"], 300)
        self.assertTrue(trial.report["landed_disarmed"])
        self.assertAlmostEqual(trial.report["rms_roll_deg"], .2)
        self.assertTrue(self.check_case("stable", baseline=True).report["passed"])

    def test_early_land_and_fail(self):
        for case in ("overshoot", "tilt", "reject"):
            with self.subTest(case=case):
                report = self.check_case(case).report
                self.assertFalse(report["passed"])
                self.assertTrue(report["early_stop"])
        report = self.check_case("wobble").report
        self.assertFalse(report["passed"])
        self.assertFalse(report["early_stop"])

    def test_missing_or_saturated_data(self):
        rows = self.check_case("stable").rows
        for invalid in ([], rows[12:], rows[:230], rows[:100]+rows[110:],
                        [dict(r, out3=1150) for r in rows],
                        [dict(r, out1=None) for r in rows],
                        [dict(r, alt_m=3.3) for r in rows]):
            self.assertFalse(metrics(invalid, "", True)["passed"])
        self.assertFalse(metrics(rows, "", False)["passed"])

    def test_peak_after_land_is_separate(self):
        rows = self.check_case("stable").rows
        seq = rows[:78] + [dict(rows[-1], phase="land", time_s=4., alt_m=9.)]
        result = metrics(seq, "cutoff", True)
        self.assertFalse(result["passed"])
        self.assertTrue(result["peak_after_land_request"])
        self.assertEqual((result["peak_before_land_m"], result["peak_recorded_m"]), (3, 9))
        self.assertNotIn("hover_range_m", result)

    def test_no_takeoff_on_bad_config(self):
        for key in ("SIM_FRM_MASS", "MOT_PWM_TYPE", "SIM_SPEEDUP", "ATC_RAT_RLL_P"):
            peer = SimulatedPeer("stable")
            peer.params[key] = 0
            with patch("compare.time.monotonic", side_effect=(i*.1 for i in range(2000))), patch("builtins.print"):
                with self.assertRaises(RuntimeError):
                    Trial(peer, {}).configure(False)
            self.assertEqual(peer.commands, [])

    def test_peer_must_be_owned_by_child(self):
        from unittest.mock import Mock
        child = Mock(pid=101)
        child.poll.return_value = None
        conn = Mock()
        conn.getsockname.return_value = ("127.0.0.1", 2345)
        conn.getpeername.return_value = ("127.0.0.1", 1234)
        table = "header\n0: 0100007F:04D2 0100007F:0929 01 a b c d e 8765\n"
        with patch.object(Path, "read_text", return_value=table), \
             patch.object(Path, "iterdir", return_value=[Path("fd")]), \
             patch("compare.os.readlink", side_effect=["socket:[999]", "socket:[8765]"]):
            self.assertFalse(owns_peer(child, conn))
            self.assertTrue(owns_peer(child, conn))
        conn.getpeername.return_value = ("192.0.2.1", 1234)
        self.assertFalse(owns_peer(child, conn))


if __name__ == "__main__":
    unittest.main()
