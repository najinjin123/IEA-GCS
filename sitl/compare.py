"""Compare the two IEA profiles with the same local ArduCopter binary.

Run with Test-IEA.cmd. Only a child process created here can receive commands.
No selectable address, parameter writes, radio interface or forced arming.
"""
from contextlib import contextmanager
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

from pymavlink.dialects.v20 import ardupilotmega as mav

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from airframe import IEA_EXPECTED, IEA_TUNE, iea_files

HOME = "37.44941,126.65343,20,0"
GUIDED, LAND = 4, 9
TARGET, DURATION = 3.0, 15.0
FIELDS = ("phase", "time_s", "alt_m", "climb_m_s", "roll_deg", "pitch_deg",
          "out1", "out2", "out3", "out4")
MOTORS = FIELDS[-4:]


def metrics(rows, stop, landed):
    """Separate the 15 s evaluation from the peak including the LAND response."""
    test = [r for r in rows if r["phase"] == "test"]
    reasons = [stop] if stop else []
    result = {"passed": False, "failures": reasons, "landed_disarmed": landed,
              "samples": len(test), "early_stop": bool(stop)}
    if rows:
        peak_row = max(rows, key=lambda r: r["alt_m"])
        result.update(peak_recorded_m=peak_row["alt_m"], peak_time_s=peak_row["time_s"],
                      peak_after_land_request=peak_row["phase"] == "land")
    if not landed:
        reasons.append("LAND and disarm not confirmed")
    if not test:
        reasons.append("no flight samples")
        return result
    peak = max(r["alt_m"] for r in test)
    result.update(peak_before_land_m=round(peak, 3), duration_s=test[-1]["time_s"])
    if peak > 3.5:
        reasons.append("peak above 3.5 m")
    times = [0.] + [r["time_s"] for r in test]
    if (times[-1] < DURATION and not stop) or any(not 0 < b-a <= .30001 for a, b in zip(times, times[1:])):
        reasons.append("incomplete or discontinuous altitude data")
    if stop:
        return result
    tail = [r for r in test if DURATION - 5 <= r["time_s"] <= DURATION + .15]
    if len(tail) < 25 or tail[0]["time_s"] > DURATION - 4.7 or tail[-1]["time_s"] < DURATION - .15:
        reasons.append("missing final five seconds")
        return result
    error = max(abs(r["alt_m"]-TARGET) for r in tail)
    result["hover_range_m"] = [min(r["alt_m"] for r in tail), max(r["alt_m"] for r in tail)]
    result["max_hover_error_m"] = round(error, 3)
    if error > .25:
        reasons.append("hover outside 3.00 +/- 0.25 m")
    for axis in ("roll_deg", "pitch_deg"):
        rms = math.sqrt(sum(r[axis] ** 2 for r in tail) / len(tail))
        result["rms_" + axis] = round(rms, 3)
        if rms > 2:
            reasons.append(axis + " RMS above 2 deg")
    if all(r[k] is not None and 800 <= r[k] <= 2200 for r in tail for k in MOTORS):
        fraction = sum(min(r[k] for k in MOTORS) <= 1150 for r in tail) / len(tail)
        result["low_output_percent"] = round(100 * fraction, 2)
        if fraction >= .1:
            reasons.append("output <= 1150 in at least 10% of hover samples")
    else:
        reasons.append("missing motor samples")
    result["passed"] = not reasons
    return result


def owns_peer(child, conn):
    """Check the connected TCP socket inode against the specific child's fds."""
    remote, local = conn.getpeername(), conn.getsockname()
    if remote[0] != "127.0.0.1" or local[0] != "127.0.0.1" or child.poll() is not None:
        return False
    proc = Path("/proc") / str(child.pid)
    for line in (proc/"net/tcp").read_text().splitlines()[1:]:
        fields = line.split()
        if fields[1:4] != ["0100007F:%04X" % remote[1], "0100007F:%04X" % local[1], "01"]:
            continue
        for fd in (proc/"fd").iterdir():
            try:
                if os.readlink(fd) == "socket:[" + fields[9] + "]":
                    return child.poll() is None
            except FileNotFoundError:
                continue
    return False


@contextmanager
def simulator(folder, log, instance):
    exe = Path.home()/"ardupilot/build/sitl/bin/arducopter"
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener, log.open("xb") as boot:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        listener.settimeout(.25)
        port = listener.getsockname()[1]
        args = [str(exe), "-I" + str(instance), "--model", "X:iea-x.json",
                "--home", HOME, "--defaults", "iea.parm", "--speedup", "2",
                "--serial0=tcpclient:127.0.0.1:" + str(port),
                "--serial1=none", "--serial2=none"]
        child = subprocess.Popen(args, cwd=folder, stdin=subprocess.DEVNULL,
                                 stdout=boot, stderr=subprocess.STDOUT)
        try:
            end = time.monotonic()+20
            while child.poll() is None and time.monotonic() < end:
                try:
                    conn, _ = listener.accept()
                except socket.timeout:
                    continue
                with conn:
                    if not owns_peer(child, conn):
                        raise RuntimeError("Unverified simulator socket")
                    listener.close()
                    conn.settimeout(.1)
                    yield conn
                    return
            raise RuntimeError(f"SITL did not connect. See {log.name}")
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


class Trial:
    def __init__(self, conn, report):
        self.conn, self.report = conn, report
        self.tx = mav.MAVLink(self, srcSystem=255, srcComponent=190)
        self.tx.robust_parsing = True
        self.hb = self.att = self.pos = self.servo = None
        self.servo_ms = self.origin = None
        self.next_beat = 0
        self.params = report["parameters"] = {}
        self.texts = report["messages"] = []
        self.phase, self.rows = "setup", []
        self.stop = ""
        self.rejected = None

    def write(self, data):
        self.conn.sendall(data)

    def command(self, command, *params):
        self.tx.command_long_send(1, 1, command, 0, *(list(params)+[0.]*(7-len(params))))

    def mode(self, value):
        self.command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, value)

    @property
    def armed(self):
        return bool(self.hb and self.hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)

    def receive(self, msg):
        if (msg.get_srcSystem(), msg.get_srcComponent()) != (1, 1):
            return
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if (msg.type, msg.autopilot) != (mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA):
                raise RuntimeError("Unexpected autopilot")
            self.hb = msg
            if self.phase == "test" and (not self.armed or msg.custom_mode != GUIDED):
                self.stop = self.stop or "left armed GUIDED"
        elif kind == "STATUSTEXT":
            if msg.text.startswith(("Arm:", "PreArm:", "Arming motors", "Disarming motors")):
                if not self.texts or msg.text != self.texts[-1]:
                    print("    " + msg.text)
            self.texts.append(msg.text)
            del self.texts[:-30]
        elif kind == "PARAM_VALUE" and self.phase == "setup" and math.isfinite(msg.param_value):
            self.params[msg.param_id] = msg.param_value
        elif kind == "COMMAND_ACK" and msg.command == mav.MAV_CMD_NAV_TAKEOFF:
            if msg.result not in (mav.MAV_RESULT_ACCEPTED, mav.MAV_RESULT_IN_PROGRESS):
                self.rejected = msg.result
        elif kind == "ATTITUDE":
            if not all(math.isfinite(v) for v in (msg.roll, msg.pitch)):
                raise RuntimeError("Invalid attitude telemetry")
            self.att = msg
            if self.phase == "test" and max(abs(msg.roll), abs(msg.pitch)) > math.radians(25):
                self.stop = self.stop or "tilt exceeded 25 deg"
        elif kind == "SERVO_OUTPUT_RAW" and msg.port == 0:
            self.servo = msg
            self.servo_ms = self.pos.time_boot_ms if self.pos else None
        elif kind == "GLOBAL_POSITION_INT":
            self.pos = msg
            if self.origin is None or msg.time_boot_ms <= self.origin:
                return
            if self.phase == "test" and msg.relative_alt > 4500:
                self.stop = self.stop or "altitude exceeded 4.5 m"
            if not self.att or abs(msg.time_boot_ms-self.att.time_boot_ms) > 250:
                self.stop = self.stop or "stale attitude"
                return
            outputs = [None]*4
            if self.servo_ms is not None and 0 <= msg.time_boot_ms-self.servo_ms <= 300:
                outputs = [getattr(self.servo, f"servo{i}_raw") for i in range(1, 5)]
            values = (self.phase, (msg.time_boot_ms-self.origin)/1000, msg.relative_alt/1000,
                      -msg.vz/100, math.degrees(self.att.roll), math.degrees(self.att.pitch), *outputs)
            self.rows.append(dict(zip(FIELDS, values)))

    def wait(self, condition, seconds, description, action=None, interval=1.):
        end, next_action = time.monotonic()+seconds, 0.
        if not condition():
            print("  " + description + " ...")
        while not condition():
            now = time.monotonic()
            if now >= end:
                raise TimeoutError(description + " / " + " | ".join(self.texts[-3:]))
            if now >= self.next_beat:
                self.tx.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 4)
                self.next_beat = now+.25
            if action and now >= next_action:
                action()
                next_action = now+interval
            try:
                data = self.conn.recv(16384)
            except socket.timeout:
                continue
            if not data:
                raise ConnectionError("SITL closed the test socket")
            for msg in self.tx.parse_buffer(data) or []:
                self.receive(msg)

    def configure(self, baseline):
        self.wait(lambda: self.hb is not None, 15, "Waiting for ArduCopter")
        if self.armed:
            raise RuntimeError("Expected a fresh disarmed simulator")
        keys = [*IEA_EXPECTED, "SIM_SPEEDUP"]

        def read():
            missing = [k for k in keys if k not in self.params]
            for key in missing[:6]:
                self.tx.param_request_read_send(1, 1, key.encode("ascii"), -1)
            keys[:] = keys[6:]+keys[:6]

        try:
            self.wait(lambda: all(k in self.params for k in keys), 12, "Reading parameters", read, .25)
        except TimeoutError as exc:
            raise RuntimeError("Missing parameters: " + ", ".join(k for k in keys if k not in self.params)) from exc
        for key, value in IEA_EXPECTED.items():
            if baseline and key in IEA_TUNE:
                continue
            if not math.isclose(self.params[key], value, rel_tol=1e-5):
                raise RuntimeError(f"{key} mismatch: {self.params[key]} vs {value}")
        if self.params["SIM_SPEEDUP"] <= 0 or self.armed:
            raise RuntimeError("Invalid SITL state")
        for message_id, hz in ((30, 50), (33, 20), (36, 20)):
            self.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, message_id, 1000000//hz)
        self.wait(lambda: self.pos and self.pos.time_boot_ms >= 12000 and self.att and self.servo
                  and abs(self.pos.lat/1e7 - 37.44941) < .001
                  and abs(self.pos.lon/1e7 - 126.65343) < .001,
                  35, "Waiting for GPS, attitude and motor data")
        if self.armed or abs(self.pos.relative_alt) > 500:
            raise RuntimeError("Expected a stationary disarmed simulator on the ground")

    def fly(self):
        self.wait(lambda: self.hb.custom_mode == GUIDED, 30, "Requesting GUIDED", lambda: self.mode(GUIDED))
        if self.armed:
            raise RuntimeError("Unexpected armed state")
        def arm():
            if self.hb.custom_mode != GUIDED:
                raise RuntimeError("Lost GUIDED before arming")
            self.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)

        self.wait(lambda: self.armed, 40, "Waiting for normal arming checks", arm, 2.)
        print("  Armed in isolated SITL. Target 3.00 m.")
        try:
            if self.hb.custom_mode != GUIDED:
                raise RuntimeError("Not in GUIDED")
            self.origin = self.pos.time_boot_ms
            self.phase = "test"
            self.command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, TARGET)
            self.wait(lambda: self.stop or self.rejected is not None or
                      self.pos.time_boot_ms >= self.origin + DURATION*1000, 25, "Recording hover")
            if self.rejected is not None:
                self.stop = "Takeoff rejected: " + str(self.rejected)
        finally:
            self.phase = "land"
            if self.armed:
                print("  LAND", self.stop)
                self.wait(lambda: not self.armed, 45, "Waiting for landing",
                          lambda: self.mode(LAND) if self.hb.custom_mode != LAND else None, 2.)
        landed = self.hb.custom_mode == LAND and abs(self.pos.relative_alt) <= 500 and not self.armed
        self.report.update(metrics(self.rows, self.stop, landed))


def main():
    if not sys.platform.startswith("linux"):
        raise SystemExit("Run Test-IEA.cmd with Ubuntu-24.04.")
    output = ROOT/"test-results"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output.mkdir(parents=True)
    print("Results:", output)
    state = Path.home()/".local/state/iea-gcs/tests"
    state.mkdir(parents=True, exist_ok=True)
    reports = {}
    for number, name in enumerate(("baseline", "candidate"), 43):
        print(f"\n{name}: starting a new isolated SITL")
        report = reports[name] = {"passed": False}
        trial = None
        try:
            folder = Path(tempfile.mkdtemp(prefix=name+"-", dir=state))
            report["sitl_run"] = str(folder)
            for filename, contents in iea_files(baseline=name=="baseline").items():
                if name == "candidate" and (ROOT/"sitl"/filename).read_text(encoding="ascii") != contents:
                    raise ValueError("Profile out of sync: " + filename)
                (folder/filename).write_text(contents, encoding="ascii")
            with simulator(folder, output/(name+".log"), number) as conn:
                trial = Trial(conn, report)
                trial.configure(name=="baseline")
                trial.fly()
        except Exception as exc:
            report.update(passed=False, error=f"{type(exc).__name__}: {exc}")
        finally:
            if trial is not None:
                with (output/(name+".csv")).open("x", newline="", encoding="ascii") as f:
                    writer = csv.DictWriter(f, FIELDS)
                    writer.writeheader()
                    writer.writerows(trial.rows)
            (output/"summary.json").write_text(
                json.dumps(reports, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        print("  " + ("PASS" if report["passed"] else "CHECK") + "  " + name)
        if "error" in report:
            print("   ", report["error"])
        if "peak_recorded_m" in report:
            print(f"    Peak including landing: {report['peak_recorded_m']:.3f} m"
                  f" at {report['peak_time_s']:.2f} s")
        if "hover_range_m" in report:
            lo, hi = report["hover_range_m"]
            print(f"    Final 5 s: {lo:.3f} to {hi:.3f} m | "
                  f"RMS roll {report['rms_roll_deg']:.3f}, pitch {report['rms_pitch_deg']:.3f} deg")
        for failure in report.get("failures", []):
            print("    " + failure)
    print("\nFinished. Results:", output)
    return 0 if reports["candidate"]["passed"] and "error" not in reports["baseline"] else 1


if __name__ == "__main__":
    sys.exit(main())
