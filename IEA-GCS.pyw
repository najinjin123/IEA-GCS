#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""IEA GCS 0.9.0 · Windows / Python 3.13 · GPS map, SITL controls, USB FC and ELRS diagnostics."""
import os
import sys
import subprocess
from importlib.util import find_spec
from pathlib import Path


def prepare():
    if find_spec("PySide6") and find_spec("pymavlink") and find_spec("serial"):
        try:
            if find_spec("serial.tools.list_ports"):
                return
        except (ImportError, AttributeError):
            pass
    folder = Path(__file__).resolve().parent
    # The development workspace already has the tested virtual environment.
    local = folder.parent / ".venv" / "Lib" / "site-packages"
    if (folder.name == "IEA-GCS" and (folder.parent / "work" / "iea-build").is_dir()
            and sys.version_info[:2]==(3,13) and (local/"PySide6").is_dir() and (local/"pymavlink").is_dir()
            and (local/"serial"/"tools"/"list_ports.py").is_file()):
        sys.path.insert(0, str(local))
        return
    from tkinter import Tk, Label, messagebox
    root=Tk()
    root.withdraw()
    if sys.version_info[:2]!=(3,13) or sys.platform!="win32":
        messagebox.showinfo("IEA GCS","Windows용 Python 3.13 x64를 설치한 뒤 열어 줘.")
        raise SystemExit(1)
    env=folder / "_IEA_GCS_py313"
    target=env / "Lib" / "site-packages"
    if (not (target / "PySide6").exists() or not (target / "pymavlink").exists()
            or not (target / "serial"/"tools"/"list_ports.py").is_file()):
        if not messagebox.askyesno("IEA GCS  |  첫 실행",
                "전용 폴더에 PySide6-Essentials, pymavlink, pyserial을 설치할까?\n"
                "인터넷 연결이 필요해. 기본 Python 환경은 변경하지 않아.\n\n"+str(env)):
            raise SystemExit(0)
        root.title("IEA GCS  |  첫 실행")
        root.resizable(False,False)
        label=Label(root,text="가상 환경을 준비하고 있어. 잠시만 기다려 줘.",padx=30,pady=28)
        label.pack()
        root.deiconify()
        root.update()
        jobs=[[sys.executable,"-m","venv",str(env)],
              [str(env/"Scripts"/"python.exe"),"-m","pip","install","--disable-pip-version-check",
               "PySide6-Essentials==6.12.1","pymavlink==2.4.50","pyserial==3.5"]]
        root.protocol("WM_DELETE_WINDOW",lambda: None)
        try:
            for i,args in enumerate(jobs):
                if i:label.config(text="관제 화면과 MAVLink 통신 패키지를 설치하고 있어. 잠시 기다려 줘.")
                process=subprocess.Popen(args,creationflags=subprocess.CREATE_NO_WINDOW)
                while process.poll() is None:
                    root.update()
                    root.after(100)
                if process.returncode:
                    raise RuntimeError("설치 단계 "+str(i+1)+"에서 작업을 완료하지 못했어.")
        except (RuntimeError,OSError) as err:
            messagebox.showerror("설치 실패",str(err)+"\n폴더 쓰기 권한과 인터넷 연결을 확인해 줘.")
            raise SystemExit(1)
    root.destroy()
    sys.path.insert(0, str(target))


if __name__=="__main__":
    prepare()


# ==== airframe.py ====
"""IEA Quad X model for local ArduCopter SITL. All dimensions use SI units."""

import json
import math

IEA_MASS_KG = 1.000  # selected simulation mass, including the battery
IEA_DIAGONAL_M = 0.400  # provisional distance between opposite motor centres
IEA_PROP_IN = 10
IEA_BATTERY_MAH = 4000
IEA_CELLS = 4
IEA_MOTORS = 4

# ArduCopter MOT_PWM_TYPE enum. This is a SITL startup default only.
# https://ardupilot.org/copter/docs/parameters.html#mot-pwm-type-output-pwm-type
IEA_DSHOT_TYPE = 6
_MOTOR_PROTOCOLS = {
    0: "PWM", 1: "OneShot", 2: "OneShot125", 3: "Brushed",
    4: "DShot150", 5: "DShot300", 6: "DShot600", 7: "DShot1200",
    8: "PWMRange", 9: "PWMAngle",
}


def motor_protocol_name(value):
    if value is None or not math.isfinite(value):
        return "—"
    return _MOTOR_PROTOCOLS.get(value, f"#{value:g}")

# SunnySky X2216 III 880 KV, 14.8 V, APC 1047 static bench data.
# https://en.rcsunnysky.com/x-fixedwingseries/44.html
# Only interpolate near hover. 1650 gf is a brief bench reference.
_IEA_BENCH = ((100, 0.6), (200, 1.3), (300, 2.3), (400, 3.4), (500, 4.7))
_IEA_BENCH_MAX_GF = 1650.0


def iea_model(mass=IEA_MASS_KG, diagonal=IEA_DIAGONAL_M):
    diameter = IEA_PROP_IN * 0.0254
    if not math.isfinite(diagonal) or diagonal / math.sqrt(2) <= diameter:
        raise ValueError("Quad X propeller discs overlap or touch")
    thrust_gf = mass * 1000 / IEA_MOTORS
    for (lo, a), (hi, b) in zip(_IEA_BENCH, _IEA_BENCH[1:]):
        if lo <= thrust_gf <= hi:
            amps = a + (thrust_gf - lo) * (b - a) / (hi - lo)
            break
    else:
        raise ValueError("Outside the 100–500 gf per motor hover reference range")
    reference_v = 14.8
    maximum_v = round(4.2 * IEA_CELLS, 2)
    # SIM_Motor scales static thrust with squared voltage. This is an
    # effective thrust fraction at full charge, not a PWM or PID setting.
    fraction = thrust_gf / _IEA_BENCH_MAX_GF * (reference_v / maximum_v) ** 2
    return {
        "mass": mass, "diagonal_size": diagonal, "num_motors": IEA_MOTORS,
        "disc_area": round(IEA_MOTORS * math.pi * (diameter / 2) ** 2, 8),
        "refVoltage": reference_v, "refCurrent": round(IEA_MOTORS * amps, 5),
        "refAlt": 20, "maxVoltage": maximum_v,
        "battCapacityAh": IEA_BATTERY_MAH / 1000, "hoverThrOut": round(fraction, 7),
    }


IEA_MODEL = iea_model()
IEA_BASELINE = {
    "FRAME_CLASS": 1, "FRAME_TYPE": 1, "MOT_PWM_TYPE": IEA_DSHOT_TYPE,
    "BATT_CAPACITY": IEA_BATTERY_MAH,
    "SIM_BATT_VOLTAGE": IEA_MODEL["maxVoltage"],
    "SIM_BATT_CAP_AH": IEA_MODEL["battCapacityAh"],
}
# Only for the 1 kg IEA simulation, in ArduCopter 4.7+ units. The hover
# estimate follows this model's static thrust scale, not a PWM fraction.
_IEA_HOVER = math.floor(IEA_MODEL["hoverThrOut"] * 1000) / 1000
# Two halvings of the default rate gains. With the ring inertia model,
# angular acceleration per unit thrust input scales as 1/(diameter*hover).
IEA_TUNE = {
    "MOT_THST_HOVER": _IEA_HOVER,
    "MOT_BAT_VOLT_MIN": round(3.3 * IEA_CELLS, 2),
    "MOT_BAT_VOLT_MAX": IEA_MODEL["maxVoltage"],
    "PSC_D_ACC_P": round(0.1 * _IEA_HOVER, 5),
    "PSC_D_ACC_I": round(0.2 * _IEA_HOVER, 5),
    **{f"ATC_RAT_{axis}_{term}": gain / 4
       for axis in ("RLL", "PIT")
       for term, gain in (("P", 0.135), ("I", 0.135), ("D", 0.0036))},
}
IEA_DEFAULTS = {**IEA_BASELINE, **IEA_TUNE}
IEA_EXPECTED = {
    **IEA_DEFAULTS,
    "SIM_FRM_MASS": IEA_MODEL["mass"],
    "SIM_FRM_DIAG_SZ": IEA_MODEL["diagonal_size"],
    "SIM_FRM_DISCAREA": IEA_MODEL["disc_area"],
    "SIM_FRM_REF_VOLT": IEA_MODEL["refVoltage"],
    "SIM_FRM_REF_AMP": IEA_MODEL["refCurrent"],
    "SIM_FRM_REF_ALT": IEA_MODEL["refAlt"],
    "SIM_FRM_BAT_VOLT": IEA_MODEL["maxVoltage"],
    "SIM_FRM_BAT_CAP": IEA_MODEL["battCapacityAh"],
    "SIM_FRM_HOVR_THR": IEA_MODEL["hoverThrOut"],
}


def iea_matches(name, value):
    # ArduCopter can learn the hover estimate in flight and save it on landing.
    return math.isclose(value, IEA_EXPECTED[name], rel_tol=1e-5,
                        abs_tol=0.015 if name == "MOT_THST_HOVER" else 0.0)


def iea_files(*, baseline=False):
    params = IEA_BASELINE if baseline else IEA_DEFAULTS
    return {
        "iea-x.json": json.dumps(IEA_MODEL, indent=2, allow_nan=False) + "\n",
        "iea.parm": "".join(f"{key} {value}\n" for key, value in params.items()),
    }


# ==== flight.py ====
"""Local quad demo. The station and vehicle only share MAVLink bytes."""

from math import radians, sin, cos, exp
from pymavlink.dialects.v20 import ardupilotmega as mav


INHA_LAT, INHA_LON = 37.44941, 126.65343


def demo_coordinates(east, north):
    """Short-range offset from the campus reference, for simulated inputs only."""
    return INHA_LAT + north / 111320, INHA_LON + east / (111320 * cos(radians(INHA_LAT)))


def clamp(v, lo, hi):
    return min(hi, max(lo, v))


class Wire:
    def __init__(self, sysid, component):
        self.tx = mav.MAVLink(None, srcSystem=sysid, srcComponent=component)
        self.rx = mav.MAVLink(None)
        self.rx.robust_parsing = True

    def send(self, msg):
        frame = msg.pack(self.tx)
        self.tx.seq = (self.tx.seq + 1) & 255
        return frame

    def read(self, data):
        # Handle both multiple packets and frames split across reads.
        try:
            return self.rx.parse_buffer(data) or []
        except (mav.MAVError, ValueError, IndexError):
            self.rx = mav.MAVLink(None)
            self.rx.robust_parsing = True
            return []


class VirtualFC:
    """Educational, damped angle/velocity response, not a flight controller."""

    def __init__(self):
        self.wire = Wire(1, 1)
        self.t = self.north = self.east = self.vn = self.ve = self.vz = 0.0
        self.roll, self.pitch, self.yaw, self.alt = 0.0, 0.0, 32.0, 12.0
        self.amps, self.remaining = 12.8, 86.0
        self.angles = [0.0, 0.0, 0.0]
        self.target = (0.0, 0.0, 0.0, 0.0)
        self.last_input = -10.0
        self.motors = [44.0] * 4
        self.next_beat = 0.0

    def receive(self, data):
        for m in self.wire.read(data):
            if m.get_type() == "MANUAL_CONTROL" and m.target == 1:
                self.last_input = self.t
                self.target = (m.y / 1000, -m.x / 1000, m.r / 1000, (m.z - 500) / 500)

    def advance(self, dt, tilt, response):
        self.t += dt
        if self.t - self.last_input > 0.3:
            self.target = (0.0, 0.0, 0.0, 0.0)
        right, up, spin, lift = self.target
        t = self.t
        tr = right * tilt + 1.6 * sin(t * 1.36) + 0.45 * sin(t * 3.4)
        tp = up * tilt + 1.2 * cos(t * 1.9) + 0.5 * sin(t * 2.8)
        dr = (tr - self.roll) * (1 - exp(-dt / response))
        dp = (tp - self.pitch) * (1 - exp(-dt / response))
        self.angles = [dr / dt, dp / dt, spin * 72]
        self.roll += dr
        self.pitch += dp
        self.yaw = (self.yaw + dt * self.angles[2]) % 360
        yaw = radians(self.yaw)
        # Horizontal acceleration in local N/E, drag limits speed.
        fwd = -9.81 * sin(radians(self.pitch))
        side = 9.81 * sin(radians(self.roll))
        self.vn += dt * (fwd * cos(yaw) - side * sin(yaw) - self.vn * 0.75)
        self.ve += dt * (fwd * sin(yaw) + side * cos(yaw) - self.ve * 0.75)
        self.north += dt * self.vn
        self.east += dt * self.ve
        self.vz += (lift * 3 - self.vz) * (1 - exp(-dt / 0.28))
        self.alt = clamp(self.alt + dt * self.vz, 0, 120)
        if self.alt in (0, 120):
            self.vz = 0.0
        # Illustrative outputs only. M1 front left, clockwise from above.
        base = 44 + 13 * lift + 0.7 * sin(t * 1.7) + 0.009 * (self.roll**2 + self.pitch**2)
        r, p, y = 0.42 * (tr - self.roll), 0.42 * (tp - self.pitch), spin * 5
        self.motors = [
            clamp(v, 0, 100)
            for v in (base + r + p - y, base - r + p + y, base - r - p - y, base + r - p + y)
        ]
        self.amps = 13 * (base / 44) ** 1.7
        self.remaining = max(0.0, self.remaining - dt * self.amps / 144)

    def frames(self):
        send = self.wire.send
        tx = self.wire.tx
        ms = int(self.t * 1000) & 0xFFFFFFFF
        data = bytearray()
        if self.t >= self.next_beat:
            data += send(
                tx.heartbeat_encode(
                    mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_GENERIC, 0, 0, mav.MAV_STATE_ACTIVE
                )
            )
            self.next_beat = self.t + 0.5
        yaw = (self.yaw + 180) % 360 - 180
        data += send(tx.attitude_encode(ms, *map(radians, (self.roll, self.pitch, yaw, *self.angles))))
        data += send(
            tx.local_position_ned_encode(
                ms, self.north, self.east, -self.alt, self.vn, self.ve, -self.vz
            )
        )
        voltage = 13.6 + 3.2 * self.remaining / 100 - 0.019 * self.amps
        data += send(
            tx.sys_status_encode(
                0,
                0,
                0,
                0,
                round(voltage * 1000),
                round(self.amps * 100),
                round(self.remaining),
                0,
                0,
                0,
                0,
                0,
                0,
            )
        )
        for i, v in enumerate(self.motors):
            data += send(tx.named_value_float_encode(ms, ("M%d" % (i + 1)).encode(), v))
        return bytes(data)


# ==== fc_serial.py ====
"""Bench telemetry for a user-selected Windows COM port. No flight commands."""

import math
import re
from typing import NamedTuple
import serial
from serial.tools import list_ports


class ComPort(NamedTuple):
    device: str
    description: str
    hwid: str


BAUD_RATES = (57600, 115200, 230400, 460800, 921600)


def com_ports():
    """Enumerate only. Never open a device while looking for an FC."""
    found = {}
    for info in list_ports.comports():
        name = info.device.upper()
        if re.fullmatch(r"COM[1-9][0-9]{0,4}", name):
            found[name] = ComPort(name, info.description or name, info.hwid or "")
    return sorted(found.values(), key=lambda port: int(port.device[3:]))


class UsbReceiver:
    """Nonblocking, passive by default. No generic outbound byte queue."""

    def __init__(self):
        self._handle = None
        self.port = None
        self.baud = 115200
        self.received = 0
        self.error = ""
        self.sample = False
        self._fixture = None

    @property
    def active(self):
        return self._handle is not None or self._fixture is not None

    def start(self, port, baud):
        if self.active:
            raise ValueError("먼저 현재 연결을 해제해 줘.")
        if baud not in BAUD_RATES or port not in com_ports():
            raise ValueError("장치가 변경됐어. 포트를 다시 검색하고 선택해 줘.")
        # Keep DTR and RTS inactive. Do not touch the modem lines to reboot a board.
        handle = serial.Serial(port=None, baudrate=baud, timeout=0, write_timeout=.2,
                               xonxoff=False, rtscts=False, dsrdtr=False)
        try:
            handle.dtr = handle.rts = False
            handle.port = port.device
            handle.open()
        except (OSError, ValueError):
            handle.close()
            raise
        self._handle = handle
        self.port, self.baud = port, baud
        self.sample, self.error, self.received = False, "", 0

    def simulate(self):
        if self.active:
            raise ValueError("먼저 현재 연결을 해제해 줘.")
        self._fixture = SampleTelemetry()
        self.port, self.sample, self.error, self.received = None, True, "", 0

    def close(self):
        handle, self._handle, self._fixture = self._handle, None, None
        if handle is not None:
            try:
                handle.close()
            except OSError:
                self.error = "포트를 닫지 못했어. USB 연결을 확인해 줘."

    def read(self, now):
        if self._fixture is not None:
            raw = self._fixture.read(now)
        elif self._handle is not None:
            # timeout=0 makes a bounded read return even if no frame is available.
            raw = self._handle.read(8192)
        else:
            return b""
        self.received += len(raw)
        return raw

    def request_instruments(self, target):
        """Only REQUEST_DATA_STREAM (#66). Never pass SITL outbox bytes here."""
        if self._handle is None or self.sample:
            return False
        groups = ((mav.MAV_DATA_STREAM_EXTRA1, 10), (mav.MAV_DATA_STREAM_EXTENDED_STATUS, 2),
                  (mav.MAV_DATA_STREAM_POSITION, 5), (mav.MAV_DATA_STREAM_EXTRA3, 2),
                  (mav.MAV_DATA_STREAM_RC_CHANNELS, 2))
        wire = Wire(254 if target[0] != 254 else 253, 190)
        # A MAVLink 1 frame is also readable by MAVLink 2 parsers.
        frames = bytearray()
        for group, hz in groups:
            msg = wire.tx.request_data_stream_encode(*target, group, hz, 1)
            frames.extend(msg.pack(wire.tx, force_mavlink1=True))
            wire.tx.seq += 1
        if self._handle.write(bytes(frames)) != len(frames):
            raise OSError("계기 요청 일부만 전송됐어.")
        return True


class SampleTelemetry:
    """In-memory, disarmed test source. No OS device access or outbound commands."""
    def __init__(self):
        self.sender = Wire(42, 1)
        self.next_status = self.next_att = 0.

    def read(self, now):
        tx, send = self.sender.tx, self.sender.send
        ms = int(now*1000) & 0xffffffff
        frames = bytearray()
        # A moving TEST signal, kept disarmed. Match the NED, GPS and attitude frames.
        a = now * .15
        east, north = 18 * (1 - math.cos(a)), 18 * math.sin(a)
        ve, vn = 2.7 * math.sin(a), 2.7 * math.cos(a)
        lat, lon = (round(v * 1e7) for v in demo_coordinates(east, north))
        hdg = round(math.degrees(a) * 100) % 36000
        if now >= self.next_status:
            self.next_status = now + 1.
            frames += send(tx.heartbeat_encode(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                               mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mav.MAV_STATE_STANDBY))
            frames += send(tx.sys_status_encode(0, 0, 0, 0, 15840, 31, 76, 0, 0, 0, 0, 0, 0))
            frames += send(tx.gps_raw_int_encode(ms*1000, 3, lat, lon, 20000, 100, 150, 270, hdg, 14))
            frames += send(tx.servo_output_raw_encode(ms*1000 & 0xffffffff, 0, 1000, 1000, 1000, 1000, 0, 0, 0, 0))
        if now >= self.next_att:
            self.next_att = now + .05
            yaw = (a + math.pi) % (2*math.pi) - math.pi
            frames += send(tx.attitude_encode(ms, .2*math.sin(now), .13*math.sin(.7*now), yaw, 0, 0, .15))
            frames += send(tx.local_position_ned_encode(ms, north, east, 0, vn, ve, 0))
            frames += send(tx.global_position_int_encode(ms, lat, lon, 20000, 0,
                                                        round(vn*100), round(ve*100), 0, hdg))
        return bytes(frames)


# ==== elrs.py ====
"""Standalone ExpressLRS bench diagnostics. The only outbound frame is a GCS heartbeat."""


ELRS_BAUD = 460800
RADIO_COLUMNS = ("usb_rx_bytes", "rx_frames", "decode_errors", "gcs_hb_written",
                 "gcs_hb_enabled", "radio_rssi_raw", "radio_remote_rssi_raw", "radio_tx_free_pct")


class ElrsReceiver(UsbReceiver):
    def __init__(self):
        super().__init__()
        self.baud = ELRS_BAUD
        self.reset_monitor()

    def reset_monitor(self):
        self.sender = Wire(254, mav.MAV_COMP_ID_MISSIONPLANNER)
        self.sending = False
        self.next_heartbeat = 0.
        self.sent = self.frames = 0
        self.last_frame = self.last_radio = None
        self.metrics = (None, None, None)

    def start(self, port, baud):
        if baud != ELRS_BAUD:
            raise ValueError("ELRS USB는 460800 baud로 연결해 줘.")
        super().start(port, baud)
        self.reset_monitor()

    def simulate(self):
        if self.active:
            raise ValueError("먼저 현재 연결을 해제해 줘.")
        self._fixture = SampleRadio()
        self.port, self.sample, self.error, self.received = None, True, "", 0
        self.reset_monitor()

    def close(self):
        self.sending = False
        self.last_frame = self.last_radio = None
        super().close()

    def request_instruments(self, target):
        return False

    def toggle_heartbeat(self):
        if self._handle is None or self.sample:
            return False
        self.sending = not self.sending
        return self.sending

    def tick(self, now):
        if not self.sending or self._handle is None or self.sample or now < self.next_heartbeat:
            return
        tx = self.sender.tx
        packet = self.sender.send(tx.heartbeat_encode(
            mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE))
        if self._handle.write(packet) != len(packet):
            raise OSError("HEARTBEAT 일부만 전송됐어.")
        self.sent += 1
        self.next_heartbeat = now + 1.0

    def observe(self, message, now):
        # The module may echo the local GCS. Neither that nor a local radio report
        # establishes that a receiver or flight controller exists at the far end.
        kind = message.get_type()
        if kind in ("BAD_DATA", "UNKNOWN") or kind.startswith("UNKNOWN_"):
            return
        if kind == "HEARTBEAT" and message.type == mav.MAV_TYPE_GCS:
            return
        self.frames += 1
        self.last_frame = now
        if kind in ("RADIO_STATUS", "RADIO"):
            self.last_radio = now
            self.metrics = (message.rssi if message.rssi < 255 else None,
                            message.remrssi if message.remrssi < 255 else None,
                            message.txbuf if message.txbuf <= 100 else None)

    def values(self, now):
        if self.last_radio is not None and now - self.last_radio <= 3.2:
            return self.metrics
        return None, None, None

    def record(self, now, errors):
        return (self.received, self.frames, errors, self.sent, int(self.sending), *self.values(now))


class SampleRadio:
    """A local radio reporting metrics without an FC or any serial hardware."""
    def __init__(self):
        self.sender = Wire(51, mav.MAV_COMP_ID_TELEMETRY_RADIO)
        self.next_frame = 0.

    def read(self, now):
        if now < self.next_frame:
            return b""
        self.next_frame = now + .5
        tx = self.sender.tx
        return self.sender.send(tx.radio_status_encode(156, 142, 91, 52, 48, 0, 0))


# ==== station.py ====
"""Telemetry receiver and bounded logs. Only the local TCP simulator can fly."""

from collections import deque
import csv
import math
import socket
import select


FIELDS = (
    "roll",
    "pitch",
    "yaw",
    "alt",
    "speed",
    "vz",
    "east",
    "north",
    "volts",
    "amps",
    "pct",
    "m1",
    "m2",
    "m3",
    "m4",
    "out1",
    "out2",
    "out3",
    "out4",
    "mode",
    "armed",
)
COLUMNS = (
    "time_s",
    "source",
    "link",
    "roll_deg",
    "pitch_deg",
    "heading_deg",
    "height_m",
    "groundspeed_m_s",
    "climb_m_s",
    "east_m",
    "north_m",
    "voltage_V",
    "current_A",
    "battery_pct",
    "M1_pct",
    "M2_pct",
    "M3_pct",
    "M4_pct",
    "OUT1_us",
    "OUT2_us",
    "OUT3_us",
    "OUT4_us",
    "custom_mode",
    "armed",
)

# Only the local ArduCopter simulator's backup serial link is queried.
# Each item is a message ID and an interval in microseconds.
RATES = ((30, 50000), (32, 100000), (33, 200000), (1, 500000), (147, 500000), (36, 200000))


class Station:
    def __init__(self):
        self.port = 0
        self.udp = None
        self.tcp = None
        self.usb = None
        self.host = "127.0.0.1"
        self.tilt = 18
        self.response = 0.26
        self.reset()

    def reset(self):
        self.wire = Wire(254, 190)
        self.fc = VirtualFC() if self.transport == "DEMO" else None
        self._close_tcp()
        if self.usb:
            self.usb.received = 0
            if self.usb.sample and self.usb.active:
                self.usb.close()
                self.usb.simulate()
            elif self.is_elrs:
                self.usb.reset_monitor()
        self.last_instrument_request = -100
        self.ardu_quad = False
        self.reason = ""
        self.retry_at = 0
        self.attitude_times = deque(maxlen=120)
        self.last_msg = None
        self.datagrams = 0
        self.paused = self.drop = False
        self.t = self.next_tx = self.next_log = 0.0
        self.beat = None
        self.source = None
        self.rx_count = self.bad_count = 0
        self.state = {}
        self.updated = {}
        self.history = deque(maxlen=18000)
        self.track = deque(maxlen=5000)
        self.gps_track = deque(maxlen=2400)
        self.gps_start = None
        self.last_position_time = None
        self.inputs = (0, 0, 0, 0)
        self.last_axes = (0, 0, 500, 0)
        self.alt_ref = "NED"
        if self.fc:
            self.ingest(self.fc.frames())

    @property
    def is_elrs(self):
        return isinstance(self.usb, ElrsReceiver)

    @property
    def transport(self):
        if self.is_elrs:
            return "RFTEST" if self.usb.sample else "ELRS"
        if self.usb:
            return "TEST" if self.usb.sample else "USB"
        return "TCP" if self.port == 5762 else "UDP" if self.port else "DEMO"

    def select_usb(self, *, elrs=False):
        if self.usb and self.is_elrs == elrs:
            return
        self.close()
        self.port, self.host, self.usb = None, "", ElrsReceiver() if elrs else UsbReceiver()
        self.reset()

    def connect_usb(self, port=None, baud=None, *, sample=False):
        if not self.usb or self.usb.active:
            return False
        # A failed open must not erase the previous recording.
        if sample:
            self.usb.simulate()
        else:
            if baud is None:
                baud = ELRS_BAUD if self.is_elrs else 115200
            self.usb.start(port, baud)
        self.reset()
        return True

    def disconnect_usb(self, error=""):
        if not self.usb:
            return
        was_active = self.usb.active
        self.usb.error = error
        self.usb.close()
        self._gps_gap()
        self.source = self.beat = self.last_msg = None
        self.ardu_quad = False
        self.state.clear()
        self.updated.clear()
        self.attitude_times.clear()
        self.wire = Wire(254, 190)
        self.outbox.clear()
        if was_active and self.history:
            self._log_row(dict.fromkeys(FIELDS))
            if self.track and self.track[-1] is not None:
                self.track.append(None)

    def can_request_instruments(self):
        return (self.transport == "USB" and self.usb.active and self.ardu_quad
                and self.source is not None and self.get("armed") == 0
                and self.t - self.beat < 1.6 and self.t - self.last_instrument_request >= 5)

    def request_instruments(self):
        if not self.can_request_instruments():
            return False
        try:
            if self.usb.request_instruments(self.source):
                self.last_instrument_request = self.t
                return True
        except (OSError, ValueError):
            self.disconnect_usb("계기 요청 실패 · 케이블과 포트 상태를 확인해 줘.")
        return False

    def _usb_step(self):
        if not self.usb.active:
            return
        try:
            data = self.usb.read(self.t)
        except (OSError, ValueError):
            self.disconnect_usb("USB 읽기 실패 · 장치를 연결하고 포트를 다시 검색해 줘.")
            return
        if data:
            self.ingest(data)
        if self.is_elrs:
            # An ELRS module can legitimately run with no FC. Keep USB diagnostics
            # alive but invalidate all stale FC data, including the map and axes.
            if self.beat is not None and self.t - self.beat > 3.2:
                self._gps_gap()
                self.state.clear()
                self.updated.clear()
                self.attitude_times.clear()
                self.ardu_quad = False
            try:
                self.usb.tick(self.t)
            except (OSError, ValueError):
                self.disconnect_usb("HEARTBEAT 전송 실패 · 포트를 닫았어. USB를 확인해 줘.")
            return
        if self.beat is not None and self.t - self.beat > 3.2:
            self.disconnect_usb("HEARTBEAT 시간 초과 · 포트를 확인한 뒤 다시 연결해 줘.")

    def change_mode(self, port=0, host="127.0.0.1"):
        if self.port == port and self.host == host:
            return
        if host != "127.0.0.1" and (host != "172.28.64.1" or port not in (14550, 18550)):
            raise ValueError("Unsupported simulator endpoint")
        sock = None
        if port and port != 5762:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.bind((host, port))
                sock.setblocking(False)
            except OSError:
                sock.close()
                raise
        if self.udp:
            self.udp.close()
        if self.usb:
            self.usb.close()
            self.usb = None
        self.udp, self.port, self.host = sock, port, host
        self.reset()

    def _close_tcp(self):
        if hasattr(self, "flight_control"):
            self.flight_control.disconnected()
        if self.tcp is not None:
            self.tcp.close()
        self.tcp = None
        self.connected = False
        self.requests_sent = False
        self.outbox = bytearray()

    def close(self):
        if self.usb:
            self.disconnect_usb()
        self._close_tcp()
        if self.udp is not None:
            self.udp.close()
            self.udp = None

    def _tcp_step(self):
        if self.t < self.retry_at:
            return
        try:
            if self.tcp is None:
                self.tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.tcp.setblocking(False)
                self.tcp.connect_ex(("127.0.0.1", 5762))
                self.attempt = self.t
            if not self.connected:
                _, write, errors = select.select([], [self.tcp], [self.tcp], 0)
                if errors or self.t - self.attempt > 3:
                    raise ConnectionError
                if not write:
                    return
                if self.tcp.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR):
                    raise ConnectionError
                self.connected = True
                self.reason = ""
                self.wire = Wire(254, 190)
            for _ in range(12):
                try:
                    data = self.tcp.recv(16384)
                except BlockingIOError:
                    break
                if not data:
                    raise ConnectionError
                self.ingest(data)
            if self.outbox:
                try:
                    n = self.tcp.send(self.outbox)
                    del self.outbox[:n]
                except BlockingIOError:
                    pass
            if self.t - max(self.beat or 0, self.attempt) > 5:
                raise ConnectionError
        except OSError:
            self._close_tcp()
            self._gps_gap()
            self.retry_at = self.t + 1.5
            self.reason = "SITL 실행 확인 중  ·  자동 재연결"
            self.state.clear()
            self.updated.clear()
            self.attitude_times.clear()
            self.source = None

    def _subscribe(self, src):
        # Subscription only. Flight control lives in the verified local SITL path.
        if self.transport != "TCP":
            return
        for mid, us in RATES:
            command = self.wire.tx.command_long_encode(
                *src, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, us, 0, 0, 0, 0, 0
            )
            self.outbox.extend(self.wire.send(command))
        self.requests_sent = True

    @property
    def link(self):
        if self.usb and not self.usb.active:
            return "LOST" if self.usb.error else "OFF"
        if self.transport == "TCP" and self.source is None and self.beat is not None:
            return "LOST"
        if self.beat is None:
            return "WAIT"
        if self.drop and self.t - self.beat <= 1.6:
            return "HOLD"
        if self.t - self.beat > (1.6 if self.fc else 3.2):
            return "LOST"
        if self.paused:
            return "PAUSE"
        return "OK"

    def get(self, field):
        if self.link not in ("OK", "PAUSE"):
            return None
        limit = 5.0 if field in ("volts", "amps", "pct") else 3.2 if field in ("mode", "armed", "fix", "satellites") else 1.5
        if self.t - self.updated.get(field, -100) > limit:
            return None
        return self.state.get(field)

    def publish(self, **values):
        for k, v in values.items():
            self.updated[k] = self.t
            self.state[k] = v if v is not None and math.isfinite(v) and abs(v) < 1e7 else None

    def map_position(self):
        """Fused MAVLink position. Never put a missing physical fix at the demo origin."""
        if self.fc:
            east, north = self.get("east"), self.get("north")
            return None if None in (east, north) else demo_coordinates(east, north)
        if self.usb or "fix" in self.updated:
            fix = self.get("fix")
            if fix is None or not 2 <= fix <= 8:
                return None
        lat, lon = self.get("latitude"), self.get("longitude")
        if None in (lat, lon):
            return None
        return lat, lon

    def _gps_gap(self):
        if self.gps_track and self.gps_track[-1] is not None:
            self.gps_track.append(None)

    def _log_position(self):
        pos = self.map_position()
        if pos is None:
            self._gps_gap()
            return
        if self.last_position_time is not None and self.t - self.last_position_time > 1.5:
            self._gps_gap()
        self.last_position_time = self.t
        if self.gps_start is None:
            self.gps_start = pos
        prev = self.gps_track[-1] if self.gps_track else None
        if prev is not None:
            dy = pos[0] - prev[0]
            dx = (pos[1] - prev[1]) * math.cos(math.radians(pos[0]))
            if math.hypot(dx, dy) * 111320 < .15:
                return
        self.gps_track.append(pos)

    def site_readout(self):
        """Never substitute the requested origin for the current MAVLink fix."""
        pos = self.map_position()
        if self.usb:
            fix = self.get("fix")
            if fix is None or not 2 <= fix <= 8:
                return "GPS 미수신" if fix is None else "위치 미확정", "", None
            if pos is None:
                return "좌표 대기", "", None
            label = "모의 GPS" if self.usb.sample else "FC 추정 위치"
            return label, f"{pos[0]:.6f}°, {pos[1]:.6f}°", None
        if pos is None:
            return "GPS 수신 대기", "", None
        lat, lon = pos
        if self.transport in ("DEMO", "UDP"):
            label = "가상 GPS" if self.fc else "FC 추정 위치"
            return label, f"{lat:.6f}°, {lon:.6f}°", None
        east = (lon - INHA_LON) * 111320 * math.cos(math.radians(INHA_LAT))
        north = (lat - INHA_LAT) * 111320
        near = math.hypot(east, north) <= 450
        coords = (f"{abs(lat):.5f}°{'N' if lat >= 0 else 'S'}   "
                  f"{abs(lon):.5f}°{'E' if lon >= 0 else 'W'}")
        return ("인하대학교" if near else "다른 위치"), coords, near

    def ingest(self, data):
        if self.usb and not self.usb.active:
            return
        for m in self.wire.read(data):
            kind = m.get_type()
            if kind == "BAD_DATA":
                self.bad_count += 1
                continue
            src = (m.get_srcSystem(), m.get_srcComponent())
            if self.is_elrs:
                self.usb.observe(m, self.t)
            if self.usb and (src[0] == 0 or src[1] != mav.MAV_COMP_ID_AUTOPILOT1):
                continue
            if (
                kind == "HEARTBEAT"
                and m.autopilot != mav.MAV_AUTOPILOT_INVALID
                and m.type != mav.MAV_TYPE_GCS
            ):
                if self.transport == "TCP" and (
                    m.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA
                    or m.type != mav.MAV_TYPE_QUADROTOR
                    or src[1] != 1
                    or src[0] == 0
                ):
                    continue
                if self.source is None:
                    self.source = src
                if src == self.source:
                    self.beat = self.t
                    self.ardu_quad = (m.autopilot == mav.MAV_AUTOPILOT_ARDUPILOTMEGA
                                      and m.type == mav.MAV_TYPE_QUADROTOR)
                    self.publish(
                        mode=m.custom_mode,
                        armed=int(bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)),
                    )
                    if self.transport == "TCP" and not self.requests_sent:
                        self._subscribe(src)
            if src != self.source:
                continue
            if self.transport == "TCP" and hasattr(self, "flight_control"):
                self.flight_control.observe(m)
            self.rx_count += 1
            self.last_msg = self.t
            if kind == "ATTITUDE":
                self.attitude_times.append(self.t)
                self.publish(
                    roll=math.degrees(m.roll),
                    pitch=math.degrees(m.pitch),
                    yaw=math.degrees(m.yaw) % 360,
                )
            elif kind == "GPS_RAW_INT":
                self.publish(fix=m.fix_type, satellites=None if m.satellites_visible == 255 else m.satellites_visible)
                if not 2 <= m.fix_type <= 8:
                    self._gps_gap()
                    self.publish(latitude=None, longitude=None)
            elif kind == "LOCAL_POSITION_NED":
                self.alt_ref = "NED"
                self.publish(east=m.y, north=m.x, alt=-m.z, speed=math.hypot(m.vx, m.vy), vz=-m.vz)
                self.updated["ned"] = self.t
            elif kind == "GLOBAL_POSITION_INT":
                self.publish(gps_heading=m.hdg / 100 if 0 <= m.hdg < 36000 else None)
                if (abs(m.lat)<=900000000 and abs(m.lon)<=1800000000
                        and (m.lat or m.lon)):
                    self.publish(latitude=m.lat*1e-7, longitude=m.lon*1e-7)
                else:
                    self._gps_gap()
                    self.publish(latitude=None, longitude=None)
                if self.t - self.updated.get("ned", -100) > 1.5:
                    self.alt_ref = "HOME"
                    self.publish(alt=m.relative_alt / 1000, speed=math.hypot(m.vx,m.vy)/100, vz=-m.vz/100)
            elif kind == "SYS_STATUS":
                self.publish(
                    volts=m.voltage_battery / 1000 if m.voltage_battery != 65535 else None,
                    amps=m.current_battery / 100 if m.current_battery != -1 else None,
                    pct=m.battery_remaining if 0 <= m.battery_remaining <= 100 else None,
                )
            elif kind == "BATTERY_STATUS" and m.id == 0:
                cells = [v for v in m.voltages if 0 < v < 65535]
                self.publish(
                    volts=sum(cells) / 1000 if cells else None,
                    amps=m.current_battery / 100 if m.current_battery != -1 else None,
                    pct=m.battery_remaining if 0 <= m.battery_remaining <= 100 else None,
                )
            elif kind == "SERVO_OUTPUT_RAW" and m.port == 0:
                for i in range(1, 5):
                    value = getattr(m, f"servo{i}_raw")
                    self.publish(**{f"out{i}": value if 0 < value < 65535 else None})
            elif kind == "NAMED_VALUE_FLOAT" and m.name in ("M1", "M2", "M3", "M4"):
                self.publish(**{m.name.lower(): m.value if 0 <= m.value <= 100 else None})

    def toggle_drop(self):
        if self.fc and not self.paused:
            self._gps_gap()
            self.drop = not self.drop
            self.inputs = (0, 0, 0, 0)

    def step(self, dt):
        if dt <= 0 or self.paused or (self.usb and not self.usb.active):
            return
        self.t += dt
        if self.fc:
            due = self.t >= self.next_tx
            if due:
                self.next_tx = self.t + 0.049
                axes = [round(clamp(v, -1, 1) * 1000) for v in self.inputs]
                self.last_axes = (axes[0], axes[1], 500 + round(axes[2] / 2), axes[3])
                if not self.drop:
                    msg = self.wire.tx.manual_control_encode(1, *self.last_axes, 0)
                    self.fc.receive(self.wire.send(msg))
            self.fc.advance(min(0.08, dt), self.tilt, self.response)
            if due and not self.drop:
                self.ingest(self.fc.frames())
        elif self.usb:
            self._usb_step()
            if not self.usb.active:
                return
        elif self.transport == "TCP":
            self._tcp_step()
        else:
            # Passive UDP listener on the selected Windows interface.
            for _ in range(80):
                try:
                    data = self.udp.recv(65535)
                except (BlockingIOError, ConnectionResetError):
                    break
                self.datagrams += 1
                self.ingest(data)
        if self.t >= self.next_log:
            self.next_log = self.t + 0.099
            self._log_position()
            s = {k: self.get(k) for k in FIELDS}
            self._log_row(s)
            if s["east"] is not None and s["north"] is not None:
                point = (s["east"], s["north"])
                if not self.track or self.track[-1] is None or math.dist(point, self.track[-1]) > 0.14:
                    self.track.append(point)
            elif self.track and self.track[-1] is not None:
                self.track.append(None)

    def _log_row(self, fields):
        row = dict(t=self.t, link=self.link, **fields)
        if self.is_elrs:
            row["radio"] = self.usb.record(self.t, self.bad_count)
        self.history.append(row)

    def export(self, path):
        with open(path, "w", newline="", encoding="utf-8-sig") as fp:
            wr = csv.writer(fp)
            wr.writerow(COLUMNS + (RADIO_COLUMNS if self.is_elrs else ()))
            for row in self.history:
                wr.writerow(
                    [
                        round(row["t"], 3),
                        self.transport,
                        row["link"],
                        *(round(row[k], 5) if row[k] is not None else "" for k in FIELDS),
                        *row.get("radio", ()),
                    ]
                )


# ==== drawing.py ====
"""IEA GCS instrumentation. All positions are in logical display pixels."""

from functools import lru_cache
from math import sin, cos, pi, radians
from PySide6.QtCore import Qt, QPointF as Pt, QRectF as Rect
from PySide6.QtGui import (
    QPainter,
    QColor,
    QPen,
    QFont,
    QPainterPath,
    QPolygonF,
    QLinearGradient,
    QRadialGradient,
    QFontDatabase,
)

BG = "#0a0f16"
CARD = "#121a24"
EDGE = "#263341"
MUT = "#94a7bb"
DIM = "#758b9f"
FG = "#eef5fa"
MINT = "#4de6cd"
BLUE = "#61acff"
ORANGE = "#ffbe65"
RED = "#ff7f77"
VIOLET = "#ba9bff"
NONE = Qt.PenStyle.NoPen
EMPTY = Qt.BrushStyle.NoBrush


def fonts():
    if not QFontDatabase.families():
        for f in ["malgun", "malgunbd", "segoeui", "seguisb", "segoeuib", "consola", "consolab"]:
            QFontDatabase.addApplicationFont("C:/Windows/Fonts/" + f + ".ttf")


@lru_cache(maxsize=200)
def font(size, bold=False, face="Segoe UI"):
    f = QFont(face)
    f.setPixelSize(size)
    f.setWeight(QFont.Weight.Bold if bold else QFont.Weight.Normal)
    return f


def color(c):
    return QColor(c) if isinstance(c, str) else c


def fade(c, a):
    v = QColor(c)
    v.setAlpha(a)
    return v


def pen(c, w=1):
    return QPen(color(c), w, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)


def grad(x, y, w, h, *stops):
    g = QLinearGradient(x, y, x + w, y + h)
    for i, v in enumerate(stops):
        g.setColorAt(i / (len(stops) - 1), color(v))
    return g


class Draw:
    def __init__(self, p):
        self.p = p
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

    def txt(self, x, y, value, size=14, c=FG, b=False, align="l", mono=False):
        p = self.p
        s = str(value)
        face = (
            "Malgun Gothic"
            if any("가" <= i <= "힣" for i in s)
            else ("Consolas" if mono else "Segoe UI")
        )
        p.setFont(font(size, b, face))
        p.setPen(color(c))
        m = p.fontMetrics()
        width = m.horizontalAdvance(s)
        p.drawText(
            Pt(x - width * {"l": 0, "c": 0.5, "r": 1}[align], y + (m.ascent() - m.descent()) / 2), s
        )
        return width

    def box(self, x, y, w, h, r=9, c=CARD, edge=None):
        p = self.p
        p.setPen(pen(edge) if edge else NONE)
        p.setBrush(color(c) if c else EMPTY)
        p.drawRoundedRect(Rect(x, y, w, h), r, r)

    def line(self, x, y, x2, y2, c=EDGE, w=1):
        self.p.setPen(pen(c, w))
        self.p.drawLine(Pt(x, y), Pt(x2, y2))

    def circle(self, x, y, r, c=None, stroke=None, w=1, ry=None):
        self.p.setPen(pen(stroke, w) if stroke else NONE)
        self.p.setBrush(color(c) if c else EMPTY)
        self.p.drawEllipse(Pt(x, y), r, r if ry is None else ry)

    def poly(self, points, c, edge=None, w=1):
        self.p.setBrush(color(c) if c else EMPTY)
        self.p.setPen(pen(edge, w) if edge else NONE)
        self.p.drawPolygon(QPolygonF([Pt(*v) for v in points]))

    def glow(self, x, y, r, c, alpha=95):
        g = QRadialGradient(x, y, r)
        g.setColorAt(0, fade(c, alpha))
        g.setColorAt(1, fade(c, 0))
        self.circle(x, y, r, g)

    def logo(self, x, y, r):
        # North-facing navigation mark with a split wing.
        def path(points, fill):
            self.poly([(x+r*a, y+r*b) for a,b in points], fill)
        path([(0,-.99),(-.91,.79),(-.18,.47)], MINT)
        path([(0,-.99),(.91,.79),(.18,.47)], "#c3fff3")
        path([(0,-.08),(-.09,.48),(0,.94),(.09,.48)], MINT)

    def icon(self, name, x, y, c=MUT, s=1.0):
        p = self.p
        p.save()
        p.translate(x, y)
        p.scale(s, s)
        ln = lambda a, b, d, e: self.line(a, b, d, e, c, 1.65)
        if name == "cross":
            self.circle(0, 0, 7, None, c, 1.6)
            for i in range(4):
                ln(0, 5, 0, 10)
                p.rotate(90)
            self.circle(0, 0, 1.6, c)
        elif name == "cube":
            self.poly([(0, -9), (8, -4.5), (8, 4.5), (0, 9), (-8, 4.5), (-8, -4.5)], None, c, 1.45)
            ln(-8, -4, 0, 0)
            ln(0, 0, 8, -4)
            ln(0, 0, 0, 9)
        elif name == "signal":
            for i in range(4):
                self.box(i * 4 - 7, 5 - i * 4, 2.5, 3 + i * 4, 1, c)
        elif name == "wave":
            for a, b in zip(
                [(-10, 1), (-5, 1), (-2, -8), (2, 8), (5, 1)],
                [(-5, 1), (-2, -8), (2, 8), (5, 1), (10, 1)],
            ):
                ln(*a, *b)
        elif name == "path":
            self.circle(-6, 6, 2.7, None, c, 1.4)
            self.circle(6, -6, 2.7, None, c, 1.4)
            ln(-6, 3, -6, -5)
            ln(-6, -5, 3, -5)
            ln(-1, 5, 6, 5)
            ln(6, 5, 6, 1)
        elif name == "sliders":
            for dy, a in [(-6, -3), (0, 4), (6, -1)]:
                ln(-9, dy, a - 3, dy)
                ln(a + 3, dy, 9, dy)
                self.circle(a, dy, 2.2, None, c, 1.5)
        elif name == "pause":
            self.box(-5.5, -6.8, 3.8, 13.6, 1, c)
            self.box(1.7, -6.8, 3.8, 13.6, 1, c)
        elif name == "play":
            self.poly([(-5, -8), (7, 0), (-5, 8)], c)
        elif name == "reset":
            p.setPen(pen(c, 1.6))
            p.setBrush(EMPTY)
            p.drawArc(Rect(-7, -7, 14, 14), -135 * 16, 280 * 16)
            ln(-6, -9, -6, -3)
            ln(-6, -3, -1, -3)
        elif name == "battery":
            self.box(-10, -5.3, 17, 10.6, 2, None, c)
            self.box(-7.8, -3, 11.5, 6, 1, c)
            ln(9, -1, 9, 1)
        elif name == "down":
            ln(0, -8, 0, 3)
            ln(-4, -1, 0, 3)
            ln(4, -1, 0, 3)
            ln(-7, 4, -7, 8)
            ln(-7, 8, 7, 8)
            ln(7, 4, 7, 8)
        elif name == "key":
            self.box(-10, -6.5, 20, 13, 2, None, c)
            for i in range(-2, 3):
                self.circle(i * 3.3, -2, 1, c)
            ln(-4, 2, 4, 2)
        p.restore()

    def attitude(self, x, y, r, roll, pitch):
        p = self.p
        p.save()
        p.translate(x, y)
        p.scale(r / 90, r / 90)
        self.circle(0, 0, 91, "#0c121b", "#334355", 1.1)
        self.circle(0, 0, 84, None, "#405063")
        clip = QPainterPath()
        clip.addEllipse(Pt(0, 0), 81, 81)
        p.save()
        p.setClipPath(clip)
        p.rotate(-roll)
        p.translate(0, pitch * 1.48)
        self.box(-200, -400, 400, 400, 0, grad(0, -90, 0, 90, "#174e88", "#519ed6"))
        self.box(-200, 0, 400, 400, 0, grad(0, 0, 0, 90, "#856552", "#4a342c"))
        self.line(-110, 0, 110, 0, "#f3faff", 1.8)
        for i in range(-90, 91, 5):
            if not i or abs(i - pitch) > 33:
                continue
            yy = -i * 1.48
            ll = 17 if i % 10 == 0 else 8
            self.line(-ll, yy, ll, yy, fade(FG, 190))
            if i % 10 == 0:
                self.txt(-ll - 5, yy, abs(i), 10, FG, True, "r")
                self.txt(ll + 5, yy, abs(i), 10, FG, True)
        p.restore()
        p.save()
        p.rotate(-roll)
        for i in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            p.save()
            p.rotate(i)
            self.line(0, -79, 0, -68 if i % 30 == 0 else -74, FG, 1.55)
            p.restore()
        p.restore()
        self.poly([(0, -80), (-5, -70), (5, -70)], ORANGE)
        for col, w in [("#312616", 5), ("#ffcd64", 3)]:
            for sign in (-1, 1):
                self.line(sign * 56, 0, sign * 18, 0, col, w)
                self.line(sign * 18, 0, sign * 18, 8, col, w)
        self.circle(0, 0, 3, ORANGE, "#493119")
        p.restore()

    def drone(self, x, y, w, h, roll, pitch, heading, clock, top=False):
        """Orthographic projection from body right-forward-up through bank, pitch and yaw."""
        p = self.p
        p.save()
        p.translate(x, y)
        scale = min(
            w / 528, h / (534 if top else 292 + min(225, 4.5 * max(0, abs(roll) + abs(pitch) - 4)))
        )
        p.scale(scale, scale)
        r, a, b, v = map(radians, (roll, pitch, heading, 90 if top else 30))
        cr, sr, cp, sp, cy, sy, cv, sv = cos(r), sin(r), cos(a), sin(a), cos(b), sin(b), cos(v), sin(v)

        def project(X, Y, Z):
            X, Z = cr * X + sr * Z, -sr * X + cr * Z
            Y, Z = cp * Y - sp * Z, sp * Y + cp * Z
            X, Y = cy * X + sy * Y, -sy * X + cy * Y
            return X, -sv * Y - cv * Z, cv * Y - sv * Z

        def pt(*u):
            return project(*u)[:2]

        def shape(outline, z, c, edge=None):
            self.poly([pt(i, j, z) for i, j in outline], c, edge, 0.75)

        def solid(outline, z0, z1, topcol, light="#496076", dark="#243447"):
            sides = []
            for l, m in zip(outline, outline[1:] + outline[:1]):
                dep = project(*l, 0)[2] + project(*m, 0)[2]
                sides.append(
                    (
                        dep,
                        [pt(*l, z0), pt(*m, z0), pt(*m, z1), pt(*l, z1)],
                        light if abs(m[0] - l[0]) > abs(m[1] - l[1]) else dark,
                    )
                )
            for _, points, c in sorted(sides, key=lambda q: -q[0]):
                self.poly(points, c, "#1d2939", 0.6)
            shape(outline, z1, topcol, "#87a0b1")

        def ring(X, Y, Z, R, n=32):
            return [(X + R * cos(i * 2 * pi / n), Y + R * sin(i * 2 * pi / n)) for i in range(n)]

        # Floor level and bearing scale, fixed to geographic north.
        self.circle(0, 11, 212, fade("#20455e", 52), "#304557", 1, 212 * sv)
        self.circle(0, 11, 187, None, "#243c50", 1, 187 * sv)
        for i in range(0, 360, 3):
            t = radians(i)
            k = 201 if i % 30 == 0 else 208
            self.line(
                k * sin(t),
                11 - k * sv * cos(t),
                212 * sin(t),
                11 - 212 * sv * cos(t),
                "#688398" if i % 30 == 0 else "#3e5769",
                1,
            )
        for i, label in enumerate("NESW"):
            self.txt(
                226 * sin(i * pi / 2),
                11 - 226 * sv * cos(i * pi / 2),
                label,
                11,
                MINT if not i else DIM,
                True,
                "c",
                True,
            )
        self.poly(
            [
                (d * sy + s * cy, 11 + sv * (-d * cy + s * sy))
                for d, s in [(215, 0), (198, 7), (201, 0), (198, -7)]
            ],
            MINT,
        )
        self.circle(0, 13, 71, fade("#03080e", 80), None, 1, 71 * sv)
        # Motor centers and carbon arms
        motors = [(-104, 104), (104, 104), (104, -104), (-104, -104)]
        order = sorted(range(4), key=lambda i: -project(*motors[i], 0)[2])
        for idx in order:
            X, Y = motors[idx]
            s = 1 if X > 0 else -1
            u = 1 if Y > 0 else -1
            wing = [(i * s, j * u) for i, j in [(6, 29), (25, 9), (111, 95), (96, 111)]]
            solid(wing, -9, 1, grad(-50, -70, 140, 165, "#435367", "#718396", "#344559"))
            shape([(i * s, j * u) for i, j in [(26, 32), (34, 26), (99, 94), (94, 99)]], 1, "#1b2936")
            self.line(*pt(44 * s, 42 * u, 2), *pt(91 * s, 89 * u, 2), "#455b72", 1.7)
            for a0 in (56, 62):
                self.line(
                    *pt((a0 - 7) * s, (a0 + 6) * u, 2),
                    *pt((a0 + 6) * s, (a0 - 7) * u, 2),
                    MINT if u > 0 else ORANGE,
                    2.7,
                )
            for t in (39, 84):
                self.circle(*pt(t * s, t * u, 2), 1.8, "#a4b1bf", "#1b2632")
        body = [(-29, -48), (29, -48), (42, -31), (38, 29), (24, 54), (-24, 54), (-38, 29), (-42, -31)]
        solid(body, -20, 7, grad(-22, -35, 60, 80, "#606f82", "#364455"), "#263849", "#172735")
        for s in (-1, 1):
            self.line(*pt(34 * s, -33, -20), *pt(39 * s, -40, -29), "#263644", 5)
            self.line(*pt(39 * s, -46, -29), *pt(39 * s, 26, -29), "#40505d", 4)
            strip = [(s * i, j) for i, j in [(27, -32), (36, -30), (34, 25), (26, 41)]]
            shape(strip, 8, "#171f2b")
            for yy in range(-26, 24, 7):
                self.line(*pt(s * 29, yy, 9), *pt(s * 34, yy + 2, 9), "#798b99", 1.3)
        cover = [(-18, -42), (18, -42), (29, -25), (23, 35), (12, 48), (-12, 48), (-23, 35), (-29, -25)]
        solid(
            cover, 8, 20, grad(-23, -10, 48, 43, "#eff6ff", "#b6c7d4", "#f4fcff"), "#90a7b7", "#6e8498"
        )
        shape(
            [(-14, -33), (14, -33), (18, -14), (13, 24), (0, 37), (-13, 24), (-18, -14)],
            21,
            "#213346",
            "#698190",
        )
        shape([(-9, -6), (0, 14), (9, -6), (0, -1)], 22, MINT)
        for yy in (-17, -22, -27):
            self.line(*pt(-7, yy, 22), *pt(7, yy, 22), "#536778", 1.8)
        for s in (-1, 1):
            self.line(*pt(s * 12, -48, -3), *pt(s * 24, -48, -3), ORANGE, 3)
            self.line(*pt(s * 23, 21, 21), *pt(s * 13, 42, 21), "#008e91", 3)
        for idx in order:
            X, Y = motors[idx]
            accent = MINT if Y > 0 else ORANGE
            for z, radius, rim in [
                (-14, 14, "#111c28"),
                (-10, 15, "#435263"),
                (-7, 14, accent),
                (-4, 15, "#202f40"),
                (0, 14, "#394958"),
                (5, 14, "#bc8051"),
                (8, 14, "#223647"),
                (12, 14, "#556b7e"),
                (14, 12, "#152231"),
            ]:
                shape(ring(X, Y, z, radius, 20), z, rim)
            for n in range(8):
                t = n * pi / 4
                self.line(
                    *pt(X + 7 * cos(t), Y + 7 * sin(t), 15),
                    *pt(X + 11 * cos(t), Y + 11 * sin(t), 15),
                    "#c88b52",
                    1.8,
                )
            self.glow(*pt(X, Y, -5), 22, accent, 48)
            shape(ring(X, Y, 17, 93, 68), 17, fade("#b8e4ff", 13), fade("#9ec8df", 76))
            for j in (0, pi):
                t = clock * (2.9 if idx % 2 else -2.9) + idx * 1.27 + j
                for z in range(8):
                    angle = t - z * 0.14
                    self.line(
                        *pt(X + 91 * cos(angle), Y + 91 * sin(angle), 18),
                        *pt(X + 91 * cos(angle - 0.135), Y + 91 * sin(angle - 0.135), 18),
                        fade(accent, 165 - z * 18),
                        1.7,
                    )
                blade = [
                    (X + i * cos(t) - j1 * sin(t), Y + i * sin(t) + j1 * cos(t))
                    for i, j1 in [
                        (3, -3),
                        (24, -6),
                        (65, -7),
                        (90, -2),
                        (91, 3),
                        (76, 6),
                        (49, 8),
                        (16, 4),
                        (3, 3),
                    ]
                ]
                shape(blade, 19, fade("#859fb3", 161), fade("#d2e9f5", 128))
            shape(ring(X, Y, 20, 7, 12), 20, "#adbfcf", "#506376")
            shape(ring(X, Y, 23, 4, 6), 23, "#304357")
            self.circle(*pt(X, Y, 24), 1.5, FG)
        p.restore()


# ==== gps_map.py ====
"""North-up flight map. The network layer only sees visible XYZ tile indices."""
import math
import time
from functools import lru_cache
from collections import OrderedDict
from PySide6.QtCore import QStandardPaths, QUrl
from PySide6.QtGui import QDesktopServices, QImage
from PySide6.QtNetwork import QNetworkAccessManager, QNetworkDiskCache, QNetworkRequest, QNetworkReply

MAX_MAP_LAT = math.degrees(math.atan(math.sinh(math.pi)))
MAX_TILE_ZOOM = 19
MAX_DISPLAY_ZOOM = MAX_TILE_ZOOM + 2
TILE_HOST = "https://tile.openstreetmap.org"
OSM_CREDIT = "https://www.openstreetmap.org/copyright"


@lru_cache(maxsize=5000)
def mercator(lat, lon):
    """Unit world coordinates, origin at the north-west corner of Web Mercator."""
    lat = max(-MAX_MAP_LAT, min(MAX_MAP_LAT, lat))
    return (lon + 180) / 360, (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2


def pixel_offset(point, center, world):
    u, v = mercator(*point)
    return ((u - center[0] + .5) % 1 - .5) * world, (v - center[1]) * world


def visible_tiles(center, zoom, width, height):
    """Draw only intersecting tiles, wrapping across the international date line."""
    n = 1 << zoom
    x, y = (coord * n * 256 for coord in center)
    tiles = []
    for i in range(math.floor((x-width/2)/256), math.ceil((x+width/2)/256)):
        for j in range(max(0, math.floor((y-height/2)/256)), min(n, math.ceil((y+height/2)/256))):
            tiles.append(((zoom, i % n, j), i*256-x, j*256-y))
    return sorted(tiles, key=lambda t: (t[1]+128)**2 + (t[2]+128)**2)


def map_scale(latitude, zoom):
    """Return a 1/2/5 scale distance in metres and its length in logical pixels."""
    mpp = 2 * math.pi * 6378137 * math.cos(math.radians(latitude)) / (256 << zoom)
    unit = 10 ** math.floor(math.log10(86 * mpp))
    metres = max(i * unit for i in (1, 2, 5) if i * unit <= 86 * mpp)
    return metres, metres / mpp


class MapTiles:
    """Small in-memory layer over Qt's HTTP cache. No worker ever touches the FC."""
    def __init__(self, parent):
        self.parent = parent
        self.manager = None
        self.images = OrderedDict()
        self.pending = {}
        self.retry_at = 0

    def cancel(self):
        replies = list(self.pending.values())
        self.pending.clear()
        for reply in replies:
            reply.abort()

    def _network(self):
        if self.manager is None:
            manager = QNetworkAccessManager(self.parent)
            cache = QNetworkDiskCache(manager)
            path = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.CacheLocation)
            cache.setCacheDirectory(path + "/iea-osm")
            cache.setMaximumCacheSize(64 * 1024 * 1024)
            manager.setCache(cache)
            self.manager = manager
        return self.manager

    def image(self, key, fetch):
        if key in self.images:
            self.images.move_to_end(key)
            return self.images[key]
        if not fetch or key in self.pending or len(self.pending) >= 3 or time.monotonic() < self.retry_at:
            return None
        z, x, y = key
        req = QNetworkRequest(QUrl(f"{TILE_HOST}/{z}/{x}/{y}.png"))
        req.setRawHeader(b"User-Agent", b"IEA-GCS/0.9.0 (Windows; IEA Quad X ground station)")
        req.setAttribute(QNetworkRequest.Attribute.CacheLoadControlAttribute,
                         QNetworkRequest.CacheLoadControl.PreferCache)
        req.setTransferTimeout(7500)
        reply = self._network().get(req)
        self.pending[key] = reply
        reply.finished.connect(lambda: self._finish(key, reply))
        return None

    def _finish(self, key, reply):
        reply.deleteLater()
        if self.pending.get(key) is not reply:
            return
        del self.pending[key]
        if reply.error() == QNetworkReply.NetworkError.NoError and reply.bytesAvailable() <= 1024*1024:
            data = bytes(reply.readAll())
            # Check dimensions before decoding a network image.
            if data[:8] == b"\x89PNG\r\n\x1a\n" and data[12:24] == b"IHDR\x00\x00\x01\x00\x00\x00\x01\x00":
                image = QImage.fromData(data)
                if not image.isNull():
                    self.images[key] = image
                    if len(self.images) > 64:
                        self.images.popitem(last=False)
                    return
        status = reply.attribute(QNetworkRequest.Attribute.HttpStatusCodeAttribute)
        self.retry_at = max(self.retry_at, time.monotonic() + (300 if status in (403, 429) else 20))


class GpsMap:
    def __init__(self, parent, auto_sim=False):
        self.tiles = MapTiles(parent)
        self.auto_sim = auto_sim
        self.expanded = False
        self.track = None
        self.sync(parent.s)

    @property
    def viewport(self):
        x = 38 if self.expanded else 420
        return Rect(x, 202, 799-x, 301)

    def sync(self, s):
        if self.track is not s.gps_track:
            self.tiles.cancel()
            self.track = s.gps_track
            self.center = None
            self.manual = None
            self.zoom = 19 if s.transport == "TEST" else 18
            self.path_key = None
        flight = getattr(s, "flight_control", None)
        simulated = s.transport in ("TEST", "DEMO") or (
            s.transport == "TCP" and flight is not None and flight.valid())
        self.online = self.manual if self.manual is not None else self.auto_sim and simulated
        if not self.online or s.map_position() is None:
            self.tiles.cancel()

    def action(self, panel, name):
        self.sync(panel.s)
        if name == "map_layer":
            self.manual = not self.online
            self.sync(panel.s)
        elif name == "map_size":
            self.expanded = not self.expanded
        elif name in ("map_minus", "map_plus"):
            self.zoom = max(3, min(MAX_DISPLAY_ZOOM, self.zoom + (1 if name == "map_plus" else -1)))
        elif name == "map_credit":
            QDesktopServices.openUrl(QUrl(OSM_CREDIT))

    def _path(self, center, world):
        key = (center, world, len(self.track), self.track[-1] if self.track else None)
        if self.path_key != key:
            path, last = QPainterPath(), None
            for pos in self.track:
                if pos is None or abs(pos[0]) > MAX_MAP_LAT:
                    last = None
                    continue
                x, y = pixel_offset(pos, center, world)
                if last is None or abs(x - last) > world / 2:
                    path.moveTo(x, y)
                else:
                    path.lineTo(x, y)
                last = x
            self.path_key, self.path = key, path
        return self.path

    def _background(self, d, view, center, live):
        # Coordinates relative to the middle of the viewport.
        w, h = view.width(), view.height()
        d.box(-w/2, -h/2, w, h, 0, grad(0, -h/2, 0, h, "#14293b", "#0d1c2a"))
        dx, dy = ((-v * (256 << self.zoom)) % 48 for v in center)
        for x in range(-480, 480, 48):
            d.line(x+dx, -h/2, x+dx, h/2, "#213b4d")
            d.line(-w/2, x+dy, w/2, x+dy, "#213b4d")
        if not self.online:
            return "좌표 격자"
        missing = False
        # Allow closer inspection of short SITL movements without requesting unsupported zooms.
        z = min(self.zoom, MAX_TILE_ZOOM)
        scale = 1 << (self.zoom - z)
        for key, left, top in visible_tiles(center, z, w/scale, h/scale):
            image = self.tiles.image(key, live)
            if image is None:
                missing = True
            else:
                d.p.drawImage(Rect(round(left*scale), round(top*scale), 256*scale, 256*scale), image)
        d.box(-w/2, -h/2, w, h, 0, fade("#0c1c2c", 34))
        if missing:
            return "배경 연결 대기" if time.monotonic() < self.tiles.retry_at else "지도 불러오는 중"
        return ""

    def _overlay(self, d, s, center, pos):
        world = 256 << self.zoom
        path = self._path(center, world)
        d.p.setBrush(EMPTY)
        for c, width in [("#102235", 6), (MINT, 3)]:
            d.p.setPen(pen(c, width))
            d.p.drawPath(path)
        if s.gps_start is not None:
            sx, sy = pixel_offset(s.gps_start, center, world)
            if math.hypot(sx, sy) > 21:
                d.circle(sx, sy, 5, ORANGE, "#102235", 2)
        if not pos:
            return
        yaw = s.get("yaw")
        if yaw is None:
            yaw = s.get("gps_heading")
        d.circle(0, 0, 20, fade("#102235", 170), fade(MINT, 180), 1.4)
        if yaw is None:
            d.circle(0, 0, 7, MINT, FG, 2)
        else:
            d.p.save()
            d.p.rotate(yaw)
            d.poly([(0,-16), (11,12), (0,7), (-11,12)], MINT, "#092032", 2)
            d.poly([(0,-11), (0,5), (-7,9)], "#cffff8")
            d.p.restore()

    def draw(self, panel):
        d, s = panel.d, panel.s
        self.sync(s)
        view = self.viewport
        x, y, w, h = view.x(), view.y(), view.width(), view.height()
        d.box(x-14, 146, w+28, 411, 14, CARD, EDGE)
        panel.title(x+4, 175, "GPS 지도", "path")
        panel.button("map_layer", 550, 161, 90, 30, "배경 끄기" if self.online else "지도 켜기",
                     active=self.online)
        panel.button("map_minus", 648, 161, 34, 30, "−", enabled=self.zoom > 3)
        panel.button("map_plus", 688, 161, 34, 30, "+", enabled=self.zoom < MAX_DISPLAY_ZOOM)
        panel.button("map_size", 730, 161, 69, 30, "나란히" if self.expanded else "크게")
        pos = s.map_position()
        outside = pos is not None and abs(pos[0]) > MAX_MAP_LAT
        if outside:
            pos = None
        if pos:
            self.center = pos
        elif self.center is None:
            self.center = next((p for p in reversed(self.track) if p and abs(p[0]) <= MAX_MAP_LAT), None)
        d.p.save()
        clip = QPainterPath()
        clip.addRoundedRect(view, 8, 8)
        d.p.setClipPath(clip)
        d.p.translate(view.center())
        center = mercator(*self.center) if self.center else (0, 0)
        layer = self._background(d, view, center, bool(pos)) if self.center else ""
        if self.center:
            self._overlay(d, s, center, pos)
        else:
            d.box(-w/2, -h/2, w, h, 0, "#0e1924")
            for radius in (42, 80, 118):
                d.circle(0, 0, radius, None, "#1c3448")
        if not pos:
            if outside:
                reason = "지도 지원 위도 범위 밖"
            elif s.link in ("OFF", "LOST", "HOLD"):
                reason = {"OFF": "연결 종료", "LOST": "통신 두절", "HOLD": "수신 중지"}[s.link]
            elif (s.usb or "fix" in s.updated) and not 2 <= (s.get("fix") or 0) <= 8:
                reason = "GPS 위치 확정 대기"
            else:
                reason = "위치 데이터 수신 대기"
            d.box(-w/2, -h/2, w, h, 0, fade("#06111d", 178 if self.center else 30))
            d.txt(0, -11, reason, 16, ORANGE if self.center else FG, True, "c")
            d.txt(0, 16, "이전 궤적만 표시 중" if self.center else "좌표가 수신되면 기체를 표시해",
                  13, FG if self.center else MUT, False, "c")
        d.p.restore()

        ink = "#10202e"
        if self.center:
            d.circle(773, 229, 17, ink)
            d.txt(773, 223, "N", 10, FG, True, "c")
            d.poly([(773,228), (778,240), (773,237), (768,240)], MINT)
            dist, length = map_scale(self.center[0], self.zoom)
            text = f"{dist:g} m" if dist < 1000 else f"{dist/1000:g} km"
            end = x+18+length
            d.box(x+9, 468, length+75, 26, 6, ink)
            d.line(x+18, 484, end, 484, FG, 1.5)
            for i in (x+18, end):
                d.line(i, 479, i, 484, FG, 1.5)
            d.txt(end+8, 480, text, 12, FG, True)
            if self.online:
                d.box(609, 470, 181, 24, 5, ink)
                d.txt(700, 481, "© OpenStreetMap contributors", 12, MINT if panel.hover == "map_credit" else FG, False, "c")
                panel.zones.append(("map_credit", Rect(609, 470, 181, 24)))
            if layer and pos:
                d.box(x+9, 212, 116, 25, 6, ink)
                d.txt(x+67, 224, layer, 12, FG, True, "c")
        d.box(x, y, w, h, 8, None, EDGE)
        if panel.hover == "map_layer" and not self.online:
            d.txt(x+w/2, 528, "켜면 OpenStreetMap에 주변 지도 영역을 요청해", 13, FG, True, "c")
            return
        fix, sats = s.get("fix"), s.get("satellites")
        if s.transport in ("TEST", "DEMO"):
            source = "모의 GPS" if s.usb else "가상 GPS"
            colour = VIOLET
        elif s.transport == "TCP":
            source, colour = "SITL", BLUE
        else:
            source, colour = s.transport, MINT
        if not pos:
            colour = MUT
        d.circle(x+8, 529, 3.5, colour)
        d.txt(x+19, 528, source, 13, colour, True)
        if pos:
            desc = {2:"2D FIX", 3:"3D FIX", 4:"DGPS", 5:"RTK FLOAT", 6:"RTK FIX",
                    7:"STATIC", 8:"PPP"}.get(fix, "가상 좌표" if s.fc else "FC 추정 위치")
            if sats is not None:
                desc += f"   ·   위성 {sats}"
            d.txt(x+108, 528, desc, 13, FG, True)
            d.txt(793, 528, "기체 추적 중", 13, MINT, True, "r")
        else:
            d.txt(793, 528, "현재 위치 없음", 13, MUT, False, "r")


# ==== sitl_control.py ====
"""Local ArduCopter SITL controls. These never drive the USB monitor."""

import time as _clock
import math as _math

# MAV_CMD_DO_SET_MODE, COMPONENT_ARM_DISARM and NAV_TAKEOFF.
# Discrete actions only. Continuous velocity targets live in FlightKeys.
_FLIGHT_ACTIONS = {
    "guide": (176, (1, 4, 0, 0, 0, 0, 0), "GUIDED 전환"),
    "arm": (400, (1, 0, 0, 0, 0, 0, 0), "시동"),
    "up": (22, (0, 0, 0, 0, 0, 0, 3), "3 m 이륙"),
    "land": (176, (1, 9, 0, 0, 0, 0, 0), "착륙"),
    "stop": (400, (0, 0, 0, 0, 0, 0, 0), "지상 시동 해제"),
}


class SimFlight:
    """No path to UDP, a serial device, or a configurable host."""
    def __init__(self, station, now=_clock.monotonic):
        self.s = station
        self.now = now
        self.disconnected()

    def disconnected(self):
        self.sock = None
        self.pending = None
        self.confirm = None
        self.allow_until = self.poll_at = self.sim_at = self.hb_at = -1e9
        self.pos_at = self.ground_at = self.probe_at = self.lift_at = -1e9
        self.landed = self.alt = self.mode = self.armed = None
        self.info = "연결 후 가상 기체를 확인해."
        self.alert = ""
        self.last_ack = ""
        self.airborne = False
        self.in_takeoff = False
        self.saw_landing = False
        self._stable = None
        self.profile_params = {}
        self.profile_requests = {}
        self.profile_started = None

    def profile_status(self):
        if not self.valid():
            return "연결 대기", None
        for name, value in self.profile_params.items():
            if not iea_matches(name, value):
                return "설정 다름", False
        if len(self.profile_params) == len(IEA_EXPECTED):
            return "사양 일치", True
        if self.profile_started is None:
            return ("시동 해제 후 확인" if self.armed else "응답 대기"), None
        if self.now() - self.profile_started > 10:
            return "일부 미확인", None
        return "확인 중", None

    def _profile_probe(self, now, tx):
        # Small read-only batches, on a verified local simulator only.
        if not self.valid() or self.armed is not False or self.pending or self.confirm:
            return
        if self.profile_started is None:
            self.profile_started = now
        count = 0
        for name in IEA_EXPECTED:
            interval = 60 if name in self.profile_params else 12
            if now - self.profile_requests.get(name, -1e9) < interval:
                continue
            request = tx.param_request_read_encode(1, 1, name.encode("ascii"), -1)
            self.s.outbox.extend(self.s.wire.send(request))
            self.profile_requests[name] = now
            count += 1
            if count >= 4:
                break

    def endpoint(self):
        s = self.s
        if (s.transport != "TCP" or s.port != 5762 or s.host != "127.0.0.1"
                or not s.connected or s.tcp is None or s.source != (1, 1)):
            return False
        try:
            return s.tcp.getpeername() == ("127.0.0.1", 5762)
        except OSError:
            return False

    def valid(self):
        t = self.now()
        return (self.endpoint() and self.s.tcp is self.sock and self.s.link == "OK"
                and 0 <= t - self.hb_at < 2.5 and 0 <= t - self.sim_at < 2.5
                and t < self.allow_until)

    def ground(self):
        t = self.now()
        return (self.landed == 1 and t - self.ground_at < 1.6 and t - self.pos_at < 1.2
                and self.alt is not None and abs(self.alt) < 0.45)

    def _probe(self):
        # Two independent simulator indicators and the autopilot's landed state.
        now = self.now()
        tx = self.s.wire.tx
        if now >= self.poll_at and (self.sim_at < now - 2 or self.ground_at < now - 2):
            for msgid in (164, 245):
                m = tx.command_long_encode(1, 1, 511, 0, msgid, 250000, 0, 0, 0, 0, 0)
                self.s.outbox.extend(self.s.wire.send(m))
            self.poll_at = now + 6
        if now >= self.probe_at:
            m = tx.param_request_read_encode(1, 1, b"SIM_SPEEDUP", -1)
            self.s.outbox.extend(self.s.wire.send(m))
            self.probe_at = now + (12 if now < self.allow_until else 4)
        self._profile_probe(now, tx)

    def observe(self, m):
        if (m.get_srcSystem(), m.get_srcComponent()) != (1, 1):
            return
        if self.s.tcp is not self.sock:
            self.disconnected()
        kind, t = m.get_type(), self.now()
        if kind == "HEARTBEAT":
            if not self.endpoint() or m.autopilot != 3 or m.type != 2:
                self.disconnected()
                return
            if self.sock is not None and t - self.hb_at >= 2.5:
                self.disconnected()
            self.sock, self.hb_at = self.s.tcp, t
            was_armed, previous_mode = self.armed, self.mode
            self.armed, self.mode = bool(m.base_mode & 128), m.custom_mode
            if self.armed or self.mode != 4:
                self.confirm = None
            self._probe()
            if not self.armed:
                if self.airborne or self.saw_landing:
                    self.info = "착륙 완료 · 시동 해제 확인" if self.ground() else "시동 해제 확인"
                elif was_armed:
                    self.info = "시동 해제됨 · 다시 시동을 걸어 줘."
                elif previous_mode == 4 and self.mode != 4:
                    self.info = "비행 모드 변경됨 · GUIDED 전환을 확인해."
                if was_armed and self.pending and self.pending[0] != "stop":
                    self.pending = None
                self.airborne = self.saw_landing = self.in_takeoff = False
                self._stable = None
            elif self.mode == 9:
                self.saw_landing = True
                self.in_takeoff = False
        if self.sock is None:
            return
        if kind == "PARAM_VALUE":
            name = m.param_id
            if isinstance(name, bytes):
                name = name.decode("ascii", errors="replace")
            name = name.rstrip("\x00")
            if name == "SIM_SPEEDUP" and self.probe_at > t:
                self.allow_until = t + 32 if _math.isfinite(m.param_value) and m.param_value > 0 else -1e9
            elif name in IEA_EXPECTED and self.valid() and name in self.profile_requests:
                if _math.isfinite(m.param_value):
                    self.profile_params[name] = m.param_value
                else:
                    self.profile_params.pop(name, None)
        elif kind == "SIMSTATE" and all(_math.isfinite(v) for v in (m.roll, m.pitch, m.yaw)):
            self.sim_at = t
        elif kind == "EXTENDED_SYS_STATE":
            self.ground_at, self.landed = t, m.landed_state
            if self.armed and m.landed_state in (2, 3, 4):
                self.airborne = True
        elif kind == "GLOBAL_POSITION_INT":
            self.alt, self.pos_at = m.relative_alt / 1000.0, t
            if self.armed and self.alt > 0.5:
                self.airborne = True
            if self.in_takeoff and self.mode == 4 and self.armed and abs(self.alt - 3) <= 0.25 and abs(m.vz) <= 30:
                if self._stable is None:
                    self._stable = t
                elif t - self._stable >= 1.0:
                    self.info = "목표 고도 도달 · 3 m 호버링"
                    self.in_takeoff = False
            else:
                self._stable = None
        elif kind == "STATUSTEXT" and m.severity <= 4:
            self.alert = str(m.text)[:96]
        elif kind == "COMMAND_ACK" and self.pending:
            key, sent_at = self.pending
            if (m.command != _FLIGHT_ACTIONS[key][0] or getattr(m, "target_system", 0) not in (0, 254)
                    or getattr(m, "target_component", 0) not in (0, 190)):
                return
            result = {0:"접수", 1:"일시 거부", 2:"거부", 3:"지원 안 함", 4:"실패", 5:"처리 중", 6:"취소"}.get(m.result, str(m.result))
            self.last_ack = _FLIGHT_ACTIONS[key][2] + " · " + result
            if m.result not in (0, 5):
                self.info = self.last_ack
                self.pending = None
                if key == "up":
                    self.in_takeoff = False

    def update(self):
        if self.sock is not None and (self.s.tcp is not self.sock or not self.endpoint()):
            self.disconnected()
        t = self.now()
        if not self.valid():
            self.confirm = None
            if self.pending:
                self.info = "연결 확인 필요 · 명령 재전송 없음"
                self.pending = None
            return
        if self.confirm and t - self.confirm[0] > 5:
            self.confirm = None
            self.info = "시동 확인 시간 만료 · 다시 선택해."
        if self.in_takeoff and t - self.lift_at > 25:
            self.in_takeoff = False
            self.info = "목표 도달 미확인 · 고도와 모드를 확인해."
        if not self.pending:
            return
        key, at = self.pending
        done = {
            "guide": self.mode == 4,
            "arm": self.armed,
            "up": self.airborne or (self.alt is not None and self.alt > 0.5 and self.pos_at > at),
            "land": self.mode == 9 or (not self.armed and self.ground()),
            "stop": self.armed is False,
        }[key]
        if done:
            self.pending = None
            self.info = {"guide":"GUIDED 확인 · 시동을 선택해.", "arm":"시동 확인 · 3 m 이륙을 선택해.",
                         "up":"상승 중 · 목표 3 m", "land":"LAND 확인 · 착륙 중", "stop":"지상 시동 해제 확인"}[key]
        elif t - at > (10 if key == "up" else 5):
            self.pending = None
            self.info = "기체 응답 미확인 · 자동 재전송 없음"

    def allowed(self, key):
        if not self.valid() or key not in _FLIGHT_ACTIONS:
            return False
        if key == "land":
            return bool(self.armed and self.mode != 9 and (not self.pending or self.pending[0] == "up"))
        if self.pending or not self.ground() or self.in_takeoff or self.airborne:
            return False
        if key == "guide":
            return not self.armed and self.mode != 4
        if key == "arm":
            return not self.armed and self.mode == 4
        if key == "up":
            return bool(self.armed and self.mode == 4)
        return bool(key == "stop" and self.armed and self.mode != 9)

    def request(self, key):
        self.update()
        if not self.allowed(key):
            return False
        now = self.now()
        if key == "arm":
            if not self.confirm:
                self.confirm = (now, self.sock)
                self.info = "5초 안에 한 번 더 눌러 시동을 확인해."
                return False
            if self.confirm[1] is not self.sock or now - self.confirm[0] < 0.35:
                return False
        self.confirm = None
        if self.s.outbox:
            self.info = "통신 처리 중 · 잠시 후 다시 선택해."
            return False
        cmd, params, desc = _FLIGHT_ACTIONS[key]
        msg = self.s.wire.tx.command_long_encode(1, 1, cmd, 0, *params)
        data = self.s.wire.send(msg)
        # Never enqueue a flight command for delivery after reconnection.
        try:
            if self.sock.send(data) != len(data):
                raise ConnectionError("short write")
        except OSError:
            self.s._close_tcp()
            self.disconnected()
            self.info = "전송 실패 · 연결을 다시 확인해."
            return False
        self.pending, self.last_ack, self.alert = (key, now), "", ""
        self.info = desc + " 요청 · 기체 응답 대기"
        if key == "up":
            self.in_takeoff, self.lift_at = True, now
            self._stable = None
        return True


class FlightKeys:
    """One local SITL session at a time. Never cache motion across connections."""
    SPEED, CLIMB, TURN, FLOOR = 1.0, 0.5, 30.0, 1.0
    PERIOD = 0.1
    ZERO = (0.0, 0.0, 0.0, 0.0)
    NAMES = ("W", "A", "S", "D", "↑", "↓", "←", "→")

    def __init__(self, flight):
        self.flight = flight
        self.held = set()
        self.last_tick = flight.now()
        self.due = 0.0
        self.latest = self.error = ""
        self.last_action = -1e9
        self.tx_count = 0
        self.braking = False
        self.reset()

    @classmethod
    def vector(cls, keys, altitude):
        forward = int("W" in keys) - int("S" in keys)
        right = int("D" in keys) - int("A" in keys)
        gain = cls.SPEED / max(1.0, _math.hypot(forward, right))
        down = int("↓" in keys) - int("↑" in keys)
        if down > 0 and altitude <= cls.FLOOR:
            down = 0
        yaw = int("→" in keys) - int("←" in keys)
        return forward*gain, right*gain, down*cls.CLIMB, _math.radians(cls.TURN*yaw)

    def can_send(self):
        f = self.flight
        return bool(f.valid() and f.armed and f.mode == 4 and not f.in_takeoff
                    and f.pending is None and not f.saw_landing)

    def ready(self):
        f, t = self.flight, self.flight.now()
        return bool(self.can_send() and f.landed == 2 and f.airborne
                    and f.alt is not None and _math.isfinite(f.alt) and f.alt > 0.25
                    and 0 <= t - f.pos_at < 1 and 0 <= t - f.ground_at < 1.3)

    def reset(self):
        self.held.clear()
        self.peer = None
        self.zeros = 0
        self.last = self.ZERO

    def transmit(self, vector):
        f = self.flight
        if self.peer is None or f.sock is not self.peer or not self.can_send():
            self.reset()
            return False
        if f.s.outbox or (vector != self.ZERO and not self.ready()):
            return False
        vx, vy, vz, turn = vector
        # MAV_FRAME_BODY_OFFSET_NED. Mask ignores position, accel and yaw angle.
        cmd = f.s.wire.tx.set_position_target_local_ned_encode(
            int(f.now()*1000) & 0xffffffff, 1, 1, 9, 1479,
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, turn)
        packet = f.s.wire.send(cmd)
        try:
            if self.peer.send(packet) != len(packet):
                raise ConnectionError("incomplete velocity frame")
        except OSError:
            self.reset()
            f.s._close_tcp()
            f.disconnected()
            self.error = "연결 끊김 · 다시 연결한 뒤 키를 눌러 줘."
            return False
        self.last = vector
        self.tx_count += 1
        self.due = f.now() + self.PERIOD
        return True

    def stop(self, brake=False):
        self.held.clear()
        if brake and self.ready():
            self.peer = self.flight.sock
            self.latest = "SPACE"
            self.last_action = self.flight.now()
        if self.peer is None:
            return
        if self.peer is not self.flight.sock or not self.can_send():
            self.reset()
            return
        if self.zeros and not brake:
            return
        self.zeros, self.due = 3, 0.0
        self._neutral()

    def _neutral(self):
        if self.zeros and self.flight.now() >= self.due and self.transmit(self.ZERO):
            self.zeros -= 1
            if not self.zeros:
                self.peer = None

    def change(self, name, pressed):
        if name == "SPACE":
            self.braking = pressed
            if pressed:
                self.stop(True)
            return
        if self.braking or name not in self.NAMES or (name in self.held) == pressed:
            return
        if not self.ready() or (self.peer is not None and self.peer is not self.flight.sock):
            self.stop()
            return
        if pressed:
            self.held.add(name)
            self.peer = self.flight.sock
            self.zeros = 0
            self.error = ""
            self.latest = " + ".join(k for k in self.NAMES if k in self.held)
        else:
            self.held.discard(name)
        self.last_action = self.flight.now()
        if not self.held:
            self.stop()
        else:
            self.due = 0.0
            self.transmit(self.vector(self.held, self.flight.alt))

    def tick(self, focused):
        f = self.flight
        now = f.now()
        gap, self.last_tick = now - self.last_tick, now
        if not focused:
            self.braking = False
        if self.peer is None:
            return
        if f.sock is not self.peer or not self.can_send():
            self.reset()
            return
        if self.held and (not focused or gap > 0.45 or not self.ready()):
            self.stop()
        if self.held:
            vector = self.vector(self.held, f.alt)
            if now >= self.due or vector != self.last:
                self.transmit(vector)
        else:
            self._neutral()


def _check_velocity(wire):
    """Round-trip the actual encoder and control logic entirely in memory."""
    from types import SimpleNamespace
    frames = []
    def capture(data):
        frames.extend(wire.read(data))
        return len(data)
    peer = SimpleNamespace(send=capture)
    now = [1.0]
    f = SimpleNamespace(s=SimpleNamespace(outbox=b"", wire=wire), sock=peer,
        armed=True, mode=4, in_takeoff=False, pending=None, saw_landing=False,
        landed=2, airborne=True, alt=3., pos_at=1., ground_at=1.,
        valid=lambda: True, now=lambda: now[0])
    keys = FlightKeys(f)
    turn = _math.pi / 6
    expected = {"W":(1,0,0,0), "S":(-1,0,0,0), "A":(0,-1,0,0),
                "D":(0,1,0,0), "↑":(0,0,-.5,0), "↓":(0,0,.5,0),
                "←":(0,0,0,-turn), "→":(0,0,0,turn)}
    def matches(v):
        m = frames[-1]
        return (m.get_type()=="SET_POSITION_TARGET_LOCAL_NED"
                and (m.target_system,m.target_component,m.coordinate_frame,m.type_mask)==(1,1,9,1479)
                and all(abs(a-b)<1e-5 for a,b in zip((m.vx,m.vy,m.vz,m.yaw_rate),v)))
    for k, vec in expected.items():
        keys.change(k, True)
        if not matches(vec):
            return False
        keys.change(k, False)
        if not matches(keys.ZERO):
            return False
    keys.change("W", True)
    keys.change("D", True)
    n = len(frames)
    now[0] += .11
    keys.tick(True)
    if len(frames)!=n+1 or not matches((2**-.5, 2**-.5, 0, 0)):
        return False
    keys.tick(False)
    if keys.held or not matches(keys.ZERO):
        return False
    keys.change("W", True)
    keys.change("SPACE", True)
    keys.change("A", True)
    keys.change("SPACE", False)
    if keys.held or not matches(keys.ZERO):
        return False
    f.alt = 1.
    keys.change("↓", True)
    if not matches(keys.ZERO):
        return False
    keys.change("↓", False)
    f.sock = SimpleNamespace(send=capture)
    n = len(frames)
    now[0] += .11
    keys.tick(True)
    f.armed = False
    keys.change("W", True)
    return not keys.held and len(frames) == n


from PySide6 import QtCore as _C, QtGui as _G, QtWidgets as _W


class SimControlWindow(_W.QDialog):
    def __init__(self, panel):
        super().__init__(panel, _C.Qt.WindowType.Tool)
        self.panel = panel
        self.f = SimFlight(panel.s)
        panel.s.flight_control = self.f
        self.setWindowTitle("IEA GCS   /   SITL 비행 제어")
        self.setFixedWidth(406)
        self.setStyleSheet("""
        QDialog { background:#0e161f; color:#f3f8fd; }
        QLabel { color:#dfeaf6; font: 13px 'Malgun Gothic'; background:transparent; }
        QLabel#title { font-size:20px; font-weight:700; color:#f1f7fc; }
        QLabel#sim { color:#52ead3; font-weight:700; }
        QLabel#dim { color:#98b1c9; font-size:12px; }
        QLabel#height { color:#f1f7fc; font: bold 27px 'Consolas'; }
        QLabel#status { color:#5be3d4; font-size:14px; font-weight:700; }
        QLabel#warning { color:#ffc477; font-size:12px; }
        QFrame#box { background:#152432; border-radius:11px; border:1px solid #273c50; }
        QProgressBar { border:0; background:#27394a; border-radius:3px; }
        QProgressBar::chunk { background:#50e1c9; border-radius:3px; }
        QPushButton { background:#23495b; border:1px solid #376279; color:#edfcff;
            border-radius:8px; padding:9px; font: bold 14px 'Malgun Gothic'; }
        QPushButton#up { background:#43e5ca; border-color:#43e5ca; color:#06282b; }
        QPushButton#land { background:#ffbf72; color:#2b1b0b; border-color:#ffbf72; }
        QPushButton#stop { color:#f6c491; border-color:#896443; background:#342b22; }
        QPushButton:hover { border:1px solid #f2ffff; }
        QPushButton:pressed { background:#b6eee6; color:#0c2028; }
        QPushButton:disabled, QPushButton#up:disabled, QPushButton#land:disabled,
        QPushButton#stop:disabled { color:#8295a8; background:#182330; border-color:#273545; }
        """)
        outer = _W.QVBoxLayout(self)
        outer.setContentsMargins(20, 18, 20, 17)
        outer.setSpacing(8)
        def label(text, name, layout=outer):
            v = _W.QLabel(text)
            v.setObjectName(name)
            v.setTextFormat(_C.Qt.TextFormat.PlainText)
            layout.addWidget(v)
            return v
        bar = _W.QHBoxLayout()
        outer.addLayout(bar)
        label("가상 비행 제어", "title", bar)
        bar.addStretch()
        label("SITL  /  01", "sim", bar)
        self.verify = label("시뮬레이터 확인 중", "dim")
        box = _W.QFrame()
        box.setObjectName("box")
        outer.addWidget(box)
        stack = _W.QVBoxLayout(box)
        stack.setContentsMargins(15, 13, 15, 12)
        stack.setSpacing(7)
        self.reading = label("비행 모드 대기", "sim", stack)
        row = _W.QHBoxLayout()
        stack.addLayout(row)
        self.height_read = label("--.- m", "height", row)
        row.addStretch()
        self.speed_label = label("홈 기준   /   이륙 3 m", "dim", row)
        self.meter = _W.QProgressBar()
        self.meter.setRange(0, 300)
        self.meter.setFixedHeight(6)
        self.meter.setTextVisible(False)
        stack.addWidget(self.meter)
        self.state_label = label("수신 대기", "dim", stack)
        self.buttons = {}
        def button(key, caption, layout=outer):
            b = _W.QPushButton(caption)
            b.setObjectName(key)
            b.setMinimumHeight(43)
            b.setAutoDefault(False)
            b.setDefault(False)
            b.setFocusPolicy(_C.Qt.FocusPolicy.NoFocus)
            b.setCursor(_C.Qt.CursorShape.PointingHandCursor)
            b.clicked.connect(lambda checked=False, k=key: self.perform(k))
            layout.addWidget(b)
            self.buttons[key] = b
        pair = _W.QHBoxLayout()
        outer.addLayout(pair)
        button("guide", "1   GUIDED 전환", pair)
        button("arm", "2   시동", pair)
        button("up", "3   이륙  ·  3 m")
        pair = _W.QHBoxLayout()
        outer.addLayout(pair)
        button("land", "착륙  ·  LAND", pair)
        button("stop", "지상 시동 해제", pair)
        self.build_keys(outer)
        self.note = label("", "status")
        self.note.setWordWrap(True)
        self.note.setMinimumHeight(23)
        self.ack = label("", "dim")
        self.warn = label("", "warning")
        self.warn.setWordWrap(True)
        self.warn.setMinimumHeight(22)
        label("창을 닫아도 자동 착륙하지 않아. 먼저 착륙을 확인해.", "dim")
        self.launch = _W.QPushButton(panel)
        self.launch.setCursor(_C.Qt.CursorShape.PointingHandCursor)
        self.launch.setFocusPolicy(_C.Qt.FocusPolicy.NoFocus)
        self.launch.setStyleSheet("""
          QPushButton {background:#143636; color:#61f3dd; border:1px solid #30746f;
          border-radius:6px; font:bold 13px 'Malgun Gothic';}
          QPushButton:hover {background:#1e5151;color:#ffffff;}
        """)
        self.launch.clicked.connect(self.open_sim)
        self.shortcut = _G.QShortcut(_G.QKeySequence("F5"), panel)
        self.shortcut.activated.connect(self.open_sim)
        self.timer = _C.QTimer(self)
        self.timer.timeout.connect(self.redraw)
        self.timer.start(125)
        self.redraw()

    def build_keys(self, outer):
        key = _C.Qt.Key
        self._map = {int(getattr(key, "Key_"+letter)):letter for letter in "WASD"}
        self._map.update({int(key.Key_Up):"↑", int(key.Key_Down):"↓", int(key.Key_Left):"←",
                          int(key.Key_Right):"→", int(key.Key_Space):"SPACE"})
        self.motion = FlightKeys(self.f)
        try:
            self.motion_ok = _check_velocity(type(self.f.s.wire)(254, 190))
        except Exception:
            self.motion_ok = False
        self._active_caps = None
        self.caps = {}
        deck = _W.QFrame()
        deck.setObjectName("box")
        outer.addWidget(deck)
        grid = _W.QGridLayout(deck)
        grid.setContentsMargins(11, 8, 11, 8)
        grid.setSpacing(4)
        self.key_info = _W.QLabel()
        self.key_info.setObjectName("sim")
        grid.addWidget(self.key_info, 0, 0, 1, 7)
        for name, r, c in (("W",1,1), ("A",2,0), ("S",2,1), ("D",2,2),
                           ("↑",1,5), ("←",2,4), ("↓",2,5), ("→",2,6), ("SPACE",1,3)):
            cap = _W.QLabel("SPACE\n정지" if name=="SPACE" else name)
            cap.setAlignment(_C.Qt.AlignmentFlag.AlignCenter)
            cap.setMinimumHeight(25)
            cap.setMinimumWidth(68 if name=="SPACE" else 32)
            grid.addWidget(cap, r, c, 2 if name=="SPACE" else 1, 1)
            self.caps[name] = cap
        for offset, title in ((0, "기체 기준 이동"), (4,"고도 · 회전")):
            caption = _W.QLabel(title)
            caption.setAlignment(_C.Qt.AlignmentFlag.AlignCenter)
            caption.setObjectName("dim")
            grid.addWidget(caption, 3, offset, 1, 3)
        self.drive_timer = _C.QTimer(self)
        self.drive_timer.setTimerType(_C.Qt.TimerType.PreciseTimer)
        self.drive_timer.timeout.connect(self._drive)
        self.drive_timer.start(25)
        _W.QApplication.instance().installEventFilter(self)

    def _focused(self):
        return (self.isVisible() and self.panel.isVisible() and not self.isMinimized()
                and not self.panel.isMinimized() and self.panel.tab in (0, 1, 2)
                and _W.QApplication.activeWindow() in (self, self.panel)
                and _W.QApplication.activeModalWidget() is None
                and _W.QApplication.activePopupWidget() is None)

    def _drive(self):
        if self.motion_ok:
            self.motion.tick(self._focused())

    def eventFilter(self, obj, e):
        if not hasattr(self, "motion") or not self.motion_ok:
            return False
        kind = e.type()
        Event = _C.QEvent.Type
        if kind in (Event.WindowDeactivate, Event.Hide, Event.Close) and obj in (self, self.panel):
            self.motion.stop()
            self.motion.braking = False
            return False
        if kind not in (Event.KeyPress, Event.KeyRelease):
            return False
        if self.panel.s.transport != "TCP" or not self.isVisible():
            return False
        if not isinstance(obj, _W.QWidget) or obj.window() not in (self, self.panel):
            return False
        key, down = e.key(), kind == Event.KeyPress
        K = _C.Qt.Key
        if key in (K.Key_Alt, K.Key_Control, K.Key_Meta, K.Key_Escape, K.Key_Tab):
            self.motion.stop()
            return False
        if int(K.Key_1) <= key <= int(K.Key_4):
            self.motion.stop()
            if down and not e.isAutoRepeat() and not e.modifiers():
                self.panel.action("tab" + str(key - int(K.Key_1)))
                self._show_keys()
            return True
        name = self._map.get(key)
        if not name and e.nativeVirtualKey() in (87, 65, 83, 68):
            name = chr(e.nativeVirtualKey())
        if not name:
            return False
        if e.isAutoRepeat():
            return True
        mods = _C.Qt.KeyboardModifier
        if down and (not self._focused() or e.modifiers() & (
                mods.ControlModifier | mods.AltModifier | mods.MetaModifier)):
            self.motion.stop()
            return False
        self.motion.change(name, down)
        self._show_keys()
        return True

    def _show_keys(self):
        m = self.motion
        ready = self.motion_ok and m.ready()
        eyes = m.held.copy()
        if m.braking or (not eyes and self.f.now()-m.last_action < .2 and m.latest=="SPACE"):
            eyes.add("SPACE")
        state = (ready, frozenset(eyes))
        if state != self._active_caps:
            self._active_caps = state
            for name, cap in self.caps.items():
                bg, fg = ("#5de9d2","#06282b") if name in eyes else (
                    ("#244052","#e6f4fe") if ready else ("#1a2b3b","#91a6b9"))
                cap.setStyleSheet("background:"+bg+";color:"+fg+";border-radius:5px;font-size:13px;font-weight:700;")
        if not self.motion_ok:
            text = "키보드 잠금  ·  입력 검사 실패"
        elif not ready:
            text = "키보드 대기  ·  GUIDED 이륙 후 활성화"
        elif self.panel.tab == 3:
            text = "입력 정지  ·  1~3번 화면에서 조종해"
        elif not self._focused():
            text = "입력 정지  ·  비행 제어 창을 선택해"
        elif m.braking:
            text = "정지  ·  Space를 놓고 새로 입력해"
        elif eyes and m.held:
            commands = {"W":"전진","S":"후진","A":"좌측","D":"우측","↑":"상승",
                        "↓":"하강","←":"좌회전","→":"우회전"}
            if self.f.alt <= m.FLOOR and "↓" in m.held:
                text = "1 m 이하 하강 제한  ·  착륙은 LAND"
            else:
                text = "  +  ".join(commands[k] for k in m.NAMES if k in m.held)
        else:
            text = "키보드 준비  ·  누르는 동안 이동"
        self.key_info.setText(text)

    def open_sim(self):
        if self.panel.s.transport != "TCP":
            return
        self.redraw()
        self.adjustSize()
        p = self.panel.mapToGlobal(_C.QPoint(self.panel.width() - self.width() - 35, 108))
        area = self.panel.screen().availableGeometry()
        self.move(max(area.left(), min(p.x(), area.right() - self.width() - 8)),
                  max(area.top() + 5, min(p.y(), area.bottom() - self.height() - 42)))
        self.show()
        self.raise_()
        self.activateWindow()

    def hideEvent(self, event):
        if self.f.confirm:
            self.f.info = "시동 확인 취소 · 다시 선택해."
        self.motion.stop()
        self.motion.braking = False
        self.f.confirm = None
        super().hideEvent(event)

    def perform(self, key):
        if self.isVisible():
            self.motion.stop()
            self.f.request(key)
            self.redraw()

    def redraw(self):
        f, p = self.f, self.panel
        f.update()
        active = p.s.transport == "TCP"
        self.launch.setVisible(active and _clock.monotonic() >= p.note_until)
        if not active:
            if self.isVisible():
                self.hide()
            return
        ok = f.valid()
        scale = min(p.width() / 1340, p.height() / 856)
        x = int(p.width()/2 + 72*scale)
        y = int(p.height()/2 + 407*scale)
        width = max(208, int(300*scale))
        h = max(25, int(33*scale))
        self.launch.setGeometry(x - width//2, y - h//2, width, h)
        self.launch.setText(("가상 비행 제어" if ok else "SITL 연결 진단") + "    ·    F5")
        self.launch.raise_()
        now = f.now()
        if ok:
            site, _, campus = p.s.site_readout()
            self.verify.setText(f"SITL 확인됨   ·   {site}   /   TCP 5762")
        else:
            missing = []
            if now - f.hb_at >= 2.5:
                missing.append("HEARTBEAT")
            if now - f.sim_at >= 2.5:
                missing.append("SIMSTATE")
            if now >= f.allow_until:
                missing.append("SIM_SPEEDUP")
            self.verify.setText("잠금   /   " + (" · ".join(missing) or "TCP 연결 대기"))
        fresh = now - f.hb_at < 2.5
        mode_text = {0:"STABILIZE", 4:"GUIDED", 9:"LAND"}.get(f.mode, str(f.mode))
        self.reading.setText((mode_text + "   /   " + ("ARMED" if f.armed else "DISARMED")) if fresh else "모드 수신 대기")
        alt = f.alt if now - f.pos_at < 1.2 else None
        self.height_read.setText(f"{alt:.2f} m" if alt is not None else "--.-- m")
        self.meter.setValue(max(0, min(300, round(100*alt))) if alt is not None else 0)
        ground = {1:"지상", 2:"비행 중", 3:"이륙 중", 4:"착륙 중"}.get(f.landed, "판정 중") if now - f.ground_at < 1.6 else "착지 상태 대기"
        yaw, speed = p.s.get("yaw"), p.s.get("speed")
        self.speed_label.setText(f"지상 속도 {speed:.2f} m/s" if speed is not None and f.armed else "홈 기준   /   이륙 3 m")
        hdg = f"   /   기수 {yaw:.1f}°" if yaw is not None else ""
        self.state_label.setText(ground + "   ·   " + ("SITL 전용" if ok else "조종 잠금") + hdg)
        self._show_keys()
        for key, b in self.buttons.items():
            b.setEnabled(f.allowed(key))
        self.buttons["arm"].setText("시동 확인" if f.confirm else "2   시동")
        message = f.info
        if not ok:
            message = "시뮬레이터가 확인될 때까지 조종을 잠가 뒀어."
        elif not f.armed and not f.ground():
            message = "지상 상태와 홈 기준 고도를 확인하고 있어."
        elif message == "연결 후 가상 기체를 확인해.":
            message = "GUIDED 전환부터 시작해." if not f.armed and f.mode != 4 else "기체 상태를 확인하고 버튼을 선택해."
        self.note.setText(message)
        self.ack.setText(("명령 응답   /   " + f.last_ack) if f.last_ack else "명령 응답   /   대기")
        if self.motion_ok and self.motion.ready():
            m = self.motion
            self.note.setText("수평 1 m/s    ·    수직 0.5 m/s    ·    회전 30°/s")
            self.ack.setText(f"최근 입력 {m.latest or '—'}  /  속도 명령 {m.tx_count}건" if m.latest
                             else "2번 비행 경로에서 이동 궤적을 확인해.")
        warn = f.alert or (self.motion.error if not ok else "")
        if ok and not f.armed and campus is False:
            warn = warn or "인하대에서 시작하려면 기존 SITL 종료 후 Start-IEA.cmd를 실행해."
        if ok and not f.armed and f.profile_status()[1] is False:
            warn = warn or "IEA Quad X와 설정이 달라. 4번 연결 설정에서 비교해 줘."
        self.warn.setText(warn)


def install_flight(panel):
    panel.sim_window = SimControlWindow(panel)




# ==== rp3.py ====
"""Bounded, FC-free MAVLink checks. Only the Ranger side can transmit."""

import csv
import time
from dataclasses import dataclass
from secrets import randbits



class ProbeTransmitter(ElrsReceiver):
    """Separate from normal ELRS monitoring. No forwarding or control messages."""

    def ping(self, stamp, seq):
        tx = self.sender.tx
        data = self.sender.send(tx.ping_encode(stamp, seq, 0, 0))
        if self._handle.write(data) != len(data):
            raise OSError("Incomplete PING")


@dataclass
class Probe:
    stamp: int
    seq: int
    sent: float
    seen: float | None = None

    @property
    def delay_ms(self):
        return None if self.seen is None else round((self.seen - self.sent)*1000, 1)


class Rp3Check:
    """Use a fresh instance per trial. USB-only trials never claim RF reception."""

    COUNT = 10
    MODES = ("USB", "RP3", "DEMO")

    def __init__(self, mode, tx_port=None, rx_port=None):
        if mode not in self.MODES:
            raise ValueError("시험 방식을 선택해 줘.")
        if mode != "DEMO" and tx_port is None:
            raise ValueError("송신기 포트를 선택해 줘.")
        if mode == "RP3" and (rx_port is None or tx_port.device == rx_port.device):
            raise ValueError("서로 다른 송신기와 수신기 포트가 필요해.")
        self.mode = mode
        self.tx_port = tx_port if mode != "DEMO" else None
        self.rx_port = rx_port if mode == "RP3" else None
        self.tx, self.rx = ProbeTransmitter(), UsbReceiver()
        self.parser, self.local_parser = Wire(0, 0), Wire(0, 0)
        self.status, self.detail = "READY", ""
        self.rows = []
        self.errors = self.duplicates = self.other = 0
        self.base = randbits(32)
        self.started = self.next_send = self.elapsed = 0.
        self.last_tick = None
        self.pending = b""
        self.cutoff = None

    @property
    def running(self):
        return self.status == "RUNNING"

    @property
    def count(self):
        return sum(row.seen is not None for row in self.rows)

    @property
    def average_ms(self):
        times = [row.delay_ms for row in self.rows if row.seen is not None]
        return round(sum(times) / len(times), 1) if times else None

    def start(self):
        if self.status != "READY":
            raise RuntimeError("Use a new trial")
        opening = self.rx_port or self.tx_port
        try:
            if self.rx_port:
                self.rx.start(self.rx_port, ELRS_BAUD)
            if self.tx_port:
                opening = self.tx_port
                self.tx.start(self.tx_port, ELRS_BAUD)
                self.tx.toggle_heartbeat()
        except (ValueError, OSError):
            self.stop("ERROR", f"{opening.device} 열기 실패 · 다른 앱을 닫고 포트를 다시 검색해 줘.")
            return
        self.started = time.monotonic()
        self.last_tick = self.started
        self.status = "RUNNING"
        self.next_send = self.started

    def stop(self, status="CANCELLED", detail=""):
        if self.status not in ("READY", "RUNNING"):
            return
        self.status, self.detail = status, detail
        self.tx.close()
        self.rx.close()
        self.pending = b""

    @staticmethod
    def _is_fc(m):
        return (m.get_type() == "HEARTBEAT" and m.type != mav.MAV_TYPE_GCS and
                m.autopilot != mav.MAV_AUTOPILOT_INVALID and
                m.get_srcComponent() == mav.MAV_COMP_ID_AUTOPILOT1)

    def _receive(self, data, now):
        for m in self.parser.read(data):
            if self._is_fc(m):
                self.stop("ERROR", "FC 신호 감지 · FC 없이 시험할 때만 사용해 줘.")
                return
            if m.get_type() == "BAD_DATA":
                self.errors += 1
                continue
            if (m.get_type() != "PING" or m.get_srcSystem() != self.tx.sender.tx.srcSystem or
                    m.get_srcComponent() != self.tx.sender.tx.srcComponent or
                    m.target_system != 0 or m.target_component != 0):
                self.other += 1
                continue
            row = next((r for r in self.rows if r.seq == m.seq and r.stamp == m.time_usec), None)
            if row is None:
                self.other += 1
            elif row.seen is not None:
                self.duplicates += 1
            else:
                row.seen = now

    def tick(self):
        if not self.running:
            return
        now = time.monotonic()
        self.elapsed = now - self.started
        # Don't resume a physical test after sleep or a suspended GUI.
        if now - self.last_tick > 2.5 or self.elapsed > 20:
            self.stop("ERROR", "시간 초과 · 전송을 중지했어. 새 시험을 시작해 줘.")
            return
        self.last_tick = now
        if self.cutoff is not None and now >= self.cutoff:
            self.stop("DONE")
            return
        try:
            if self.tx_port:
                local = self.tx.read(now)
                if any(self._is_fc(m) for m in self.local_parser.read(local)):
                    self.stop("ERROR", "FC 신호 감지 · FC 없이 시험할 때만 사용해 줘.")
                    return
            if self.rx_port:
                incoming = self.rx.read(now)
                self._receive(incoming, now)
            elif self.pending and now - self.rows[-1].sent >= .06:
                self._receive(self.pending, now)
                self.pending = b""
        except (OSError, ValueError):
            self.stop("ERROR", "USB 수신 오류 · 케이블과 포트를 확인해 줘.")
            return
        if not self.running or self.cutoff is not None or now < self.next_send:
            return
        self.next_send = now + 1.
        try:
            if self.tx_port:
                self.tx.tick(now)
            if self.mode == "USB":
                self.rows.append(Probe(0, 0, now))
            elif self.mode == "DEMO" or self.tx.sent > 2:
                # Two setup heartbeats let a standalone transmitter start the link.
                stamp = time.time_ns() // 1000
                seq = (self.base + len(self.rows)) & 0xffffffff
                if self.mode == "DEMO":
                    wire = self.tx.sender
                    self.pending = wire.send(wire.tx.ping_encode(stamp, seq, 0, 0))
                else:
                    self.tx.ping(stamp, seq)
                self.rows.append(Probe(stamp, seq, now))
        except (OSError, ValueError):
            self.stop("ERROR", "송신기 USB 쓰기 실패 · 전송을 중지했어.")
            return
        if len(self.rows) == self.COUNT:
            self.cutoff = now + (3 if self.mode == "RP3" else 1)

    def export(self, path):
        if self.running or not self.rows:
            raise ValueError("결과가 없어.")
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(("mode", "status", "tx_port", "rx_port", "number", "message",
                             "ping_time_us", "ping_seq", "sent_s", "seen_s", "elapsed_ms",
                             "result", "total_rx_bytes", "total_decode_errors", "total_duplicates"))
            for i, row in enumerate(self.rows, 1):
                usb = self.mode == "USB"
                result = ("USB_ONLY" if usb else "RECEIVED" if row.seen is not None
                          else "NOT_SEEN" if self.status == "DONE" else "INCOMPLETE")
                writer.writerow((self.mode, self.status, self.tx_port.device if self.tx_port else "",
                                 self.rx_port.device if self.rx_port else "", i, "HEARTBEAT" if usb else "PING",
                                 "" if usb else row.stamp, "" if usb else row.seq,
                                 round(row.sent-self.started, 4),
                                 "" if row.seen is None else round(row.seen-self.started, 4), row.delay_ms,
                                 result, self.rx.received if self.rx_port else "",
                                 self.errors if not usb else "", self.duplicates if not usb else ""))


# ==== rp3_ui.py ====
"""Standalone and in-app bench window for the Ranger and RP3."""

from datetime import datetime
from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import QDialog, QVBoxLayout, QHBoxLayout, QLabel, QComboBox, QPushButton
from PySide6.QtWidgets import QFrame, QCheckBox, QFileDialog, QMessageBox, QSizePolicy



class Rp3Dialog(QDialog):
    def __init__(self, parent=None, *, demo=False):
        super().__init__(parent)
        self.setWindowTitle("IEA GCS 0.9.0  ·  ELRS 통신 시험")
        self.setMinimumWidth(716)
        self.resize(774, 571)
        self.setStyleSheet("""
            QDialog {background:#0a1018}
            QWidget {color:#eef5fa;font:14px "Malgun Gothic"}
            QPushButton,QComboBox {background:#162331;border:1px solid #314359;
                border-radius:7px;min-height:36px;padding:0 12px;font-weight:bold}
            QPushButton:hover,QComboBox:hover {background:#203446}
            QPushButton:checked {background:#12322f;color:#4de6cd;border-color:#328678}
            QPushButton#go {background:#4de6cd;color:#072820;border-color:#4de6cd}
            QPushButton#cancel {background:#41252b;color:#ff948c;border-color:#693640}
            QPushButton:disabled,QComboBox:disabled,QPushButton#go:disabled,QPushButton#cancel:disabled
                {background:#111b26;color:#637589;border-color:#233141}
            QComboBox QAbstractItemView {background:#1c2b3b;selection-background-color:#216057}
            QFrame#results {background:#121c28;border:1px solid #29394c;border-radius:13px}
            QCheckBox {font-size:13px;color:#ffc378;spacing:9px}
            QCheckBox:disabled {color:#7c8ca4}
        """)
        self.mode = ""
        self.trial = None
        self.timer = QTimer(self)
        self.timer.setInterval(25)
        self.timer.timeout.connect(self._tick)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 21, 24, 21)
        layout.setSpacing(12)

        def line(box, spacing=10):
            row = QHBoxLayout()
            row.setSpacing(spacing)
            box.addLayout(row)
            return row

        def label(box, text, size=13, tint=MUT, bold=False):
            item = QLabel(text)
            item.setStyleSheet(f"font-size:{size}px;color:{tint};font-weight:{700 if bold else 400}")
            box.addWidget(item)
            return item

        def button(box, text, handler, stretch=0):
            btn = QPushButton(text)
            btn.setAutoDefault(False)
            btn.setDefault(False)
            btn.clicked.connect(handler)
            box.addWidget(btn, stretch)
            return btn

        header = line(layout)
        label(header, "IEA  /  ELRS", 14, MINT, True)
        header.addStretch()
        label(header, "460800 baud    ·    8N1    ·    조종 명령 차단", 12)
        label(layout, "송신기와 수신기 통신 시험", 23, "#f3f7fb", True)
        tabs = line(layout)
        self.tabs = {}
        for mode, text in zip(Rp3Check.MODES, ("송신기만", "RP3 도달 확인", "모의 시험")):
            btn = button(tabs, text, lambda checked, choice=mode: self.choose(choice), 1)
            btn.setCheckable(True)
            self.tabs[mode] = btn

        self.guide = label(layout, "")
        self.guide.setWordWrap(True)
        ports = line(layout)
        self.boxes = []
        for name in ("송신기  /  Ranger Micro", "수신기  /  USB-UART"):
            group = QVBoxLayout()
            group.setSpacing(6)
            ports.addLayout(group, 1)
            label(group, name, 12, MUT, True)
            box = QComboBox()
            box.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            box.setMinimumContentsLength(8)
            box.currentIndexChanged.connect(self._update_ready)
            group.addWidget(box)
            self.boxes.append(box)
        self.scan = button(ports, "다시 검색", self.refresh)
        ports.setAlignment(self.scan, Qt.AlignmentFlag.AlignBottom)
        self.confirm = QCheckBox("안테나와 전원을 확인했고 FC·모터·ESC는 연결하지 않았어.")
        layout.addWidget(self.confirm)
        self.confirm.toggled.connect(self._update_ready)

        card = QFrame()
        card.setObjectName("results")
        layout.addWidget(card)
        result = QVBoxLayout(card)
        result.setContentsMargins(18, 15, 18, 15)
        result.setSpacing(11)
        top = line(result)
        self.status = label(top, "", 16, MINT, True)
        top.addStretch()
        self.elapsed = label(top, "", 13)
        cells = line(result, 6)
        self.cells = []
        for i in range(Rp3Check.COUNT):
            cell = label(cells, f"{i+1:02d}")
            cell.setAlignment(Qt.AlignmentFlag.AlignCenter)
            cell.setFixedHeight(35)
            self.cells.append(cell)
        stats = line(result)
        self.values = []
        for _ in range(4):
            col = QVBoxLayout()
            stats.addLayout(col, 1)
            self.values.append((label(col, "", 12), label(col, "—", 18, "#edf5ff", True)))
        self.message = label(result, "")
        self.message.setWordWrap(True)
        self.message.setMinimumHeight(38)
        layout.addStretch()
        controls = line(layout)
        self.save = button(controls, "CSV 저장", self.export)
        controls.addStretch()
        self.cancel = button(controls, "시험 중지", self.abort)
        self.cancel.setObjectName("cancel")
        self.go = button(controls, "시험 시작", self.begin)
        self.go.setMinimumWidth(140)
        self.go.setObjectName("go")
        self.port_error = ""
        if not demo:
            self.refresh()
        self.choose("DEMO" if demo else "USB")
        self.finished.connect(lambda _: self.abort())

    def refresh(self):
        if self.trial and self.trial.running:
            return
        self.port_error = ""
        try:
            ports = com_ports()
        except (OSError, ValueError):
            ports = []
            self.port_error = "포트 검색 실패 · 장치 관리자에서 포트 상태를 확인해 줘."
        for box in self.boxes:
            box.blockSignals(True)
            box.clear()
            box.addItem("포트 선택" if ports else "검색된 포트 없음", None)
            for port in ports:
                desc = port.description
                box.addItem(f"{port.device}  ·  {desc[:22]}" + ("…" if len(desc) > 22 else ""), port)
                box.setItemData(box.count()-1, desc, Qt.ItemDataRole.ToolTipRole)
            box.blockSignals(False)
        self.confirm.setChecked(False)
        if self.mode:
            self._update_ready()

    def choose(self, mode):
        if self.trial and self.trial.running:
            return
        for key, btn in self.tabs.items():
            btn.setChecked(key == mode)
        if self.mode == mode:
            return
        self.mode = mode
        self.trial = None
        if mode == "DEMO":
            self.boxes[0].setCurrentIndex(0)
        if mode != "RP3":
            self.boxes[1].setCurrentIndex(0)
        self.confirm.setChecked(False)
        self.guide.setText({
            "USB": "송신기에 HEARTBEAT를 1초 간격으로 10번 보내. 수신기 전원은 꺼 둬도 돼.",
            "RP3": "전원을 끄고 RP3의 TX → 변환기 RX, GND → GND만 연결해. 별도 5V 전원을 사용해.",
            "DEMO": "모의 데이터로 PING 10개를 확인해. USB 포트를 열거나 무선으로 송신하지 않아.",
        }[mode])
        self.go.setText({"USB": "10초 송신 시험", "RP3": "도달 시험 시작", "DEMO": "모의 시험 시작"}[mode])
        self.confirm.setText("모의 시험은 실제 장치를 사용하지 않아." if mode == "DEMO" else
                             "안테나와 전원을 확인했고 FC·모터·ESC는 연결하지 않았어.")
        self._render()

    def _update_ready(self):
        busy = bool(self.trial and self.trial.running)
        usb, rp3 = self.mode == "USB", self.mode == "RP3"
        tx, rx = (box.currentData() for box in self.boxes)
        for btn in self.tabs.values():
            btn.setEnabled(not busy)
        self.boxes[0].setEnabled(not busy and (usb or rp3))
        self.boxes[1].setEnabled(not busy and rp3)
        self.scan.setEnabled(not busy and (usb or rp3))
        self.confirm.setEnabled(not busy and (usb or rp3))
        problem = ""
        if usb or rp3:
            if self.port_error:
                problem = self.port_error
            elif rp3 and self.boxes[0].count() < 3:
                problem = "RP3 쪽 별도 USB-UART 포트가 필요해. 송신기만 연결했다면 ‘송신기만’을 선택해 줘."
            elif not tx or (rp3 and not rx):
                problem = "연결된 장치의 COM 포트를 직접 선택해 줘."
            elif rp3 and tx.device == rx.device:
                problem = "같은 COM 포트는 두 번 사용할 수 없어."
            elif not self.confirm.isChecked():
                problem = "배선과 안테나를 확인한 뒤 위의 확인란을 체크해 줘."
        self.go.setEnabled(not busy and not problem)
        self.cancel.setEnabled(busy)
        self.save.setEnabled(bool(self.trial and self.trial.rows and not busy))
        if not self.trial:
            self.message.setText(problem or "시작 버튼을 누르면 시험이 진행돼. 끝나면 전송을 자동으로 멈춰.")

    def begin(self):
        if not self.go.isEnabled() or (self.trial and self.trial.running):
            return
        try:
            self.trial = Rp3Check(self.mode, *(b.currentData() for b in self.boxes))
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.trial.start()
        self.confirm.setChecked(False)
        if self.trial.running:
            self.timer.start()
        self._render()

    def _tick(self):
        self.trial.tick()
        if not self.trial.running:
            self.timer.stop()
        self._render()

    def abort(self):
        self.timer.stop()
        if self.trial and self.trial.running:
            self.trial.stop()
            self._render()

    def closeEvent(self, event):
        self.abort()
        super().closeEvent(event)

    def _render(self):
        t = self.trial
        usb, demo = self.mode == "USB", self.mode == "DEMO"
        tint = VIOLET if demo else BLUE if usb else MINT
        rows = t.rows if t else []
        sent = len(rows)
        count = t.count if t else 0
        avg = t.average_ms if t else None
        heading, note = "시험 준비", ""
        if t:
            if t.running:
                heading = ("신호 대기 중" if t.cutoff and not usb else
                           "무선 연결 준비 중" if not sent and not demo and not usb else "시험 진행 중")
                note = "번호가 있는 칸은 각 전송을 나타내. 파란색은 USB 쓰기 완료야." if usb else (
                    "보라색은 모의 수신 완료야." if demo else "파란색은 전송, 민트색은 RP3 포트에서 확인한 PING이야.")
            elif t.status != "DONE":
                heading = "시험 오류" if t.status == "ERROR" else "시험 중지"
                note = t.detail or "시험을 중단했어. 이전에 전송한 항목만 기록에 남아."
                tint = RED if t.status == "ERROR" else ORANGE
            elif usb:
                heading, note = "USB 쓰기 완료", "무선 도달 여부는 미확인이야. 확인하려면 RP3 쪽 USB-UART 포트가 필요해."
            elif demo:
                heading, note = "모의 시험 완료", "프로그램 내부에서 만든 결과야. 실제 송수신기와 무선 성능은 시험하지 않았어."
            else:
                heading = f"RP3 도달 확인   {count} / {sent}" if count else "RP3 도달 미확인"
                if count != sent:
                    tint = ORANGE
                note = ("PC에서 보낸 PING을 RP3 쪽 포트에서 읽었어. 관측 시간에는 USB와 PC 처리 시간도 포함돼."
                        if count else "일치하는 PING이 없어. RP3의 TX 배선, 공통 GND, MAVLink 설정과 무선 링크를 확인해 줘.")
        self.status.setText(("모의  ·  " if demo and (not t or t.running) else "") + heading)
        self.status.setStyleSheet(f"font-size:16px;font-weight:bold;color:{tint}")
        if t:
            tag = "모의" if demo else t.tx_port.device + (" / " + t.rx_port.device if t.rx_port else "")
            self.elapsed.setText(f"{tag}    ·    {t.elapsed:.1f} s")
            self.message.setText(note)
        else:
            self.elapsed.setText("전송 전")
        for i, cell in enumerate(self.cells):
            color, fg = "#213041", MUT
            if i < sent:
                seen = rows[i].seen is not None
                color = ((VIOLET if demo else MINT) if seen else
                         ORANGE if not usb and t.status == "DONE" else BLUE)
                fg = "#0a1721"
            cell.setStyleSheet(f"background:{color};color:{fg};border-radius:6px;font-weight:bold")
        stats = (("HEARTBEAT" if usb else "모의 PING" if demo else "PING 송신", f"{sent} / 10"),
                 ("RP3 도달" if not demo else "모의 도달", "미측정" if usb else f"{count} / {sent}" if sent else "—"),
                 ("평균 관측 시간", f"{avg:.1f} ms" if avg is not None and not demo else "—"),
                 ("수신 바이트" if not demo else "모의 해석 오류",
                  f"{t.errors}" if t and demo else f"{t.rx.received:,} B" if t and not usb else "—"))
        for (name, val), (key, value) in zip(self.values, stats):
            name.setText(key)
            val.setText(value)
        self._update_ready()

    def export(self):
        if not self.trial or self.trial.running or not self.trial.rows:
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path, _ = QFileDialog.getSaveFileName(self, "통신 시험 결과 저장",
            str(Path.home() / f"IEA_ELRS_{self.trial.mode}_{stamp}.csv"), "CSV (*.csv)")
        if path:
            try:
                self.trial.export(path)
            except OSError:
                QMessageBox.warning(self, "저장 실패", "다른 프로그램에서 파일이 열려 있는지 확인해 줘.")


# ==== app.py ====
"""IEA GCS desktop station. Use --fc or --elrs for bench monitoring without SITL."""

import ctypes
import sys
import time
from datetime import datetime
from math import floor, hypot, log10
from pathlib import Path
from PySide6.QtWidgets import QApplication, QWidget, QFileDialog, QMessageBox, QMenu
from PySide6.QtGui import QIcon, QPixmap
from PySide6.QtCore import QTimer

K = Qt.Key
KEYS = {
    K.Key_W: "W",
    K.Key_S: "S",
    K.Key_A: "A",
    K.Key_D: "D",
    K.Key_Q: "Q",
    K.Key_E: "E",
    K.Key_Left: "Q",
    K.Key_Right: "E",
    K.Key_Up: "↑",
    K.Key_Down: "↓",
}
TABS = ["비행 화면", "비행 경로", "텔레메트리", "연결 설정"]
MODES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    9: "LAND",
    16: "POSHOLD",
    17: "BRAKE",
}
SOURCES = [
    ("127.0.0.1", 5762, "ArduCopter SITL   ·   자동 연결"),
    ("127.0.0.1", 0, "가상 FC   ·   키보드 연습"),
    ("172.28.64.1", 18550, "WSL   ·   추가 출력"),
    ("172.28.64.1", 14550, "WSL   ·   기본 출력"),
    ("127.0.0.1", 14550, "로컬   ·   UDP 1"),
    ("127.0.0.1", 14551, "로컬   ·   UDP 2"),
]
DOTS = [MINT, VIOLET, ORANGE, BLUE]


def fmt(v, places=1, unit=""):
    if v is None:
        return "—"
    return f"{(0.0 if abs(v) < 0.5 * 10 ** (-places) else v):.{places}f}" + unit


def pad_input():
    if sys.platform != "win32":
        return None
    raw = ctypes.create_string_buffer(16)
    try:
        if ctypes.windll.xinput1_4.XInputGetState(0, ctypes.byref(raw)) != 0:
            return None
    except (AttributeError, OSError):
        return None

    def axis(n):
        v = ctypes.c_short.from_buffer(raw, n).value / 32768
        return (1 if v >= 0 else -1) * max(0, abs(v) - 0.16) / 0.84

    return (axis(14), axis(12), axis(10), axis(8))


class Panel(QWidget):
    def __init__(self, *, auto_sim_map=False):
        super().__init__()
        self.setWindowTitle("IEA GCS 0.9.0")
        self.com_list = []
        self.selected_com = None
        self.baud = 115200
        self.port_note = ""
        self.show_gains = False
        self.setMinimumSize(880, 560)
        area = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1380, int(area.width() * 0.95)), min(880, int(area.height() * 0.92)))
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        icon = QPixmap(64, 64)
        icon.fill(QColor(BG))
        p = QPainter(icon)
        Draw(p).logo(32, 32, 27)
        p.end()
        self.setWindowIcon(QIcon(icon))
        self.s = Station()
        self.gps = GpsMap(self, auto_sim_map)
        self.tab = 0
        self.top = False
        self.pad = False
        self.pad_found = False
        self.keys = set()
        self.held = None
        self.hover = None
        self.zones = []
        self.scale = 1
        self.offset = Pt(0, 0)
        self.zoom = 1
        self.span = 15
        self.note = ""
        self.note_until = 0
        self.last = time.monotonic()
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)

    def clear(self):
        if hasattr(self, "sim_window"):
            self.sim_window.motion.stop()
        self.keys.clear()
        self.held = None
        self.s.inputs = (0, 0, 0, 0)

    def focusOutEvent(self, e):
        self.clear()
        super().focusOutEvent(e)

    def keyPressEvent(self, e):
        if e.isAutoRepeat():
            return
        if e.key() in KEYS:
            if self.s.fc and self.s.link == "OK" and self.tab != 3:
                self.keys.add(KEYS[e.key()])
        elif e.key() == K.Key_Space:
            self.action("pause")
        elif e.key() == K.Key_Escape:
            self.clear()
            self.tab = 0
        elif e.key() in (K.Key_1, K.Key_2, K.Key_3, K.Key_4):
            self.action("tab" + str(e.key() - K.Key_1))
        elif e.key() == K.Key_R and not e.modifiers():
            self.action("view")
        else:
            super().keyPressEvent(e)

    def keyReleaseEvent(self, e):
        if not e.isAutoRepeat():
            self.keys.discard(KEYS.get(e.key()))

    def pressed(self, k):
        return k in self.keys or k == self.held

    def tick(self):
        t = time.monotonic()
        dt = t - self.last
        self.last = t
        self.advance(dt)
        self.update()

    def update_title(self):
        s = self.s
        if s.is_elrs:
            label = "ELRS  /  모의 수신 RFTEST" if s.usb.sample else "ELRS  /  송신기 진단"
        elif s.usb:
            label = "모의 수신  /  TEST" if s.usb.sample else "실물 FC  /  USB 모니터"
        elif s.transport == "TCP":
            label = "ArduCopter SITL  /  키보드 비행 F5"
        else:
            label = "내장 가상 FC" if s.fc else "UDP 텔레메트리"
        title = "IEA GCS 0.9.0  ·  " + label
        if self.windowTitle() != title:
            self.setWindowTitle(title)

    def advance(self, dt):
        s = self.s
        if dt > 0.5:
            self.clear()
        pad = pad_input() if self.pad and self.isActiveWindow() and s.fc else None
        self.pad_found = pad is not None
        if s.fc and not s.paused and not s.drop and s.link == "OK" and self.tab != 3:
            s.inputs = (
                pad
                if pad is not None
                else tuple(
                    int(self.pressed(a)) - int(self.pressed(b))
                    for a, b in [("W", "S"), ("D", "A"), ("↑", "↓"), ("E", "Q")]
                )
            )
        else:
            s.inputs = (0, 0, 0, 0)
        s.step(dt)
        self.update_title()

    def hit(self, pos):
        pt = (pos - self.offset) / self.scale
        for a, r in reversed(self.zones):
            if r.contains(pt):
                return a
        return None

    def mouseMoveEvent(self, e):
        self.hover = self.hit(e.position())
        self.setCursor(Qt.CursorShape.PointingHandCursor if self.hover else Qt.CursorShape.ArrowCursor)
        if self.held and self.hover != "key" + self.held:
            self.held = None
        self.update()

    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton:
            a = self.hit(e.position())
            if a:
                self.action(a)

    def mouseReleaseEvent(self, e):
        self.held = None

    def wheelEvent(self, e):
        point = (e.position() - self.offset) / self.scale
        steps = e.angleDelta().y()
        if self.tab == 0 and self.gps.viewport.contains(point) and steps:
            self.action("map_plus" if steps > 0 else "map_minus")
            e.accept()
            return
        super().wheelEvent(e)

    def leaveEvent(self, e):
        self.held = self.hover = None

    def notify(self, m):
        self.note = m
        self.note_until = time.monotonic() + 3

    def may_clear_log(self):
        s = self.s
        has_data = s.rx_count or (s.is_elrs and (s.usb.received or s.usb.sent))
        if not s.history or not has_data or (not s.usb and len(s.history) <= 15):
            return True
        return QMessageBox.question(
            self, "기록 초기화", "현재 세션의 그래프와 경로, CSV 기록이 지워져. 계속할까?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        ) == QMessageBox.StandardButton.Yes

    def refresh_ports(self):
        self.port_note = ""
        try:
            self.com_list = com_ports()
        except (OSError, ValueError):
            self.com_list = []
            self.port_note = "포트 검색 실패 · 장치 관리자에서 COM 포트를 확인해 줘."
        if self.selected_com not in self.com_list:
            self.selected_com = self.com_list[0] if len(self.com_list) == 1 and not self.s.is_elrs else None

    def usb_action(self, action):
        s = self.s
        self.clear()
        if action in ("usb_select", "usb_elrs"):
            elrs = action == "usb_elrs"
            if not s.usb or s.is_elrs != elrs:
                if not self.may_clear_log():
                    return
                s.select_usb(elrs=elrs)
                self.selected_com = None
                self.baud = s.usb.baud
                self.zoom, self.pad, self.tab = 1, False, 3
                self.refresh_ports()
                if hasattr(self, "sim_window"):
                    self.sim_window.redraw()
        elif not s.usb:
            return
        elif action == "usb_bench" and s.is_elrs:
            if s.usb.active:
                self.notify("포트나 모의 수신을 먼저 닫아 줘.")
                return
            dialog = Rp3Dialog(self)
            try:
                dialog.exec()
            finally:
                dialog.abort()
                dialog.deleteLater()
                self.refresh_ports()
        elif action == "usb_stop":
            s.disconnect_usb()
            self.selected_com = None
            self.refresh_ports()
        elif action == "usb_heartbeat" and s.is_elrs and s.usb.active and not s.usb.sample:
            enabled = s.usb.toggle_heartbeat()
            self.notify("GCS HEARTBEAT만 전송해. 무선 연결은 수신기에서 확인해 줘." if enabled
                        else "GCS HEARTBEAT 전송을 멈췄어. USB 포트는 열려 있어.")
        elif action == "usb_request":
            if s.request_instruments():
                self.notify("자세·위치·배터리·출력 채널 수신을 요청했어.")
        elif not s.usb.active:
            if action == "usb_scan":
                self.refresh_ports()
            elif action == "usb_port" and self.com_list:
                menu = QMenu(self)
                menu.setStyleSheet("QMenu{background:#172432;color:#eef5fa;border:1px solid #365063;"
                                   "font:14px 'Malgun Gothic';padding:5px}QMenu::item{padding:9px 17px}"
                                   "QMenu::item:selected{background:#22504f;color:#4de6cd}")
                choices = {menu.addAction(f"{p.device}    {p.description[:48]}"): p for p in self.com_list}
                origin = self.offset + Pt(703, 301) * self.scale
                pick = menu.exec(self.mapToGlobal(origin.toPoint()))
                if pick in choices:
                    self.selected_com = choices[pick]
                    self.port_note = ""
                menu.deleteLater()
            elif action.startswith("usb_baud_") and not s.is_elrs:
                self.baud = int(action.rsplit("_", 1)[1])
            elif action in ("usb_start", "usb_sample"):
                sample = action == "usb_sample"
                if not sample and self.selected_com is None:
                    return
                if not self.may_clear_log():
                    return
                self.port_note = ""
                try:
                    s.connect_usb(self.selected_com, self.baud, sample=sample)
                    self.zoom = 1
                except ValueError:
                    self.refresh_ports()
                    self.port_note = "선택한 장치가 바뀌었어. 포트를 다시 선택해 줘."
                except OSError:
                    self.port_note = "포트 열기 실패 · 다른 GCS를 닫고 USB 연결과 권한을 확인해 줘."
        self.last = time.monotonic()

    def action(self, a):
        s = self.s
        if a.startswith("map_"):
            self.gps.action(self, a)
            self.update()
            return
        if a.startswith("usb_"):
            self.usb_action(a)
            self.gps.sync(s)
            self.update()
            return
        if a.startswith("key"):
            self.held = a[3:]
            return
        if a.startswith("tab"):
            self.clear()
            self.tab = int(a[-1])
            if self.tab != 0:
                self.gps.tiles.cancel()
        elif a in ("profile_model", "profile_gains"):
            self.show_gains = a == "profile_gains"
        elif a == "pause" and s.fc and not s.drop:
            self.clear()
            s.paused = not s.paused
        elif a == "drop" and s.fc and not s.paused:
            self.clear()
            s.toggle_drop()
        elif a == "view":
            self.top = not self.top
        elif a == "span":
            self.span = {15: 30, 30: 60, 60: 15}[self.span]
        elif a == "game":
            self.pad = not self.pad
            self.clear()
        elif a in ("in", "out", "auto"):
            self.zoom = 1 if a == "auto" else clamp(self.zoom * (1.5 if a == "in" else 1 / 1.5), 0.3, 8)
        elif a.startswith("tilt"):
            s.tilt = int(a[4:])
        elif a.startswith("resp"):
            s.response = float(a[4:])
        elif a == "reset" or a.startswith("source"):
            host, port = SOURCES[int(a[6:])][:2] if a != "reset" else (s.host, s.port)
            if a != "reset" and (s.host, s.port) == (host, port):
                return
            self.clear()
            if not self.may_clear_log():
                return
            try:
                if a == "reset":
                    s.reset()
                else:
                    s.change_mode(port, host)
                    self.pad = False
                    self.tab = 0
                self.zoom = 1
                self.gps.sync(s)
                self.last = time.monotonic()
            except OSError as err:
                QMessageBox.warning(
                    self,
                    "포트 연결 실패",
                    str(err) + "\n연결 설정에서 ArduCopter SITL · TCP 5762를 선택해 줘.",
                )
        elif a == "save":
            self.clear()
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            path, _ = QFileDialog.getSaveFileName(
                self, "비행 기록 저장", str(Path.home() / f"IEA_GCS_{stamp}.csv"), "CSV (*.csv)"
            )
            if path:
                try:
                    s.export(path)
                    self.notify("CSV 저장 완료")
                except OSError as e:
                    QMessageBox.warning(self, "저장 실패", str(e))
        self.update()

    def closeEvent(self, e):
        self.gps.tiles.cancel()
        self.s.close()
        self.timer.stop()
        super().closeEvent(e)

    def button(
        self, a, x, y, w, h, label, active=False, icon="", enabled=True, primary=False, alert=False
    ):
        d = self.d
        fill, c, edge = "#1a2532", FG, "#303e4f"
        if active:
            fill, c, edge = "#143232", MINT, "#22504f"
        if alert:
            fill, c, edge = "#41252b", RED, "#68363d"
        if primary:
            fill, c, edge = MINT, "#092724", None
        if not enabled and not active:
            fill, c, edge = "#121b25", "#526476", EDGE
        elif self.hover == a:
            fill = QColor(fill).lighter(125)
        d.box(x, y, w, h, 7, fill, edge)
        if icon:
            d.icon(icon, x + 18 if label else x + w / 2, y + h / 2, c, 0.9)
        if label:
            d.txt(x + w / 2 + (10 if icon else 0), y + h / 2 - 1, label, 13, c, True, "c")
        if enabled:
            self.zones.append((a, Rect(x, y, w, h)))

    def title(self, x, y, name, icon):
        self.d.icon(icon, x + 9, y, MINT)
        self.d.txt(x + 29, y - 1, name, 16, FG, True)

    def paintEvent(self, e):
        p = QPainter(self)
        try:
            p.fillRect(self.rect(), QColor(BG))
            self.scale = min(self.width() / 1340, self.height() / 856)
            self.offset = Pt(
                (self.width() - 1340 * self.scale) * 0.5, (self.height() - 856 * self.scale) * 0.5
            )
            p.translate(self.offset)
            p.scale(self.scale, self.scale)
            self.d = Draw(p)
            self.zones = []
            self.bars()
            (self.dashboard, self.route, self.telemetry, self.settings)[self.tab]()
        finally:
            p.end()

    def bars(self):
        s, d = self.s, self.d
        d.box(0, 0, 1340, 68, 0, "#101720")
        d.line(0, 68, 1340, 68)
        d.logo(44, 35, 18)
        d.txt(73, 33, "IEA", 24, FG, True)
        d.txt(122, 34, "GCS", 19, MINT, True)
        d.line(202, 20, 202, 48)
        for i, name in enumerate(TABS):
            x = 247 + i * 146
            c = MINT if i == self.tab else FG if self.hover == "tab" + str(i) else MUT
            d.icon(("cross", "path", "wave", "sliders")[i], x + 21, 35, c, 0.92)
            d.txt(x + 42, 33, name, 15, c, True)
            if self.tab == i:
                d.box(x + 4, 65, 124, 3, 1, MINT)
            self.zones.append(("tab" + str(i), Rect(x, 0, 138, 66)))
        link = s.link
        c = {"HOLD": ORANGE, "WAIT": ORANGE, "OK": MINT, "LOST": RED, "PAUSE": ORANGE, "OFF": MUT}[link]
        txt = {
            "HOLD": "차단 중",
            "WAIT": "수신 대기",
            "OK": "연결됨",
            "LOST": "연결 끊김",
            "PAUSE": "일시정지",
            "OFF": "연결 안 됨",
        }[link]
        if s.usb and s.usb.sample:
            c, txt = VIOLET, "모의 수신" if s.usb.active else "모의 종료"
        elif s.is_elrs and s.usb.active:
            txt = {"WAIT": "포트 열림", "LOST": "FC 끊김", "OK": "FC 수신"}.get(link, txt)
        d.box(985, 18, 192, 33, 16, fade(c, 17), fade(c, 53))
        d.circle(1004, 34, 4, c)
        d.txt(1016, 33, s.transport, 12 if s.transport == "RFTEST" else 14, c, True)
        d.line(1069, 26, 1069, 42, fade(c, 100))
        d.txt(1122, 33, txt, 13, c, True, "c")
        self.zones.append(("tab3", Rect(985, 18, 192, 33)))
        self.button("save", 1192, 17, 124, 35, "CSV 저장", icon="down", enabled=bool(s.history))
        d.txt(25, 108, TABS[self.tab], 25, FG, True)
        if self.tab == 0:
            d.txt(
                170,
                111,
                "모의 수신  /  TEST" if s.usb and s.usb.sample
                else "실물 FC  /  ELRS" if s.is_elrs
                else "실물 FC  /  USB" if s.usb
                else "QUAD X    /    10 IN    /    4S"
                if s.fc
                else "ARDUCOPTER   /   SITL"
                if s.transport == "TCP"
                else "MAVLINK    /    UDP",
                13,
                MUT,
                True,
                "l",
                True,
            )
        elif self.tab == 1:
            d.txt(170, 110, "로컬 좌표계    /    북쪽 고정", 14, MUT)
        elif self.tab == 2:
            d.txt(196, 110, "최근 기록    /    최대 18,000개 샘플", 14, MUT)
        else:
            d.txt(170, 110, "데이터 소스 및 기체 설정", 14, MUT)
        if s.fc and self.tab != 3:
            self.button(
                "drop",
                950,
                90,
                130,
                36,
                "통신 복구" if s.drop else "통신 끊기",
                alert=s.drop,
                enabled=not s.paused,
            )
            self.button("reset", 1090, 90, 100, 36, "초기화", icon="reset")
            self.button(
                "pause",
                1200,
                90,
                116,
                36,
                "재개" if s.paused else "일시정지",
                primary=True,
                icon="play" if s.paused else "pause",
                enabled=not s.drop,
            )
        elif s.usb:
            u = s.usb
            text = ("모의 데이터  ·  실제 장치 미사용" if u.sample else
                    f"{u.port.device}   ·   " + ("HEARTBEAT 1 Hz" if u.sending else "수신 전용")
                    if s.is_elrs and u.active else "ELRS  ·  포트 닫힘" if s.is_elrs else
                    f"{u.port.device}   /   {u.baud} baud   ·   조종 잠금" if u.active else "실물 FC  ·  포트 닫힘")
            d.txt(1160, 108, text, 14, VIOLET if u.sample else BLUE, True, "r")
            if u.active:
                self.button("usb_stop", 1184, 90, 132, 36, "모의 수신 종료" if u.sample else "연결 해제", alert=True)
            else:
                self.button("reset", 1184, 90, 132, 36, "기록 초기화", icon="reset", enabled=bool(s.history))
        elif not s.fc:
            hint = "SITL  /  F5" if s.transport == "TCP" else "모니터링"
            d.txt(1160, 108, f"{s.host}  /  {s.transport} {s.port}   ·   {hint}", 14, BLUE, True, "r")
            self.button("reset", 1184, 90, 132, 36, "기록 초기화", icon="reset")
        if (s.transport == "TCP" or (s.usb and s.link == "OK") or
                (self.tab == 0 and s.transport in ("DEMO", "UDP"))) and self.tab in (0,1):
            name, coords, campus = s.site_readout()
            tint = MUT if campus is None else MINT if campus else ORANGE
            d.circle(450, 109, 3.5, tint)
            d.txt(462, 108, name, 14, tint, True)
            if coords:
                d.txt(569, 109, coords, 14, FG, False, "l", True)
        d.line(25, 815, 1315, 815)
        d.icon("signal", 34, 835, c, 0.82)
        d.txt(
            54,
            834,
            "MAVLink   /   모의 수신" if s.usb and s.usb.sample else "MAVLink   /   ELRS USB"
            if s.is_elrs else "MAVLink   /   USB 시리얼"
            if s.usb else "MAVLink 2   /   내부 시뮬레이션" if s.fc else f"MAVLink   /   {s.transport} {s.port}",
            13,
            MUT,
            True,
        )
        count = s.usb.frames if s.is_elrs else s.rx_count
        d.txt(321, 835, f"RX  {count:,}   /   ERR  {s.bad_count:,}", 13, MUT, False, "l", True)
        note = "실제 기체로 명령을 보내지 않음" if s.fc else ("" if s.transport == "TCP" else "수신 전용")
        if s.usb:
            note = "비행 명령 차단   ·   F5 / WASD 비활성"
        if s.drop:
            note = "송수신 차단 중    /    마지막 명령 자동 해제"
        if time.monotonic() < self.note_until:
            note = self.note
        d.txt(742, 834, note, 13, ORANGE if s.drop else MUT, False, "c")
        d.txt(1176, 834, "세션 시간", 13, MUT, False, "r")
        t = int(s.t)
        d.txt(1314, 835, f"{t // 3600:02}:{t // 60 % 60:02}:{t % 60:02}", 17, FG, True, "r", True)

    def attitude_card(self, roll, pitch, yaw):
        d, s = self.d, self.s
        d.box(24, 146, 366, 411, 14, grad(24, 146, 0, 411, "#142331", "#101922"), EDGE)
        self.title(45, 175, "기체 자세", "cube")
        self.button("view", 253, 161, 119, 30, "사선으로 보기" if self.top else "위에서 보기")
        for i in range(51, 381, 24):
            for j in range(231, 478, 24):
                d.circle(i, j, 0.85, "#304253")
        d.glow(207, 350, 178, "#1682a7", 24)
        if s.transport == "TCP" and hasattr(s, "flight_control"):
            label, match = s.flight_control.profile_status()
            colour = MINT if match else ORANGE if match is False else MUT
            d.txt(207, 211, f"IEA Quad X   ·   {label}   /   4", 13, colour, True, "c")
        if None not in (roll, pitch, yaw):
            d.p.save()
            d.p.setClipRect(Rect(26, 223, 362, 261))
            d.drone(
                207,
                351,
                348,
                258,
                roll,
                pitch,
                yaw,
                s.t if s.fc or s.get("armed") == 1 else 0,
                self.top,
            )
            d.p.restore()
        else:
            msg = {
                "HOLD": "송수신 차단  ·  타임아웃 확인 중",
                "WAIT": "MAVLink HEARTBEAT 수신 대기",
                "LOST": "통신 두절  ·  데이터 표시 중지",
                "OFF": "포트 닫힘",
            }.get(s.link, "자세 데이터 수신 대기")
            d.txt(207, 328, msg, 16, RED if s.link == "LOST" else MUT, True, "c")
            d.txt(
                207,
                363,
                ("4번 연결 설정에서 계기 데이터를 요청해 줘."
                 if s.can_request_instruments() else "4번 연결 설정에서 수신 상태를 확인해 줘.")
                if s.usb else "오른쪽 위의 통신 복구 버튼을 눌러 줘."
                if s.drop
                else (
                    s.reason or "Ubuntu의 SITL 창을 켜 두면 자동으로 연결돼."
                    if s.transport == "TCP"
                    else "연결 설정에서 출력 주소와 수신 포트를 확인해 줘."
                ),
                13,
                MUT,
                False,
                "c",
            )
        d.line(42, 485, 372, 485)
        for i, (k, v) in enumerate(zip(("ROLL", "PITCH", "YAW"), (roll, pitch, yaw))):
            xx = 91 + 116 * i
            d.txt(xx, 505, k, 12, DOTS[i], True, "c")
            d.txt(xx, 531, fmt(v, 1, "°"), 22, FG, True, "c", True)
            if i < 2:
                d.line(xx + 58, 501, xx + 58, 540)

    def dashboard(self):
        d, s = self.d, self.s
        roll, pitch, yaw = map(s.get, ["roll", "pitch", "yaw"])
        valid = None not in (roll, pitch, yaw)
        if not self.gps.expanded:
            self.attitude_card(roll, pitch, yaw)
        self.gps.draw(self)
        d.box(829, 146, 487, 229, 14, CARD, EDGE)
        self.title(850, 175, "비행 계기", "cross")
        d.txt(1295, 176, "LOCAL  /  " + s.alt_ref, 12, DIM, True, "r", True)
        if valid:
            d.attitude(942, 276, 82, roll, pitch)
        else:
            d.circle(942, 271, 79, None, EDGE, 2)
            d.txt(942, 271, "NO DATA", 13, DIM, True, "c")
        d.line(1052, 203, 1052, 352)
        for j, (title, key, unit) in enumerate(
            [("상대 고도", "alt", "m"), ("지상 속도", "speed", "m/s"), ("상승 속도", "vz", "m/s")]
        ):
            yy = 222 + 55 * j
            d.txt(1074, yy, title, 14, MUT)
            d.txt(1241, yy + 1, fmt(s.get(key)), 24, FG, True, "r", True)
            d.txt(1252, yy + 3, unit, 13, MUT)
            if j < 2:
                d.line(1074, yy + 28, 1293, yy + 28)
        self.power()
        self.graph(24, 573, 789, 225, "자세 변화", ("roll", "pitch"), ("Roll", "Pitch"), "°", 2.5, True)
        self.controls()

    def channel_caption(self):
        # MAVLink reports channel values in microseconds even when a digital
        # protocol is selected. Never infer the protocol from those values.
        if self.s.fc:
            return "모의 출력  /  %", DIM
        control = getattr(self.s, "flight_control", None)
        if self.s.transport != "TCP" or not control or not control.valid():
            return "MAVLink  /  µs", DIM
        value = control.profile_params.get("MOT_PWM_TYPE")
        if value is None:
            return "설정 대기  /  µs", DIM
        colour = MINT if value == IEA_EXPECTED["MOT_PWM_TYPE"] else ORANGE
        return f"{motor_protocol_name(value)}  /  환산 µs", colour

    def power(self):
        s, d = self.s, self.d
        d.box(829, 391, 487, 166, 14, CARD, EDGE)
        self.title(850, 420, "배터리", "battery")
        d.line(1045, 411, 1045, 536)
        pct = s.get("pct")
        color1 = MUT if pct is None else MINT if pct > 30 else ORANGE if pct > 15 else RED
        d.txt(850, 461, fmt(pct, 0, "%"), 30, color1, True, "l", True)
        for j in range(18):
            d.box(
                851 + j * 9.5,
                486,
                7.1,
                9,
                1.8,
                color1 if pct is not None and pct / 100 * 18 > j else "#2c3a49",
            )
        d.txt(851, 521, fmt(s.get("volts"), 2, " V"), 15, FG, True, "l", True)
        d.txt(1019, 521, fmt(s.get("amps"), 1, " A"), 15, FG, True, "r", True)
        d.txt(1067, 419, "모터 출력" if s.fc else "출력 채널", 15, FG, True)
        caption, tint = self.channel_caption()
        d.txt(1294, 419, caption, 12, tint, True, "r")
        for i in range(4):
            v = s.get(("m" if s.fc else "out") + str(i + 1))
            yy = 452 + 24 * i
            c = MINT if i < 2 else ORANGE
            d.txt(1067, yy, ("M" if s.fc else "CH") + str(i + 1), 13, MUT, True, "l", True)
            d.box(1104, yy - 3, 142, 6, 3, "#2b3949")
            if v:
                fraction = v / 100 if s.fc else clamp((v - 1000) / 1000, 0, 1)
                if fraction:
                    d.box(1104, yy - 3, 142 * fraction, 6, 3, c)
            d.txt(1294, yy, fmt(v, 0), 14, FG, True, "r", True)

    def controls(self):
        s, d = self.s, self.d
        d.box(829, 573, 487, 225, 14, CARD, EDGE)
        if not s.fc:
            self.title(850, 602, "기체 상태", "signal")
            d.txt(1294, 602, "F5  ·  키보드 비행" if s.transport == "TCP" else "모니터링 전용", 13, BLUE, True, "r")
            mode, armed = s.get("mode"), s.get("armed")
            status = "—" if armed is None else "ARMED" if armed else "DISARMED"
            d.txt(
                851,
                647,
                MODES.get(mode, "—" if mode is None else f"MODE {mode}")
                if s.transport == "TCP" or (s.usb and s.ardu_quad)
                else ("—" if mode is None else f"MODE {mode}"),
                22,
                FG,
                True,
                "l",
                True,
            )
            d.txt(
                1293,
                647,
                status,
                18,
                ORANGE if armed else MUT if armed is None else MINT,
                True,
                "r",
                True,
            )
            d.line(850, 675, 1295, 675)
            rate = sum(t > s.t - 1 for t in s.attitude_times)
            for i, (title, value) in enumerate(
                [
                    (
                        "기체 / 장치",
                        f"{s.source[0]} / {s.source[1]}" if s.source and s.link == "OK" else "—",
                    ),
                    ("자세 수신률", str(rate) + " Hz"),
                    ("하트비트 경과", fmt(s.t - s.beat if s.beat is not None else None, 1, " s")),
                ]
            ):
                x = 852 + i * 154
                d.txt(x, 706, title, 13, MUT)
                d.txt(x, 744, value, 20, FG, True, "l", True)
            return
        self.title(850, 602, "조종 입력", "key")
        state = "게임패드" if self.pad_found else "키보드  /  마우스"
        if s.drop or s.paused:
            state = "입력 정지"
        d.txt(1294, 601, state, 13, MINT if s.link == "OK" and not s.drop else ORANGE, True, "r")
        for j, key in enumerate(("Q", "W", "E", "A", "S", "D", "↑", "↓")):
            x = 853 + (j % 3) * 52 if j < 6 else 1025
            y = 632 + (j // 3) * 47 if j < 6 else 632 + (j - 6) * 47
            lit = self.pressed(key)
            enable = not (s.drop or s.paused or self.pad_found)
            self.button("key" + key, x, y, 43, 38, key, enabled=enable, primary=lit)
        for i, (keys, label) in enumerate(
            [("W S", "전진 · 후진"), ("A D", "좌우 이동"), ("Q E", "기수 회전"), ("↑ ↓", "상승 · 하강")]
        ):
            d.txt(1106, 641 + 24 * i, keys, 14, FG, True, "l", True)
            d.txt(1165, 640 + 24 * i, label, 13, MUT)
        d.line(850, 740, 1295, 740)
        d.txt(852, 768, "SPACE", 13, MINT, True, "l", True)
        d.txt(906, 767, "일시정지", 13, MUT)
        d.txt(1014, 768, "R", 14, MINT, True, "l", True)
        d.txt(1033, 767, "시점 전환", 13, MUT)
        d.txt(1150, 768, "1 – 4", 13, MINT, True, "l", True)
        d.txt(1198, 767, "화면 이동", 13, MUT)

    def graph(
        self,
        x,
        y,
        w,
        h,
        title,
        ks,
        labels,
        unit,
        minrange=2.5,
        spanbutton=False,
        positive=False,
        colors=DOTS,
    ):
        s, d = self.s, self.d
        d.box(x, y, w, h, 14, CARD, EDGE)
        self.title(x + 21, y + 29, title, "wave")
        if spanbutton:
            self.button("span", x + w - 99, y + 14, 78, 29, f"{self.span}초", icon="reset")
        right = x + w - (120 if spanbutton else 16)
        for i in reversed(range(len(ks))):
            right -= len(labels[i]) * 8 + 35
            d.circle(right, y + 30, 4, colors[i])
            d.txt(right + 12, y + 29, labels[i], 13, MUT, True)
        rows = []
        for v in reversed(s.history):
            if v["t"] < s.t - self.span:
                break
            rows.append(v)
        rows.reverse()
        vals = [r[k] for r in rows for k in ks if r[k] is not None]
        rng = max(minrange, max((abs(v) for v in vals), default=0))
        rng = next((a for a in [2.5, 5, 10, 20, 25, 40, 50, 100, 180, 360] if a >= rng), rng)
        lo = 0 if positive and min(vals, default=0) >= 0 else -rng
        hi = rng
        if ks[0] == "out1":
            lo = min(900, min(vals, default=900))
            hi = max(2100, max(vals, default=2100))
        left = x + 78
        width = w - 104
        base = y + h - 39
        hh = h - 107
        for i in range(5):
            line_y = base - hh * i / 4
            v = lo + i * (hi - lo) / 4
            d.line(left, line_y, left + width, line_y, "#384b5c" if v == 0 else "#22303e")
            d.txt(left - 12, line_y, f"{v:g}" + unit, 12, MUT, False, "r", True)
        for i in range(6):
            xx = left + width * i / 5
            d.line(xx, base, xx, base - hh, fade(EDGE, 123))
            d.txt(
                xx,
                base + 20,
                str(int(self.span * (i - 5) / 5)) + "s" if i != 5 else "0s",
                12,
                MUT,
                False,
                "c",
                True,
            )
        for i, k in enumerate(ks):
            path = QPainterPath()
            last = None
            point = None
            for row in rows:
                v = row[k]
                if v is None:
                    last = point = None
                    continue
                point = Pt(
                    left + width * (1 - (s.t - row["t"]) / self.span), base - hh * (v - lo) / (hi - lo)
                )
                if last is None or (k == "yaw" and abs(last - v) > 180):
                    path.moveTo(point)
                else:
                    path.lineTo(point)
                last = v
            d.p.setPen(pen(colors[i], 2))
            d.p.setBrush(EMPTY)
            d.p.drawPath(path)
            if point is not None:
                d.circle(point.x(), point.y(), 3, colors[i])
        if not vals:
            d.txt(left + width / 2, base - hh / 2, "데이터 대기 중", 14, MUT, True, "c")

    def telemetry(self):
        self.graph(24, 146, 638, 317, "자세각", ("roll", "pitch"), ("Roll", "Pitch"), "°", 2.5, True)
        self.graph(
            678,
            146,
            638,
            317,
            "기수 방위",
            ("yaw",),
            ("Yaw",),
            "°",
            360,
            positive=True,
            colors=[ORANGE],
        )
        self.graph(
            24,
            480,
            638,
            318,
            "전압 및 전류",
            ("volts", "amps"),
            ("V", "A"),
            "",
            20,
            positive=True,
            colors=[BLUE, ORANGE],
        )
        self.graph(
            678,
            480,
            638,
            318,
            "모터 출력" if self.s.fc else "MAVLink 출력 채널 (µs)",
            ("m1", "m2", "m3", "m4") if self.s.fc else ("out1", "out2", "out3", "out4"),
            ("M1", "M2", "M3", "M4") if self.s.fc else ("CH1", "CH2", "CH3", "CH4"),
            "%" if self.s.fc else "",
            100 if self.s.fc else 2100,
            positive=True,
        )

    def route(self):
        d, s = self.d, self.s
        d.box(24, 146, 790, 652, 14, CARD, EDGE)
        self.title(45, 176, "이동 궤적", "path")
        self.button("out", 620, 160, 37, 32, "−")
        self.button("auto", 665, 160, 77, 32, "자동")
        self.button("in", 750, 160, 37, 32, "+")
        east, north = s.get("east"), s.get("north")
        points = [(0, 0)] + [p for p in s.track if p]
        xs, ys = zip(*points)
        cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
        scale = min(600 / max(30, max(xs) - min(xs)), 442 / max(24, max(ys) - min(ys))) * self.zoom
        step = 10 ** floor(log10(110 / scale))
        if step * scale < 23:
            step *= 5
        elif step * scale < 46:
            step *= 2

        def project(x, y):
            return (418 + (x - cx) * scale, 484 - (y - cy) * scale)

        d.p.save()
        d.p.setClipRect(Rect(44, 209, 750, 528))
        for i in range(-15, 16):
            xv = (round(cx / step) + i) * step
            yv = (round(cy / step) + i) * step
            x, y = project(xv, yv)
            d.line(x, 209, x, 737, EDGE if xv else "#4c6377")
            d.line(44, y, 794, y, EDGE if yv else "#4c6377")
            d.txt(x, 726, f"{xv:g}", 11, DIM, False, "c", True)
            d.txt(50, y, f"{yv:g}", 11, DIM, False, "l", True)
        last = None
        for point in s.track:
            if point and last:
                d.line(*project(*last), *project(*point), MINT, 2.3)
            last = point
        x, y = project(0, 0)
        d.circle(x, y, 6, CARD, ORANGE, 2)
        d.txt(x, y + 22, "ORIGIN", 11, ORANGE, True, "c", True)
        if None not in (east, north, s.get("yaw")):
            x, y = project(east, north)
            d.glow(x, y, 35, MINT, 114)
            d.p.save()
            d.p.translate(x, y)
            d.p.rotate(s.get("yaw"))
            d.poly([(0, -15), (-10, 11), (0, 6), (10, 11)], MINT, BG, 1.7)
            d.p.restore()
        else:
            d.txt(418, 412, "LOCAL_POSITION_NED 수신 대기", 16, MUT, True, "c")
        d.p.restore()
        d.txt(52, 765, f"격자 간격   {step:g} m", 14, MUT)
        d.txt(787, 765, "위쪽  북(N)      오른쪽  동(E)", 14, MUT, False, "r")
        d.box(829, 146, 487, 411, 14, CARD, EDGE)
        self.title(850, 176, "로컬 위치", "cross")
        dist = hypot(east, north) if east is not None and north is not None else None
        for i, (k, v, u) in enumerate(
            [
                ("동쪽 거리", east, "m"),
                ("북쪽 거리", north, "m"),
                ("원점 거리", dist, "m"),
                ("상대 고도", s.get("alt"), "m"),
                ("지상 속도", s.get("speed"), "m/s"),
                ("기수 방위", s.get("yaw"), "°"),
            ]
        ):
            yy = 225 + i * 55
            d.txt(852, yy, k, 15, MUT)
            d.txt(1230, yy, fmt(v), 22, FG, True, "r", True)
            d.txt(1244, yy, u, 14, MUT)
            if i < 5:
                d.line(851, yy + 26, 1290, yy + 26)
        self.controls()

    def airframe_settings(self):
        d = self.d
        control = getattr(self.s, "flight_control", None)
        label, match = control.profile_status() if control else ("연결 대기", None)
        live = control.profile_params if control and control.valid() else {}
        colour = MINT if match else ORANGE if match is False else MUT
        self.title(701, 180, "IEA Quad X", "sliders")
        d.txt(1288, 180, f"{label}    {len(live)} / {len(IEA_EXPECTED)}", 16, colour, True, "r")
        bad = {key for key, value in live.items() if not iea_matches(key, value)}
        self.button("profile_model", 704, 201, 136, 32, "기체 사양", not self.show_gains,
                    alert=bool(bad.difference(IEA_TUNE)))
        self.button("profile_gains", 850, 201, 136, 32, "제어기 튜닝", self.show_gains,
                    alert=bool(bad.intersection(IEA_TUNE)))
        detail = "ArduCopter 4.7+   ·   읽기 전용" if self.show_gains else f"X2216 880KV × 4   /   {IEA_PROP_IN}×4.7   /   4S"
        d.txt(1288, 217, detail, 14, MUT, True, "r")
        d.line(702, 240, 1292, 240)
        for x, text, align in [(705, "확인 항목", "l"), (1100, "목표값", "r"), (1288, "SITL 응답", "r")]:
            d.txt(x, 263, text, 14, MUT, True, align)
        rows = [
            ("FRAME_CLASS", "기체 종류", 1, ".0f", ""),
            ("FRAME_TYPE", "모터 배치", 1, ".0f", ""),
            ("MOT_PWM_TYPE", "ESC 구동 방식 · MOT_PWM_TYPE", 1, ".0f", ""),
            ("SIM_FRM_MASS", "이륙 중량 · 배터리 포함", 1, ".3f", " kg"),
            ("SIM_FRM_DIAG_SZ", "모터 대각선 · 임시", 1000, ".0f", " mm"),
            ("SIM_FRM_DISCAREA", "프로펠러 총 원판 면적", 1, ".5f", " m²"),
            ("BATT_CAPACITY", "FC 배터리 용량", 1, ".0f", " mAh"),
            ("SIM_BATT_CAP_AH", "시뮬레이터 배터리 용량", 1, ".2f", " Ah"),
            ("SIM_BATT_VOLTAGE", "배터리 초기 전압", 1, ".2f", " V"),
            ("SIM_FRM_BAT_CAP", "모델 배터리 용량", 1, ".2f", " Ah"),
            ("SIM_FRM_BAT_VOLT", "모델 완충 전압", 1, ".2f", " V"),
            ("SIM_FRM_REF_ALT", "공기 밀도 기준 고도", 1, ".0f", " m"),
            ("SIM_FRM_REF_VOLT", "모터 시험 전압", 1, ".1f", " V"),
            ("SIM_FRM_REF_AMP", "호버 전류 · 모터 합계 추정", 1, ".2f", " A"),
            ("SIM_FRM_HOVR_THR", "호버 추력 비율 · 추정", 100, ".2f", " %"),
        ]
        if self.show_gains:
            captions = {
                "MOT_THST_HOVER": "호버 추력",
                "MOT_BAT_VOLT_MIN": "보상 하한",
                "MOT_BAT_VOLT_MAX": "보상 상한",
                "PSC_D_ACC_P": "수직 가속도 P",
                "PSC_D_ACC_I": "수직 가속도 I",
            }
            rows = []
            for key in IEA_TUNE:
                axis = "롤" if "_RLL_" in key else "피치"
                caption = captions.get(key, f"{axis} 각속도 {key[-1]}")
                scale, spec, unit = 1, ".5f", ""
                if key == "MOT_THST_HOVER":
                    scale, spec, unit = 100, ".2f", " %"
                if key.startswith("MOT_BAT_"):
                    spec, unit = ".1f", " V"
                rows.append((key, f"{caption}  ·  {key}", scale, spec, unit))
        for i, (name, title, scale, fmt_spec, unit) in enumerate(rows):
            y = 295 + i * (34 if self.show_gains else 25)
            desired, actual = IEA_EXPECTED[name], live.get(name)
            def format_value(v):
                if v is None:
                    return "—"
                if name == "FRAME_CLASS" and v == 1:
                    return "1  Quad"
                if name == "FRAME_TYPE" and v == 1:
                    return "1  X"
                if name == "MOT_PWM_TYPE":
                    return motor_protocol_name(v)
                return format(v * scale, fmt_spec) + unit
            tint = DIM if actual is None else MINT if iea_matches(name, actual) else ORANGE
            d.txt(705, y, title, 14, MUT)
            d.txt(1100, y, format_value(desired), 15, FG, True, "r", True)
            d.txt(1288, y, format_value(actual), 15, tint, True, "r", True)
        d.line(702, 671, 1292, 671)
        hover_gf = IEA_MASS_KG * 1000 / IEA_MOTORS
        note = ("호버 추력은 비행 중 학습돼. 초기값에서 ±1.5%p 이내면 일치로 표시해."
                if self.show_gains else f"모터당 약 {hover_gf:g} gf 기준    ·    배터리와 모터 값은 시뮬레이션용이야.")
        d.txt(705, 699, note, 14, MUT)
        hint = {
            "사양 일치": "설정값을 확인했어. 3 m 이륙 안정성은 별도 비행 시험에서 확인해.",
            "설정 다름": "주황색 항목을 확인해. 착륙과 시동 해제 후 통합 실행기로 다시 시작해.",
            "일부 미확인": "응답이 없는 항목은 — 로 표시돼. SITL 버전에 따라 지원 항목이 달라.",
        }.get(label, "SITL이 연결되고 시동이 꺼져 있으면 기체 설정을 자동으로 읽어 와.")
        d.txt(705, 731, hint, 14, colour, True)
        d.txt(705, 765, "IEA GCS   /   0.9.0     •     SITL ONLY", 13, DIM, True, "l", True)

    def usb_settings(self):
        s, d = self.s, self.d
        u = s.usb
        active, sample = u.active, u.sample and u.active
        self.title(703, 180, "ELRS 송신기 진단" if s.is_elrs else "실물 FC 연결", "sliders")
        d.txt(1290, 180, "모의 수신 중" if sample else "460800   /   8N1   ·   비행 명령 차단"
              if s.is_elrs else "USB   /   비행 명령 차단", 14,
              VIOLET if sample else BLUE, True, "r")
        d.line(701, 207, 1291, 207)
        d.txt(704, 232, "Windows COM 포트", 14, MUT, True)
        port = self.selected_com
        if sample:
            caption = "TEST    ·    가상 MAVLink 데이터"
        elif port is not None:
            desc = port.description
            caption = port.device + "    ·    " + (desc[:25] + "…" if len(desc) > 25 else desc)
        else:
            caption = "연결할 포트를 선택해 줘" if self.com_list else "검색된 COM 포트 없음"
        if not active and self.com_list:
            caption += "     ▾"
        self.button("usb_port", 703, 253, 435, 44, caption, active=active,
                    enabled=bool(self.com_list) and not active)
        self.button("usb_scan", 1149, 253, 142, 44, "다시 검색", enabled=not active, icon="reset")
        if s.is_elrs:
            self.elrs_settings()
            return
        d.txt(704, 327, "통신 속도  /  baud", 14, MUT, True)
        for i, baud in enumerate(BAUD_RATES):
            self.button(f"usb_baud_{baud}", 703 + i * 119, 348, 111, 37, str(baud),
                        active=not sample and self.baud == baud, enabled=not active)
        if active:
            self.button("usb_stop", 703, 404, 280, 43, "모의 수신 종료" if sample else "USB 연결 해제", alert=True)
            self.button("tab0", 995, 404, 296, 43, "비행 화면 보기   ·   1", primary=True)
        else:
            self.button("usb_start", 703, 404, 280, 43, "USB 연결", enabled=port is not None, primary=port is not None)
            self.button("usb_sample", 995, 404, 296, 43, "FC 없이 모의 수신", primary=not self.com_list)
        if self.port_note or u.error:
            line, color = self.port_note or u.error, RED
        elif sample:
            line, color = "화면 점검용 데이터야. 실제 포트는 열지 않았어.", VIOLET
        elif not active:
            line, color = "FC를 데이터용 USB 케이블로 연결하고 포트를 다시 검색해 줘.", MUT
        elif s.link != "OK":
            line = ("포트 열림   ·   FC의 HEARTBEAT 수신 대기 중" if s.t < 5 else
                    "신호 없음 · USB 케이블과 포트를 확인해 줘." if not u.received else
                    "데이터 수신 중 · MAVLink 프로토콜과 통신 속도를 확인해 줘.")
            color = ORANGE
        elif s.get("armed"):
            line, color = "ARMED   ·   시동이 켜져 있어. 계기 데이터 요청을 잠갔어.", RED
        elif not s.ardu_quad:
            line, color = "MAVLink 수신 중  ·  ArduPilot 쿼드콥터만 계기 요청을 지원해.", BLUE
        else:
            line, color = "FC 연결 확인  ·  계기가 비어 있으면 아래에서 데이터를 요청해 줘.", MINT
        d.txt(704, 474, line, 14, color, True)
        d.line(702, 500, 1292, 500)
        d.txt(704, 534, "계기 수신 상태", 16, FG, True)
        self.button("usb_request", 1101, 516, 190, 36, "계기 데이터 요청",
                    enabled=s.can_request_instruments(), primary=s.can_request_instruments())
        rate = sum(t > s.t-1 for t in s.attitude_times)
        sat = s.get("satellites")
        readings = [
            ("수신량", f"{u.received:,} B"),
            ("자세", f"{rate} Hz" if s.get("roll") is not None else "—"),
            ("전압", fmt(s.get("volts"), 2, " V")),
            ("GPS 위성", str(sat) if sat is not None else "—"),
        ]
        for i, (label, value) in enumerate(readings):
            x = (704, 895, 1031, 1176)[i]
            d.txt(x, 584, label, 13, MUT)
            d.txt(x, 616, value, 18, FG, True, "l", True)
        d.line(702, 648, 1292, 648)
        d.txt(704, 682, "프로펠러를 분리하고 시동이 꺼진 상태에서 점검해 줘.", 14, ORANGE, True)
        d.txt(704, 718, "기본은 수신 전용이야. 계기 데이터 요청을 누르면 전송 주기를 지정해.", 14, MUT)
        d.txt(704, 757, "IEA GCS   /   0.9.0     •     USB MONITOR", 13, DIM, True, "l", True)

    def elrs_settings(self):
        d, s = self.d, self.s
        u = s.usb
        sample = u.active and u.sample
        if u.active:
            self.button("usb_stop", 703, 314, 282, 43, "모의 수신 종료" if sample else "포트 닫기", alert=True)
            self.button("usb_heartbeat", 996, 314, 295, 43,
                        "송신 비활성" if sample else "HEARTBEAT 중지" if u.sending else "HEARTBEAT 시작",
                        primary=not u.sending and not sample, alert=u.sending, enabled=not sample)
        else:
            ready = self.selected_com is not None
            self.button("usb_start", 703, 314, 282, 43, "포트 열기   ·   수신만", enabled=ready, primary=ready)
            self.button("usb_sample", 996, 314, 295, 43, "장치 없이 모의 수신")

        if self.port_note or u.error:
            hint, color = self.port_note or u.error, RED
        elif sample:
            hint, color = "모의 무전기 데이터야. 실제 포트를 열거나 신호를 보내지 않아.", VIOLET
        elif not u.active:
            hint = ("송신기 USB를 연결하고 새로 나타난 COM 포트를 직접 선택해 줘." if self.com_list
                    else "COM 포트가 없어. 데이터 케이블과 CP210x 드라이버 설치를 확인해 줘.")
            color = MUT
        elif u.sending:
            hint, color = "GCS가 송신기에 초당 한 번 신호를 보내고 있어. RP3의 LED를 확인해 줘.", BLUE
        else:
            hint, color = "포트가 열렸어. 수신기를 꺼 둬도 여기까지 확인할 수 있어.", BLUE
        d.txt(704, 385, hint, 14, color, True)
        d.line(703, 412, 1291, 412)

        usb = ("모의 수신" if sample else u.port.device + " 열림" if u.active else "닫힘")
        radio = ("모의 데이터" if sample else "FC 데이터 수신" if s.link == "OK" else "미확인")
        fc = {"OK": "수신 중", "LOST": "수신 끊김", "WAIT": "수신 대기"}.get(s.link, "—") if u.active else "—"
        for i, (label, value, tint) in enumerate((
                ("송신기 USB", usb, VIOLET if sample else MINT if u.active else MUT),
                ("무선 구간", radio, VIOLET if sample else BLUE if s.link == "OK" else MUT),
                ("FC HEARTBEAT", fc, MINT if s.link == "OK" else ORANGE if u.active else MUT))):
            x = 703 + i * 199
            d.box(x, 432, 189, 80, 10, fade(tint, 13), fade(tint, 47))
            d.txt(x + 15, 455, label, 13, MUT, True)
            d.circle(x + 19, 487, 4, tint)
            d.txt(x + 33, 486, value, 16, tint, True)

        rssi, remote, free = u.values(s.t)
        readings = (
            ("GCS 송신 횟수", f"{u.sent:,}"), ("USB 수신량", f"{u.received:,} B"),
            ("수신 프레임", f"{u.frames:,}"), ("최근 수신", fmt(s.t-u.last_frame, 1, " s") if u.last_frame is not None else "—"),
            ("RSSI 원시값", fmt(rssi, 0)), ("원격 RSSI 원시값", fmt(remote, 0)),
            ("송신 버퍼 여유", fmt(free, 0, " %")), ("조종 명령", "차단"),
        )
        for i, (label, value) in enumerate(readings):
            x, y = 705 + (i % 4) * 150, 544 + (i // 4) * 71
            d.txt(x, y, label, 13, MUT)
            d.txt(x, y + 28, value, 16, FG, True, "l", i != 7)
        d.line(703, 670, 1291, 670)
        d.txt(704, 697, "송신 전에 안테나와 단독 MAVLink 설정을 확인해 줘.", 14, ORANGE, True)
        d.txt(704, 729, "USB 송신 횟수만으로는 무선 연결을 알 수 없어. FC가 없으면 수신 대기가 정상이야.", 13, MUT)
        d.txt(704, 763, "IEA GCS   /   0.9.0     •     ELRS", 13, DIM, True, "l", True)
        if u.active:
            self.button("tab0", 1100, 745, 190, 36, "비행 화면 보기   ·   1", enabled=s.link == "OK")
        else:
            self.button("usb_bench", 1042, 745, 248, 36, "통신 시험   ·   송신기 / RP3", primary=True)

    def settings(self):
        d, s = self.d, self.s
        d.box(24, 146, 636, 652, 14, CARD, EDGE)
        self.title(46, 180, "데이터 소스", "signal")
        self.button("usb_select", 48, 210, 288, 52, "실물 FC 연결   ·   USB", active=s.usb and not s.is_elrs)
        self.button("usb_elrs", 348, 210, 288, 52, "ELRS 송신기   ·   USB", active=s.is_elrs)
        for i, (host, port, name) in enumerate(SOURCES):
            sub = (
                "DEMO   /   내장 가상 기체"
                if port == 0
                else f"{'TCP' if port == 5762 else 'UDP'}   {host}:{port}"
            )
            xx = 48 + i % 2 * 300
            yy = 276 + (i // 2) * 77
            selected = (s.host, s.port) == (host, port)
            a = "source" + str(i)
            c = MINT if selected else FG
            d.box(
                xx,
                yy,
                288,
                67,
                10,
                "#14302f" if selected else "#1c2b39" if self.hover == a else "#16212d",
                "#307264" if selected else EDGE,
            )
            d.circle(xx + 21, yy + 33, 8, None, c, 1.5)
            if selected:
                d.circle(xx + 21, yy + 33, 4, c)
            d.txt(xx + 41, yy + 21, name, 14, c, True)
            d.txt(xx + 41, yy + 46, sub, 13, MUT)
            self.zones.append((a, Rect(xx, yy, 288, 67)))
        d.txt(49, 535, "FC 수신 진단" if s.is_elrs else "수신 진단", 17, FG, True)
        for i, (k, v) in enumerate(
            [
                ("System ID / Component ID", f"{s.source[0]} / {s.source[1]}" if s.source else "—"),
                ("마지막 HEARTBEAT", fmt(s.t - s.beat, 2, " s") if s.beat is not None else "—"),
                ("FC 수신 메시지" if s.is_elrs else "수신 메시지", str(s.rx_count)),
                ("전체 디코딩 오류" if s.is_elrs else "디코딩 오류", str(s.bad_count)),
            ]
        ):
            yy = 576 + 41 * i
            d.txt(50, yy, k, 14, MUT)
            d.txt(627, yy, v, 16, FG, True, "r", True)
            d.line(49, yy + 20, 634, yy + 20)
        d.txt(
            50, 758, "소스를 변경하면 세션이 초기화돼. 필요한 기록은 먼저 CSV로 저장해 줘.", 14, ORANGE
        )
        d.box(677, 146, 639, 652, 14, CARD, EDGE)
        if s.usb:
            self.usb_settings()
            return
        if s.transport == "TCP":
            self.airframe_settings()
            return
        self.title(701, 180, "가상 기체 설정", "sliders")
        for i, (title, prefix, options, now) in enumerate(
            [
                ("최대 기울기", "tilt", [(10, "10°"), (18, "18°"), (25, "25°")], s.tilt),
                (
                    "자세 응답",
                    "resp",
                    [(0.45, "완만하게"), (0.26, "기본"), (0.13, "빠르게")],
                    s.response,
                ),
            ]
        ):
            yy = 238 + i * 64
            d.txt(704, yy, title, 15, MUT, True)
            for j, (key, label) in enumerate(options):
                self.button(
                    prefix + str(key),
                    886 + j * 137,
                    yy - 18,
                    125,
                    36,
                    label,
                    key == now,
                    enabled=bool(s.fc),
                )
        d.txt(704, 370, "입력 장치", 15, MUT, True)
        self.button(
            "game",
            886,
            352,
            184,
            36,
            "키보드 · 마우스",
            not self.pad and bool(s.fc),
            enabled=bool(s.fc and self.pad),
        )
        self.button(
            "game", 1082, 352, 202, 36, "게임패드 우선", self.pad, enabled=bool(s.fc and not self.pad)
        )
        d.txt(705, 424, "XInput 1번 패드    /    왼쪽 스틱 회전·고도    /    오른쪽 스틱 이동", 14, MUT)
        d.txt(
            705,
            456,
            ("패드 인식됨" if self.pad_found else "패드 미연결  ·  키보드 사용 중")
            if self.pad
            else ("키보드 사용 중" if s.fc else "가상 비행 제어  ·  F5" if s.transport == "TCP" else "수신 전용 모드  ·  입력 중지"),
            14,
            MINT,
        )
        d.line(702, 490, 1292, 490)
        d.txt(704, 531, "조종과 연결 테스트", 17, FG, True)
        lines = [
            "1   비행 화면에서 W를 누르고 피치와 기체의 움직임을 비교해 봐.",
            "2   통신 끊기를 누르면 가상 FC가 0.3초 후 입력을 중립으로 돌려.",
            "3   하트비트가 끊기면 계기 표시가 멈춰. 통신 복구로 다시 연결해.",
            "4   WSL로 실행한 ArduCopter는 왼쪽 위의 TCP 5762를 선택해.",
        ]
        for i, line in enumerate(lines):
            d.txt(704, 578 + i * 38, line, 14, MUT)
        d.txt(704, 758, "IEA GCS   /   0.9.0     •     SIMULATION ONLY", 13, DIM, True, "l", True)


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("IEA GCS")
    app.setApplicationDisplayName("IEA GCS")
    fonts()
    if "--rp3" in sys.argv and "--check" not in sys.argv:
        dialog = Rp3Dialog()
        dialog.show()
        try:
            return app.exec()
        finally:
            dialog.abort()
    panel = Panel(auto_sim_map="--check" not in sys.argv)
    if "--check" in sys.argv:
        install_flight(panel)
        if not panel.sim_window.motion_ok:
            return 4
        panel.timer.stop()
        for i in range(60):
            panel.advance(1 / 30)
        for panel.tab in range(4):
            if panel.grab().isNull():
                return 2
        if panel.s.get("volts") is None or panel.s.bad_count:
            return 3
        # Check the bundled serial parser and UI without touching any COM port.
        panel.s.select_usb()
        panel.s.connect_usb(sample=True)
        panel.advance(.1)
        panel.tab = 0
        panel.sim_window.redraw()
        if (panel.s.transport != "TEST" or panel.s.link != "OK" or panel.s.get("volts") != 15.84
                or panel.s.map_position() is None or panel.s.flight_control.valid()
                or panel.s.outbox or panel.grab().isNull() or panel.gps.tiles.manager is not None):
            return 5
        panel.s.select_usb(elrs=True)
        panel.s.connect_usb(sample=True)
        panel.advance(.1)
        panel.tab = 3
        if (panel.s.transport != "RFTEST" or panel.s.link != "WAIT" or panel.s.usb.frames != 1
                or panel.s.usb.sending or panel.s.source or panel.s.outbox or panel.grab().isNull()):
            return 6
        dialog = Rp3Dialog(demo=True)
        dialog.begin()
        dialog._tick()
        if (dialog.trial.mode != "DEMO" or len(dialog.trial.rows) != 1
                or dialog.trial.tx.active or dialog.trial.rx.active or dialog.grab().isNull()):
            return 7
        dialog.close()
        panel.close()
        return 0
    if "--elrs" in sys.argv:
        panel.action("usb_elrs")
    elif "--fc" in sys.argv:
        panel.action("usb_select")
    elif "--demo" not in sys.argv:
        panel.s.change_mode(5762)
    install_flight(panel)
    panel.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
