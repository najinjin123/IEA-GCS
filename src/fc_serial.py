"""Bench telemetry for a user-selected Windows COM port. No flight commands."""

import math
import re
from typing import NamedTuple
import serial
from serial.tools import list_ports
from flight import Wire, mav, demo_coordinates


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
