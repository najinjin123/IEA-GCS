"""Telemetry receiver, bounded logs and the two strictly separated transports."""

from collections import deque
import csv
import math
import socket
import select

from flight import Wire, VirtualFC, clamp, mav

# WGS84 campus reference, for matching a fresh SITL position only.
INHA_LAT, INHA_LON = 37.44941, 126.65343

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
        self.host = "127.0.0.1"
        self.tilt = 18
        self.response = 0.26
        self.reset()

    def reset(self):
        self.wire = Wire(254, 190)
        self.fc = VirtualFC() if not self.port else None
        self._close_tcp()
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
        self.inputs = (0, 0, 0, 0)
        self.last_axes = (0, 0, 500, 0)
        self.alt_ref = "NED"
        if self.fc:
            self.ingest(self.fc.frames())

    @property
    def transport(self):
        return "TCP" if self.port == 5762 else "UDP" if self.port else "DEMO"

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
            self.retry_at = self.t + 1.5
            self.reason = "SITL 실행 확인 중  ·  자동 재연결"
            self.state.clear()
            self.updated.clear()
            self.attitude_times.clear()
            self.source = None

    def _subscribe(self, src):
        # Subscription only. Flight control lives in the verified local SITL path.
        for mid, us in RATES:
            command = self.wire.tx.command_long_encode(
                *src, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, us, 0, 0, 0, 0, 0
            )
            self.outbox.extend(self.wire.send(command))
        self.requests_sent = True

    @property
    def link(self):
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
        limit = 5.0 if field in ("volts", "amps", "pct") else 3.2 if field in ("mode", "armed") else 1.5
        if self.t - self.updated.get(field, -100) > limit:
            return None
        return self.state.get(field)

    def publish(self, **values):
        for k, v in values.items():
            self.updated[k] = self.t
            self.state[k] = v if v is not None and math.isfinite(v) and abs(v) < 1e7 else None

    def site_readout(self):
        """Never substitute the requested origin for the current MAVLink fix."""
        lat, lon = self.get("latitude"), self.get("longitude")
        if self.transport != "TCP" or lat is None or lon is None:
            return "GPS 수신 대기", "", None
        east = (lon - INHA_LON) * 111320 * math.cos(math.radians(INHA_LAT))
        north = (lat - INHA_LAT) * 111320
        near = math.hypot(east, north) <= 450
        coords = (f"{abs(lat):.5f}°{'N' if lat >= 0 else 'S'}   "
                  f"{abs(lon):.5f}°{'E' if lon >= 0 else 'W'}")
        return ("인하대학교" if near else "다른 위치"), coords, near

    def ingest(self, data):
        for m in self.wire.read(data):
            kind = m.get_type()
            if kind == "BAD_DATA":
                self.bad_count += 1
                continue
            src = (m.get_srcSystem(), m.get_srcComponent())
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
            elif kind == "LOCAL_POSITION_NED":
                self.alt_ref = "NED"
                self.publish(east=m.y, north=m.x, alt=-m.z, speed=math.hypot(m.vx, m.vy), vz=-m.vz)
                self.updated["ned"] = self.t
            elif kind == "GLOBAL_POSITION_INT":
                if (abs(m.lat)<=900000000 and abs(m.lon)<=1800000000
                        and (m.lat or m.lon)):
                    self.publish(latitude=m.lat*1e-7, longitude=m.lon*1e-7)
                else:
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
            self.drop = not self.drop
            self.inputs = (0, 0, 0, 0)

    def step(self, dt):
        if dt <= 0 or self.paused:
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
            s = {k: self.get(k) for k in FIELDS}
            self.history.append(dict(t=self.t, link=self.link, **s))
            if s["east"] is not None and s["north"] is not None:
                point = (s["east"], s["north"])
                if not self.track or self.track[-1] is None or math.dist(point, self.track[-1]) > 0.14:
                    self.track.append(point)
            elif self.track and self.track[-1] is not None:
                self.track.append(None)

    def export(self, path):
        with open(path, "w", newline="", encoding="utf-8-sig") as fp:
            wr = csv.writer(fp)
            wr.writerow(COLUMNS)
            for row in self.history:
                wr.writerow(
                    [
                        round(row["t"], 3),
                        self.transport,
                        row["link"],
                        *(round(row[k], 5) if row[k] is not None else "" for k in FIELDS),
                    ]
                )
