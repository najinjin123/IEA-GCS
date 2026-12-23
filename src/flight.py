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
