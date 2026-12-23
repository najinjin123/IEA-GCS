"""Local ArduCopter SITL controls for IEA GCS 0.5.0."""

import time as _clock
import math as _math
from airframe import IEA_EXPECTED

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
            if not _math.isclose(value, IEA_EXPECTED[name], rel_tol=1e-5):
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
        title = "IEA GCS 0.5.0  ·  ArduCopter SITL  /  키보드 비행 F5"
        if p.windowTitle() != title:
            p.setWindowTitle(title)


def install_flight(panel):
    panel.sim_window = SimControlWindow(panel)


