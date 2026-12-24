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
from drawing import (
    Draw,
    fonts,
    fade,
    grad,
    pen,
    BG,
    CARD,
    EDGE,
    MUT,
    DIM,
    FG,
    MINT,
    BLUE,
    ORANGE,
    RED,
    VIOLET,
    EMPTY,
    QPainter,
    QColor,
    QPainterPath,
    Qt,
    Pt,
    Rect,
)
from station import Station
from rp3_ui import Rp3Dialog
from gps_map import GpsMap
from fc_serial import BAUD_RATES, com_ports
from flight import clamp
from sitl_control import install_flight
from airframe import IEA_EXPECTED, IEA_PROP_IN, IEA_MASS_KG, IEA_MOTORS, motor_protocol_name
from airframe import IEA_TUNE, iea_matches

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
