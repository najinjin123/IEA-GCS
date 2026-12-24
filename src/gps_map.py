"""North-up flight map. The network layer only sees visible XYZ tile indices."""
import math
import time
from functools import lru_cache
from collections import OrderedDict
from PySide6.QtCore import QStandardPaths, QUrl
from PySide6.QtGui import QDesktopServices, QImage
from PySide6.QtNetwork import QNetworkAccessManager, QNetworkDiskCache, QNetworkRequest, QNetworkReply
from drawing import (
    Rect, QPainterPath, EMPTY, CARD, FG, MUT, MINT, ORANGE, EDGE, VIOLET,
    BLUE, fade, pen, grad,
)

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
