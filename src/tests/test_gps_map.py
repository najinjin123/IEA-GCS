"""Flight map tests with generated MAVLink frames and private, in-memory PNG tiles."""
import math
import os
import time
import unittest
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import QBuffer, QIODevice, QUrl, Qt
from PySide6.QtGui import QColor, QImage
from PySide6.QtNetwork import QNetworkAccessManager, QNetworkRequest
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from app import Panel, fonts
from station import Station, Wire, INHA_LAT, INHA_LON
from gps_map import mercator, pixel_offset, visible_tiles, map_scale

CAMPUS = (INHA_LAT, INHA_LON)


class MapProjectionTests(unittest.TestCase):
    def test_campus_and_orientation(self):
        center = mercator(*CAMPUS)
        tiles = visible_tiles(center, 18, 379, 301)
        self.assertEqual(tiles[0][0], (18, 223298, 101623))
        self.assertEqual(len(tiles), 4)
        dx, dy = pixel_offset((INHA_LAT+.0001, INHA_LON+.0001), center, 256 << 18)
        self.assertGreater(dx, 0)
        self.assertLess(dy, 0)
        metres, pixels = map_scale(INHA_LAT, 18)
        self.assertAlmostEqual(-dy*metres/pixels, 11.132, places=2)
        for z in range(3, 22):
            self.assertLessEqual(map_scale(INHA_LAT, z)[1], 86)

    def test_dateline_and_poles(self):
        dx, dy = pixel_offset((0, -179.999), mercator(0, 179.999), 256 << 14)
        self.assertTrue(0 < dx < 24)
        self.assertEqual(dy, 0)
        keys = [k for k, _, _ in visible_tiles(mercator(90, -180), 3, 760, 301)]
        self.assertEqual({k[1] for k in keys}, {6,7,0,1})
        self.assertTrue(all(0 <= k[2] < 8 for k in keys))


class FlightTrackTests(unittest.TestCase):
    def setUp(self):
        self.s = s = Station()
        self.addCleanup(s.close)
        s.change_mode(5762)
        self.w = Wire(1, 1)
        self.send(self.w.tx.heartbeat_encode(2, 3, 81, 4, 3))

    def send(self, frame):
        self.s.ingest(self.w.send(frame))

    def fix(self, value):
        self.send(self.w.tx.gps_raw_int_encode(0, value, 0, 0, 0, 0, 0, 0, 0, 12))

    def loc(self, lat=INHA_LAT, lon=INHA_LON, heading=65535):
        self.send(self.w.tx.global_position_int_encode(
            0, round(lat*1e7), round(lon*1e7), 18000, 0, 0, 0, 0, heading))
        self.s._log_position()

    def test_no_placeholder_and_signal_gaps(self):
        s = self.s
        self.assertIsNone(s.map_position())
        for pos in ((0,0), (91,5), (1,-181)):
            self.loc(*pos)
            self.assertIsNone(s.map_position())
        self.loc(heading=12945)
        self.assertAlmostEqual(s.get("gps_heading"), 129.45)
        self.assertAlmostEqual(s.map_position()[0], INHA_LAT)
        self.loc()
        self.assertIsNone(s.get("gps_heading"))
        self.assertEqual(len(s.gps_track), 1)
        s.t += 1.6
        self.assertIsNone(s.map_position())
        self.loc(INHA_LAT + .001)
        self.assertIsNone(s.gps_track[-2])
        self.fix(1)
        self.assertIsNone(s.map_position())
        self.assertIsNone(s.gps_track[-1])
        self.fix(3)
        self.assertIsNone(s.map_position())
        self.loc()
        self.assertIsNotNone(s.map_position())
        self.assertIsNone(s.gps_track[-2])
        s.t += 3.3
        self.send(self.w.tx.heartbeat_encode(2, 3, 81, 4, 3))
        self.loc()
        self.assertIsNone(s.map_position())  # the previous GPS status is stale
        s.reset()
        self.assertFalse(s.gps_track)
        self.assertIsNone(s.gps_start)

    def test_usb_requires_fix_even_if_global_received(self):
        s = self.s
        s.select_usb()
        s.usb._handle = Mock()
        self.send(self.w.tx.heartbeat_encode(2, 3, 81, 0, 3))
        self.loc()
        self.assertIsNone(s.map_position())
        self.fix(3)
        self.assertAlmostEqual(s.map_position()[1], INHA_LON)
        self.assertFalse(s.outbox)
        s.usb._handle.write.assert_not_called()
        s.disconnect_usb()
        self.assertIsNone(s.map_position())

    def test_virtual_and_test_never_share_histories(self):
        s = self.s
        s.change_mode(0)
        s.inputs = (1, 0, 0, 0)
        for _ in range(50):
            s.step(.05)
        self.assertNotEqual(s.map_position(), CAMPUS)
        s.toggle_drop()
        self.assertIsNone(s.map_position())
        self.assertIsNone(s.gps_track[-1])
        s.select_usb()
        self.assertFalse(s.gps_track)
        self.assertIsNone(s.map_position())
        s.connect_usb(sample=True)
        s.step(.1)
        start = s.map_position()
        for _ in range(90):
            s.step(.05)
        self.assertGreater(math.dist(start, s.map_position()), .00005)
        self.assertGreater(len(s.gps_track), 20)
        self.assertEqual(s.get("satellites"), 14)
        self.assertEqual(s.get("armed"), 0)
        self.assertFalse(s.outbox)
        self.assertEqual(s.bad_count, 0)
        s.disconnect_usb()
        self.assertIsNone(s.gps_track[-1])


class PngNetwork(QNetworkAccessManager):
    """Give Qt real async replies, substituting a data URL before any DNS or HTTP."""
    def __init__(self, parent):
        super().__init__(parent)
        self.requests = []
        b = QBuffer()
        b.open(QIODevice.OpenModeFlag.WriteOnly)
        img = QImage(256, 256, QImage.Format.Format_RGB32)
        img.fill(QColor("#f1dfcc"))
        assert img.save(b, "PNG")
        self.url = QUrl("data:image/png;base64," + bytes(b.data().toBase64()).decode())

    def get(self, request):
        self.requests.append(request)
        return super().get(QNetworkRequest(self.url))


class MapWidgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        fonts()

    def setUp(self):
        self.p = p = Panel(auto_sim_map=True)
        self.addCleanup(p.close)
        p.timer.stop()
        p.resize(1340,856)
        self.net = PngNetwork(p)
        self.tiles = p.gps.tiles
        self.tiles.manager = self.net

    def test_visible_tile_delivery_and_overlay_controls(self):
        p = self.p
        p.show()
        p.grab()
        self.assertTrue(0 < len(self.net.requests) <= 3)
        p.grab()
        self.assertEqual(len(self.net.requests), 3)
        for _ in range(12):
            QTest.qWait(5)
            shot = p.grab()
            if len(self.tiles.images) == 4:
                break
        self.assertEqual(len(self.net.requests), 4)
        self.assertEqual(len(self.tiles.images), 4)
        self.assertGreater(shot.toImage().pixelColor(530,330).red(), 160)
        self.assertIn("map_credit", dict(p.zones))
        req = self.net.requests[0]
        self.assertEqual(req.url().toString(), "https://tile.openstreetmap.org/18/223298/101623.png")
        self.assertIn(b"IEA-GCS/",bytes(req.rawHeader("User-Agent")))
        for action in ("map_size","map_minus","map_plus","map_size","map_layer"):
            QTest.mouseClick(p, Qt.MouseButton.LeftButton, pos=dict(p.zones)[action].center().toPoint())
            p.grab()
            if action == "map_size":
                self.assertEqual(p.gps.expanded, "view" not in dict(p.zones))
        self.assertFalse(p.gps.online)
        self.assertEqual(p.gps.zoom,18)
        self.assertNotIn("map_credit",dict(p.zones))
        self.assertFalse(self.tiles.pending)

    def test_close_inspection_magnifies_existing_zoom_level(self):
        for i in range(5):
            self.p.action("map_plus")
        self.p.grab()
        self.assertEqual(self.p.gps.zoom, 21)
        self.assertNotIn("map_plus", dict(self.p.zones))
        self.assertTrue(self.net.requests)
        self.assertTrue(all(req.url().path().startswith("/19/") for req in self.net.requests))

    def test_usb_off_until_requested_and_reset_cancels(self):
        p = self.p
        p.s.select_usb()
        p.s.usb._handle = Mock()
        p.s.usb.port = Mock(device="COM12")
        w = Wire(1, 1)
        p.s.ingest(w.send(w.tx.heartbeat_encode(2,3,81,0,3)) +
                   w.send(w.tx.gps_raw_int_encode(0,3,0,0,0,0,0,0,0,13)) +
                   w.send(w.tx.global_position_int_encode(0,374494100,1266534300,0,0,0,0,0,0)))
        p.grab()
        self.assertIsNotNone(p.gps.center)
        self.assertFalse(p.gps.online)
        self.assertFalse(self.net.requests)
        p.action("map_layer")
        p.grab()
        self.assertTrue(self.tiles.pending)
        p.s.reset()
        p.grab()
        QTest.qWait(5)
        self.assertFalse(p.gps.online)
        self.assertIsNone(p.gps.center)
        self.assertFalse(self.tiles.pending)
        self.assertFalse(self.tiles.images)
        p.s.usb._handle.write.assert_not_called()

    def test_failed_tiles_back_off_and_keep_position(self):
        self.net.url = QUrl("data:text/plain,invalid")
        self.p.grab()
        QTest.qWait(10)
        count = len(self.net.requests)
        self.assertGreater(count, 0)
        self.assertGreater(self.tiles.retry_at, time.monotonic())
        self.assertFalse(self.p.grab().isNull())
        self.assertEqual(len(self.net.requests), count)
        self.assertEqual(self.p.gps.center, CAMPUS)
        self.assertFalse(self.tiles.images)


if __name__ == "__main__":
    unittest.main()
