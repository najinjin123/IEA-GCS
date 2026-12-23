"""Verify the simulator command and the telemetry shown by IEA GCS."""
import os
import re
from pathlib import Path
import unittest
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from station import Station, Wire, INHA_LAT, INHA_LON

class InhaLocationTests(unittest.TestCase):
    def setUp(self):
        self.s = Station()
        self.s.change_mode(5762)
        self.peer = Wire(1, 1)
        self.s.ingest(self.peer.send(self.peer.tx.heartbeat_encode(2,3,81,0,3)))

    def tearDown(self):
        self.s.close()

    def send_location(self, lat, lon):
        tx = self.peer.tx
        self.s.ingest(self.peer.send(tx.global_position_int_encode(
            400, round(lat * 1e7), round(lon * 1e7), 20000, 0, 0, 0, 0, 0)))

    def test_launcher_uses_inha(self):
        folder = Path(__file__).resolve().parents[2]
        cmd = (folder / "Start-IEA.cmd").read_text(encoding="ascii")
        argv = re.search(r"exec \S*sim_vehicle\.py\s+([^\";]+)", cmd).group(1).split()
        location = next(arg.split("=",1)[1] for arg in argv if arg.startswith("--custom-location="))
        self.assertEqual(tuple(map(float,location.split(","))), (INHA_LAT, INHA_LON, 20, 0))
        self.assertEqual((INHA_LAT,INHA_LON),(37.44941,126.65343))
        self.assertIn("--map",argv)
        self.assertIn("--console",argv)
        self.assertIn("IEA-GCS.cmd",cmd)
        self.assertNotIn("-w",argv)

    def test_live_global_and_local(self):
        self.s.ingest(self.peer.send(self.peer.tx.local_position_ned_encode(0,3,4,-5,0,0,0)))
        self.send_location(INHA_LAT, INHA_LON)
        self.assertEqual(self.s.site_readout(),("인하대학교", "37.44941°N   126.65343°E", True))
        self.assertEqual((self.s.get("east"),self.s.get("north"),self.s.get("alt")), (4,3,5))
        self.send_location(-35.363262,149.165237)
        self.assertEqual(self.s.site_readout(),("다른 위치","35.36326°S   149.16524°E", False))

    def test_missing_stale_or_invalid_gps(self):
        self.assertIsNone(self.s.site_readout()[2])
        self.send_location(INHA_LAT,INHA_LON)
        self.s.t+=1.6
        self.assertIsNone(self.s.site_readout()[2])
        self.send_location(0,0)
        self.assertIsNone(self.s.site_readout()[2])
        self.send_location(91,141)
        self.assertIsNone(self.s.site_readout()[2])
        self.s.reset()
        self.assertIsNone(self.s.site_readout()[2])
