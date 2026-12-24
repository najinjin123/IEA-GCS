"""Standalone ExpressLRS bench diagnostics. The only outbound frame is a GCS heartbeat."""

from fc_serial import UsbReceiver
from flight import Wire, mav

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
