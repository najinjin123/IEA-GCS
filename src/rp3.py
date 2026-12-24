"""Bounded, FC-free MAVLink checks. Only the Ranger side can transmit."""

import csv
import time
from dataclasses import dataclass
from secrets import randbits

from flight import Wire, mav
from fc_serial import UsbReceiver
from elrs import ElrsReceiver, ELRS_BAUD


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
