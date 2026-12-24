"""Standalone and in-app bench window for the Ranger and RP3."""

from datetime import datetime
from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import QDialog, QVBoxLayout, QHBoxLayout, QLabel, QComboBox, QPushButton
from PySide6.QtWidgets import QFrame, QCheckBox, QFileDialog, QMessageBox, QSizePolicy

from drawing import MINT, BLUE, VIOLET, RED, MUT, ORANGE
from fc_serial import com_ports
from rp3 import Rp3Check


class Rp3Dialog(QDialog):
    def __init__(self, parent=None, *, demo=False):
        super().__init__(parent)
        self.setWindowTitle("IEA GCS 0.9.0  ·  ELRS 통신 시험")
        self.setMinimumWidth(716)
        self.resize(774, 571)
        self.setStyleSheet("""
            QDialog {background:#0a1018}
            QWidget {color:#eef5fa;font:14px "Malgun Gothic"}
            QPushButton,QComboBox {background:#162331;border:1px solid #314359;
                border-radius:7px;min-height:36px;padding:0 12px;font-weight:bold}
            QPushButton:hover,QComboBox:hover {background:#203446}
            QPushButton:checked {background:#12322f;color:#4de6cd;border-color:#328678}
            QPushButton#go {background:#4de6cd;color:#072820;border-color:#4de6cd}
            QPushButton#cancel {background:#41252b;color:#ff948c;border-color:#693640}
            QPushButton:disabled,QComboBox:disabled,QPushButton#go:disabled,QPushButton#cancel:disabled
                {background:#111b26;color:#637589;border-color:#233141}
            QComboBox QAbstractItemView {background:#1c2b3b;selection-background-color:#216057}
            QFrame#results {background:#121c28;border:1px solid #29394c;border-radius:13px}
            QCheckBox {font-size:13px;color:#ffc378;spacing:9px}
            QCheckBox:disabled {color:#7c8ca4}
        """)
        self.mode = ""
        self.trial = None
        self.timer = QTimer(self)
        self.timer.setInterval(25)
        self.timer.timeout.connect(self._tick)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 21, 24, 21)
        layout.setSpacing(12)

        def line(box, spacing=10):
            row = QHBoxLayout()
            row.setSpacing(spacing)
            box.addLayout(row)
            return row

        def label(box, text, size=13, tint=MUT, bold=False):
            item = QLabel(text)
            item.setStyleSheet(f"font-size:{size}px;color:{tint};font-weight:{700 if bold else 400}")
            box.addWidget(item)
            return item

        def button(box, text, handler, stretch=0):
            btn = QPushButton(text)
            btn.setAutoDefault(False)
            btn.setDefault(False)
            btn.clicked.connect(handler)
            box.addWidget(btn, stretch)
            return btn

        header = line(layout)
        label(header, "IEA  /  ELRS", 14, MINT, True)
        header.addStretch()
        label(header, "460800 baud    ·    8N1    ·    조종 명령 차단", 12)
        label(layout, "송신기와 수신기 통신 시험", 23, "#f3f7fb", True)
        tabs = line(layout)
        self.tabs = {}
        for mode, text in zip(Rp3Check.MODES, ("송신기만", "RP3 도달 확인", "모의 시험")):
            btn = button(tabs, text, lambda checked, choice=mode: self.choose(choice), 1)
            btn.setCheckable(True)
            self.tabs[mode] = btn

        self.guide = label(layout, "")
        self.guide.setWordWrap(True)
        ports = line(layout)
        self.boxes = []
        for name in ("송신기  /  Ranger Micro", "수신기  /  USB-UART"):
            group = QVBoxLayout()
            group.setSpacing(6)
            ports.addLayout(group, 1)
            label(group, name, 12, MUT, True)
            box = QComboBox()
            box.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            box.setMinimumContentsLength(8)
            box.currentIndexChanged.connect(self._update_ready)
            group.addWidget(box)
            self.boxes.append(box)
        self.scan = button(ports, "다시 검색", self.refresh)
        ports.setAlignment(self.scan, Qt.AlignmentFlag.AlignBottom)
        self.confirm = QCheckBox("안테나와 전원을 확인했고 FC·모터·ESC는 연결하지 않았어.")
        layout.addWidget(self.confirm)
        self.confirm.toggled.connect(self._update_ready)

        card = QFrame()
        card.setObjectName("results")
        layout.addWidget(card)
        result = QVBoxLayout(card)
        result.setContentsMargins(18, 15, 18, 15)
        result.setSpacing(11)
        top = line(result)
        self.status = label(top, "", 16, MINT, True)
        top.addStretch()
        self.elapsed = label(top, "", 13)
        cells = line(result, 6)
        self.cells = []
        for i in range(Rp3Check.COUNT):
            cell = label(cells, f"{i+1:02d}")
            cell.setAlignment(Qt.AlignmentFlag.AlignCenter)
            cell.setFixedHeight(35)
            self.cells.append(cell)
        stats = line(result)
        self.values = []
        for _ in range(4):
            col = QVBoxLayout()
            stats.addLayout(col, 1)
            self.values.append((label(col, "", 12), label(col, "—", 18, "#edf5ff", True)))
        self.message = label(result, "")
        self.message.setWordWrap(True)
        self.message.setMinimumHeight(38)
        layout.addStretch()
        controls = line(layout)
        self.save = button(controls, "CSV 저장", self.export)
        controls.addStretch()
        self.cancel = button(controls, "시험 중지", self.abort)
        self.cancel.setObjectName("cancel")
        self.go = button(controls, "시험 시작", self.begin)
        self.go.setMinimumWidth(140)
        self.go.setObjectName("go")
        self.port_error = ""
        if not demo:
            self.refresh()
        self.choose("DEMO" if demo else "USB")
        self.finished.connect(lambda _: self.abort())

    def refresh(self):
        if self.trial and self.trial.running:
            return
        self.port_error = ""
        try:
            ports = com_ports()
        except (OSError, ValueError):
            ports = []
            self.port_error = "포트 검색 실패 · 장치 관리자에서 포트 상태를 확인해 줘."
        for box in self.boxes:
            box.blockSignals(True)
            box.clear()
            box.addItem("포트 선택" if ports else "검색된 포트 없음", None)
            for port in ports:
                desc = port.description
                box.addItem(f"{port.device}  ·  {desc[:22]}" + ("…" if len(desc) > 22 else ""), port)
                box.setItemData(box.count()-1, desc, Qt.ItemDataRole.ToolTipRole)
            box.blockSignals(False)
        self.confirm.setChecked(False)
        if self.mode:
            self._update_ready()

    def choose(self, mode):
        if self.trial and self.trial.running:
            return
        for key, btn in self.tabs.items():
            btn.setChecked(key == mode)
        if self.mode == mode:
            return
        self.mode = mode
        self.trial = None
        if mode == "DEMO":
            self.boxes[0].setCurrentIndex(0)
        if mode != "RP3":
            self.boxes[1].setCurrentIndex(0)
        self.confirm.setChecked(False)
        self.guide.setText({
            "USB": "송신기에 HEARTBEAT를 1초 간격으로 10번 보내. 수신기 전원은 꺼 둬도 돼.",
            "RP3": "전원을 끄고 RP3의 TX → 변환기 RX, GND → GND만 연결해. 별도 5V 전원을 사용해.",
            "DEMO": "모의 데이터로 PING 10개를 확인해. USB 포트를 열거나 무선으로 송신하지 않아.",
        }[mode])
        self.go.setText({"USB": "10초 송신 시험", "RP3": "도달 시험 시작", "DEMO": "모의 시험 시작"}[mode])
        self.confirm.setText("모의 시험은 실제 장치를 사용하지 않아." if mode == "DEMO" else
                             "안테나와 전원을 확인했고 FC·모터·ESC는 연결하지 않았어.")
        self._render()

    def _update_ready(self):
        busy = bool(self.trial and self.trial.running)
        usb, rp3 = self.mode == "USB", self.mode == "RP3"
        tx, rx = (box.currentData() for box in self.boxes)
        for btn in self.tabs.values():
            btn.setEnabled(not busy)
        self.boxes[0].setEnabled(not busy and (usb or rp3))
        self.boxes[1].setEnabled(not busy and rp3)
        self.scan.setEnabled(not busy and (usb or rp3))
        self.confirm.setEnabled(not busy and (usb or rp3))
        problem = ""
        if usb or rp3:
            if self.port_error:
                problem = self.port_error
            elif rp3 and self.boxes[0].count() < 3:
                problem = "RP3 쪽 별도 USB-UART 포트가 필요해. 송신기만 연결했다면 ‘송신기만’을 선택해 줘."
            elif not tx or (rp3 and not rx):
                problem = "연결된 장치의 COM 포트를 직접 선택해 줘."
            elif rp3 and tx.device == rx.device:
                problem = "같은 COM 포트는 두 번 사용할 수 없어."
            elif not self.confirm.isChecked():
                problem = "배선과 안테나를 확인한 뒤 위의 확인란을 체크해 줘."
        self.go.setEnabled(not busy and not problem)
        self.cancel.setEnabled(busy)
        self.save.setEnabled(bool(self.trial and self.trial.rows and not busy))
        if not self.trial:
            self.message.setText(problem or "시작 버튼을 누르면 시험이 진행돼. 끝나면 전송을 자동으로 멈춰.")

    def begin(self):
        if not self.go.isEnabled() or (self.trial and self.trial.running):
            return
        try:
            self.trial = Rp3Check(self.mode, *(b.currentData() for b in self.boxes))
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.trial.start()
        self.confirm.setChecked(False)
        if self.trial.running:
            self.timer.start()
        self._render()

    def _tick(self):
        self.trial.tick()
        if not self.trial.running:
            self.timer.stop()
        self._render()

    def abort(self):
        self.timer.stop()
        if self.trial and self.trial.running:
            self.trial.stop()
            self._render()

    def closeEvent(self, event):
        self.abort()
        super().closeEvent(event)

    def _render(self):
        t = self.trial
        usb, demo = self.mode == "USB", self.mode == "DEMO"
        tint = VIOLET if demo else BLUE if usb else MINT
        rows = t.rows if t else []
        sent = len(rows)
        count = t.count if t else 0
        avg = t.average_ms if t else None
        heading, note = "시험 준비", ""
        if t:
            if t.running:
                heading = ("신호 대기 중" if t.cutoff and not usb else
                           "무선 연결 준비 중" if not sent and not demo and not usb else "시험 진행 중")
                note = "번호가 있는 칸은 각 전송을 나타내. 파란색은 USB 쓰기 완료야." if usb else (
                    "보라색은 모의 수신 완료야." if demo else "파란색은 전송, 민트색은 RP3 포트에서 확인한 PING이야.")
            elif t.status != "DONE":
                heading = "시험 오류" if t.status == "ERROR" else "시험 중지"
                note = t.detail or "시험을 중단했어. 이전에 전송한 항목만 기록에 남아."
                tint = RED if t.status == "ERROR" else ORANGE
            elif usb:
                heading, note = "USB 쓰기 완료", "무선 도달 여부는 미확인이야. 확인하려면 RP3 쪽 USB-UART 포트가 필요해."
            elif demo:
                heading, note = "모의 시험 완료", "프로그램 내부에서 만든 결과야. 실제 송수신기와 무선 성능은 시험하지 않았어."
            else:
                heading = f"RP3 도달 확인   {count} / {sent}" if count else "RP3 도달 미확인"
                if count != sent:
                    tint = ORANGE
                note = ("PC에서 보낸 PING을 RP3 쪽 포트에서 읽었어. 관측 시간에는 USB와 PC 처리 시간도 포함돼."
                        if count else "일치하는 PING이 없어. RP3의 TX 배선, 공통 GND, MAVLink 설정과 무선 링크를 확인해 줘.")
        self.status.setText(("모의  ·  " if demo and (not t or t.running) else "") + heading)
        self.status.setStyleSheet(f"font-size:16px;font-weight:bold;color:{tint}")
        if t:
            tag = "모의" if demo else t.tx_port.device + (" / " + t.rx_port.device if t.rx_port else "")
            self.elapsed.setText(f"{tag}    ·    {t.elapsed:.1f} s")
            self.message.setText(note)
        else:
            self.elapsed.setText("전송 전")
        for i, cell in enumerate(self.cells):
            color, fg = "#213041", MUT
            if i < sent:
                seen = rows[i].seen is not None
                color = ((VIOLET if demo else MINT) if seen else
                         ORANGE if not usb and t.status == "DONE" else BLUE)
                fg = "#0a1721"
            cell.setStyleSheet(f"background:{color};color:{fg};border-radius:6px;font-weight:bold")
        stats = (("HEARTBEAT" if usb else "모의 PING" if demo else "PING 송신", f"{sent} / 10"),
                 ("RP3 도달" if not demo else "모의 도달", "미측정" if usb else f"{count} / {sent}" if sent else "—"),
                 ("평균 관측 시간", f"{avg:.1f} ms" if avg is not None and not demo else "—"),
                 ("수신 바이트" if not demo else "모의 해석 오류",
                  f"{t.errors}" if t and demo else f"{t.rx.received:,} B" if t and not usb else "—"))
        for (name, val), (key, value) in zip(self.values, stats):
            name.setText(key)
            val.setText(value)
        self._update_ready()

    def export(self):
        if not self.trial or self.trial.running or not self.trial.rows:
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path, _ = QFileDialog.getSaveFileName(self, "통신 시험 결과 저장",
            str(Path.home() / f"IEA_ELRS_{self.trial.mode}_{stamp}.csv"), "CSV (*.csv)")
        if path:
            try:
                self.trial.export(path)
            except OSError:
                QMessageBox.warning(self, "저장 실패", "다른 프로그램에서 파일이 열려 있는지 확인해 줘.")
