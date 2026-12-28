"""Qt 线程只负责绘制，服务或文件交互由单独任务完成。"""

import json
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

from PySide6 import QtCore as C
from PySide6 import QtGui as G
from PySide6 import QtWidgets as W

from ..client import Client
from ..config import load_config
from ..hardware.replay import ReplaySource
from .dashboard import QUALITY, Dashboard, formatted
from .scope import Scope


def table(headers):
    view = W.QTableWidget(0, len(headers))
    view.setHorizontalHeaderLabels(headers)
    view.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
    view.setSelectionBehavior(W.QAbstractItemView.SelectRows)
    view.verticalHeader().hide()
    view.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
    return view


def fill(t, rows):
    t.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, x in enumerate(row):
            item = t.item(i, j)
            if not item:
                item = W.QTableWidgetItem()
                t.setItem(i, j, item)
            item.setText(str(x))
            item.setForeground(G.QColor("#97a7b9" if "已过期" in row else "#dbe6f2"))


class Feed:
    def __init__(self, path, speed, client):
        self.path, self.speed = path, speed
        self.client = client or Client()
        self.replay = None
        self.last = self.details = 0
        self.sid = self.cursor = self.info = None
        self.position = 0
        self.generation = 0
        self.paused = False
        self.started = False

    def poll(self, action=None):
        now = time.monotonic()
        if self.path:
            if not self.replay:
                replay = ReplaySource()
                replay.open(self.path)
                self.replay = replay
                self.info = replay.profile.describe()
                self.last = now
            r = self.replay
            if action and action[0] == "seek":
                self.position = r.duration * action[1]
                r.seek(self.position)
                self.generation += 1
                self.cursor = None
            elif not self.paused:
                self.position = min(r.duration, self.position + (now - self.last) * self.speed)
                r.receive(self.position)
            if action and action[0] == "pause":
                self.paused = action[1]
            self.last = now
            status = dict(
                state="Replay",
                session_id="replay",
                received=r.monitor.seq,
                generation=self.generation,
                profile=r.profile.name,
                record=r.capture.info,
                source=r.capture.info.get("source"),
                progress=self.position / (r.duration or 1),
                **r.monitor.snapshot(r.now),
            )

            def query(kind, **args):
                if kind == "stats":
                    return r.monitor.statistics()
                return r.monitor.read_since(kind, now=r.now, **args)
        else:
            if not self.started:
                self.client.start()
                self.started = True
            if action:
                self.client.query(action[0], **action[1])
            status = self.client.query("status")
            sid = status["session_id"]
            if not sid:
                self.sid = self.info = self.cursor = None
                return status, None, [], None

            def query(kind, **args):
                return self.client.query(kind, session=sid, **args)

            if sid != self.sid:
                self.info = query("profile")
                self.cursor = None
                self.sid = sid
        pages = []
        end = None
        for _ in range(8):
            page = query("recent", after_seq=self.cursor, through_seq=end, seconds=60)
            pages.append(page)
            self.cursor = page["next_after_seq"]
            end = page["through_seq"]
            if self.cursor >= end:
                break
        detail = None
        if now - self.details >= 0.2:
            detail = (query("frames", after_seq=max(0, status["as_of_seq"] - 150)), query("stats"))
            self.details = now
        return status, self.info, pages, detail

    def close(self):
        if self.replay:
            self.replay.close()


class MainWindow(W.QMainWindow):
    def __init__(self, path=None, speed=1, client=None, settings=None):
        super().__init__()
        self.setWindowTitle("PECtrl Monitor   /   只读工作区")
        self.resize(1380, 880)
        self.settings = settings or C.QSettings("PECtrl", "Monitor")
        self.feed = Feed(path, speed, client)
        self.pool = ThreadPoolExecutor(1)
        self.pending = self.action = self.sid = self.rid = None
        self.last_status = {}
        self.last_ui = 0
        self.generation = 0
        self.last_event = None
        self.rate_sample = None
        self.rate = None
        self.tabs = W.QTabWidget()
        self.setCentralWidget(self.tabs)
        self.dashboard = Dashboard()
        self.overview = table(["信号", "当前值", "单位", "质量", "距更新 / ms"])
        self.scope = Scope()
        self.raw = table(["ID", "时刻 / ns", "DLC", "原始数据", "序号"])
        self.faults = W.QPlainTextEdit(readOnly=True)
        self.records = W.QPlainTextEdit(readOnly=True)
        self.tabs.addTab(self.dashboard, "总览")
        self.tabs.addTab(self.scope, "实时波形")
        self.tabs.addTab(self.overview, "全部信号")
        rawpage = W.QWidget()
        rawbox = W.QVBoxLayout(rawpage)
        self.filter = W.QLineEdit(placeholderText="按十六进制 ID 或报文名过滤")
        self.aggregate = W.QCheckBox("按 ID 聚合")
        rawbox.addWidget(self.filter)
        rawbox.addWidget(self.aggregate)
        rawbox.addWidget(self.raw)
        self.raw.installEventFilter(self)
        self.raw.cellDoubleClicked.connect(self.show_frame)
        self.tabs.addTab(rawpage, "CAN 报文")
        self.tabs.addTab(self.faults, "故障与事件")
        self.tabs.addTab(self.records, "记录详情")
        self.banner = W.QLabel("正在读取…")
        self.banner.setObjectName("banner")
        bar = self.addToolBar("会话")
        bar.setObjectName("session")
        bar.addWidget(self.banner)
        self.events = W.QPlainTextEdit(readOnly=True)
        self.events.setMaximumBlockCount(100)
        self.events.setMaximumHeight(105)
        self.dock("事件日志", self.events, C.Qt.BottomDockWidgetArea)
        left = W.QWidget()
        left.setMinimumWidth(255)
        left.setMaximumWidth(355)
        layout = W.QVBoxLayout(left)
        layout.addWidget(W.QLabel("PECtrl   /   MONITOR     0.1"))
        self.summary = W.QLabel("等待数据")
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)

        def button(text, fn):
            b = W.QPushButton(text)
            b.clicked.connect(fn)
            layout.addWidget(b)
            return b

        if path:
            layout.addWidget(W.QLabel("离线回放   ·   " + Path(path).name))
            pause = button("暂停回放", lambda on: self.enqueue("pause", on))
            pause.toggled.connect(lambda on: pause.setText("继续回放" if on else "暂停回放"))
            pause.setCheckable(True)
            self.slider = W.QSlider(C.Qt.Horizontal)
            self.slider.setRange(0, 1000)
            self.slider.sliderReleased.connect(self.seek)
            layout.addWidget(self.slider)
        else:
            form = W.QFormLayout()
            self.profile = W.QComboBox()
            self.profile.addItems([*load_config().get("profiles", {}), "demo"])
            self.index = W.QSpinBox()
            self.channel, self.mode = W.QComboBox(), W.QComboBox()
            self.channel.addItems(["请选择", "CAN0", "CAN1"])
            self.mode.addItems(["请选择", "只听 · 无 ACK", "正常 · 参与 ACK"])
            for label, w in [
                ("协议", self.profile),
                ("设备索引", self.index),
                ("通道", self.channel),
                ("模式", self.mode),
            ]:
                form.addRow(label, w)
            layout.addLayout(form)
            self.connect_btn = button("连接设备   ·   1 Mbit/s", self.connect_device)
            self.disconnect_btn = button("断开共享设备", self.disconnect_device)
            self.duration = W.QSpinBox()
            self.duration.setRange(0, 86400)
            self.duration.setSuffix(" s")
            self.duration.setSpecialValueText("手动结束")
            self.duration.setValue(60)
            layout.addWidget(self.duration)
            self.notes = W.QLineEdit(placeholderText="实验名 / 固件 / 电机 / 工况与备注")
            layout.addWidget(self.notes)
            self.record_btn = button("开始记录…", self.record)
            self.stop_btn = button("停止本次记录", self.stop_record)
            button("打开离线记录…", self.open_file)
            button("重新附加服务", self.reattach)
        self.tree = W.QTreeWidget()
        self.tree.setHeaderLabels(["信号目录"])
        layout.addWidget(self.tree, 1)
        button("离开查看", self.close)
        if not path:
            hint = W.QLabel("关闭窗口后，后台采集与记录继续。")
            hint.setObjectName("hint")
            layout.addWidget(hint)
        self.dock("连接与信号", left, C.Qt.LeftDockWidgetArea)
        self.setStyleSheet("""
            QMainWindow,QWidget{background:#111b28;color:#dde7f4;font:10pt 'Microsoft YaHei UI'}
            QTabBar::tab,QHeaderView::section,QDockWidget::title{background:#1d2c3e;padding:8px;border:none}
            QTabBar::tab:selected{color:#51e0c7;border-bottom:2px solid #51e0c7}
            QTableView,QTreeView,QPlainTextEdit{background:#0d1621;gridline-color:#233349;border:0}
            QLineEdit,QComboBox,QSpinBox,QPushButton{padding:5px;background:#203348;border:1px solid #354963;border-radius:4px}
            QPushButton:hover{border-color:#51e0c7} QPushButton:disabled{color:#75879b}
            QLabel#banner{font-weight:bold;color:#51e0c7;padding:9px}
            QFrame#metric{background:#192b3e;border:1px solid #273d54;border-radius:6px}
            QFrame#metric QLabel{background:transparent}
            QLabel#hint{color:#abc1d7;padding:5px}
            QToolBar{border:0} QStatusBar{color:#a1cfe0}
        """)
        if self.settings.contains("layout"):
            self.restoreState(self.settings.value("layout"))
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(40)

    def dock(self, title, widget, area):
        d = W.QDockWidget(title, self)
        d.setObjectName(title)
        d.setWidget(widget)
        self.addDockWidget(area, d)
        self.menuBar().addAction(d.toggleViewAction())

    def log(self, text):
        if getattr(self, "last_message", None) != text:
            self.events.appendPlainText(datetime.now().strftime("%H:%M:%S  ") + text)
            self.last_message = text

    def reattach(self):
        self.feed.started = False

    def enqueue(self, op, args):
        if not self.action:
            self.action = (op, args)

    def connect_device(self):
        if not self.channel.currentIndex() or not self.mode.currentIndex():
            self.log("请明确选择通道和应答模式")
            return
        self.enqueue(
            "connect",
            {
                "profile": self.profile.currentText(),
                "channel": self.channel.currentIndex() - 1,
                "mode": ("listen", "normal")[self.mode.currentIndex() - 1],
                "index": self.index.value(),
            },
        )

    def disconnect_device(self):
        sid = self.sid
        if W.QMessageBox.question(self, "影响全部客户端", f"断开共享会话 {sid}？") == W.QMessageBox.Yes:
            self.enqueue("disconnect", {"session": sid})

    def record(self):
        sid = self.sid
        folder = W.QFileDialog.getExistingDirectory(self, "选择实验根目录")
        if folder:
            self.enqueue(
                "record.start",
                {
                    "session": sid,
                    "origin": "GUI",
                    "notes": self.notes.text(),
                    "output": str(Path(folder) / datetime.now().strftime("%Y%m%d_%H%M%S_%f")),
                    "duration": self.duration.value() or None,
                },
            )

    def stop_record(self):
        r = self.last_status.get("record") or {}
        sid, rid = self.sid, self.rid
        if (
            W.QMessageBox.question(self, "共享记录", f"停止 {r.get('origin')} 发起的记录 {rid}？")
            == W.QMessageBox.Yes
        ):
            self.enqueue("record.stop", {"session": sid, "record_id": rid})

    def open_file(self):
        file, _ = W.QFileDialog.getOpenFileName(self, "打开实验文件", "", "SQLite (*.sqlite)")
        if file:
            w = MainWindow(file)
            w.setAttribute(C.Qt.WA_DeleteOnClose)
            W.QApplication.instance().windows_open.append(w)
            w.show()

    def seek(self):
        self.enqueue("seek", self.slider.value() / 1000)

    def refresh(self):
        if self.pending is not None:
            if not self.pending.done():
                return
            try:
                self.display(*self.pending.result())
            except Exception as e:  # noqa: BLE001  异步任务异常统一呈现，不能保留失效的读数。
                self.log(str(e))
                self.banner.setText("数据不可用   ·   " + str(e)[:100])
                self.overview.setRowCount(0)
                self.raw.setRowCount(0)
                self.faults.clear()
                self.summary.setText("未取得有效快照")
                if self.sid:
                    self.dashboard.configure(None)
                self.sid = None
                self.scope.clear()
            self.pending = None
        action, self.action = self.action, None
        self.pending = self.pool.submit(self.feed.poll, action)

    def display(self, status, info, pages, detail):
        self.last_status = status
        sid = status["session_id"]
        r = status.get("record") or {}
        self.rid = r.get("record_id")
        if not self.feed.path:
            active = r.get("state") in ("Recording", "Starting", "Finalizing")
            self.connect_btn.setEnabled(not sid)
            self.disconnect_btn.setEnabled(bool(sid) and not active)
            self.record_btn.setEnabled(status["state"] == "Monitoring" and not active)
            self.stop_btn.setEnabled(bool(active))
        elif not self.slider.isSliderDown():
            self.slider.setValue(round(1000 * status["progress"]))
        if self.generation != status.get("generation", 0):
            self.generation = status["generation"]
            self.scope.clear()
            self.last_ui = 0
        if self.sid != sid:
            self.sid = sid
            self.rate_sample = self.rate = self.last_event = None
            self.tree.clear()
            self.scope.clear()
            self.overview.setRowCount(0)
            self.raw.setRowCount(0)
            self.faults.clear()
            self.records.clear()
            self.dashboard.configure(info)
            if info:
                groups = {}
                for key, m in info["meta"].items():
                    group = m["message"]
                    if group not in groups:
                        groups[group] = W.QTreeWidgetItem(self.tree, [group])
                    W.QTreeWidgetItem(groups[group], [m["label"] + "  " + key])
                self.meta = info["meta"]
                saved = self.settings.value("channels/" + info["digest"])
                self.scope.configure(info, json.loads(saved) if saved else None)
                self.digest = info["digest"]
                self.log("附加 " + sid)
        if not info:
            self.banner.setText("●   服务空闲     /     未连接设备    ·    只读")
            self.summary.setText("选择设备、协议和工作模式")
            self.statusBar().clearMessage()
            return
        for page in pages:
            self.scope.append(page)
            if page["gap"]:
                self.log(f"客户端历史缺口 {page['gap']}")
        if self.tabs.currentIndex() == 1:
            self.scope.render()
        now = time.monotonic()
        if detail:
            self.show_raw(*detail)
        if now - self.last_ui < 0.095:
            return
        self.last_ui = now
        if self.rate_sample is None:
            self.rate_sample = (status["host_ns"], status["received"])
        elapsed = (status["host_ns"] - self.rate_sample[0]) / 1e9
        if elapsed >= 1 or elapsed < 0:
            self.rate = (
                round((status["received"] - self.rate_sample[1]) / elapsed) if elapsed > 0 else None
            )
            self.rate_sample = (status["host_ns"], status["received"])
        if status["events"] and self.last_event != status["events"][-1]:
            self.last_event = status["events"][-1]
            self.log(f"#{self.last_event[0]}  {self.last_event[2]}")
        if r.get("error"):
            self.log(r["error"])
        if self.tabs.currentIndex() == 0:
            self.dashboard.update_status(status, self.scope)
        source = "离线回放" if self.feed.path else "在线监控"
        if status.get("source") == "synthetic":
            source += " · 合成数据"
        state = status["state"]
        warning = (
            "   ·   记录不完整"
            if r
            and r.get("state") not in ("Starting", "Recording", "Finalizing")
            and not r.get("complete")
            else ""
        )
        self.banner.setText(
            f"●   {source}   /   {state}    ·    {info['name']}    ·    {sid}    ·    {r.get('state', '未记录')}"
            + warning
        )
        origin = r if self.feed.path else status
        summary = ""
        if r:
            summary = f"\n记录 {str(r.get('record_id', ''))[:8]}  ·  {r.get('file_bytes', 0) / 1048576:.1f} MiB"
            if r.get("state") == "Recording" and r.get("deadline_ns"):
                remain = max(0, (r["deadline_ns"] - status["host_ns"]) / 1e9)
                summary += f"  ·  剩余 {remain:.1f} s"
        self.summary.setText(
            f"{origin.get('model', '')}  {origin.get('mode', '')}  通道 {origin.get('channel', '—')}\n"
            f"心跳 {status['heartbeat']['value']}   接收 {status['received']:,} 帧\n"
            f"固件身份未核实    {status.get('error') or ''}{summary}"
        )
        rows = []
        for k, v in status["signals"].items():
            m = self.meta[k]
            val = formatted(m, v)
            age = v["age_ms"]
            rows.append(
                [m["label"], val, m["unit"], QUALITY[v["quality"]], "—" if age is None else f"{age:.1f}"]
            )
        fill(self.overview, rows)
        self.faults.setPlainText(
            json.dumps(
                {
                    k: status.get(k)
                    for k in (
                        "last_fault",
                        "last_fault_bits",
                        "mirror_mismatch",
                        "heartbeat",
                        "error",
                        "events",
                    )
                },
                indent=2,
                ensure_ascii=False,
            )
        )
        self.records.setPlainText(
            json.dumps(
                {k: v for k, v in r.items() if k not in ("profile_text", "dbc_b64")},
                indent=2,
                ensure_ascii=False,
            )
        )
        queue = status.get("process_queue", {})
        pending = queue.get("pending", 0)
        lost = queue.get("lost", 0)
        rate = "—" if self.rate is None else f"{self.rate:,}"
        self.statusBar().showMessage(
            f"RX {rate} 帧/s    处理至 #{status['as_of_seq']:,}    已提交 {r.get('committed_frames', 0):,} 帧    "
            f"待处理 {pending:,}    本地处理缺失 {lost:,}    {r.get('error') or ''}"
        )

    def show_raw(self, page, stats):
        self.raw_data = page["rows"]
        search = self.filter.text().lower()
        names = {m["can_id"]: m["message"] for m in self.meta.values()}
        if self.aggregate.isChecked():
            self.raw.setHorizontalHeaderLabels(["ID", "计数", "均值 / μs", "最大 / μs", "无效"])
            fill(
                self.raw,
                [
                    [i, v["count"], v["mean_us"], v["max_us"], v["invalid"]]
                    for i, v in stats["intervals"].items()
                    if search in (i + " " + names.get(int(i.split(":")[1], 16), "")).lower()
                ],
            )
        else:
            self.raw.setHorizontalHeaderLabels(["ID", "时刻 / ns", "DLC", "原始数据", "序号"])
            fill(
                self.raw,
                [
                    [f"{x['can_id']:03X}", x["ns"], x["dlc"], x["data"], x["seq"]]
                    for x in self.raw_data
                    if search in (f"{x['can_id']:03X} " + names.get(x["can_id"], "")).lower()
                ],
            )

    def show_frame(self, row, col):
        if not self.aggregate.isChecked():
            seq = int(self.raw.item(row, 4).text())
            frame = next(f for f in self.raw_data if f["seq"] == seq)
            lines = [f"#{seq}    {frame['data']}"]
            for key, (value, quality) in (frame["decoded"] or {}).items():
                meta = self.meta[key]
                lines.append(
                    f"{meta['label']}   {value if value is not None else '—'} {meta['unit']}   {QUALITY[quality]}"
                )
            W.QMessageBox.information(self, "报文详情", "\n".join(lines))

    def eventFilter(self, obj, event):
        if obj is self.raw and event.type() == C.QEvent.KeyPress and event.matches(G.QKeySequence.Copy):
            W.QApplication.clipboard().setText("\t".join(x.text() for x in self.raw.selectedItems()))
            return True
        return super().eventFilter(obj, event)

    def closeEvent(self, event):
        if getattr(self, "closed", False):
            event.accept()
            return
        self.closed = True
        self.timer.stop()
        if self.sid and hasattr(self, "digest"):
            self.settings.setValue(
                "channels/" + self.digest,
                json.dumps([[box.currentData() for box, _ in items] for _, items in self.scope.panels]),
            )
        self.settings.setValue("layout", self.saveState())
        self.pool.submit(self.feed.close)
        self.pool.shutdown(wait=False)
        super().closeEvent(event)


def launch(path=None, speed=1):
    if not 0 < speed <= 100:
        raise ValueError("播放速度应在 0 到 100 之间")
    app = W.QApplication.instance() or W.QApplication([])
    window = MainWindow(path, speed)
    app.windows_open = [window]
    window.show()
    app.exec()
