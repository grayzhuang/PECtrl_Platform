"""四窗口按原始样本绘图，曲线断点与文件独立。"""

import csv
import itertools
from collections import defaultdict, deque

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore as C
from PySide6 import QtWidgets as W


class Scope(W.QWidget):
    def __init__(self):
        super().__init__()
        self.series = defaultdict(lambda: deque(maxlen=60001))
        self.panels, self.markers = [], []
        self.meta = {}
        self.zero = None
        self.last_ns = self.segment = None
        layout = W.QVBoxLayout(self)
        bar = W.QHBoxLayout()
        self.freeze = W.QPushButton("暂停显示")
        self.freeze.setCheckable(True)
        self.freeze.toggled.connect(self.pause_view)
        self.span = W.QComboBox()
        self.span.addItems(["10", "2", "5", "30", "60"])
        reset = W.QPushButton("自动量程")
        reset.clicked.connect(self.autoscale)
        self.cursor = W.QCheckBox("双游标")
        self.cursor.toggled.connect(self.set_markers)
        self.measure = W.QLabel("时间轴 / s")
        export = W.QPushButton("导出视窗")
        export.clicked.connect(self.export)
        for w in (
            self.freeze,
            self.span,
            W.QLabel("秒"),
            reset,
            self.cursor,
            self.measure,
            export,
        ):
            bar.addWidget(w)
        self.raw_id = W.QComboBox()
        self.raw_id.setToolTip("选择标准帧或扩展帧，以字节或位绘图")
        self.raw_id.setVisible(False)
        self.raw_id.currentIndexChanged.connect(self.reset_raw)
        bar.insertWidget(0, self.raw_id)
        self.raw_cache = deque(maxlen=26500)
        self.raw_names = set()
        layout.addLayout(bar)
        grid = W.QGridLayout()
        layout.addLayout(grid, 1)
        for i in range(4):
            v = W.QVBoxLayout()
            grid.addLayout(v, i // 2, i % 2)
            selectors = W.QHBoxLayout()
            v.addLayout(selectors)
            plot = pg.PlotWidget(background="#101923")
            plot.showGrid(x=True, y=True, alpha=0.2)
            plot.setMouseEnabled(x=True, y=True)
            if i:
                plot.setXLink(self.panels[0][0])
            v.addWidget(plot)
            channels = []
            for n, color in enumerate(("#4aded3", "#ffbd6b")):
                choice = W.QComboBox()
                choice.setMinimumContentsLength(8)
                choice.setSizeAdjustPolicy(
                    W.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
                )
                choice.setStyleSheet(f"color:{color}")
                selectors.addWidget(choice)
                pen = pg.mkPen(color, width=1.6, style=C.Qt.DashLine if n else C.Qt.SolidLine)
                curve = plot.plot(pen=pen, connect="finite")
                curve.setDownsampling(auto=True, method="peak")
                choice.currentIndexChanged.connect(self.reset_raw)
                channels.append((choice, curve))
            self.panels.append((plot, channels))
            marks = []
            for j in range(2):
                line = pg.InfiniteLine(angle=90, movable=True, pen=pg.mkPen("#b1bfda", width=1))
                plot.addItem(line, ignoreBounds=True)
                line.hide()
                line.sigPositionChanged.connect(lambda obj, k=j: self.move_marker(k, obj.value()))
                marks.append(line)
            self.markers.append(marks)

    def move_marker(self, k, x):
        for pair in self.markers:
            with C.QSignalBlocker(pair[k]):
                pair[k].setValue(x)
        if self.markers:
            a, b = [m.value() for m in self.markers[0]]
            text = f"Δt {(b - a) * 1000:.2f} ms"
            key = self.panels[0][1][0][0].currentData()
            data = self.series.get(key)
            if data:
                v, w = [min(data, key=lambda p: abs(p[0] - x))[1] for x in (a, b)]
                if np.isfinite(v + w):
                    text += f"  Δy {w - v:.4g} {self.meta[key]['unit']}"
            self.measure.setText(text)

    def set_markers(self, on):
        a, b = self.panels[0][0].viewRange()[0]
        for pair in self.markers:
            for m in pair:
                m.setVisible(on)
        if on:
            self.move_marker(0, a + (b - a) * 0.3)
            self.move_marker(1, a + (b - a) * 0.7)

    def pause_view(self, on):
        self.freeze.setText("继续显示" if on else "暂停显示")
        if not on:
            self.render()

    def configure(self, info, choices=None):
        self.raw = info.get("raw", False)
        self.raw_id.setVisible(self.raw)
        self.meta = info["meta"]
        if self.raw:
            self.meta = {
                k: {"label": k, "unit": "", "expiry_ms": float("inf")}
                for i in range(8)
                for k in [f"B{i}", *[f"B{i}.{j}" for j in range(8)]]
            }
            choices = [[f"B{i}", f"B{i + 1}"] for i in range(0, 8, 2)]
        self.clear()
        groups = choices or info["plots"]
        for i, (plot, items) in enumerate(self.panels):
            for j, (box, _) in enumerate(items):
                box.clear()
                box.addItem("未选择", None)
                for key, m in self.meta.items():
                    box.addItem(f"{m['label']}  {m['unit']}", key)
                if i < len(groups) and j < len(groups[i]):
                    box.setCurrentIndex(max(0, box.findData(groups[i][j])))

    def clear(self):
        self.raw_cache.clear()
        self.raw_id.clear()
        self.raw_names = set()
        self.series.clear()
        self.zero = self.last_ns = self.segment = None
        for _, items in self.panels:
            for _, curve in items:
                curve.clear()

    def reset_raw(self, *args):
        if not getattr(self, "raw", False):
            return
        self.series.clear()
        self.zero = self.last_ns = self.segment = None
        for _, items in self.panels:
            for _, curve in items:
                curve.clear()
        self.plot_raw(self.raw_cache)

    def plot_raw(self, rows):
        key = self.raw_id.currentData()
        if key is None:
            return
        keys = {box.currentData() for _, items in self.panels for box, _ in items}
        fields = [(k, int(k[1]), int(k[3]) if len(k) > 2 else None) for k in keys if k]

        def samples():
            for seq, ns, ident, data, seg in rows:
                if key != ident:
                    continue
                values = {
                    k: None if i >= len(data) else data[i] if bit is None else (data[i] >> bit) & 1
                    for k, i, bit in fields
                }
                yield seq, ns, values, (seg, len(data))

        self.append({"rows": samples()})

    def append_raw(self, page):
        fresh = []
        for f in page["rows"]:
            if f["remote"]:
                continue
            ident = f"{'EXT' if f['extended'] else 'STD'}:{f['can_id']:03X}"
            if ident not in self.raw_names and len(self.raw_names) < 4096:
                self.raw_names.add(ident)
                self.raw_id.addItem(ident, ident)
            data = bytes.fromhex(f["data"]) if f["decode_status"] != "malformed" else b""
            fresh.append((f["seq"], f["ns"], ident, data, f["segment"]))
        if page.get("gap"):
            self.segment = None
            self.raw_cache.clear()
        self.raw_cache.extend(fresh)
        if fresh:
            while self.raw_cache and self.raw_cache[0][1] < fresh[-1][1] - 5_000_000_000:
                self.raw_cache.popleft()
        self.plot_raw(fresh)

    def append(self, page):
        if page.get("gap"):
            self.segment = None
        for seq, ns, values, segment in page["rows"]:
            if self.zero is None:
                self.zero = ns
            t = (ns - self.zero) * 1e-9
            if segment != self.segment:
                for d in self.series.values():
                    d.append((t, np.nan))
                self.segment = segment
            self.last_ns = ns
            for k, val in values.items():
                d = self.series[k]
                if d and t - d[-1][0] >= self.meta[k]["expiry_ms"] * 0.001:
                    d.append((t, np.nan))
                d.append((t, np.nan if val is None else val))
                while d[0][0] < t - 60:
                    d.popleft()

    def autoscale(self):
        for plot, _ in self.panels:
            plot.enableAutoRange()

    def render(self):
        if self.freeze.isChecked() or self.zero is None:
            return
        end = (self.last_ns - self.zero) * 1e-9
        for plot, items in self.panels:
            for box, curve in items:
                data = self.series.get(box.currentData())
                if data:
                    cutoff = end - float(self.span.currentText())
                    visible = list(
                        itertools.takewhile(lambda p, c=cutoff: p[0] >= c, reversed(data))
                    )
                    if not visible:
                        curve.clear()
                        continue
                    xy = np.asarray(visible[::-1])
                    curve.setData(xy[:, 0], xy[:, 1], connect="finite")
                else:
                    curve.clear()
        self.panels[0][0].setXRange(end - float(self.span.currentText()), max(0.01, end), padding=0)

    def export(self):
        path, _ = W.QFileDialog.getSaveFileName(self, "导出内存视窗", "window.csv", "CSV (*.csv)")
        if not path:
            return
        try:
            a, b = self.panels[0][0].viewRange()[0]
            if self.cursor.isChecked():
                a, b = sorted(m.value() for m in self.markers[0])
            with open(path, "x", encoding="utf-8-sig", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["source", "signal", "unit", "time_s", "value"])
                for _, items in self.panels:
                    for box, curve in items:
                        k = box.currentData()
                        if k and curve.xData is not None:
                            for t, y in zip(curve.xData, curve.yData):
                                if a <= t <= b:
                                    writer.writerow(
                                        [
                                            "view",
                                            k,
                                            self.meta[k]["unit"],
                                            t,
                                            y if np.isfinite(y) else "",
                                        ]
                                    )
        except OSError as e:
            W.QMessageBox.warning(self, "导出失败", str(e))
