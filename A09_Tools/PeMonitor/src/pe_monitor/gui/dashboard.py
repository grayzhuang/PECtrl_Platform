"""面板只消费同一份监控快照与历史，不在 UI 重解码。"""

import itertools

import numpy as np
import pyqtgraph as pg
from PySide6 import QtWidgets as W

QUALITY = {
    "Valid": "有效",
    "NotSeen": "未收到",
    "Invalid": "非法",
    "NotAvailable": "缺测",
    "Stale": "已过期",
    "Disconnected": "已断开",
    "Inactive": "未选中",
}


def formatted(m, v):
    x = v["value"]
    if x is None:
        return "—"
    if str(x) in m["choices"]:
        return m["choices"][str(x)].removeprefix("Device ")
    return f"{x:.6g}"


class Dashboard(W.QWidget):
    def __init__(self):
        super().__init__()
        self.root = W.QVBoxLayout(self)
        self.root.setSpacing(8)
        self.note = W.QLabel("等待会话   ·   可从左侧打开已保存的实验文件")
        self.note.setObjectName("hint")
        self.root.addWidget(self.note)
        self.body = W.QWidget()
        self.root.addWidget(self.body, 1)
        self.cards, self.trends = {}, []

    def configure(self, info):
        self.root.removeWidget(self.body)
        self.body.deleteLater()
        self.body = W.QWidget()
        self.root.addWidget(self.body, 1)
        self.cards, self.trends = {}, []
        if not info:
            self.note.setText("尚未接入数据源   ·   可从左侧打开已保存的实验文件")
            return
        meta = info["meta"]
        v = W.QVBoxLayout(self.body)
        v.setContentsMargins(0, 0, 0, 0)
        if info.get("raw"):
            self.raw_text = W.QLabel()
            self.raw_text.setWordWrap(True)
            self.raw_text.setStyleSheet("font-size:16px; padding:24px;")
            v.addWidget(self.raw_text)
            v.addStretch()
            return
        grid = W.QGridLayout()
        v.addLayout(grid)
        for i, k in enumerate(info["cards"]):
            frame = W.QFrame()
            frame.setObjectName("metric")
            layout = W.QVBoxLayout(frame)
            layout.setSpacing(1)
            title = W.QLabel(meta[k]["label"])
            title.setToolTip(meta[k]["name"])
            val = W.QLabel("—")
            age = W.QLabel("未收到")
            self.cards[k] = val, age
            for label in (title, val, age):
                layout.addWidget(label)
            grid.addWidget(frame, i // 4, i % 4)
        for group in info["trends"]:
            strip = W.QHBoxLayout()
            box = W.QVBoxLayout()
            strip.addLayout(box)
            graph = pg.PlotWidget(background="#0d1621")
            graph.setMinimumHeight(68)
            graph.setMouseEnabled(x=False, y=False)
            graph.hideButtons()
            graph.showGrid(x=True, y=True, alpha=0.22)
            graph.getAxis("left").setWidth(58)
            graph.setXRange(-10, 0, padding=0)
            strip.addWidget(graph, 1)
            v.addLayout(strip, 1)
            curves = []
            box.addStretch()
            for k, color in zip(group, ("#4aded3", "#ffbd6b")):
                label = W.QLabel(meta[k]["label"])
                label.setFixedWidth(170)
                label.setStyleSheet(f"color:{color};padding-left:4px")
                box.addWidget(label)
                curve = graph.plot(pen=pg.mkPen(color, width=1.5), connect="finite")
                curves.append((k, label, curve))
            self.trends.extend(curves)
            box.addStretch()
        if not self.trends:
            v.addStretch()

    def update_status(self, s, scope):
        if s.get("raw"):
            age = s.get("last_frame_ns")
            last = f"{(s['host_ns'] - age) / 1e6:.1f} ms 前" if age is not None else "未收到"
            self.note.setText("RAW  ·  未解析产品信号或故障")
            self.raw_text.setText(
                f"接收 {s['received']:,} 帧     {s.get('time_source', 'unknown')} 时标     报文类型 {s['id_count']}     最近一帧 {last}\n"
                f"处理队列缺失 {s.get('process_queue', {}).get('lost', 0)} 帧     已提交 {(s.get('record') or {}).get('committed_frames', 0)} 帧\n"
                "在 CAN 报文页按 ID 聚合或定位序号。在实时波形页选择 ID 和 B0～B7，B4.0 表示第五字节最低位。"
            )
            return
        hb = s["heartbeat"]
        age = hb["progress_age_ms"]
        progress = "未见" if age is None else f"{age:.0f} ms 前"
        msg = [
            f"心跳变化   {progress}",
            f"重复   {hb['repeated']}",
            f"不连续   {hb['discontinuities']}",
        ]
        if s.get("mirror_mismatch"):
            msg.append("两桥状态不一致")
        if s["last_fault_bits"]:
            msg.append("上次故障字   " + " / ".join(s["last_fault_bits"]))
        self.note.setText("     ·     ".join(msg))
        self.note.setWordWrap(True)
        for k, (value, quality) in self.cards.items():
            m = scope.meta[k]
            v = s["signals"][k]
            ok = v["quality"] == "Valid"
            color = "#eff6ff" if ok else "#859bb1"
            value.setText(formatted(m, v) + "  " + (m["unit"] if ok else ""))
            value.setStyleSheet(f"font-size:21px;font-weight:600;color:{color}")
            age = v["age_ms"]
            quality.setText(
                QUALITY[v["quality"]] + (f"   ·   {age:.0f} ms" if age is not None else "")
            )
            quality.setStyleSheet("color:#8ea5bd;font-size:12px")
        if scope.zero is None:
            return
        t = (s["host_ns"] - scope.zero) / 1e9
        for k, label, curve in self.trends:
            m = scope.meta[k]
            label.setText(m["label"] + "\n" + formatted(m, s["signals"][k]) + " " + m["unit"])
            points = list(
                itertools.takewhile(lambda p: p[0] >= t - 10, reversed(scope.series.get(k, ())))
            )
            if points:
                xy = np.asarray(points[::-1])
                curve.setData(xy[:, 0] - t, xy[:, 1], connect="finite")
            else:
                curve.clear()
