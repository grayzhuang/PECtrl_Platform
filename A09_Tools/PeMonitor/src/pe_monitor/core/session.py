"""管理请求由服务串行处理，接收线程独占设备和批次边界。"""

import threading
import time
import uuid
from datetime import UTC, datetime

from ..config import MonitorError
from ..storage.recorder import BatchQueue, Recorder
from .monitor import Monitor


class Session:
    def __init__(self, profile, source, options, grant=None):
        self.grant = grant
        self.id = uuid.uuid4().hex
        self.profile, self.source, self.options = profile, source, options
        self.monitor = Monitor(profile)
        self.queue = BatchQueue()
        self.ready, self.stop, self.done = (threading.Event() for _ in range(3))
        self.rx = threading.Thread(target=self.receive_loop, name="CAN")
        self.process = threading.Thread(target=self.process_loop, name="Decode")
        self.boundary = threading.Lock()
        self.rec = self.error = self.close_error = None
        self.stopping = False
        self.received = 0
        self.state = "Opening"
        self.info = dict(
            options,
            session_id=self.id,
            source="device",
            utc=datetime.now(UTC).isoformat(),
            host_origin_ns=time.monotonic_ns(),
        )

    def connect(self):
        self.process.start()
        self.rx.start()
        if not self.ready.wait(5):
            self.stop.set()
            raise MonitorError("设备打开超时，正在清理", 3)
        if self.error:
            raise MonitorError(self.error, 3)

    def disconnect(self):
        if self.record_active():
            raise MonitorError("请先结束活动记录", 8)
        self.stop.set()
        self.rx.join(5)
        self.process.join(5)
        if self.rx.is_alive() or self.process.is_alive():
            raise MonitorError("尚未完成关闭", 8)
        if self.close_error:
            raise MonitorError(self.close_error, 3)

    def record_active(self):
        # 即使写线程异常退出，也不能在设备线程提交或收尾期间替换当前任务。
        r = self.rec
        return r is not None and (
            r.thread.is_alive() or (r.tx is not None and r.tx.stage != "FINALIZING")
        )

    def start_record(
        self, output, duration=None, origin="CLI", notes="", *, tx=None, rx_trace=False
    ):
        if self.state != "Monitoring" or self.record_active():
            raise MonitorError("当前不可开始新记录", 8)
        if duration is not None and not 0 < duration < 1e8:
            raise MonitorError("记录时长无效")
        try:
            rec = Recorder(
                output,
                self.profile,
                dict(self.info, origin=origin, notes=notes),
                duration,
                tx=tx,
                rx_trace=rx_trace,
            )
        except MemoryError as exc:
            raise MonitorError("无法为录制分配内存", 5) from exc
        rec.thread.start()
        if not rec.ready.wait(5):
            rec.finish(self.received, "建库超时")
            raise MonitorError("建库超时", 5)
        if rec.error:
            raise MonitorError(rec.error, 5)
        with self.boundary:
            if self.done.is_set():
                rec.finish(self.received, "设备已断开")
                raise MonitorError("已断开", 3)
            self.rec = rec
        return rec.status()

    def stop_record(self, record_id):
        with self.boundary:
            if not self.rec or self.rec.id != record_id:
                raise MonitorError("记录编号已失效", 8)
            if self.rec.tx and self.record_active():
                raise MonitorError("实验记录由发送任务管理", 8)
            if self.rec.state in ("Recording", "Starting"):
                self.stopping = True
        return self.rec.status()

    def receive_loop(self):
        try:
            self.info.update(
                self.source.open(
                    **{
                        k: self.options[k]
                        for k in ("channel", "mode", "index", "bitrate")
                        if k in self.options
                    },
                    **({"action": self.grant.action} if self.grant else {}),
                )
            )
            self.monitor.tick_ns = self.info.get("tick_ns")
            self.state = "Monitoring"
            if self.grant:
                self.grant.open()
            self.ready.set()
            while not self.stop.is_set():
                attempt = None
                with self.boundary:
                    r = self.rec
                    now = time.monotonic_ns()
                    if r and r.state in ("Incomplete", "Complete"):
                        self.stopping = False
                    if r and r.state == "Starting":
                        r.begin(self.received + 1, now)
                    if r and r.tx and r.tx.stage != "FINALIZING":
                        attempt = r.tx.step(self, now)
                    if r and (self.stopping or (r.deadline and now >= r.deadline)):
                        r.finish(self.received)
                        self.stopping = False
                if attempt:
                    r.tx.invoke(self, *attempt)
                    continue
                trace = r.trace if r and r.state == "Recording" else None
                if trace:
                    enter = time.perf_counter_ns()
                batch = self.source.receive(self.received + 1)
                if trace:
                    trace.observe(enter, time.perf_counter_ns(), batch)
                if batch:
                    self.received += len(batch)
                    if r and r.state == "Recording" and not r.queue.put(batch):
                        if r.tx:
                            with self.boundary:
                                r.tx.abort("RECORD_ERROR", 5)
                        r.finish(self.received, "记录队列溢出")
                    if not self.queue.put(batch) and r and r.state == "Recording":
                        if r.diagnostics and r.diagnostics[-1][0] + 1 == batch[0].seq:
                            _, start, _ = r.diagnostics[-1]
                            r.diagnostics[-1] = (
                                self.received,
                                start,
                                "处理队列连续缺口，原始记录独立",
                            )
                        else:
                            r.diagnostics.append(
                                (
                                    self.received,
                                    batch[0].ns,
                                    "处理队列缺口，原始记录独立",
                                )
                            )
        except Exception as exc:  # noqa: BLE001  线程边界必须上报终态，不能让客户端继续相信旧数据。
            self.error = str(exc)
        finally:
            self.state = "Closing"
            with self.boundary:
                self.done.set()
                if self.grant:
                    self.grant.closed = True
                if self.rec and self.rec.tx:
                    self.rec.tx.abort("DEVICE_ERROR", 3)
                if self.rec and self.rec.state in ("Starting", "Recording"):
                    self.rec.finish(self.received, self.error or "采集中断")
            try:
                self.source.close()
            except Exception as exc:  # noqa: BLE001  线程边界必须上报终态，不能让客户端继续相信旧数据。
                self.close_error = f"设备关闭未确认，禁止重新打开 · {exc}"
                self.error = self.close_error
            self.state = "Error" if self.error else "Idle"
            self.ready.set()

    def process_loop(self):
        try:
            while not self.done.is_set() or self.queue.size:
                batch = self.queue.get()
                if batch:
                    self.monitor.update(batch)
        except Exception as exc:  # noqa: BLE001  线程边界必须上报终态，不能让客户端继续相信旧数据。
            self.error = str(exc)
            self.stop.set()

    def status(self):
        return dict(
            self.info,
            state=self.state,
            error=self.error,
            received=self.received,
            process_queue=self.queue.status(),
            record=self.rec.status() if self.rec else None,
            tx=self.grant.summary() if self.grant else None,
            **self.monitor.snapshot(disconnected=self.state != "Monitoring"),
        )
