"""写线程持有 SQLite，仅接收线程变更分发边界。"""

import base64
import hashlib
import json
import os
import sqlite3
import threading
import time
import uuid
from collections import deque
from datetime import UTC, datetime
from itertools import chain
from pathlib import Path

from .. import __version__


class BatchQueue:
    def __init__(self, capacity=26500):
        self.capacity = capacity
        self.items = deque()
        self.size = self.peak = self.lost = 0
        self.cv = threading.Condition()

    def put(self, batch):
        with self.cv:
            if self.size + len(batch) > self.capacity:
                self.lost += len(batch)
                return False
            self.items.append(batch)
            self.size += len(batch)
            self.peak = max(self.peak, self.size)
            self.cv.notify()
            return True

    def get(self, timeout=0.05):
        with self.cv:
            if not self.items:
                self.cv.wait(timeout)
            if not self.items:
                return ()
            batch = self.items.popleft()
            self.size -= len(batch)
            return batch

    def status(self):
        return {"pending": self.size, "peak": self.peak, "lost": self.lost}


class Recorder:
    def __init__(self, output, profile, info, duration=None, *, tx=None, rx_trace=False):
        self.tx = tx
        self.path = Path(output).resolve()
        self.info = dict(
            info,
            version=__version__,
            schema_version=2,
            profile=profile.name if profile else None,
            decoder={
                "type": "dbc",
                "name": profile.name,
                "profile_text": profile.text,
                "profile_hash": hashlib.sha256(profile.text.encode()).hexdigest(),
                "dbc_hash": profile.digest,
                "dbc_b64": base64.b64encode(profile.dbc).decode("ascii"),
            }
            if profile
            else None,
            created_utc=datetime.now(UTC).isoformat(),
        )
        self.id = uuid.uuid4().hex
        self.queue = BatchQueue()
        self.duration = duration
        self.ready, self.stop = threading.Event(), threading.Event()
        self.thread = threading.Thread(target=self._write, name="SQLite")
        self.state = "Starting"
        self.start_seq = self.end_seq = self.start_ns = self.end_ns = self.deadline = None
        self.committed = 0
        self.file_bytes = 0
        self.export_error = None
        self.diagnostics = []
        self.error = None
        self.trace = self.trace_result = None
        if rx_trace:
            from .rx_trace import RxTrace

            self.trace = RxTrace()
            self.info["rx_trace"] = True
        if tx:
            self.intent_ready = False
            self.tx_hash = hashlib.sha256()
            self.outcome_written = False
            # 申请期间观察端已能按序次查询，构造完整后才能发布记录引用。
            tx.rec = self

    def status(self):
        return {
            "record_id": self.id,
            "state": self.state,
            "output": str(self.path),
            "start_seq": self.start_seq,
            "end_seq": self.end_seq,
            "start_ns": self.start_ns,
            "end_ns": self.end_ns,
            "duration": self.duration,
            "committed_frames": self.committed,
            "queue": self.queue.status(),
            "error": self.error,
            "origin": self.info.get("origin"),
            "complete": self.state == "Complete",
            "empty": self.committed == 0,
            "notes": self.info.get("notes"),
            "file_bytes": self.file_bytes,
            "deadline_ns": self.deadline,
            "metadata_error": self.export_error,
            **({"trace": self.trace_result} if self.trace_result else {}),
        }

    def begin(self, seq, ns):
        if self.trace:
            self.trace.begin(time.perf_counter_ns())
        self.start_seq, self.start_ns = seq, ns
        self.deadline = ns + int(self.duration * 1e9) if self.duration else None
        self.state = "Recording"

    def finish(self, last, reason=None):
        if self.stop.is_set():
            return
        self.end_seq, self.end_ns = last, time.monotonic_ns()
        if self.trace and self.start_ns is not None:
            self.trace.freeze(time.perf_counter_ns())
        self.error = self.error or reason
        if self.state != "Incomplete":
            self.state = "Finalizing"
        self.stop.set()

    def write_tx_event(self, event):
        """只在记录线程追加发送证据，写入错误不能伪造已完成的发送记录。"""
        from ..tx import event_bytes

        raw = event_bytes(event)
        with (self.path / "tx.jsonl").open("xb" if event["event"] == "intent" else "ab") as f:
            f.write(raw)
            f.flush()
            os.fsync(f.fileno())
        self.tx_hash.update(raw)

    def _publish_outcome(self):
        if self.tx.outcome and not self.outcome_written and not self.tx.journal_error:
            try:
                self.write_tx_event(self.tx.outcome)
                self.outcome_written = True
            except OSError as exc:
                self.tx.journal_error = str(exc)
                self.tx.grant.closed = True

    def _write(self):
        db = None
        try:
            self.path.mkdir(parents=True, exist_ok=False)
            db = sqlite3.connect(self.path / "capture.sqlite")
            db.executescript("""
                CREATE TABLE session(metadata TEXT NOT NULL);
                CREATE TABLE frames(seq INTEGER PRIMARY KEY, ns INTEGER, channel INTEGER,
                  can_id INTEGER, data BLOB, dlc INTEGER, extended INTEGER, remote INTEGER,
                  timestamp INTEGER, valid INTEGER);
                CREATE TABLE events(seq INTEGER, ns INTEGER, detail TEXT);
            """)
            db.execute(
                "INSERT INTO session VALUES (?)",
                (json.dumps({**self.info, **self.status()}),),
            )
            db.commit()
            if self.tx:
                self.write_tx_event(self.tx.intent())
                self.intent_ready = True
            self.ready.set()
            next_commit = time.monotonic() + 0.2
            pending = 0
            while not self.stop.is_set() or self.queue.size:
                batch = self.queue.get()
                if self.tx:
                    self._publish_outcome()
                if batch:
                    if batch[0].seq != self.start_seq + self.committed + pending:
                        raise ValueError("记录序号不连续")
                    # 每批至多 512 帧，一条多行语句减少逐帧 SQLite 调用和线程切换。
                    # SQL 只拼接占位符。原始数据、时标及标志均经绑定参数写入。
                    values = ",".join(["(?,?,?,?,?,?,?,?,?,?)"] * len(batch))
                    db.execute(
                        "INSERT INTO frames VALUES " + values, tuple(chain.from_iterable(batch))
                    )
                    pending += len(batch)
                if pending and (pending >= 1024 or time.monotonic() >= next_commit):
                    db.commit()
                    self.file_bytes = (self.path / "capture.sqlite").stat().st_size
                    self.committed += pending
                    pending = 0
                    next_commit = time.monotonic() + 0.2
            db.commit()
            self.file_bytes = (self.path / "capture.sqlite").stat().st_size
            self.committed += pending
            if (
                self.start_seq is None
                or self.end_seq - self.start_seq + 1 != self.committed
                or self.queue.lost
            ):
                self.error = self.error or "记录范围不完整"
            final = "Incomplete" if self.error else "Complete"
            if self.tx:
                self._publish_outcome()
                if self.outcome_written:
                    self.info["tx_digest"] = self.tx_hash.hexdigest()
            result = {
                **self.info,
                **self.status(),
                "state": final,
                "complete": not self.error,
            }
            db.executemany(
                "INSERT INTO events VALUES (?,?,?)",
                [
                    (
                        None,
                        self.info.get("host_origin_ns"),
                        "来源 " + self.info.get("source", "unknown"),
                    ),
                    (self.start_seq, self.start_ns, "记录开始"),
                    *self.diagnostics,
                    (self.end_seq, self.end_ns, self.error or "记录结束"),
                ],
            )
            db.execute("UPDATE session SET metadata=?", (json.dumps(result),))
            db.commit()
            if self.trace and not self.error:
                # 先关闭原库再计算摘要。旁证写失败不撤销原始记录的封存事实。
                db.close()
                db = None
                try:
                    with (self.path / "capture.sqlite").open("rb") as stream:
                        digest = hashlib.file_digest(stream, "sha256").hexdigest()
                    self.trace_result = self.trace.write(self.path, result, digest)
                except (OSError, ValueError, TypeError, OverflowError) as exc:
                    self.trace_result = dict(status="WRITE_ERROR", error=str(exc))
                result["trace"] = self.trace_result
                self.trace = None
            self.state = final
            if self.tx:
                db.close()
                db = None
                if self.error or not self.outcome_written:
                    self.tx.grant.closed = True
                if self.outcome_written:
                    try:
                        with (self.path / "capture.sqlite").open("rb") as stream:
                            digest = hashlib.file_digest(stream, "sha256").hexdigest()
                        self.write_tx_event(
                            self.tx.event(
                                "seal",
                                state=final,
                                source_sha256=digest,
                                start_seq=self.start_seq,
                                end_seq=self.end_seq,
                            )
                        )
                        self.tx.journal_complete = True
                    except OSError as exc:
                        self.tx.journal_error = str(exc)
                        self.tx.grant.closed = True
            try:
                (self.path / "metadata.json").write_text(
                    json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
                )
            except OSError as exc:
                # 辅助文件失败不改变已经提交的数据库终态。
                self.export_error = str(exc)
        except (OSError, sqlite3.Error, ValueError, TypeError, OverflowError) as exc:
            self.error = str(exc)
            self.state = "Incomplete"
            if self.tx:
                self.tx.grant.closed = True
        finally:
            if db is not None:
                db.close()
            self.ready.set()
