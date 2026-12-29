"""按录制计量接收源调用，在 SQLite 封存后才将冻结数据写入新文件。"""

import hashlib
import json
import platform
import time
from struct import Struct

from .. import __version__

CAPACITY = 65536
ROW = Struct("<7Q")
FIELDS = (
    "first_seq",
    "count",
    "enter_ns",
    "return_ns",
    "empty_calls",
    "empty_total_ns",
    "empty_max_ns",
)
FILENAME = "rx-trace.jsonl"


class RxTrace:
    """原接收线程独写，停止事件之后只有原录制线程可以消费缓冲区。"""

    def __init__(self):
        self.buffer = bytearray(CAPACITY * ROW.size)
        self.rows = self.omitted = 0
        self.first_omitted = None
        self.empty_calls = self.empty_total = self.empty_max = 0
        self.elapsed = None

    def begin(self, origin):
        self.origin = origin

    def observe(self, enter, returned, batch):
        if not batch:
            span = returned - enter
            self.empty_calls += 1
            self.empty_total += span
            self.empty_max = max(self.empty_max, span)
            return
        seq = batch[0].seq
        if self.rows < CAPACITY:
            ROW.pack_into(
                self.buffer,
                self.rows * ROW.size,
                seq,
                len(batch),
                enter - self.origin,
                returned - self.origin,
                self.empty_calls,
                self.empty_total,
                self.empty_max,
            )
            self.rows += 1
        else:
            if not self.omitted:
                self.first_omitted = seq
            self.omitted += 1
        self.empty_calls = self.empty_total = self.empty_max = 0

    def freeze(self, end):
        self.elapsed = end - self.origin

    def write(self, directory, meta, source_sha256):
        """在交接完成后发布完整前缀和覆盖范围，禁止覆盖原件。"""
        clock = time.get_clock_info("perf_counter")
        header = dict(
            kind="rx_trace",
            version=1,
            service_version=meta["version"],
            tool_version=__version__,
            python=platform.python_version(),
            session_id=meta["session_id"],
            record_id=meta["record_id"],
            start_seq=meta["start_seq"],
            end_seq=meta["end_seq"],
            source_sha256=source_sha256,
            capacity=CAPACITY,
            clock=dict(implementation=clock.implementation, resolution_s=clock.resolution),
        )
        tail = dict(
            kind="end",
            rows=self.rows,
            elapsed_ns=self.elapsed,
            omitted=self.omitted,
            first_omitted_seq=self.first_omitted,
            tail_empty_calls=self.empty_calls,
            tail_empty_total_ns=self.empty_total,
            tail_empty_max_ns=self.empty_max,
        )
        path = directory / FILENAME
        tmp = directory / (FILENAME + ".tmp")
        digest = hashlib.sha256()
        with tmp.open("xb") as stream:

            def emit(item):
                raw = (json.dumps(item, allow_nan=False, separators=(",", ":")) + "\n").encode()
                stream.write(raw)
                digest.update(raw)

            emit(header)
            for values in ROW.iter_unpack(memoryview(self.buffer)[: self.rows * ROW.size]):
                emit(dict(zip(FIELDS, values)))
            emit(tail)
        if path.exists():
            raise FileExistsError(FILENAME)
        tmp.rename(path)
        return dict(
            status="TRUNCATED" if self.omitted else "COMPLETE",
            sha256=digest.hexdigest(),
            rows=self.rows,
            omitted=self.omitted,
            first_omitted_seq=self.first_omitted,
        )
