"""只读打开实验文件，使用记录内的协议快照。"""

import base64
import csv
import json
import sqlite3
from contextlib import ExitStack
from pathlib import Path

from ..core.monitor import Monitor
from ..protocol import Frame, Profile


class Capture:
    def __init__(self, path):
        self.path = Path(path).resolve()
        self.db = sqlite3.connect(self.path.as_uri() + "?mode=ro", uri=True)
        try:
            self.info = json.loads(self.db.execute("SELECT metadata FROM session").fetchone()[0])
            self.profile = Profile(self.info["profile_text"], base64.b64decode(self.info["dbc_b64"]))
            if self.profile.digest != self.info["dbc_hash"]:
                raise ValueError("归档的协议摘要不一致")
            self.first_ns = self.db.execute("SELECT ns FROM frames ORDER BY seq LIMIT 1").fetchone()
            self.first_ns = self.first_ns[0] if self.first_ns else 0
            self.last_ns = self.db.execute("SELECT ns FROM frames ORDER BY seq DESC LIMIT 1").fetchone()
            self.last_ns = self.last_ns[0] if self.last_ns else 0
        except Exception:
            self.db.close()
            raise

    def close(self):
        self.db.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def read_frames(self, start=0, end=None):
        stop = self.last_ns if end is None else self.first_ns + round(end * 1e9)
        for row in self.db.execute(
            "SELECT * FROM frames WHERE ns BETWEEN ? AND ? ORDER BY seq",
            (self.first_ns + round(start * 1e9), stop),
        ):
            yield Frame(*row)

    def analyze(self):
        from itertools import batched

        monitor = Monitor(self.profile, self.info.get("tick_ns"))
        count = 0
        contiguous = True
        start = self.info.get("start_seq")
        for batch in batched(self.read_frames(), 512):
            for f in batch:
                if start is None or f.seq != start + count:
                    contiguous = False
                count += 1
            monitor.update(batch)
        snapshot = monitor.snapshot(self.last_ns)
        return dict(
            schema_version=1,
            source="recording",
            profile=self.profile.name,
            session_id=self.info.get("session_id"),
            duration_s=(self.last_ns - self.first_ns) / 1e9,
            record_complete=bool(
                self.info["complete"]
                and start is not None
                and contiguous
                and count == self.info["committed_frames"]
                and start + count - 1 == self.info["end_seq"]
            ),
            frames_saved=count,
            heartbeat=snapshot["heartbeat"],
            events=snapshot["events"],
            error=self.info.get("error"),
            **monitor.statistics(),
        )

    def export_csv(self, output, start=0, end=None):
        if not 0 <= start < 1e10 or (end is not None and not start <= end < 1e10):
            raise ValueError("时间范围无效")
        root = Path(output)
        root.mkdir(parents=True, exist_ok=True)
        files = {}
        with ExitStack() as stack:

            def writer(name):
                return csv.writer(
                    stack.enter_context((root / name).open("x", encoding="utf-8-sig", newline=""))
                )

            for f in self.read_frames(start, end):
                i = f.can_id
                values = self.profile.decode(f)
                if values is None:
                    continue
                if i not in files:
                    out = files[i] = writer(f"can_{i:03X}.csv")
                    out.writerow(
                        [
                            "time_s",
                            "sequence",
                            "host_time_ns",
                            "device_timestamp",
                            "device_time_valid",
                            "raw_hex",
                            *[
                                col
                                for k, _, _ in self.profile.fields[i].values()
                                for col in (
                                    k + " [" + self.profile.meta[k]["unit"] + "]",
                                    k + "_quality",
                                )
                            ],
                        ]
                    )
                files[i].writerow(
                    [
                        (f.ns - self.first_ns) / 1e9,
                        f.seq,
                        f.ns,
                        f.timestamp,
                        f.valid,
                        f.data.hex(),
                        *[
                            x
                            for k, _, _ in self.profile.fields[i].values()
                            for x in values.get(k, (None, "Inactive"))
                        ],
                    ]
                )
            events = writer("events.csv")
            events.writerow(["sequence", "host_time_ns", "detail"])
            events.writerows(self.db.execute("SELECT * FROM events ORDER BY rowid"))
            with (root / "metadata.json").open("x", encoding="utf-8") as output_file:
                json.dump(
                    {k: v for k, v in self.info.items() if k != "dbc_b64"},
                    output_file,
                    ensure_ascii=False,
                    indent=2,
                )
        return {"files": len(files), "output": str(root), "record_complete": self.info["complete"]}
