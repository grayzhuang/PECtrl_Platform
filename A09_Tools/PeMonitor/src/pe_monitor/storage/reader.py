"""只读快照、全量原始导出和可选的归档解码。"""

import base64
import csv
import hashlib
import json
import sqlite3
from contextlib import ExitStack
from itertools import batched
from pathlib import Path

from ..analysis import Timeline, frame_type, matches, scan, select_ids
from ..checks import check_rows, make_rule
from ..config import MonitorError, profile_path
from ..core.monitor import Monitor
from ..protocol import Frame, Profile, classify, load_profile


class Capture:
    @classmethod
    def open(cls, path, view=None):
        return cls(path, view)

    def __init__(self, path, view=None):
        self.path = Path(path).resolve()
        self.db = sqlite3.connect(self.path.as_uri() + "?mode=ro", uri=True)
        try:
            self.db.execute("BEGIN")
            row = self.db.execute("SELECT metadata FROM session").fetchone()
            try:
                self.info = json.loads(row[0])
                self.version = self.info["schema_version"]
            except (KeyError, ValueError, TypeError) as exc:
                raise MonitorError("记录元数据不可读", 5) from exc
            if self.version not in (1, 2):
                raise MonitorError("未知记录格式", 5)
            # 写入中的库尽快释放读锁，分析只读取这一已提交前缀。
            if self.info.get("state") not in ("Complete", "Incomplete"):
                snapshot = sqlite3.connect("")
                try:
                    self.db.backup(snapshot)
                except Exception:
                    snapshot.close()
                    raise
                self.db.close()
                self.db = snapshot
            self.first_ns, self.last_ns = self.db.execute(
                "SELECT COALESCE((SELECT ns FROM frames ORDER BY seq LIMIT 1),0),"
                "COALESCE((SELECT ns FROM frames ORDER BY seq DESC LIMIT 1),0)"
            ).fetchone()
            self._integrity = None
            self.warning = None
            self.profile = self.resolve_view(view)
        except Exception:
            self.db.close()
            raise

    def resolve_view(self, view):
        if view == "raw":
            self.warning = "仅核验原始记录，未验证协议"
            return None
        if view is not None:
            try:
                return load_profile(profile_path(view))
            except (KeyError, TypeError, AttributeError, OSError, ValueError) as exc:
                raise MonitorError(f"所选协议无效 {exc}") from exc
        try:
            d = self.info if self.version == 1 else self.info["decoder"]
            if d is None and self.version == 2:
                return None
            if self.version == 2 and (
                d["type"] != "dbc"
                or hashlib.sha256(d["profile_text"].encode()).hexdigest() != d["profile_hash"]
            ):
                raise ValueError("配置摘要不一致")
            dbc = base64.b64decode(d["dbc_b64"], validate=True)
            if hashlib.sha256(dbc).hexdigest() != d["dbc_hash"]:
                raise ValueError("DBC 摘要不一致")
            return Profile(d["profile_text"], dbc)
        except MonitorError as exc:
            self.warning = str(exc) + "，已按 RAW 查看"
            return None
        except (KeyError, ValueError, TypeError, AttributeError) as exc:
            raise MonitorError(f"归档协议无效，可显式指定 --raw 查证 · {exc}", 5) from exc

    def close(self):
        self.db.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def bounds(self, start=0, end=None):
        if not 0 <= start < 1e10 or (end is not None and not start <= end < 1e10):
            raise MonitorError("时间范围无效")
        return self.first_ns + round(
            start * 1e9
        ), self.last_ns if end is None else self.first_ns + round(end * 1e9)

    def read_frames(self, start=0, end=None, from_seq=None, to_seq=None):
        if from_seq is not None or to_seq is not None:
            lo = 1 if from_seq is None else from_seq
            hi = 2**63 - 1 if to_seq is None else to_seq
            if (
                start
                or end is not None
                or type(lo) is not int
                or type(hi) is not int
                or not 1 <= lo <= hi < 2**63
            ):
                raise MonitorError("序号范围无效或与时间窗冲突")
            clause = "seq BETWEEN ? AND ?"
            limits = (lo, hi)
        else:
            clause = "ns BETWEEN ? AND ?"
            limits = self.bounds(start, end)
        for row in self.db.execute(
            "SELECT seq,ns,channel,can_id,data,dlc,extended,remote,timestamp,valid FROM frames WHERE "
            + clause
            + " ORDER BY seq",
            limits,
        ):
            yield Frame(*row)

    def iter_frames(self, can_id=None, frame=None, *, ids=None, **window):
        ids = select_ids(can_id, ids, frame)
        for f in self.read_frames(**window):
            if matches(f, ids, frame):
                yield f

    def integrity(self):
        if self._integrity is not None:
            return self._integrity
        meta = self.info
        n, lo, hi = self.db.execute("SELECT count(*),min(seq),max(seq) FROM frames").fetchone()
        a, b = meta.get("start_seq"), meta.get("end_seq")
        gap = None
        if n and a is not None and lo != a:
            gap = a
        elif n and hi - lo + 1 != n:
            gap = self.db.execute(
                "SELECT seq+1 FROM frames f WHERE seq<? AND NOT EXISTS "
                "(SELECT 1 FROM frames g WHERE g.seq=f.seq+1) ORDER BY seq LIMIT 1",
                (hi,),
            ).fetchone()[0]
        elif b is not None and (hi if n else (a or 1) - 1) != b:
            gap = hi + 1 if n else a
        complete = bool(
            meta.get("complete")
            and meta.get("state") == "Complete"
            and gap is None
            and a is not None
            and b is not None
            and n == meta.get("committed_frames") == b - a + 1
        )
        self._integrity = {
            "record_complete": complete,
            "frames_saved": n,
            "first_gap": gap,
            "record_first_seq": lo,
            "record_last_seq": hi,
        }
        return self._integrity

    def source_digest(self):
        """写入中的主文件可能仍在变化，不能对其宣称固定摘要。"""
        if self.info.get("state") not in ("Complete", "Incomplete"):
            return None
        with self.path.open("rb") as f:
            return hashlib.file_digest(f, "sha256").hexdigest()

    def provenance(self):
        dec = self.info.get("decoder") if self.version == 2 else self.info
        if not isinstance(dec, dict):
            dec = {}
        return dict(
            result_version=2,
            schema_version=self.version,
            source="recording",
            session_id=self.info.get("session_id"),
            record_id=self.info.get("record_id"),
            bitrate=self.info.get("bitrate"),
            profile=self.profile.name if self.profile else None,
            dbc_hash=self.profile.digest if self.profile else None,
            archived_dbc_hash=dec.get("dbc_hash"),
            warning=self.warning,
            tick_ns=self.info.get("tick_ns"),
            channel=self.info.get("channel"),
            mode=self.info.get("mode"),
            **self.integrity(),
        )

    def timed(self, **window):
        t = Timeline(self.info.get("tick_ns"))
        for f in self.read_frames(**window):
            t.advance(f)
            yield f, t

    def check(self, kind, *, can_id, frame, **options):
        """在同一只读快照内核验完整性与目标规则。"""
        spec = make_rule(kind, can_id, frame, **options)
        info = self.provenance()
        info.update(source="file", source_sha256=self.source_digest())
        window = dict(
            start_ns=self.info.get("start_ns"),
            end_ns=self.info.get("end_ns"),
            first_seq=info["record_first_seq"],
            through_seq=info["record_last_seq"],
            gap=info["first_gap"],
        )
        # 全记录判定按序号扫描，异常主机时标不能让中间帧落在查询范围外。
        return check_rows(spec, self.timed(from_seq=1), info, window)

    def discover(self, can_id=None, frame=None, *, ids=None, _inspect=False, **window):
        ids = select_ids(can_id, ids, frame)
        data = scan(self.timed(**window), ids, frame, _inspect)
        return {
            **self.provenance(),
            **data,
            "gap": self.integrity()["first_gap"] is not None,
        }

    def inspect(self, can_id=None, **kwargs):
        return self.discover(can_id, _inspect=True, **kwargs)

    def frame_rows(self, ids=None, frame=None, **window):
        ids = select_ids(None, ids, frame)
        for f, t in self.timed(**window):
            if matches(f, ids, frame):
                status, values = classify(f, self.profile)
                yield dict(
                    f.json(),
                    segment=t.segment,
                    time_source=t.source,
                    decode_status=status,
                    decoded=values,
                )

    def frames(self, ids=None, frame=None, **window):
        rows = []
        for row in self.frame_rows(ids, frame, **window):
            if len(rows) >= 26500:
                raise MonitorError("结果超过 26500 帧，请缩小范围、用 iter_frames 或 export 导出")
            rows.append(row)
        meta = self.provenance()
        first = window.get("from_seq")
        last = window.get("to_seq")
        truncated = bool(
            first is not None
            and (
                meta["record_first_seq"] is None
                or first < meta["record_first_seq"]
                or last is not None
                and last > meta["record_last_seq"]
            )
        )
        return dict(
            meta,
            rows=rows,
            first_seq=rows[0]["seq"] if rows else None,
            last_seq=rows[-1]["seq"] if rows else None,
            through_seq=last or meta["record_last_seq"],
            gap=meta["first_gap"] is not None,
            truncated=truncated,
        )

    def analyze(self):
        monitor = Monitor(self.profile, self.info.get("tick_ns"))
        for batch in batched(self.read_frames(), 512):
            monitor.update(batch)
        snap = monitor.snapshot(self.last_ns)
        return dict(
            self.provenance(),
            duration_s=(self.last_ns - self.first_ns) / 1e9,
            heartbeat=snap["heartbeat"],
            events=snap["events"],
            decode_counts=snap["decode_counts"],
            decoder_error=snap["decoder_error"],
            error=self.info.get("error"),
            **monitor.statistics(),
        )

    def export_csv(self, output, start=0, end=None):
        low, high = self.bounds(start, end)
        root = Path(output)
        root.mkdir(parents=True, exist_ok=False)
        files = {}
        count = 0
        profile = self.profile
        integrity = self.integrity()
        with ExitStack() as stack:

            def writer(name, header):
                w = csv.writer(
                    stack.enter_context((root / name).open("x", encoding="utf-8-sig", newline=""))
                )
                w.writerow(header)
                return w

            raw = writer(
                "frames.csv",
                [
                    "sequence",
                    "time_s",
                    "host_time_ns",
                    "channel",
                    "can_id",
                    "frame",
                    "extended",
                    "remote",
                    "dlc",
                    "data_length",
                    "raw_hex",
                    "device_timestamp",
                    "device_time_valid",
                    "tick_ns",
                    "time_source",
                    "segment",
                    "decode_status",
                ],
            )
            if profile:
                issues = writer(
                    "decode_issues.csv",
                    ["sequence", "can_id", "reason", "expected_dlc", "dlc"],
                )
            for f, t in self.timed(start=start, end=end):
                i = f.can_id
                status, values = classify(f, profile)
                sec = (f.ns - self.first_ns) / 1e9
                raw.writerow(
                    [
                        f.seq,
                        sec,
                        f.ns,
                        f.channel,
                        i,
                        frame_type(f),
                        int(f.extended),
                        int(f.remote),
                        f.dlc,
                        len(f.data),
                        f.data.hex(),
                        f.timestamp,
                        int(f.valid),
                        t.tick,
                        t.source,
                        t.segment,
                        status,
                    ]
                )
                count += 1
                if not profile:
                    continue
                if values is None:
                    expected = profile.messages[i].length if status == "length_mismatch" else None
                    issues.writerow([f.seq, i, status, expected, f.dlc])
                    continue
                if i not in files:
                    files[i] = writer(
                        f"can_{i:03X}.csv",
                        [
                            "time_s",
                            "sequence",
                            "host_time_ns",
                            "device_timestamp",
                            "device_time_valid",
                            "raw_hex",
                            *[
                                col
                                for k, _, _ in profile.fields[i].values()
                                for col in (
                                    k + " [" + profile.meta[k]["unit"] + "]",
                                    k + "_quality",
                                )
                            ],
                        ],
                    )
                files[i].writerow(
                    [
                        sec,
                        f.seq,
                        f.ns,
                        f.timestamp,
                        f.valid,
                        f.data.hex(),
                        *[
                            x
                            for k, _, _ in profile.fields[i].values()
                            for x in values.get(k, (None, "Inactive"))
                        ],
                    ]
                )
            events = writer("events.csv", ["sequence", "host_time_ns", "detail"])
            event_sql = "SELECT seq,ns,detail FROM events WHERE ns IS NOT NULL"
            params = ()
            if start or end is not None:
                event_sql += " AND ns BETWEEN ? AND ?"
                params = (low, high)
            events.writerows(self.db.execute(event_sql + " ORDER BY rowid", params))
            unlocated = self.db.execute(
                "SELECT seq,detail FROM events WHERE ns IS NULL ORDER BY rowid"
            ).fetchall()
            info = {
                k: v
                for k, v in self.info.items()
                if k not in ("profile_text", "dbc_b64", "decoder")
            }
            info.update(
                self.provenance(),
                complete=integrity["record_complete"],
                exported_frames=count,
                start_s=start,
                end_s=end,
                export_complete=True,
                unlocated_events=unlocated,
                source_file=self.path.name,
                source_sha256=self.source_digest(),
                source_type=self.info.get("source"),
                source_profile=self.info.get("profile"),
                source_complete_declared=self.info.get("complete"),
                window_covered=bool(
                    integrity["record_complete"] and low <= high <= self.last_ns and count
                ),
            )
            (root / "metadata.json").write_text(
                json.dumps(info, ensure_ascii=False, indent=2), "utf-8"
            )
        return dict(
            files=len(files),
            output=str(root),
            exported_frames=count,
            export_complete=True,
            window_covered=info["window_covered"],
            **integrity,
        )
