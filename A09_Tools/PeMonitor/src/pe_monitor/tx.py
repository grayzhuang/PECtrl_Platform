"""单帧实验的动作快照、纯字节构造及封存证据判定。"""

import hashlib
import json
import re
from dataclasses import dataclass
from pathlib import Path

from . import __version__
from .config import MonitorError
from .hardware.zlg_vci import BIT_TIMING
from .storage.reader import Capture

MS = 1_000_000
PRE = 100 * MS
GATE = 1000 * MS
POST = 50 * MS
RECORD = 2000 * MS
TTL = 60_000 * MS


def _object(pairs):
    obj = dict(pairs)
    if len(pairs) != len(obj):
        raise ValueError("重复的 JSON 字段")
    return obj


def _parse(text):
    def invalid(_):
        raise ValueError("无效数值")

    return json.loads(text, object_pairs_hook=_object, parse_constant=invalid)


def _keys(obj, *fields):
    if type(obj) is not dict or obj.keys() != set(fields):
        raise MonitorError("字段必须为 " + ", ".join(fields))


def integer(n, lo, hi):
    if type(n) is not int or not lo <= n <= hi:
        raise MonitorError(f"需要 {lo}～{hi} 的整数")
    return n


def _octets(value, maximum):
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-fA-F]{2}( [0-9a-fA-F]{2})*", value):
        raise MonitorError("每个字节用两位十六进制，单空格分隔")
    raw = bytes.fromhex(value)
    if len(raw) > maximum:
        raise MonitorError("字节数超出模板范围")
    return raw


@dataclass(frozen=True, slots=True)
class Action:
    text: str
    digest: str
    name: str
    kind: str
    index: int
    channel: int
    bitrate: int
    tx_id: int
    payload: bytes
    rx_id: int | None = None
    prefix: bytes = b""
    ok: int | None = None
    window: int = 0

    def preview(self):
        data = self.payload.hex(" ").upper() + (" TT TT TT TT" if self.kind == "echo" else "")
        return dict(
            action=self.name,
            digest=self.digest,
            kind=self.kind,
            frame="std-data",
            index=self.index,
            channel=self.channel,
            bitrate=self.bitrate,
            id=self.tx_id,
            dlc=len(data.split()),
            data=data,
            response=(
                dict(
                    id=self.rx_id,
                    prefix=self.prefix.hex(" ").upper(),
                    dlc=len(self.prefix) + 5,
                    ok=self.ok,
                    timeout_ms=self.window // MS,
                )
                if self.kind == "echo"
                else None
            ),
            record_ms=RECORD // MS,
            pre_ms=PRE // MS,
            gate_ms=GATE // MS,
            post_ms=POST // MS,
            notice="无应答判据" if self.kind == "fixed" else "TT 由服务在每轮生成",
        )


def _action(raw):
    if len(raw) > 4096:
        raise MonitorError("动作文件超过 4 KiB")
    try:
        text = raw.decode("utf-8")
        obj = _parse(text)
    except (ValueError, RecursionError) as exc:
        raise MonitorError("动作 JSON 无效") from exc
    echo = isinstance(obj, dict) and obj.get("kind") == "echo"
    _keys(obj, "schema", "action", "kind", "device", "request", *(["response"] if echo else []))
    integer(obj["schema"], 1, 1)
    name = obj["action"]
    if not isinstance(name, str) or not name.strip() or obj["kind"] not in ("echo", "fixed"):
        raise MonitorError("动作名称或类型无效")
    name.encode("utf-8")
    dev, q = obj["device"], obj["request"]
    _keys(dev, "index", "channel", "bitrate")
    rate = dev["bitrate"]
    if type(rate) is not int or rate not in BIT_TIMING:
        raise MonitorError("速率无效")
    field = "prefix" if echo else "data"
    _keys(q, "id", field)
    args = (
        text,
        hashlib.sha256(raw).hexdigest(),
        name,
        obj["kind"],
        integer(dev["index"], 0, 255),
        integer(dev["channel"], 0, 1),
        rate,
        integer(q["id"], 0, 2047),
        _octets(q[field], 4 if echo else 8),
    )
    if not echo:
        return Action(*args)
    r = obj["response"]
    _keys(r, "id", "prefix", "ok", "timeout_ms")
    if r["id"] == q["id"]:
        raise MonitorError("请求与应答 ID 应不同")
    return Action(
        *args,
        integer(r["id"], 0, 2047),
        _octets(r["prefix"], 3),
        integer(r["ok"], 0, 255),
        integer(r["timeout_ms"], 20, 500) * MS,
    )


def load_action(path, expected=None):
    file = Path(path).resolve()
    if file.drive.startswith("\\\\"):
        raise MonitorError("请使用本地动作文件")
    with file.open("rb") as stream:
        action = _action(stream.read(4097))
    if expected is not None and action.digest != expected:
        raise MonitorError("动作文件与已审核摘要不一致", 8)
    return action


def build_request(action, tag):
    if not isinstance(tag, bytes) or len(tag) != (4 if action.kind == "echo" else 0):
        raise MonitorError("请求标识长度错误")
    return action.payload + tag


def verdict(reason, code, **info):
    result = "INCONCLUSIVE" if code in (6, 10) else "FAIL" if code == 9 else "ERROR"
    if code == 0:
        result = "SUBMITTED" if reason == "DRIVER_ACCEPTED" else "PASS"
    return dict(info, result=result, reason=reason, exit_code=code)


def match_response(action, tag, rows, before, call_ns, return_ns):
    """扫描整份原始记录，候选只保留首条和首个冲突。延时为主机观测值。"""
    counts = dict(
        scanned=0,
        other_channel=0,
        other_id=0,
        extended=0,
        remote=0,
        other_prefix=0,
        other_tag=0,
        malformed=0,
        matched=0,
    )
    first = issue = None
    prev = None
    end = call_ns + action.window
    data = dict(counts=counts, rx=None)
    for f in rows:
        counts["scanned"] += 1
        if type(f.ns) is not int or (prev is not None and f.ns < prev):
            return verdict("INVALID_TIME", 10, seq=f.seq, **data)
        prev = f.ns
        if f.channel != action.channel:
            counts["other_channel"] += 1
            continue
        if f.can_id != action.rx_id:
            counts["other_id"] += 1
            continue
        if f.extended or f.remote:
            counts["extended" if f.extended else "remote"] += 1
            continue
        if not isinstance(f.data, bytes) or f.dlc != len(f.data) or f.dlc > 8:
            counts["malformed"] += 1
            issue = issue or ("MALFORMED_FRAME", f.seq)
            continue
        if not f.data.startswith(action.prefix):
            counts["other_prefix"] += 1
            continue
        payload = f.data[len(action.prefix) :]
        if len(payload) < 4:
            counts["malformed"] += 1
            issue = issue or ("TAG_UNREADABLE", f.seq)
            continue
        if payload[:4] != tag:
            counts["other_tag"] += 1
            continue
        counts["matched"] += 1
        if first is not None or f.seq <= before or f.ns < call_ns:
            issue = issue or ("TAG_CONFLICT", f.seq)
        if first is None:
            first = f
            data["rx"] = dict(
                seq=f.seq,
                host_ns=f.ns,
                id=f.can_id,
                data=f.data.hex(" ").upper(),
                observed_delay_ns=f.ns - call_ns,
            )
        elif "second_seq" not in data:
            data["second_seq"] = f.seq
    if issue:
        return verdict(issue[0], 10, seq=issue[1], **data)
    if return_ns > end:
        return verdict("DRIVER_OVERRAN_WINDOW", 10, **data)
    if first is None:
        return verdict("NO_RESPONSE_IN_WINDOW", 9, **data)
    if first.ns > end:
        return verdict("RESPONSE_LATE", 9, **data)
    if first.dlc != len(action.prefix) + 5:
        return verdict("RESPONSE_LENGTH", 9, **data)
    if first.data[-1] != action.ok:
        return verdict("RESPONSE_STATUS", 9, **data)
    return verdict("RESPONSE_MATCHED", 0, **data)


def event_bytes(event):
    return (
        json.dumps(event, allow_nan=False, separators=(",", ":"), sort_keys=True) + "\n"
    ).encode()


def verify_tx(directory):
    """从封存库与原始日志重算，绝不读取已有结论。"""
    root = Path(directory).resolve() / "record"
    info = dict(
        operation="tx.verify",
        result_version=2,
        tx_schema=1,
        tool_version=__version__,
        file=str(root / "capture.sqlite"),
        journal_complete=False,
        physical_state="UNKNOWN",
    )
    if root.drive.startswith("\\\\"):
        raise MonitorError("需要本机实验目录")
    journal = root / "tx.jsonl"
    info.update(journal=str(journal), metadata_present=(root / "metadata.json").is_file())
    if not journal.exists():
        return verdict("MISSING_TX_EVIDENCE", 6, **info)
    try:
        with journal.open("rb") as file:
            raw = file.read(65537)
        if len(raw) > 65536:
            raise ValueError
        events = [_parse(x) for x in raw.decode("utf-8").splitlines()]
        if len(events) != 3:
            if len(events) == 2 and events[1].get("event") == "outcome":
                info["unsealed_outcome"] = events[1]
            return verdict("INCOMPLETE_JOURNAL", 6, **info)
        intent, tx, seal = events
        if [x["event"] for x in events] != ["intent", "outcome", "seal"]:
            raise ValueError
        if any(type(x["tx_schema"]) is not int or x["tx_schema"] != 1 for x in events):
            raise ValueError
        for k in ("record_id", "session_id", "task_id", "service_id"):
            if (
                not isinstance(intent[k], str)
                or not intent[k]
                or any(x[k] != intent[k] for x in events)
            ):
                raise ValueError
            info[k] = intent[k]
        a = _action(intent["spec"].encode("utf-8"))
        tag = bytes.fromhex(intent["tag"])
        if (
            a.digest != intent["digest"]
            or intent["id"] != a.tx_id
            or intent["data"] != build_request(a, tag).hex(" ").upper()
        ):
            raise ValueError
        slot = integer(intent["slot"], 1, 16)
        info.update(
            action=a.name,
            digest=a.digest,
            kind=a.kind,
            slot=slot,
            tag=intent["tag"],
            source=intent["source"],
            device=a.preview(),
            tx={**tx, "id": a.tx_id, "data": intent["data"]},
        )
        key = root / "capture.sqlite"
        with Capture.open(key, view="raw") as db:
            m = db.info
            info.update(
                db.integrity(),
                source_sha256=db.source_digest(),
                service_version=m["version"],
                start_ns=m["start_ns"],
                end_ns=m["end_ns"],
            )
            if (
                m["record_id"] != info["record_id"]
                or m["session_id"] != info["session_id"]
                or m["channel"] != a.channel
                or m["bitrate"] != a.bitrate
                or m["index"] != a.index
                or m["mode"] != "normal"
                or m["source"] != intent["source"]
                or m.get("tx_digest")
                != hashlib.sha256(event_bytes(intent) + event_bytes(tx)).hexdigest()
                or info["source_sha256"] != seal["source_sha256"]
                or m["state"] != seal["state"]
                or any(m[k] != seal[k] for k in ("start_seq", "end_seq"))
            ):
                return verdict("EVIDENCE_MISMATCH", 6, **info)
            info["journal_complete"] = True
            if tx["called"] is True and (tx["driver_return"] != 1 or tx.get("error")):
                return verdict("DRIVER_ERROR", 3, **info)
            if not info["record_complete"]:
                return verdict("INCOMPLETE_RX", 6, **info)
            if tx["called"] is False:
                return (
                    verdict(tx["reason"], tx["code"], **info)
                    if tx["code"] in (3, 5, 8)
                    else verdict("INVALID_OUTCOME", 6, **info)
                )
            if tx["called"] is not True or tx["calls"] != 1 or type(tx["driver_return"]) is not int:
                raise ValueError
            start, end = info["start_ns"], info["end_ns"]
            t0, t1, before = tx["call_ns"], tx["return_ns"], tx["rx_before_seq"]
            if (
                not all(type(x) is int for x in (start, end, t0, t1, before))
                or not start + PRE <= t0 < min(start + GATE, intent["expires_ns"])
                or not t0 <= t1 <= end
                or not m["start_seq"] - 1 <= before <= m["end_seq"]
                or m["deadline_ns"] != start + RECORD
                or end < max(start + RECORD, t0 + a.window + POST)
            ):
                return verdict("INSUFFICIENT_COVERAGE", 10, **info)
            if not start + PRE <= tx["queued_ns"] <= t0:
                return verdict("INVALID_TIME", 10, **info)
            info.update(
                queue_ns=t0 - tx["queued_ns"], driver_ns=t1 - t0, physical_state="UNVERIFIED"
            )
            if a.kind == "fixed":
                return verdict("DRIVER_ACCEPTED", 0, **info)
            reply = match_response(a, tag, db.read_frames(from_seq=1), before, t0, t1)
            return {**info, **reply}
    except (ValueError, AttributeError, KeyError, TypeError, RecursionError, MonitorError) as err:
        if isinstance(err, MonitorError) and err.code == 5:
            raise
        return verdict("INVALID_TX_EVIDENCE", 6, **info)
