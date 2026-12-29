"""一次有时限的录制。服务拥有任务，前台只负责等待和核对原记录。"""

import sqlite3
import time
from pathlib import Path

from .checks import duration_ns
from .config import MonitorError
from .storage.reader import Capture


def capture_coverage(meta, duration):
    """实际起止和登记的定时截止点都须覆盖请求区间。"""
    start, end = meta.get("start_ns"), meta.get("end_ns")
    deadline = meta.get("deadline_ns")
    return (
        type(start) is int
        and type(end) is int
        and type(deadline) is int
        and type(meta.get("duration")) in (float, int)
        and meta["duration"] == duration
        and deadline == start + int(duration * 1e9)
        and end >= deadline
    )


def record_queue_lost(meta):
    """只投影本轮原库的已知丢帧数，缺失和无效值不作零处理。"""
    queue = meta.get("queue")
    lost = queue.get("lost") if isinstance(queue, dict) else None
    return lost if type(lost) is int and lost >= 0 else None


def verify_capture(path, task, state, duration, terminal):
    """同一封存库的提交范围、记录身份和录制区间必须同时成立。"""
    with Capture.open(path, view="raw") as source:
        meta = source.info
        expected = dict(
            session_id=task["session_id"],
            record_id=task["record_id"],
            channel=state["channel"],
            bitrate=state["bitrate"],
        )
        if any(meta.get(k) != v for k, v in expected.items()):
            raise MonitorError("文件与请求的记录或会话配置不一致", 8)
        integrity = source.integrity()
        start, end = meta.get("start_ns"), meta.get("end_ns")
        elapsed = end - start if type(start) is int and type(end) is int else None
        actual_deadline = meta.get("deadline_ns")
        info = dict(
            task,
            **integrity,
            record_state=meta.get("state"),
            record_queue_lost=record_queue_lost(meta),
            channel=state["channel"],
            bitrate=state["bitrate"],
            start_ns=start,
            end_ns=end,
            deadline_ns=actual_deadline,
            elapsed_ns=elapsed,
            empty=integrity["frames_saved"] == 0,
            source_sha256=source.source_digest(),
            metadata_error=(terminal or {}).get("metadata_error"),
            record_error=(terminal or {}).get("error") or meta.get("error"),
        )
        if not integrity["record_complete"] or (terminal and terminal["state"] == "Incomplete"):
            return dict(info, result="INCONCLUSIVE", reason="INCOMPLETE", exit_code=6)
        if not capture_coverage(meta, duration):
            return dict(info, result="INCONCLUSIVE", reason="DURATION_NOT_COVERED", exit_code=10)
        return dict(info, result="CAPTURED", reason="SEALED", exit_code=0)


def capture_record(
    client,
    session,
    output,
    duration,
    *,
    timeout=None,
    notes="",
    expected_service=None,
    rx_trace=False,
):
    span = duration_ns(duration)
    seconds = span / 1e9
    budget = duration_ns(timeout) if timeout is not None else span + 15000000000
    root = Path(output).resolve()
    path = root / "capture.sqlite"
    if not session or root.drive.startswith("\\\\") or len(notes) > 4096:
        raise MonitorError("请提供会话、本机新目录和有效的实验备注")
    if root.exists():
        raise MonitorError("输出目录已存在", 5)
    state = client.query("status", session=session)
    if expected_service is not None and client.service_id != expected_service:
        raise MonitorError("服务实例已更换", 8)
    if state["state"] != "Monitoring":
        raise MonitorError(state.get("error") or "采集会话未就绪", 3)
    task = dict(
        result_version=2,
        operation="capture",
        session_id=session,
        service_id=client.service_id,
        output=str(root),
        file=str(path),
        requested_ns=span,
    )
    deadline = time.monotonic_ns() + budget
    try:
        rec = client.query(
            "record.start",
            session=session,
            output=str(root),
            duration=seconds,
            origin="CLI",
            notes=notes,
            **({"rx_trace": True} if rx_trace else {}),
        )
        task.update(record_id=rec["record_id"], request_id=client.last_request_id)
        if Path(rec["output"]) != root:
            raise MonitorError("记录输出路径不一致", 8)
        while True:
            if client.service_id != task["service_id"]:
                raise MonitorError("服务实例已更换", 8)
            if rec.get("record_id") != task["record_id"]:
                # 新记录只能在旧写线程退出后开始。只认本任务自己的封存库。
                if not path.is_file():
                    raise MonitorError("原记录已被替换且文件不可用", 8)
                rec = None
                break
            task["record_state"] = rec["state"]
            if rec["state"] in ("Complete", "Incomplete"):
                break
            left = (deadline - time.monotonic_ns()) / 1e9
            if left <= 0:
                raise MonitorError(
                    "前台等待超时，请核对后台记录", 7, reason="RECORD_PENDING", unconfirmed=True
                )
            time.sleep(min(0.1, left))
            if time.monotonic_ns() >= deadline:
                continue
            rec = client.query("record.status", session=session)
        status = client.query("status", session=session)
        # 当前设备错误与原任务的文件完整性分别取证，后续任务不能替代原记录。
        failed = status["state"] in ("Error", "Closing")
        try:
            checked = verify_capture(path, task, state, seconds, rec)
        except (MonitorError, OSError, sqlite3.Error) as exc:
            if not failed:
                raise
            raise MonitorError(
                status.get("error") or "接收中断", 3, record_complete=None, record_error=str(exc)
            ) from exc
        if failed:
            raise MonitorError(
                status.get("error") or "接收中断",
                3,
                record_complete=checked["record_complete"],
                record_queue_lost=checked["record_queue_lost"],
                record_state=checked["record_state"],
                source_sha256=checked["source_sha256"],
            )
        if rx_trace and rec and rec.get("trace"):
            checked["trace"] = rec["trace"]
        return checked
    except MonitorError as exc:
        exc.details = {**task, **exc.details}
        raise
    except KeyboardInterrupt as exc:
        raise MonitorError("前台等待中断，定时任务由服务继续管理", 130, **task) from exc
    except (OSError, sqlite3.Error) as exc:
        raise MonitorError(str(exc), 5, **task) from exc
