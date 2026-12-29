"""一个新会话的发送额度与有界任务。设备调用始终由原接收线程执行。"""

import secrets
import time
import uuid
from pathlib import Path

from ..config import MonitorError
from ..tx import GATE, PRE, TTL, RECORD, build_request, integer


class Grant:
    """只在显式开通的会话存活。管理入口串行分配，提交与撤销共用会话边界锁。"""

    def __init__(self, action, limit, service_id):
        self.action = action
        self.limit = integer(limit, 1, 16)
        self.service_id = service_id
        self.expires = 0
        self.closed = False
        self.jobs = {}

    def open(self):
        self.expires = time.monotonic_ns() + TTL

    def summary(self):
        remaining = self.limit - len(self.jobs)
        enabled = not self.closed and remaining > 0 and time.monotonic_ns() + GATE <= self.expires
        return dict(
            enabled=enabled,
            remaining=remaining if enabled else 0,
            next_slot=len(self.jobs) + 1,
            digest=self.action.digest,
            expires_ns=self.expires,
            action=self.action.name,
        )

    def prepare(self, s, slot, digest, output):
        if s.record_active() or s.state != "Monitoring":
            raise MonitorError("会话不可用或正在录制", 8)
        path = Path(output).resolve()
        if not Path(output).is_absolute() or path.drive.startswith("\\") or not path.is_dir():
            raise MonitorError("需要已独占创建的本机实验目录", 5)
        if (path / "record").exists():
            raise MonitorError("记录目录已占用", 5)
        with s.boundary:
            if (
                integer(slot, 1, 16) != len(self.jobs) + 1
                or digest != self.action.digest
                or not self.summary()["enabled"]
                or s.stop.is_set()
            ):
                raise MonitorError("动作、轮次或期限冲突", 8)
            task = TxTask(self, slot, s.id)
            self.jobs[slot] = task
        try:
            s.start_record(path / "record", duration=RECORD / 1e9, origin="TX", tx=task)
        except Exception as exc:
            with s.boundary:
                # 建库超时也必须保留仍在收尾的写线程，直至它释放记录。
                if task.rec is not None and task.rec.thread.is_alive():
                    s.rec = task.rec
                if s.done.is_set() or s.error or getattr(exc, "code", None) == 3:
                    task.abort("DEVICE_ERROR", 3)
                    raise MonitorError(s.error or "设备已断开", 3) from exc
                task.abort("PREPARE_FAILED", 5)
            raise
        with s.boundary:
            return dict(task.status(), ticket=task.ticket)

    def find(self, slot, task=None):
        job = self.jobs.get(integer(slot, 1, 16))
        if job is None or (task is not None and task != job.id):
            raise MonitorError("轮次或任务不匹配", 8)
        return job


class TxTask:
    def __init__(self, grant, slot, session):
        self.id = uuid.uuid4().hex
        self.session = session
        self.grant = grant
        self.slot = slot
        self.ticket = secrets.token_hex(24)
        self.stage = "PREPARING"
        self.rec = None
        self.queued = None
        self.outcome = None
        self.journal_complete = False
        self.journal_error = None
        self.action = grant.action
        self.tag = b""
        if self.action.kind == "echo":
            used = {task.tag for task in grant.jobs.values()}
            while self.tag in used or not self.tag:
                self.tag = secrets.token_bytes(4)
        self.data = build_request(self.action, self.tag)

    def event(self, kind, **fields):
        return dict(
            event=kind,
            tx_schema=1,
            service_id=self.grant.service_id,
            session_id=self.session,
            record_id=self.rec.id if self.rec else None,
            task_id=self.id,
            **fields,
        )

    def intent(self):
        return self.event(
            "intent",
            spec=self.action.text,
            digest=self.action.digest,
            slot=self.slot,
            id=self.action.tx_id,
            data=self.data.hex(" ").upper(),
            tag=self.tag.hex(" ").upper(),
            source=self.rec.info["source"],
            expires_ns=self.grant.expires,
        )

    def abort(self, reason, code=8):
        self.grant.closed = True
        self.ticket = None
        if self.stage in ("PENDING", "PREPARING", "READY"):
            self.stage = "FINALIZING"
            self.outcome = self.event(
                "outcome",
                called=False,
                calls=0,
                reason=reason,
                code=code,
                disposition="NOT_CALLED",
                decided_ns=time.monotonic_ns(),
            )

    def expired(self, now):
        return now >= self.grant.expires or now >= self.rec.start_ns + GATE

    def commit(self, ticket):
        now = time.monotonic_ns()
        if self.stage != "READY" or not self.ticket or ticket != self.ticket:
            raise MonitorError("任务未就绪或提交票据无效", 8)
        if self.expired(now):
            self.abort("GATE_EXPIRED")
            raise MonitorError("已超过提交期限", 8)
        self.ticket = None
        self.queued = now
        self.stage = "PENDING"
        return self.status()

    def cancel(self):
        result = "ALREADY_COMMITTED"
        if self.stage in ("PREPARING", "READY", "PENDING"):
            self.abort("CANCELLED_BEFORE_CALL")
            result = "CANCELLED_BEFORE_CALL"
        elif self.stage == "IN_FLIGHT" or (
            self.outcome and self.outcome["called"] and self.rec.thread.is_alive()
        ):
            # 驱动返回至封存之间仍是本轮。历史任务不能撤掉后续轮次的额度。
            self.grant.closed = True
        elif self.outcome:
            result = self.outcome["reason"]
        return dict(self.status(), cancel_result=result)

    def status(self):
        r = self.rec
        finished = self.stage == "FINALIZING" and (r is None or not r.thread.is_alive())
        res = self.outcome or {}
        return dict(
            task_id=self.id,
            slot=self.slot,
            stage="DONE" if finished else self.stage,
            digest=self.action.digest,
            # 即使写盘失败，查询仍能取得设备线程已发布的调用事实。
            outcome=self.outcome,
            record_id=r.id if r else None,
            output=str(r.path) if r else None,
            remaining=self.grant.summary()["remaining"],
            called=res.get("called"),
            committed=self.stage == "IN_FLIGHT" or res.get("called") is True,
            driver_return=res.get("driver_return"),
            reason=res.get("reason"),
            record_complete=(r is not None and r.state == "Complete") if finished else None,
            journal_complete=self.journal_complete,
            journal_error=self.journal_error,
            record_error=r.error if r else None,
            metadata_error=r.export_error if r else None,
        )

    def step(self, s, now):
        """在批次间持边界锁裁决，返回本次唯一的调用起点和最后接收序号。"""
        if self.stage not in ("PREPARING", "READY", "PENDING"):
            return None
        r = self.rec
        if s.stop.is_set() or s.error or s.state != "Monitoring":
            self.abort("DEVICE_ERROR", 3)
        elif (
            r is not s.rec
            or not r.intent_ready
            or r.state != "Recording"
            or r.error
            or r.stop.is_set()
            or r.queue.lost
            or self.journal_error
        ):
            self.abort("RECORD_ERROR", 5)
        elif self.expired(now):
            self.abort("GATE_EXPIRED")
        elif self.stage == "PREPARING" and now - r.start_ns >= PRE:
            self.stage = "READY"
        elif self.stage == "PENDING":
            self.stage = "IN_FLIGHT"
            return now, s.received
        return None

    def invoke(self, s, call_ns, before):
        """不持有管理锁或接收边界锁。在途调用只能归原任务。"""
        error = None
        try:
            ret = s.source.transmit_one(self)
        except Exception as exc:
            ret = None
            error = str(exc)
        end = time.monotonic_ns()
        ok = type(ret) is int and ret == 1
        with s.boundary:
            if not ok:
                self.grant.closed = True
            self.outcome = self.event(
                "outcome",
                called=True,
                calls=1,
                driver_return=ret,
                error=error,
                disposition="CALLED",
                queued_ns=self.queued,
                call_ns=call_ns,
                return_ns=end,
                rx_before_seq=before,
                reason="DRIVER_ACCEPTED" if ok else "DRIVER_ERROR",
            )
            self.stage = "FINALIZING"
