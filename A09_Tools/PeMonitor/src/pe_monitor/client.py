"""两个客户端共享的服务访问入口。"""

import subprocess
import sys
import time
import uuid

from .config import MonitorError


class Client:
    def __init__(self, name=None):
        self.name = name
        self.service_id = None

    def query(self, method, **params):
        from .service.ipc import request

        req = {
            "version": 1,
            "request_id": uuid.uuid4().hex,
            "service_id": self.service_id,
            "method": method,
            "params": params,
        }
        from .service.server import MANAGE

        management = method in MANAGE
        context = {}
        if management:
            self.last_request_id = req["request_id"]
            context = dict(
                request_id=self.last_request_id,
                service_id=self.service_id,
                session_id=params.get("session"),
            )
            if method.startswith("tx."):
                context.update(slot=params.get("slot"), task_id=params.get("task"))
        try:
            reply = request(req, self.name)
        except (MonitorError, KeyboardInterrupt) as exc:
            if not management:
                raise
            if isinstance(exc, KeyboardInterrupt):
                raise MonitorError(
                    "管理操作已中断，请核对请求结果", 130, unconfirmed=True, **context
                ) from exc
            exc.details.update(context, unconfirmed=True)
            exc.reason = "REQUEST_UNCONFIRMED"
            raise
        if management and reply["service_id"] != req["service_id"]:
            raise MonitorError("服务实例已更换", 8, **context)
        if not reply["ok"]:
            raise MonitorError(reply["error"], reply["code"], **context)
        self.service_id = reply["service_id"]
        return reply["result"]

    def start(self):
        try:
            return self.query("hello")
        except MonitorError as e:
            if e.code != 7:
                raise
        proc = subprocess.Popen(
            [sys.executable, "-m", "pe_monitor", "service", "run"],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        for _ in range(60):
            time.sleep(0.1)
            try:
                return self.query("hello")
            except MonitorError:
                if proc.poll() is not None:
                    break
        raise MonitorError("无法启动服务，请用 service run 检查错误", 7)
