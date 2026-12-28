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
        reply = request(req, self.name)
        if not reply["ok"]:
            raise MonitorError(reply["error"], reply["code"])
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
