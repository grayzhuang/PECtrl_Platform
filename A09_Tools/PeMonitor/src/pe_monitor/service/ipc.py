"""Windows 本机命名管道。每个连接使用独立的有限等待。"""

import json
import struct
import threading
import time

import pywintypes
import win32api
import win32con
import win32event
import win32file
import win32pipe
import win32security

from ..config import MonitorError

MAX_SIZE = 1 << 20
READ_WRITE = 3  # FILE_READ_DATA | FILE_WRITE_DATA


def identity():
    token = win32security.OpenProcessToken(win32api.GetCurrentProcess(), win32con.TOKEN_QUERY)
    groups = win32security.GetTokenInformation(token, win32security.TokenGroups)
    return next(s for s, flags in groups if flags & 0xC0000000 == 0xC0000000)


def endpoint():
    return r"\\.\pipe\PeMonitor-" + win32security.ConvertSidToStringSid(identity())


def permissions():
    acl = win32security.ACL()
    # 服务需创建后续实例。客户端打开时只请求数据读写。
    acl.AddAccessAllowedAce(win32security.ACL_REVISION, win32con.GENERIC_ALL, identity())
    sa = pywintypes.SECURITY_ATTRIBUTES()
    sa.SECURITY_DESCRIPTOR.SetSecurityDescriptorDacl(1, acl, 0)
    return sa


def transfer(h, data, timeout=5000):
    op = pywintypes.OVERLAPPED()
    op.hEvent = win32event.CreateEvent(None, True, False, None)
    reading = isinstance(data, int)
    err, buf = (win32file.ReadFile if reading else win32file.WriteFile)(h, data, op)
    if err == 997 and win32event.WaitForSingleObject(op.hEvent, timeout) != 0:
        win32file.CancelIo(h)
        try:
            win32file.GetOverlappedResult(h, op, True)
        except pywintypes.error:
            pass
        raise TimeoutError("管道超时，管理结果待查询")
    n = win32file.GetOverlappedResult(h, op, True)
    if not n:
        raise EOFError("管道已关闭")
    if reading:
        return bytes(buf[:n])
    if n != len(data):
        raise EOFError("管道写入不完整")


def read_exact(h, n):
    data = bytearray()
    while len(data) < n:
        data.extend(transfer(h, n - len(data)))
    return data


def read(h):
    (n,) = struct.unpack("<I", read_exact(h, 4))
    if not 0 < n <= MAX_SIZE:
        raise ValueError("消息长度越界")
    return json.loads(read_exact(h, n).decode("utf-8"))


def write(h, obj):
    raw = json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    if len(raw) > MAX_SIZE:
        raise MonitorError("结果过大，请缩小查询范围")
    transfer(h, struct.pack("<I", len(raw)) + raw)


def request(payload, name=None):
    path = name or endpoint()
    try:
        # WaitNamedPipe 不预留实例。并发客户端可能抢先接入，共用原 1 s 等待预算。
        # 仅重试尚未建立的连接。写入或读取出错时不得重发管理请求。
        deadline = time.monotonic() + 1
        while True:
            try:
                h = win32file.CreateFile(
                    path, READ_WRITE, 0, None, 3, win32con.FILE_FLAG_OVERLAPPED, None
                )
                break
            except pywintypes.error as exc:
                remaining_ms = int((deadline - time.monotonic()) * 1000)
                if exc.winerror != 231 or remaining_ms < 1:
                    raise
                win32pipe.WaitNamedPipe(path, remaining_ms)
        try:
            write(h, payload)
            response = read(h)
            if response["request_id"] != payload["request_id"] or response["version"] != 1:
                raise MonitorError("服务协议不匹配", 7)
            return response
        finally:
            h.Close()
    except (OSError, EOFError, pywintypes.error) as exc:
        raise MonitorError(
            f"服务不可达或请求结果待确认 {payload['request_id']} · {exc}", 7
        ) from exc


def serve_one(h, server, slots):
    try:
        data = read(h)
        response = server.dispatch(data)
        try:
            write(h, response)
        except MonitorError as exc:
            response.pop("result", None)
            response.update(ok=False, code=2, error=str(exc))
            write(h, response)
        # 等待读端关闭，避免异步写完成后提前释放未读字节。
        transfer(h, 1, 1000)
    except (OSError, EOFError, ValueError, MonitorError, pywintypes.error):
        pass
    finally:
        h.Close()
        slots.release()


def listen(server, name=None, ready=None):
    path = name or endpoint()
    security = permissions()
    first = 0x80000

    # 始终保留一个实例，防止服务处理请求时另一进程创建同名首实例。
    def create(flag):
        return win32pipe.CreateNamedPipe(
            path,
            3 | win32con.FILE_FLAG_OVERLAPPED | flag,
            8,
            32,
            65536,
            65536,
            1000,
            security,
        )

    slots = threading.BoundedSemaphore(16)
    h = create(first)
    if ready:
        ready.set()
    try:
        while not server.stopping:
            op = pywintypes.OVERLAPPED()
            op.hEvent = win32event.CreateEvent(None, True, False, None)
            try:
                pending = win32pipe.ConnectNamedPipe(h, op)
            except pywintypes.error as e:
                if e.winerror != 535:
                    raise
                pending = 535
            if pending != 535:
                while win32event.WaitForSingleObject(op.hEvent, 250) != 0:
                    if server.should_exit():
                        win32file.CancelIo(h)
                        return
            if not slots.acquire(blocking=False):
                win32pipe.DisconnectNamedPipe(h)
                continue
            peer, h = h, create(0)
            threading.Thread(target=serve_one, args=(peer, server, slots), daemon=False).start()
    finally:
        h.Close()
