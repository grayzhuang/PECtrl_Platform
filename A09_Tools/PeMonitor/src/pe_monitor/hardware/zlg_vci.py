"""ControlCAN x64，经典 CAN 多档位定时。"""

import ctypes as c
import os
import time

from ..config import check_sdk
from ..protocol import Frame

U, B, W = c.c_uint32, c.c_uint8, c.c_uint16


# ZLG ControlCAN V3.10，VCI_INIT_CONFIG，仅用于类型 4。
BIT_TIMING = {
    1000000: (0, 0x14),
    800000: (0, 0x16),
    500000: (0, 0x1C),
    400000: (0x80, 0xFA),
    250000: (1, 0x1C),
    200000: (0x81, 0xFA),
    125000: (3, 0x1C),
    100000: (4, 0x1C),
    50000: (9, 0x1C),
}


class Board(c.Structure):
    _fields_ = [
        ("versions", W * 5),
        ("channels", B),
        ("serial", c.c_char * 20),
        ("model", c.c_char * 40),
        ("reserved", W * 4),
    ]


class Packet(c.Structure):
    _fields_ = [
        ("id", U),
        ("stamp", U),
        ("valid", B),
        ("kind", B),
        ("remote", B),
        ("ext", B),
        ("length", B),
        ("data", B * 8),
        ("reserved", B * 3),
    ]


class Init(c.Structure):
    _fields_ = [
        ("code", U),
        ("mask", U),
        ("reserved", U),
        ("filter", B),
        ("timing0", B),
        ("timing1", B),
        ("mode", B),
    ]


class ErrorInfo(c.Structure):
    _fields_ = [("code", U), ("details", B * 4)]


def load_sdk():
    path = check_sdk()
    with os.add_dll_directory(str(path.parent / "kerneldlls")):
        sdk = c.WinDLL(str(path))
    for name, args in {
        "VCI_OpenDevice": [U, U, U],
        "VCI_CloseDevice": [U, U],
        "VCI_ReadBoardInfo": [U, U, c.POINTER(Board)],
        "VCI_InitCAN": [U, U, U, c.POINTER(Init)],
        "VCI_StartCAN": [U, U, U],
        "VCI_Receive": [U, U, U, c.POINTER(Packet), U, c.c_int],
        "VCI_ReadErrInfo": [U, U, U, c.POINTER(ErrorInfo)],
    }.items():
        fn = getattr(sdk, name)
        fn.argtypes, fn.restype = args, U
    return sdk


class ZlgCanSource:
    opened = False

    def open(self, channel, mode, index, bitrate=1000000, *, action=None):
        timing = BIT_TIMING[bitrate]
        self.close_error = None
        self.sdk = load_sdk()
        self.action = action
        if action is not None:
            if mode != "normal" or (action.channel, action.index, action.bitrate) != (
                channel,
                index,
                bitrate,
            ):
                raise OSError("发送动作与通道不符")
            # V3.10 §2.6.13。普通会话不解析发送符号。
            self.sdk.VCI_Transmit.argtypes = [U, U, U, c.POINTER(Packet), U]
            self.sdk.VCI_Transmit.restype = U
        self.dev = (4, index)
        self.ch = (*self.dev, channel)
        self.buffer = (Packet * 512)()
        if self.sdk.VCI_OpenDevice(*self.dev, 0) != 1:
            raise OSError("打开设备失败，请检查设备型号、驱动及占用")
        self.opened = True
        try:
            board = Board()
            if (
                self.sdk.VCI_ReadBoardInfo(*self.dev, c.byref(board)) != 1
                or board.channels <= channel
            ):
                raise OSError("无法核实设备信息或通道")
            # ZLG CAN 测试软件与接口函数使用手册，表 2.3。
            cfg = Init(0, 0xFFFFFFFF, 0, 1, *timing, {"normal": 0, "listen": 1}[mode])
            if self.sdk.VCI_InitCAN(*self.ch, c.byref(cfg)) != 1:
                raise OSError("通道配置失败")
            if self.sdk.VCI_StartCAN(*self.ch) != 1:
                raise OSError("启动通道失败")
            # VCI_CAN_OBJ.TimeStamp 单位 0.1 ms，仅 TimeFlag 为 1 的接收帧有效。
            return {
                "model": board.model.decode("gb18030", "replace"),
                "channels": board.channels,
                "versions": list(board.versions),
                "bitrate": bitrate,
                "tick_ns": 100_000,
            }
        except Exception:
            self.close()
            raise

    def transmit_one(self, task):
        """仅由持有设备的接收线程在一次性提交点后调用。"""
        if (
            not self.opened
            or self.action is None
            or self.action is not task.action
            or task.stage != "IN_FLIGHT"
        ):
            raise OSError("当前设备未获得单帧提交资格")
        p = Packet()
        p.id, p.kind, p.length = self.action.tx_id, 1, len(task.data)
        p.data[: p.length] = task.data
        return self.sdk.VCI_Transmit(*self.ch, c.byref(p), 1)

    def receive(self, first):
        n = self.sdk.VCI_Receive(*self.ch, self.buffer, 512, 10)
        if not 0 <= n <= 512:
            e = ErrorInfo()
            ok = self.sdk.VCI_ReadErrInfo(*self.ch, c.byref(e))
            raise OSError(f"VCI_Receive={n}, ErrCode={hex(e.code) if ok == 1 else '未知'}")
        ns = time.monotonic_ns()
        if n == 0:
            time.sleep(0.001)
        return tuple(
            Frame(
                first + i,
                ns,
                self.ch[2],
                p.id,
                b"" if p.remote else bytes(p.data[: p.length]),
                p.length,
                bool(p.ext),
                bool(p.remote),
                p.stamp,
                p.valid == 1,
            )
            for i, p in enumerate(self.buffer[:n])
        )

    def close(self):
        if self.opened:
            # 初始化失败时已尝试释放，线程收尾只传播原错误。
            if self.close_error:
                raise OSError(self.close_error)
            if self.sdk.VCI_CloseDevice(*self.dev) != 1:
                self.close_error = "设备关闭失败"
                raise OSError(self.close_error)
            self.opened = False
