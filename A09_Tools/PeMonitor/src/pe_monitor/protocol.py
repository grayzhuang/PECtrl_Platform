"""协议在会话内固定，原始帧可独立重解码。"""

import hashlib
import math
import tomllib
from typing import NamedTuple

import cantools
from cantools.database.errors import DecodeError


class Frame(NamedTuple):
    seq: int
    ns: int
    channel: int
    can_id: int
    data: bytes
    dlc: int
    extended: bool = False
    remote: bool = False
    timestamp: int = 0
    valid: bool = False

    def json(self):
        return {**self._asdict(), "data": self.data.hex(" ").upper()}


def load_profile(path):
    text = path.read_text("utf-8-sig")
    return Profile(text, (path.parent / tomllib.loads(text)["dbc"]).read_bytes())


class Profile:
    def __init__(self, text, dbc):
        self.text, self.dbc = text, dbc
        self.cfg = cfg = tomllib.loads(text)
        self.name = cfg["name"]
        self.digest = hashlib.sha256(dbc).hexdigest()
        if cfg.get("sha256", self.digest).lower() != self.digest:
            raise ValueError("DBC 摘要不匹配")
        try:
            source = dbc.decode("utf-8-sig")
        except UnicodeDecodeError:
            source = dbc.decode("gb18030")
        db = cantools.database.load_string(source, database_format="dbc")
        self.messages = {m.frame_id: m for m in db.messages if not m.is_extended_frame}
        for key, length in cfg.get("required", {}).items():
            if int(key) not in self.messages or self.messages[int(key)].length != length:
                raise ValueError(f"报文 {key} 不匹配")
        self.meta, self.fields = {}, {}
        aliases = cfg.get("aliases", {})
        for i, m in self.messages.items():
            fields = self.fields[i] = {}
            for s in m.signals:
                k = aliases.get(s.name, s.name)
                if k in self.meta:
                    raise ValueError(f"信号名冲突 {k}")
                self.meta[k] = {
                    "label": cfg.get("labels", {}).get(k, k),
                    "unit": cfg.get("units", {}).get(k, s.unit or ""),
                    "name": s.name,
                    "can_id": i,
                    "message": m.name,
                    "expiry_ms": cfg.get("expiry_ms", {}).get(str(i), 100),
                    "choices": {str(n): str(v) for n, v in (s.choices or {}).items()},
                }
                fields[s.name] = (k, s, cfg.get("missing", {}).get(k))
        keys = {
            *aliases.values(),
            *cfg.get("labels", {}),
            *cfg.get("mirror", []),
            *cfg.get("missing", {}),
            *(x for pair in cfg.get("plots", []) for x in pair),
        }
        keys.update(cfg[k] for k in ("heartbeat", "fault") if k in cfg)
        keys.update(cfg.get("cards", []))
        keys.update(x for pair in cfg.get("trends", []) for x in pair)
        if keys - self.meta.keys():
            raise ValueError(f"缺少信号 {keys - self.meta.keys()}")

    def describe(self):
        return {
            "meta": self.meta,
            "plots": self.cfg.get("plots", []),
            "name": self.name,
            "digest": self.digest,
            "cards": self.cfg.get("cards", list(self.meta)[:8]),
            "trends": self.cfg.get("trends", self.cfg.get("plots", [])[:3]),
        }

    def decode(self, f):
        m = self.messages.get(f.can_id)
        if not m or f.extended or f.remote or f.dlc != m.length or len(f.data) != m.length:
            return None
        try:
            raw = m.decode(f.data, scaling=False, decode_choices=False)
        except (DecodeError, ValueError):
            return None
        out = {}
        fields = self.fields[f.can_id]
        for name, x in raw.items():
            key, sig, missing = fields[name]
            v = sig.raw_to_scaled(x, decode_choices=False)
            if x == missing:
                out[key] = (None, "NotAvailable")
            elif not math.isfinite(v):
                out[key] = (None, "Invalid")
            else:
                out[key] = (v, "Valid")
        return out
