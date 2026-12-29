"""前台批量实验。离线处理只读原件，服务仍独占设备和单轮记录。"""

import hashlib
import json
import re
import sqlite3
import time
import uuid
from dataclasses import dataclass
from decimal import Decimal
from pathlib import Path
from types import SimpleNamespace

from . import __version__
from .checks import OPTIONS, duration_ns, make_rule
from .cli import bitrate
from .config import MonitorError
from .hardware.zlg_vci import BIT_TIMING
from .tx import RECORD, _keys, _object, integer, load_action


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read_json(data):
    def reject(value):
        raise ValueError("数值必须有限")

    try:
        return json.loads(
            data.decode("utf-8"),
            object_pairs_hook=_object,
            parse_constant=reject,
            parse_float=Decimal,
        )
    except (ValueError, RecursionError) as exc:
        raise MonitorError("无效 JSON") from exc


def local(path):
    p = Path(path).resolve()
    if p.drive.startswith("\\"):
        raise MonitorError("仅支持本机路径")
    return p


def new_dir(path):
    root = local(path)
    root.mkdir(parents=True, exist_ok=False)
    return root


def write_result(path, value):
    temp = path.with_suffix(path.suffix + ".tmp")
    with temp.open("x", encoding="utf-8") as out:
        json.dump(value, out, ensure_ascii=False, allow_nan=False, indent=2)
        out.write("\n")
    temp.replace(path)


def outcome(code, reason, **info):
    result = {0: "PASS", 4: "NO_MATCH", 6: "INCONCLUSIVE", 9: "FAIL", 10: "INCONCLUSIVE"}.get(
        code, "ERROR"
    )
    return dict(result=result, reason=reason, exit_code=code, **info)


def envelope(op):
    return dict(
        operation="experiment." + op,
        result_version=2,
        experiment_schema=1,
        tool_version=__version__,
    )


@dataclass(frozen=True, slots=True)
class Plan:
    raw: bytes
    kind: str
    source: str
    rounds: int
    bus: dict
    duration: int
    specs: dict
    context: dict | None
    action: object | None
    rx_trace: bool = False


def load_plan(path, *, frozen=False):
    path = local(path)
    raw = path.read_bytes()
    obj = read_json(raw)
    if not isinstance(obj, dict) or obj.get("kind") not in ("rx", "echo"):
        raise MonitorError("需要 rx 或 echo 实验")
    rx = obj["kind"] == "rx"
    keys = ["schema", "kind", "rounds", "source"] + (
        ["bus", "checks", "duration_ms"] if rx else ["spec"]
    )
    context = None
    if rx and "rx_trace" in obj:
        keys.append("rx_trace")
        if type(obj["rx_trace"]) is not bool:
            raise MonitorError("rx_trace 仅允许布尔值")
    if "context" in obj:
        keys.append("context")
        _keys(obj["context"], "before_ms", "after_ms")
        context = {
            k: duration_ns(integer(v, 0, 10**11 - 1), "ms", zero=True)
            for k, v in obj["context"].items()
        }
        context = dict(before_ns=context["before_ms"], after_ns=context["after_ms"])
    _keys(obj, *keys)
    integer(obj["schema"], 1, 1)
    rounds = integer(obj["rounds"], 1, 16)
    if obj["source"] not in ("device", "synthetic"):
        raise MonitorError("实验来源无效")
    action = None
    specs = {}
    if rx:
        bus = obj["bus"]
        _keys(bus, "index", "channel", "mode", "bitrate")
        integer(bus["index"], 0, 255)
        integer(bus["channel"], 0, 1)
        if bus["mode"] not in ("listen", "normal") or type(bus["bitrate"]) not in (str, int):
            raise MonitorError("总线模式或波特率无效")
        bus["bitrate"] = bitrate(str(bus["bitrate"]), BIT_TIMING)
        span = duration_ns(integer(obj["duration_ms"], 1, 10**11 - 1), "ms")
        if int(span / 1e9 * 1e9) != span:
            raise MonitorError("服务无法精确表示该时长")
        if not isinstance(obj["checks"], list) or not obj["checks"]:
            raise MonitorError("至少需要一项检查")
        for row in obj["checks"]:
            if not isinstance(row, dict) or not {"name", "kind", "frame", "id"} <= row.keys():
                raise MonitorError("检查项缺少名称、类别或目标")
            name = row.pop("name")
            kind = row.pop("kind")
            if (
                not isinstance(name, str)
                or not name.strip()
                or name in specs
                or kind not in tuple(OPTIONS)
            ):
                raise MonitorError("检查名称或类别无效")
            name.encode("utf-8")
            ident, frame = row.pop("id"), row.pop("frame")
            if row.keys() - set(OPTIONS[kind]) or any(
                type(x) not in (int, Decimal) for x in row.values()
            ):
                raise MonitorError("规则参数必须为数值")
            specs[name] = make_rule(kind, ident, frame, **row)
    else:
        spec = obj["spec"]
        if (
            not isinstance(spec, str)
            or not spec
            or Path(spec).name != spec
            or spec == ".."
            or ":" in spec
        ):
            raise MonitorError("动作须为同目录文件名")
        src = path.with_name("action.json" if frozen else spec).resolve()
        if src.parent != path.parent:
            raise MonitorError("动作不能跨目录")
        action = load_action(src)
        if action.kind != "echo":
            raise MonitorError("实验仅支持回显动作")
        bus = dict(
            index=action.index, channel=action.channel, bitrate=action.bitrate, mode="normal"
        )
        span = RECORD
    return Plan(
        raw,
        obj["kind"],
        obj["source"],
        rounds,
        bus,
        span,
        specs,
        context,
        action,
        obj.get("rx_trace", False),
    )


def preview_plan(plan):
    result = dict(
        kind=plan.kind,
        source=plan.source,
        rounds=plan.rounds,
        bus=plan.bus,
        duration_ns=plan.duration,
        total_ns=plan.rounds * plan.duration,
        checks={
            name: dict(kind=k, selector=sel, rule=rule)
            for name, (k, sel, rule) in plan.specs.items()
        },
        context=plan.context,
        plan_sha256=hashlib.sha256(plan.raw).hexdigest(),
        action=plan.action.preview() if plan.action else None,
        max_calls=plan.rounds if plan.action else 0,
        requires=["session", "digest", "slots", "tx_v1"] if plan.action else ["session", "capture"],
    )
    if plan.rx_trace:
        from .storage.rx_trace import CAPACITY, ROW

        result["requires"].append("rx_trace_v1")
        result.update(
            rx_trace=True, trace_capacity=CAPACITY, trace_buffer_bytes=CAPACITY * ROW.size
        )
    return result


def slots_for(a, plan):
    if not a.session.strip():
        raise MonitorError("缺少会话")
    if not plan.action:
        if a.slots is not None or a.digest is not None:
            raise MonitorError("接收计划不接受发送选项")
        return None
    m = re.fullmatch(r"([1-9][0-9]?)-([1-9][0-9]?)", a.slots or "")
    if not m or not re.fullmatch("[0-9a-f]{64}", a.digest or ""):
        raise MonitorError("请给出已审核摘要与首尾槽位 A-B")
    lo, hi = map(int, m.groups())
    if hi > 16 or hi - lo + 1 != plan.rounds:
        raise MonitorError("槽位范围与轮数不匹配")
    if plan.action.digest != a.digest:
        raise MonitorError("动作摘要与已审核值不一致", 8)
    return lo


def dispatch(a, run_tx):
    """所有实验入口使用同一份错误信封，含计划和离线文件错误。"""
    try:
        return _dispatch(a, run_tx)
    except ERRORS as exc:
        return {**envelope(a.op), **failure(exc)}


def _dispatch(a, run_tx):
    if a.op == "preview":
        return dict(
            envelope(a.op),
            **preview_plan(load_plan(a.plan)),
            result="PREVIEWED",
            reason="OFFLINE",
            exit_code=0,
        )
    if a.op == "run":
        plan = load_plan(a.plan)
        first = slots_for(a, plan)
        return run_experiment(a, plan, first, run_tx)
    if a.op == "verify":
        if bool(a.dir) == bool(a.input):
            raise MonitorError("复核请指定原目录，或给出计划和逐轮输入")
        return verify_experiment(a.dir, a.output, a.plan, a.input)
    if a.op == "locate":
        from .events import locate

        return locate(a)
    from .comparison import compare_runs

    return compare_runs(a)


ERRORS = (
    MonitorError,
    OSError,
    sqlite3.Error,
    KeyboardInterrupt,
    ValueError,
    KeyError,
    TypeError,
    OverflowError,
)


def failure(exc):
    if isinstance(exc, KeyboardInterrupt):
        return outcome(130, "INTERRUPTED")
    if isinstance(exc, MonitorError):
        info = outcome(exc.code, exc.reason, error=str(exc))
        info.update(exc.details)
        return info
    if isinstance(exc, (OSError, sqlite3.Error)):
        return outcome(5, "FILE_ERROR", error=str(exc))
    return outcome(1, "INTERNAL_ERROR", error=str(exc))


def select_result(items):
    """同级保持轮次顺序。有效的违反不能被其他规则样本不足掩盖。"""
    priority = {0: 0, 10: 1, 9: 2, 6: 3}
    worst = max(items, key=lambda x: priority.get(x["exit_code"], 4))
    return outcome(worst["exit_code"], worst["reason"])


def validate_bus(plan, meta):
    expect = dict(plan.bus, source=plan.source)
    actual = {k: meta.get(k) for k in expect}
    if actual != expect:
        raise MonitorError("来源或配置不匹配", 8, expected=expect, actual=actual)


def evaluate_rx(db, plan, dest, source_sha256, *, expected=None, online=None):
    from .capture import capture_coverage, record_queue_lost
    from .checks import check_many
    from .rx_diagnosis import RxDiagnosis, read_trace

    m = db.info
    integrity = db.integrity()
    info = dict(channel=m.get("channel"), record_complete=integrity["record_complete"])
    window = dict(
        start_ns=m.get("start_ns"),
        end_ns=m.get("end_ns"),
        gap=integrity["first_gap"],
        first_seq=integrity["record_first_seq"],
        through_seq=integrity["record_last_seq"],
    )
    trace = None
    if plan.rx_trace:
        known = (expected or online or {}).get("trace")
        if not isinstance(known, dict):
            known = {}
        trace = read_trace(db.path.parent, m, source_sha256, known.get("sha256"))
        if online and known.get("status") == "WRITE_ERROR":
            trace.info = known
    started = time.perf_counter_ns()
    with RxDiagnosis(plan.specs, window, dest, integrity["record_complete"], trace) as observer:
        checks = check_many(
            plan.specs,
            db.timed(from_seq=1),
            info,
            window,
            diagnosis=observer if observer.enabled else None,
        )
        diagnosis = observer.finish(checks)
    scan_ns = time.perf_counter_ns() - started
    result = select_result(checks.values())
    if trace:
        diagnosis["trace_status"] = trace.info["status"]
    if not integrity["record_complete"]:
        result = outcome(6, "INCOMPLETE")
    elif trace and trace.info["status"] == "WRITE_ERROR":
        result = outcome(5, "RX_TRACE_WRITE_ERROR")
    elif trace and trace.info["status"] == "INVALID":
        result = outcome(6, "RX_TRACE_INVALID")
    elif not capture_coverage(m, plan.duration / 1e9):
        result = outcome(10, "DURATION_NOT_COVERED")
    elif diagnosis["status"] == "UNAVAILABLE" and not result["exit_code"]:
        result = outcome(10, diagnosis["reason"])
    elif trace and trace.info["status"] == "TRUNCATED" and result["exit_code"] != 9:
        result = outcome(10, "RX_TRACE_TRUNCATED")
    if trace:
        result["trace"] = trace.info
    # 当前原库只持久化本轮录制队列，不能用会话累计或处理缺口事件数代替逐轮计数。
    return dict(
        result,
        checks=checks,
        rule_scan_ns=scan_ns,
        rx_diagnosis=diagnosis,
        record_queue_lost=record_queue_lost(m),
        process_queue_lost=None,
    )


def evaluate(plan, src, dest, *, online=None, expected=None):
    """RX 输入为原库，TX 输入为原轮目录。在线 TX 只使用已复算过的本次响应。"""
    from .events import event_anchor, write_window
    from .storage.reader import Capture
    from .tx import verify_tx

    action = plan.action
    path = src / "record/capture.sqlite" if action else src
    if action:
        result = online if online is not None else verify_tx(src)
        if not result.get("journal_complete"):
            return dict(result)
        if result.get("digest") != action.digest or result.get("kind") != "echo":
            raise MonitorError("动作与计划不一致", 8)
        if result.get("exit_code") == 0 and result.get("result") != "PASS":
            raise MonitorError("无有效应答判据", 6)
        result = {
            k: v
            for k, v in result.items()
            if k not in ("task", "file", "output", "journal", "verify_args", "operation")
        }
        result["journal_sha256"] = digest(src / "record/tx.jsonl")
        result["calls"] = result["tx"]["calls"]
    else:
        result = {}
    with Capture.open(path, view="raw") as db:
        meta = db.info
        actual = dict(source_sha256=db.source_digest(), **db.integrity())
        for key in ("session_id", "record_id", "start_ns", "end_ns", "source", "model", "tick_ns"):
            actual[key] = meta.get(key)
        actual.update(service_version=meta.get("version"), bus={k: meta.get(k) for k in plan.bus})
        if action:
            for k in ("slot", "task_id", "service_id", "digest", "journal_sha256"):
                actual[k] = result.get(k)
        for ref in (expected, online):
            if ref:
                for k, v in actual.items():
                    if ref.get(k) is not None and ref[k] != v:
                        raise MonitorError("原件与登记不符", 6, reason="EVIDENCE_MISMATCH", field=k)
        validate_bus(plan, meta)
        if not action:
            result = evaluate_rx(
                db, plan, dest, actual["source_sha256"], expected=expected, online=online
            )
        result.update(actual)
        if type(actual["start_ns"]) is int and type(actual["end_ns"]) is int:
            result["elapsed_ns"] = actual["end_ns"] - actual["start_ns"]
        anchor = event_anchor(db, result.get("checks", {}), result, action)
        result["event"] = anchor
        if anchor and plan.context is not None:
            started = time.perf_counter_ns()
            result["context"] = write_window(db, dest, anchor, plan.context)
            result["context_write_ns"] = time.perf_counter_ns() - started
        return result


def bind_session(client, plan, session, service, slot, needed):
    hello = client.query("hello")
    original = service or client.service_id
    if not original or client.service_id != original or hello.get("session") != session:
        raise MonitorError("服务或会话已更换", 8)
    state = client.query("status", session=session)
    if client.service_id != original or state.get("session_id") != session:
        raise MonitorError("服务或会话已更换", 8)
    if state.get("state") != "Monitoring" or state.get("error"):
        raise MonitorError(state.get("error") or "设备未就绪", 3)
    validate_bus(plan, state)
    if plan.rx_trace and (
        hello.get("capabilities", {}).get("rx_trace_v1") is not True or state.get("tx") is not None
    ):
        raise MonitorError("本会话不支持只读接收计时", 8, reason="RX_TRACE_UNAVAILABLE")
    if (state.get("record") or {}).get("state") in ("Starting", "Recording", "Finalizing"):
        raise MonitorError("已有录制任务", 8)
    if slot is not None:
        tx = state.get("tx") or {}
        if (
            not hello.get("capabilities", {}).get("tx_v1")
            or not tx.get("enabled")
            or tx.get("digest") != plan.action.digest
            or tx.get("next_slot") != slot
            or tx.get("remaining", 0) < needed
        ):
            raise MonitorError("动作未开通、已过期或槽位不符", 8, reason="TX_UNAVAILABLE")
    return original


def publish_summary(root, summary):
    try:
        write_result(root / "summary.json", summary)
    except OSError as exc:
        summary["result_file_error"] = str(exc)
        if summary["exit_code"] not in (3, 7, 130):
            summary.update(outcome(5, "FILE_ERROR"))
    return summary


def summarize(root, op, plan, rows, stop=None, first=None, **info):
    result = stop or (select_result(rows) if rows else outcome(10, "NO_ROUNDS"))
    if len(rows) < plan.rounds and result["exit_code"] == 0:
        result = outcome(10, "MISSING_ROUNDS")
    started = len(rows)
    for n in range(started + 1, plan.rounds + 1):
        item = dict(
            round=n,
            result="NOT_RUN",
            reason="STOPPED_AFTER_FAILURE" if op == "run" else "NOT_RECORDED",
            exit_code=None,
        )
        if first is not None:
            item.update(slot=first + n - 1, calls=0)
        rows.append(item)
    summary = dict(
        {**envelope(op), **info, **result},
        planned=plan.rounds,
        source=plan.source,
        kind=plan.kind,
        started=started,
        completed=sum(r["result"] in ("PASS", "FAIL") and "file" in r for r in rows),
        passed=sum(r["result"] == "PASS" for r in rows),
        rounds=rows,
        stopped_at=info.get("stopped_at", started or None) if stop else None,
    )
    return publish_summary(root, summary)


def save_round(root, n, data):
    from .rx_diagnosis import brief

    directory = root / f"round{n}"
    directory.mkdir(exist_ok=True)
    path = directory / "evaluation.json"
    write_result(path, data)
    keys = (
        "slot",
        "result",
        "exit_code",
        "reason",
        "record_id",
        "calls",
        "frames_saved",
        "event",
        "start_ns",
        "end_ns",
        "elapsed_ns",
        "between_ns",
        "processing_ns",
        "pending",
        "differences",
        "rule_scan_ns",
        "context_write_ns",
        "foreground_after_end_ns",
    )
    return dict(
        {k: data[k] for k in keys if k in data},
        **({"rx_diagnosis": brief(data["rx_diagnosis"])} if "rx_diagnosis" in data else {}),
        round=n,
        file=path.relative_to(root).as_posix(),
        evaluation_sha256=digest(path),
    )


def run_round(client, plan, session, service, slot, directory, run_tx):
    from .capture import capture_record

    try:
        if slot is not None:
            request = SimpleNamespace(
                op="run", session=session, digest=plan.action.digest, slot=slot, output=directory
            )
            reply = run_tx(request, expected_service=service)
            src = directory
        else:
            directory.mkdir()
            reply = capture_record(
                client,
                session,
                directory / "record",
                plan.duration / 1e9,
                expected_service=service,
                **({"rx_trace": True} if plan.rx_trace else {}),
            )
            src = directory / "record/capture.sqlite"
    except ERRORS as exc:
        reply = failure(exc)
    facts = {
        k: v
        for k, v in reply.items()
        if k
        in (
            "session_id",
            "service_id",
            "task_id",
            "record_id",
            "request_id",
            "prepare_request_id",
            "commit_request_id",
            "slot",
            "cancel",
            "reason",
            "result",
            "exit_code",
            "unconfirmed",
            "result_file_error",
            "error",
            "source_sha256",
            "record_complete",
            "journal_complete",
        )
    }
    if reply["exit_code"] in (7, 130) and not reply.get("journal_complete"):
        facts.setdefault("unconfirmed", True)
    data = dict(execution=facts)
    if type(reply.get("end_ns")) is int:
        # 包含轮询和既有单次校验，只表示前台首次得到封存回复时的延后。
        data["foreground_after_end_ns"] = time.monotonic_ns() - reply["end_ns"]
    if slot is not None:
        data.update(slot=slot, calls=(reply.get("tx") or {}).get("calls"))
    if reply.get("result") == "CAPTURED" or (plan.action and reply.get("journal_complete")):
        try:
            data.update(evaluate(plan, src, directory, online=reply))
        except ERRORS as exc:
            data.update(failure(exc))
            if reply["exit_code"] in (3, 7, 130):
                data.update(outcome(reply["exit_code"], reply["reason"]))
    else:
        data.update(
            outcome(reply["exit_code"], reply["reason"]), pending=bool(facts.get("unconfirmed"))
        )
    if not plan.action and "record_queue_lost" not in data:
        # 原件不完整时不会进入规则扫描，沿用本轮封存核对取得的证据。
        data.update(record_queue_lost=reply.get("record_queue_lost"), process_queue_lost=None)
    return data


def run_experiment(a, plan, first, run_tx):
    from .client import Client

    root = new_dir(a.output)
    run_id = uuid.uuid4().hex
    rows = []
    stop = None
    client = Client()
    service = None
    n = None
    data = None
    declared = {
        k: (getattr(a, k) or "").strip() or None for k in ("board", "firmware", "condition")
    }
    try:
        (root / "plan.json").write_bytes(plan.raw)
        if plan.action:
            (root / "action.json").write_bytes(plan.action.text.encode("utf-8"))
        for n in range(1, plan.rounds + 1):
            slot = first + n - 1 if first is not None else None
            service = bind_session(client, plan, a.session, service, slot, plan.rounds - n + 1)
            if n == 1:
                manifest = dict(
                    preview_plan(plan),
                    run_id=run_id,
                    service_id=service,
                    session_id=a.session,
                    first_slot=first,
                    declared=declared,
                    tool_version=__version__,
                    experiment_schema=1,
                )
                write_result(root / "manifest.json", manifest)
            start = time.monotonic_ns()
            # 已进入单轮路径。执行回执到达前，不能把中断解释为零次调用。
            data = {"execution": {"unconfirmed": True}}
            data = run_round(client, plan, a.session, service, slot, root / f"round{n}", run_tx)
            data.update(round=n, run_id=run_id, processing_ns=time.monotonic_ns() - start)
            if rows and type(rows[-1].get("end_ns")) is int and type(data.get("start_ns")) is int:
                data["between_ns"] = data["start_ns"] - rows[-1]["end_ns"]
            if data["exit_code"]:
                stop = outcome(data["exit_code"], data["reason"])
            rows.append(save_round(root, n, data))
            data = None
            if stop:
                break
    except ERRORS as exc:
        if stop and stop["exit_code"] in (3, 7, 130) and isinstance(exc, OSError):
            stop["result_file_error"] = str(exc)
        else:
            stop = failure(exc)
        if data is not None and len(rows) < n:
            # 发布轮结果或计算摘要时中断也要保留实际回执，不登记未发布的文件。
            item = dict(stop, round=n, execution=data["execution"])
            if slot is not None:
                item.update(slot=slot, calls=data.get("calls"))
            rows.append(item)
    return summarize(
        root,
        "run",
        plan,
        rows,
        stop,
        first,
        run_id=run_id,
        session_id=a.session,
        service_id=service,
        declared=declared,
        stopped_at=n,
    )


def read_report(path):
    """派生报告损坏不妨碍重新读取原库。"""
    try:
        value = json.loads(
            path.read_bytes().decode("utf-8"),
            object_pairs_hook=_object,
            parse_constant=lambda x: None,
        )
    except (ValueError, RecursionError, FileNotFoundError):
        return {}
    return value if isinstance(value, dict) else {}


def verify_experiment(directory, output, plan_file=None, inputs=None, *, details=None):
    native = directory is not None
    origin = local(directory) if native else None
    manifest = {}
    summary = {}
    first = None
    if native:
        manifest = read_report(origin / "manifest.json")
        summary = read_report(origin / "summary.json")
        try:
            plan = load_plan(origin / "plan.json", frozen=True)
        except (MonitorError, OSError, ValueError) as exc:
            raise MonitorError("冻结的计划或动作不可用", 6) from exc
        first = manifest.get("first_slot")
        if plan.action and (type(first) is not int or not 1 <= first <= 17 - plan.rounds):
            first = None
    else:
        plan = load_plan(plan_file)
        if len(inputs) != plan.rounds:
            raise MonitorError("输入数量与计划轮数不符")
    root = new_dir(output)
    manifest_ok = not native or (
        manifest.get("experiment_schema") == 1
        and all(manifest.get(k) == v for k, v in preview_plan(plan).items())
        and all(manifest.get(k) for k in ("session_id", "service_id", "run_id"))
        and bool(plan.action) == (first is not None)
    )
    rows = []
    seen = set()
    differences = []
    execution = None
    if native:
        if (
            summary.get("run_id") == manifest.get("run_id")
            and summary.get("operation") == "experiment.run"
            and isinstance(summary.get("rounds"), list)
            and len(summary["rounds"]) == plan.rounds
            and all(isinstance(obj, dict) for obj in summary["rounds"])
        ):
            execution = {
                k: summary.get(k)
                for k in ("result", "reason", "exit_code", "started", "planned", "passed")
            }
        else:
            differences.append("EXECUTION_UNKNOWN")
    if not manifest_ok:
        differences.append("MANIFEST_MISMATCH")
    stop = None
    for n in range(1, plan.rounds + 1):
        old = {}
        expected = {}
        original = None
        if native:
            rd = origin / f"round{n}"
            if not rd.exists() and not (
                execution and summary["rounds"][n - 1].get("result") != "NOT_RUN"
            ):
                if any((origin / f"round{i}").exists() for i in range(n + 1, plan.rounds + 1)):
                    stop = outcome(6, "MISSING_ROUND")
                break
            src = rd if plan.action else rd / "record/capture.sqlite"
        else:
            src = local(inputs[n - 1])
        target = root / f"round{n}"
        target.mkdir()
        try:
            if native:
                ep = rd / "evaluation.json"
                old = read_report(ep)
                original = old.get("execution")
                if not isinstance(original, dict):
                    original = None
                if original and original.get("unconfirmed") and execution is not None:
                    execution["unconfirmed"] = True
                if execution and (
                    not ep.is_file()
                    or digest(ep) != summary["rounds"][n - 1].get("evaluation_sha256")
                ):
                    differences.append(f"round{n}.evaluation")
                expected = dict(
                    old,
                    session_id=manifest.get("session_id"),
                    service_id=manifest.get("service_id"),
                )
                if plan.action and first:
                    expected["slot"] = first + n - 1
                for key in ("task_id", "record_id", "source_sha256"):
                    if original and original.get(key) and not expected.get(key):
                        expected[key] = original[key]
                if not (rd / "record/capture.sqlite").is_file():
                    raise MonitorError("原轮记录缺失", 6)
            data = evaluate(plan, src, target, expected=expected)
            if native:
                if (
                    old.get("round") != n
                    or old.get("run_id") != manifest.get("run_id")
                    or not expected.get("record_id")
                    or (plan.action and not expected.get("task_id"))
                ):
                    data.update(outcome(6, "UNBOUND_ROUND"))
                if old.get("pending"):
                    data["digest_first_seen"] = "verify"
                if any(
                    data.get(k) != old.get(k)
                    for k in ("exit_code", "result", "reason", "checks", "event", "rx")
                ):
                    differences.append(f"round{n}.verdict")
                if execution and any(
                    summary["rounds"][n - 1].get(k) != old.get(k)
                    for k in ("exit_code", "result", "reason", "record_id", "round")
                ):
                    differences.append(f"round{n}.index")
                if plan.rx_trace and old.get("trace") != data.get("trace"):
                    differences.append(f"round{n}.trace")
                if not plan.action and (
                    "rx_diagnosis" in old
                    or (execution and "rx_diagnosis" in summary["rounds"][n - 1])
                ):
                    from .rx_diagnosis import brief

                    detail = data.get("rx_diagnosis", {})
                    gaps = rd / "rx-gaps.jsonl"
                    try:
                        changed = detail.get("sha256") and (
                            not gaps.is_file()
                            or gaps.resolve().parent != rd.resolve()
                            or digest(gaps) != detail["sha256"]
                        )
                    except OSError:
                        changed = True
                    if (
                        old.get("rx_diagnosis") != detail
                        or changed
                        or (
                            execution
                            and summary["rounds"][n - 1].get("rx_diagnosis") != brief(detail)
                        )
                    ):
                        differences.append(f"round{n}.rx_diagnosis")
                if plan.action:
                    single = read_report(rd / "result.json")
                    if (
                        not original
                        or any(
                            original.get(k) != single.get(k)
                            for k in ("task_id", "record_id", "result", "exit_code", "reason")
                        )
                        or single.get("rx") != old.get("rx")
                    ):
                        differences.append(f"round{n}.tx")
            identity = (data.get("session_id"), data.get("record_id"))
            sha = data.get("source_sha256")
            if sha and (sha in seen or (all(identity) and identity in seen)):
                data.update(outcome(6, "DUPLICATE_RECORD"))
            if sha:
                seen.update([sha, identity])
        except ERRORS as exc:
            data = failure(exc)
        data.update(round=n, execution=original, input=str(src))
        if details is not None:
            details.append(data)
        rows.append(save_round(root, n, data))
        if data["exit_code"] == 130:
            stop = outcome(130, "INTERRUPTED")
            break
    if not manifest_ok and stop is None:
        stop = outcome(6, "MANIFEST_MISMATCH")
    if execution and not stop:
        actual = select_result(rows) if rows else outcome(10, "NO_ROUNDS")
        if (
            execution.get("exit_code") != actual["exit_code"]
            or execution.get("result") != actual["result"]
            or execution.get("reason") != actual["reason"]
            or summary.get("declared") != manifest.get("declared")
            or any(
                summary.get(k) != manifest.get(k)
                for k in ("service_id", "session_id", "source", "kind")
            )
            or execution.get("started") != len(rows)
            or execution.get("planned") != plan.rounds
            or execution.get("passed") != sum(r["result"] == "PASS" for r in rows)
        ):
            differences.append("GROUP_RESULT")
    return summarize(
        root,
        "verify",
        plan,
        rows,
        stop,
        first,
        origin="native" if native else "imported",
        run_id=manifest.get("run_id"),
        execution=execution,
        execution_known=execution is not None,
        differences=differences,
        declared=manifest.get("declared"),
        definition=preview_plan(plan),
        original_tool_version=manifest.get("tool_version"),
    )
