"""按同一规则重算两个独立批次。声明不同、时钟不明或原执行未确认时不放行。"""

from .experiment import (
    envelope,
    new_dir,
    outcome,
    publish_summary,
    verify_experiment,
    write_result,
)


def compare_metrics(base, candidate):
    rows = []

    def add(name, metric, unit, x, y):
        delta = y - x if type(x) in (int, float) and type(y) in (int, float) else None
        rows.append(dict(name=name, metric=metric, unit=unit, base=x, candidate=y, delta=delta))

    for name, left in base.get("checks", {}).items():
        right = candidate["checks"][name]
        for k in ("matched", "violations", "repeats", "jumps"):
            if k in left["counts"]:
                add(name, k, "count", left["counts"][k], right["counts"][k])
        for k in sorted(left["metrics"].keys() | right["metrics"].keys()):
            if k in ("max_silence_ns", "min_ns", "max_ns", "dlc"):
                add(
                    name,
                    k,
                    "ns" if k.endswith("_ns") else "histogram",
                    left["metrics"].get(k),
                    right["metrics"].get(k),
                )
        add(name, "first_violation", "frame", left["first_violation"], right["first_violation"])
    diag = base.get("rx_diagnosis", {})
    other = candidate.get("rx_diagnosis", {})
    if diag.get("status") == other.get("status") == "COMPLETE":
        add("record", "host_gap_intervals", "count", diag["intervals"], other["intervals"])
        add(
            "record",
            "longest_gap_ns",
            "ns",
            (diag["longest"] or {}).get("gap_ns"),
            (other["longest"] or {}).get("gap_ns"),
        )
    if "tx" in base:
        add("echo", "reason", "status", base["reason"], candidate["reason"])
        add(
            "echo",
            "observed_delay_ns",
            "ns",
            (base.get("rx") or {}).get("observed_delay_ns"),
            (candidate.get("rx") or {}).get("observed_delay_ns"),
        )
    add("record", "elapsed_ns", "ns", base.get("elapsed_ns"), candidate.get("elapsed_ns"))
    return rows


def compare_runs(a):
    root = new_dir(a.output)
    left, right = [], []
    base = verify_experiment(a.base, root / "base", details=left)
    other = verify_experiment(a.candidate, root / "candidate", details=right)
    blockers = []

    def block(field, x, y):
        blockers.append(dict(field=field, base=x, candidate=y))

    def same(x, y, fields, scope="", required=False):
        for key in fields:
            if x.get(key) != y.get(key) or (required and x.get(key) is None):
                block(scope + key, x.get(key), y.get(key))

    x, y = base["definition"], other["definition"]
    same(x, y, ("kind", "source", "bus", "rounds", "duration_ns", "checks", "action", "rx_trace"))
    d1, d2 = base.get("declared"), other.get("declared")
    if not isinstance(d1, dict) or not isinstance(d2, dict):
        block("declared", d1, d2)
    else:
        same(d1, d2, ("condition",), required=True)
        same(d1, d2, ("board",), required=x["source"] == "device")
        if x["source"] == "device":
            if not d1.get("firmware") or not d2.get("firmware"):
                block("firmware", d1.get("firmware"), d2.get("firmware"))
    for result, allowed in ((base, (0,)), (other, (0, 9))):
        original = result.get("execution") or {}
        if (
            result["exit_code"] not in allowed
            or original.get("exit_code") != result["exit_code"]
            or result["differences"]
            or original.get("unconfirmed")
        ):
            block("execution", base["execution"], other["execution"])
            break
    hashes = {r.get("source_sha256") for r in left}
    identities = {(r.get("session_id"), r.get("record_id")) for r in left}
    if any(
        r.get("source_sha256") in hashes or (r.get("session_id"), r.get("record_id")) in identities
        for r in right
    ):
        block("reused_record", base["run_id"], other["run_id"])
    for n, (old, new) in enumerate(zip(left, right), 1):
        prefix = f"round{n}."
        same(old, new, ("service_version",), prefix, True)
        same(old, new, ("model", "tick_ns"), prefix)
        if x.get("rx_trace") or y.get("rx_trace"):
            t1, t2 = old.get("trace", {}), new.get("trace", {})
            if t1.get("status") != "COMPLETE" or t2.get("status") != "COMPLETE":
                block(prefix + "trace", t1.get("status"), t2.get("status"))
            same(t1, t2, ("version", "clock", "python"), prefix + "trace.", True)
        if left and right:
            for key in ("model", "tick_ns", "service_version"):
                if old.get(key) != left[0].get(key) or new.get(key) != right[0].get(key):
                    block(prefix + "changed_" + key, old.get(key), new.get(key))
        if x["source"] == "device" and (not old.get("model") or not new.get("model")):
            block(prefix + "model", old.get("model"), new.get("model"))
        for name, c in old.get("checks", {}).items():
            rc = new.get("checks", {}).get(name, {})
            if c["timebase"] != rc.get("timebase") or c["timebase"] in ("unknown", "mixed"):
                block(prefix + name + ".timebase", c["timebase"], rc.get("timebase"))
    comparable = not blockers
    code = next((c for c in (130, 1, 5, 6) if c in (base["exit_code"], other["exit_code"])), None)
    code = code or (other["exit_code"] if comparable else 10)
    pairs = []
    if comparable:
        for n, (old, new) in enumerate(zip(left, right), 1):
            pairs.append(
                dict(
                    round=n,
                    base_record=old["record_id"],
                    candidate_record=new["record_id"],
                    metrics=compare_metrics(old, new),
                )
            )
    reason = {0: "WITHIN_RULES", 9: "CANDIDATE_VIOLATION", 10: "NOT_COMPARABLE"}.get(
        code, "INPUT_ERROR"
    )
    summary = dict(
        envelope("compare"),
        **outcome(code, reason),
        comparable=comparable,
        blockers=blockers,
        scope=("full" if len(right) == x["rounds"] else "prefix") if comparable else None,
        base=base["run_id"],
        candidate=other["run_id"],
        source=x["source"],
        paired=len(pairs),
    )
    write_result(
        root / "comparison.json",
        dict(
            summary,
            pairs=pairs,
            originals=dict(base=left, candidate=right),
            declared=dict(base=d1, candidate=d2),
        ),
    )
    return publish_summary(root, summary)
