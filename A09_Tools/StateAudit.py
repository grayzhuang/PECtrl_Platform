# SPDX-License-Identifier: Apache-2.0
"""主机侧状态审核。只产出候选清单与断言，不自动接受任何变化。"""
import argparse
from difflib import unified_diff
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import re
import subprocess
from xml.etree import ElementTree as ET
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
TEST = Path("A07_Tests/Integration/Drive")
PROFILES = {"formal": (0, 0, 0), "UT": (1, 0, 0), "IT": (0, 1, 0),
            "UT+IT": (1, 1, 0), "virtual": (0, 0, 1), "board-mock": (0, 1, 0)}
HEADER, SEAL = "StateZero.h", "StateReview.json"


def sources(root):
    return {p.relative_to(root).as_posix(): p.read_bytes() for p in sorted(root.glob("A0[0-69]_*/**/*"))
            if p.suffix.lower() in (".c", ".h") and p.is_file() and p.resolve().is_relative_to(root)}


def parse(root, files, profile):
    """一次审查翻译单元。PC 寄存器替身只用于观察板端实例，不冒充目标编译。"""
    unit, integration, virtual = PROFILES[profile]
    args = ["clang", "-x", "c", "-std=c99", "-fsyntax-only", "-Xclang", "-ast-dump=json",
            "-IA07_Tests/Mock/F28335", "-IA03_ControlLib", '-DPE_PARAM_SOURCE="host"',
            f"-DPE_UNIT_TEST={unit}", f"-DPE_INTEGRATION_TEST={integration}"]
    if profile == "board-mock" or integration:
        args.append("-DPE_CCS_TUNE=1")
    if virtual:
        args.append("-DPE_VIRTUAL_IO=1")
    headers = [p for p in files if p.endswith(".h")]
    args.extend("-I" + folder for folder in sorted({Path(h).parent.as_posix() for h in headers}))
    lines = [f'#include "{p}"' for p in headers]
    for p in files:
        if p.endswith((".h", "Ref_SFun.c")) or (not virtual and p.endswith("PC_PWM_ISR.c")):
            continue
        if p.endswith("F28335_Main.c"):
            if profile != "board-mock":
                continue
        else:
            lines.append("#define main main_" + Path(p).stem)
        lines.extend([f'#include "{p}"', "#undef main"])
    result = subprocess.run(args + ["-"], input="\n".join(lines).encode(), cwd=root,
                            stdout=subprocess.PIPE, check=True)
    return json.loads(result.stdout)["inner"]


def location(loc):
    return loc.get("expansionLoc", loc)


def walk(node):
    yield node
    for child in node.get("inner", ()):
        yield from walk(child)


def source(node, data):
    span = node["range"]
    lo, hi = (location(span[k]) for k in ("begin", "end"))
    text = data[lo["offset"]:hi["offset"] + hi["tokLen"]].decode("utf-8")
    return " ".join(re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S).split())


def events(node, data, owner, storage):
    """保留写入、取址和出口的上下文。只定位潜在别名，不声称完成指针分析。"""
    for n in walk(node):
        kind, op = n.get("kind"), n.get("opcode")
        typ = n.get("type", {}).get("qualType", "")
        if kind == "VarDecl" and (node is n or n.get("storageClass") == "static"):
            if n.get("storageClass") == "extern":
                continue
            key = "initial" if typ.startswith("const ") or "*const" in typ else "storage"
        elif kind in ("ParmVarDecl", "VarDecl") and "*" in typ:
            key = "pointer"
        elif kind == "UnaryOperator" and op == "&":
            key = "address"
        elif kind in ("ReturnStmt", "GotoStmt"):
            key = "exit"
        elif kind == "IfStmt":
            condition = source(n["inner"][0], data)
            if any(x.get("kind") in ("ReturnStmt", "GotoStmt") for x in walk(n)):
                yield "exit", owner + " if " + condition
            if re.search(r"->|\.|\bPE_(?:RUN|FAILURE|STANDBY)\b", condition):
                yield "guard", owner + " if " + condition
            continue
        elif kind == "CallExpr":
            call = source(n, data)
            # --base 也可能来自符号迁移前的版本。
            if not re.match(r"(?:(?:__builtin_)?mem\w+|.*(?:Rst|Reset|Latch\w*|Init|Rebind|Commit)|"
                            r"Drive_Mode_Set|Drive_Flt_Finish|Drive_RTE_Inhibit|change_mode|pe_rte_inhibit)\s*\(", call):
                continue
            key = "transfer"
        elif kind == "CompoundAssignOperator" or op in ("=", "++", "--"):
            lhs = source(n["inner"][0], data)
            if (lhs not in storage and not re.search(r"\.|->|\*|\[", lhs)
                    and not typ.startswith(("Struct_", "Enum_", "Union_", "Pe"))):
                continue
            key = "write"
        else:
            continue
        yield key, owner + " " + source(n, data)


def collect(nodes, files, *, baseline=False):
    records, audit = {}, {}
    declarations = {}
    storage = set()
    path = ""
    for i, n in enumerate(nodes):
        loc = location(n.get("loc", {}))
        if "file" in loc:
            path = Path(loc["file"]).as_posix()
        if path not in files or "offset" not in loc:
            continue
        kind, name = n["kind"], n.get("name")
        # Clang 会诊断不兼容的 C 类型，兼容原型的形参名和顶层限定符需另行比对。
        if not baseline and kind == "FunctionDecl" and not n.get("isImplicit"):
            params = tuple((arg.get("name"), arg["type"]["qualType"].replace("_Bool", "bool"))
                           for arg in n.get("inner", []) if arg["kind"] == "ParmVarDecl")
            signature = (n["type"]["qualType"].replace("_Bool", "bool"), params)
            origin, expected = declarations.setdefault(name, (path, signature))
            if any(not key for key, _ in params) or signature != expected:
                raise ValueError(f"{name} 声明与定义的签名或形参名不一致，请核对 {origin} 和 {path}")
        if kind == "RecordDecl" and n.get("completeDefinition"):
            if not name and nodes[i+1]["kind"] == "TypedefDecl":
                name = nodes[i+1]["name"]
            if not name or name in records or n["tagUsed"] != "struct":
                raise ValueError(f"{path} 有未识别的复合声明，请单独审核")
            members = [(x["name"], x["type"]["qualType"]) for x in n["inner"] if x["kind"] == "FieldDecl"]
            records[name] = members
            audit.setdefault("fields", []).extend(f"{path} {name}.{k} {t}" for k, t in members)
        if kind == "VarDecl" or (kind == "FunctionDecl" and
                                any(x["kind"] == "CompoundStmt" for x in n.get("inner", []))):
            if kind == "VarDecl":
                storage.add(name)
            local = {x["name"] for x in walk(n) if x.get("kind") == "VarDecl" and x.get("storageClass") == "static"}
            for key, event in events(n, files[path], f"{path} {name}", storage | local):
                audit.setdefault(key, []).append(event)
    return records, audit


def leaves(records, typ, prefix=""):
    """展开真实维数。指针指向的对象由持有者说明，绝不自动解引用。"""
    name = typ.split("[")[0].strip()
    # CCS 编辑区整体为 volatile，按底层记录展开，叶子类型和指针仍保留限定符。
    record = re.sub(r"^(?:(?:const|volatile)\s+)+", "", name)
    dims = [range(int(x)) for x in re.findall(r"\[(\d+)\]", typ)]
    if typ.count("[") != len(dims):
        raise ValueError(f"{prefix} 的数组界未确定")
    for indices in product(*dims):
        current = prefix + "".join(f"[{index}]" for index in indices)
        if record in records:
            for key, child in records[record]:
                yield from leaves(records, child, f"{current}.{key}" if current else key)
        else:
            yield current, name


def zero_assertions(records, group, access):
    """为已审共同零态展开断言，数据归属由具体产品指定。"""
    before, after = [], []
    for key, typ in leaves(records, group):
        if "*" in typ or typ not in ("float", "_Bool", "bool", "uint32_t", "uint16_t", "int32_t", "int16_t"):
            raise ValueError(f"{typ} {key} 需单独审定初值和来源")
        before.append(f"    CHECK({access}.{key} != 0);")
        after.append(f"    if ({access}.{key} != 0) return false;")
    return before, after


def header(records):
    """双三相运行组。新增互斥或特殊语义成员时另审向量，不自动豁免。"""
    if dict(records["Struct_Drive_State"]).get("Ctrl") != "Struct_Mtr_Ctrl_State":
        raise ValueError("Struct_Drive_State.Ctrl 归属改变，请复审清理入口")
    before, after = zero_assertions(records, "Struct_Mtr_Ctrl_State", "State->Ctrl")
    return "\n".join([
        "/* SPDX-License-Identifier: Apache-2.0 */",
        "/**",
        " * @file StateZero.h",
        " * @brief 由 StateAudit.py 生成的运行组非零激活与退出清零断言。",
        " */",
        "",
        "/**",
        " * @brief 确认退出前每个运行状态成员均已非零激活。",
        " *",
        " * @param[in]  State  即将退出运行的驱动状态",
        " *",
        " * @retval 0  全部运行成员已激活。",
        " * @retval 1  至少一项仍为零。",
        " */",
        "static int Test_Run_State(const Struct_Drive_State *State)", "{", *before, "    return 0;", "}", "",
        "/**",
        " * @brief 检查退出后运行组所有成员是否归零。",
        " *",
        " * @param[in]  State  完成退出处理后的驱动状态",
        " *",
        " * @retval true   所有运行成员均为零。",
        " * @retval false  至少一项未清零。",
        " */",
        "static bool Test_Stopped(const Struct_Drive_State *State)", "{", *after, "    return true;", "}", ""
    ])


def models(root):
    result = []
    for file in sorted((root / "A06_Simulation").rglob("*")):
        if file.suffix == ".slx":
            with ZipFile(file) as package:
                for path in sorted(package.namelist()):
                    if not path.startswith("simulink/systems/") or not path.endswith(".xml"):
                        continue
                    for block in ET.fromstring(package.read(path)).iter("Block"):
                        kind = block.get("BlockType", "")
                        if re.search("Delay|Memory|Discrete|DataStore|S-Function", kind):
                            params = [(x.get("Name"), x.text) for x in block.findall("P")
                                      if re.search("Initial|Length|SampleTime|FunctionName", x.get("Name", ""))]
                            result.append(f"{file.name} {path} {block.get('SID')} {kind} {block.get('Name')} {params}")
        elif file.suffix == ".m" or file.name.endswith("SFun.c"):
            for line in file.read_text(encoding="utf-8-sig").splitlines():
                if re.search(r"\bpersistent\b|\bstatic\b|ss\w*(?:States|Work)", line):
                    result.append(f"{file.name} {line.strip()}")
    return result


def scan(root, *, baseline=False):
    files = sources(root)
    if not files:
        raise ValueError(f"{root} 缺少待审源码")
    audit = {"Simulink": {"memory": models(root)}}
    common = None
    for profile in PROFILES:
        records, audit[profile] = collect(parse(root, files, profile), files, baseline=baseline)
        generated = None if baseline else header(records)
        if profile == "formal":
            common = generated
        elif generated != common:
            raise ValueError(f"{profile} 改变运行状态布局，请分开审核")
        fields = audit[profile]["fields"]
        print(f"{profile}  struct={len(records)}  fields={len(fields)}  storage={len(audit[profile].get('storage', []))}")
        owners = ("Struct_F28335_Target", "Struct_Board", "Struct_Loop_State")
        if baseline and "PeTarget" in records:
            owners = ("PeTarget", "PeBoard", "PeLoop")
        audit[profile]["instances"] = [f"{owner}.{k} {t}" for owner in owners
                                       for k, t in leaves(records, owner)]
    return audit, common


def seals(audit):
    return {p: {k: sha256(json.dumps(v, ensure_ascii=False).encode()).hexdigest() for k, v in a.items()}
            for p, a in audit.items()}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--base", type=Path, help="额外与旧源码目录对照，含未提交的源文件")
    cli.add_argument("--report", action="store_true", help="在 Build/StateAudit 导出候选，不更新已审基线")
    opts = cli.parse_args()
    audit, generated = scan(ROOT)
    current = seals(audit)
    if opts.report:
        folder = ROOT / "Build/StateAudit"
        folder.mkdir(parents=True, exist_ok=True)
        for name, obj in ((SEAL, current), ("inventory.json", audit)):
            (folder / name).write_text(json.dumps(obj, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        (folder / HEADER).write_text(generated, encoding="utf-8")
    if opts.base:
        old, _ = scan(opts.base.resolve(), baseline=True)
        for profile, groups in audit.items():
            for key in sorted(groups.keys() | old[profile].keys()):
                for line in unified_diff(old[profile].get(key, []), groups.get(key, []),
                                         "base", profile + "/" + key, n=0, lineterm=""):
                    print(line)
    path = ROOT / TEST / SEAL
    approved = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    changes = [f"{p}/{k}" for p in current.keys() | approved.keys()
               for k in current.get(p, {}).keys() | approved.get(p, {}).keys()
               if current.get(p, {}).get(k) != approved.get(p, {}).get(k)]
    path = ROOT / TEST / HEADER
    if not path.exists() or path.read_text(encoding="utf-8") != generated:
        changes.append(HEADER)
    if changes:
        raise SystemExit("REVIEW 待审状态差异 " + ", ".join(sorted(changes)) + "\n用 --base 旧源码目录 --report 定位差异，核实初值、写入和退出路径。")
    print("StateAudit PASS  INFO 扫描结果与已审基线一致，行为和目标构建另验。")


if __name__ == "__main__":
    main()
