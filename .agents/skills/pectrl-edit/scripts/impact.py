# SPDX-License-Identifier: Apache-2.0
"""只读定位公开源码中的 C 符号。默认核对控制库引用、PI、端口、调用路径、测试分派和多实例隔离。"""
import argparse
import csv
from collections import defaultdict, deque
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[4]
TREES = ("A00_Products", "A01_BSW", "A02_ASW", "A03_ControlLib", "A04_Interface",
         "A05_RTE", "A06_Simulation", "A07_Tests", "A09_Tools")
PUBLIC, AXIS = "PI_Reg_Step", "PI_Axis_Step"
AXIS_HEADER = "A03_ControlLib/Common/Regulator/PI_Reg_Internal.h"
PI, DTP = "A03_ControlLib/Common/Regulator/PI_Reg.c", "A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c"
LOOP, MOTOR = "A02_ASW/Loop_Ctrl.c", "A02_ASW/Mtr_Ctrl.c"
RTE_TEST, DRIVE_TEST = "A07_Tests/Integration/RTE/Test_Loop_RTE.c", "A07_Tests/Integration/Drive/Test_Drive_Ctrl.c"
CMAKE = "A07_Tests/CMakeLists.txt"
IMPORTER = "A06_Simulation/Simulink/BuildPeLibrary.m"
INPUTS = ["Err", "Kp", "Ki_Ts", "Lower", "Upper", "Integral"]
OUTPUTS = ["Cmd", "Next_Integral"]


def sources():
    files = {}
    for tree in TREES:
        base = ROOT / tree
        if not base.resolve().is_relative_to(ROOT):
            continue
        for path in sorted(base.rglob("*")):
            name = path.relative_to(ROOT).as_posix()
            if path.suffix.lower() not in (".c", ".h", ".m") and name != CMAKE:
                continue
            if path.is_file() and path.resolve().is_relative_to(base.resolve()):
                files[name] = path.read_text(encoding="utf-8-sig")
    return files


# 掩去注释和字面量，保留偏移和行号。只解析项目常用的 C 函数定义形式。
IGNORED = re.compile(r"""/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'""", re.S)
DECL = re.compile(r"[ \t]*(?:(?:static|inline|extern|const|__interrupt)\s+)*([A-Za-z_]\w*)[ \t*]+")
FUNCTION = re.compile(r"(?m)^" + DECL.pattern + r"([A-Za-z_]\w*)\s*\([^;{}]*\)\s*\{")
CALL = re.compile(r"\b([A-Za-z_]\w*)\s*\(")


def mask(match):
    return re.sub(r"[^\n]", " ", match[0])


def functions(code):
    end = 0
    for m in FUNCTION.finditer(code):
        if m.start() < end or m[1] in ("return", "else"):
            continue
        depth = 1
        for brace in re.finditer(r"[{}]", code[m.end():]):
            depth += 1 if brace[0] == "{" else -1
            if depth == 0:
                end = m.end() + brace.start()
                yield m[2], "static" in m[0].split(), m.end(), end
                break


def references(file, code, token, owners, refs, review):
    for m in token.finditer(code):
        line = code.count("\n", 0, m.start()) + 1
        item = {"file": file, "line": line, "kind": "reference"}
        refs[m[0]].append(item)
        tail = code[m.end():].lstrip()
        if not tail.startswith("("):
            continue
        # 只在当前调用的顶层逗号处分隔，保留嵌套函数、复合字面量和数组下标。
        level, start, args = 1, 1, []
        for pos, ch in enumerate(tail[1:], 1):
            if ch in "([{":
                level += 1
            elif ch in ")]}":
                level -= 1
            if level == 0 or (ch == "," and level == 1):
                arg = " ".join(tail[start:pos].split())
                if arg or args:
                    args.append(arg)
                start = pos + 1
            if level == 0:
                break
        if level:
            review.append(f"{file}:{line} 未识别完整参数列表")
            continue
        prefix = code[code.rfind("\n", 0, m.start())+1:m.start()]
        match = DECL.fullmatch(prefix)
        end = tail[start:].lstrip()[:1]
        if match and match[1] not in ("return", "else") and end in (";", "{"):
            item.update(kind="definition" if end == "{" else "declaration", returns=match[1])
        else:
            item["kind"] = "call"
            if m.start() in owners:
                item["caller"] = owners[m.start()]
        item["args"] = args


def scan(files, symbol, review):
    # 以 (文件, 函数名) 区分不同翻译单元中的同名 static 函数。
    refs, bodies, exports, calls = defaultdict(list), {}, defaultdict(list), defaultdict(list)
    token = re.compile(r"\b(?:PI_Reg_Step|PI_Axis_Step)\b" if symbol == PUBLIC else rf"\b{symbol}\b")
    for file, text in files.items():
        if file.lower().endswith(".m"):
            for line, row in enumerate(text.splitlines(), 1):
                if not row.lstrip().startswith("%"):
                    for name in dict.fromkeys(token.findall(row)):
                        refs[name].append({"file": file, "line": line, "kind": "matlab"})
            continue
        if file == CMAKE or (symbol != PUBLIC and not token.search(text)):
            continue
        code = IGNORED.sub(mask, text)
        owners = {}
        for name, local, start, end in functions(code):
            key = (file, name)
            bodies[key] = (start, end)
            if not local:
                exports[name].append(key)
            for call in CALL.finditer(code, start, end):
                owners[call.start()] = name
                calls[key].append((call[1], call.start()))
        references(file, code, token, owners, refs, review)
    graph = defaultdict(list)
    for node, sites in calls.items():
        file = node[0]
        for name, pos in sites:
            local = (file, name)
            targets = [local] if local in bodies else exports[name]
            if len(targets) == 1:
                graph[node].append((targets[0], files[file].count("\n", 0, pos) + 1))
    return refs, bodies, graph


def trace(graph, start, target, exclude):
    """只沿已定位的调用点找一条最短证据链。重名歧义和递归不能伪造连通性。"""
    pending, seen = deque([(start, [])]), {start, exclude}
    while pending:
        node, path = pending.popleft()
        for dest, line in graph[node]:
            if dest in seen:
                continue
            route = path + [(node, line, dest)]
            if dest == target:
                return route
            seen.add(dest)
            pending.append((dest, route))
    return []


def check_paths(graph, result, review, use_axis, consumers, isolation):
    # 端点来自实际运行和测试入口。按当版 PI 调用者找中间段，重命名不要求恢复包装层。
    tick = ("A05_RTE/Loop_RTE.c", "Loop_RTE_Step")
    board = ("A00_Products/DTP/F28335/F28335_Target.c", "F28335_Target_IO_Step")
    speed_check = (MOTOR, "Spd_Ctrl_Step")
    scalar = (PI, PUBLIC)
    terminal = (PI, AXIS) if use_axis else scalar
    scalar_path = (scalar, terminal) if use_axis else (scalar,)
    routes = {
        "loop": (tick, *scalar_path),
        "adapter": ((LOOP, "Loop_Ctrl_Step"), *scalar_path),
        "independent": ((RTE_TEST, "Test_Two_Ch"), tick),
    }
    for label, start, file in (
        ("speed", board, MOTOR), ("speed_checked", speed_check, MOTOR),
        ("current", board, DTP), ("current_ref", (DTP, "Cur_Ctrl_By_Ref_Step"), DTP),
        ("isolation", (isolation, "Test_Isolation"), DTP),
    ):
        sites = consumers[file]
        if start[0] and len(sites) == 1 and sites[0].get("caller"):
            node = (file, sites[0]["caller"])
            routes[label] = (start, terminal) if node == start else (start, node, terminal)
    paths, sites = {}, {}
    for label, points in routes.items():
        names = [points[0][1]]
        for src, dst in zip(points, points[1:]):
            # 已核准参数的速度支路不能靠另一支路的 Spd_Ctrl_Step 补齐。
            segment = trace(graph, src, dst, speed_check if label == "speed" else None)
            if not segment:
                review.append(f"{src[0]} 的 {src[1]} 未追踪到 {dst[0]} 的 {dst[1]}")
                break
            for caller, line, callee in segment:
                names.append(callee[1])
                sites[caller, line, callee] = dict(file=caller[0], line=line, caller=caller[1], callee=callee[1])
        else:
            paths[label] = names
    result.update(call_paths=paths, call_sites=list(sites.values()))


def check_pi(refs, review, fail, use_axis):
    params = ["float " + name for name in INPUTS] + ["float *" + name for name in OUTPUTS]
    signatures = [(PUBLIC, "A03_ControlLib/Common/Regulator/PI_Reg.h")]
    if use_axis:
        signatures.append((AXIS, AXIS_HEADER))
    for name, header in signatures:
        expected = params if name == PUBLIC else params + ["float *Raw_Value"]
        for kind, file in (("declaration", header), ("definition", PI)):
            found = [r for r in refs[name] if r["kind"] == kind]
            if len(found) != 1 or found[0]["file"] != file:
                review.append(f"{file} 需要唯一的 {name} {kind}，请核对声明、定义和条件编译")
                continue
            args = [re.sub(r"\s*\*\s*", " *", arg) for arg in found[0]["args"]]
            if found[0]["returns"] != "uint16_t" or args != expected:
                (fail if name == PUBLIC and kind == "declaration" else review).append(
                    f"{file}:{found[0]['line']} 的 {name} 返回值或参数与当前约定不符")
        for ref in refs[name]:
            if ref["kind"] == "call" and len(ref["args"]) != len(expected):
                fail.append(f"{ref['file']}:{ref['line']} 的 {name} 应有 {len(expected)} 个实参")

    public = [r for r in refs[PUBLIC] if r["kind"] == "call"]
    for file, caller in ((LOOP, "Loop_Step"),
                         ("A07_Tests/Unit/ControlLib/Test_PI_Reg.c", "Test_PI_Lim"),
                         ("A07_Tests/Unit/ControlLib/Test_PI_Reg.c", "Test_Bad_In"),
                         ("A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c", "Test_Signal")):
        if not any(r["file"] == file and r.get("caller") == caller for r in public):
            review.append(f"{file} 的 {caller} 未找到预期的 {PUBLIC} 直接调用")
    if use_axis:
        for r in public:
            if r["file"] in (DTP, MOTOR):
                review.append(f"{r['file']}:{r['line']} 核对直接调用 {PUBLIC} 的校验责任")

    target = AXIS if use_axis else PUBLIC
    consumers = {MOTOR: [], DTP: []}
    if use_axis:
        consumers[PI] = []
    for r in refs[target]:
        if r["kind"] != "call" or r["file"].startswith("A07_Tests/"):
            continue
        file = r["file"]
        if file in consumers:
            consumers[file].append(r)
        elif use_axis:
            review.append(f"{file}:{r['line']} 新的 {AXIS} 调用方需复核参数校验责任")
    for file, sites in consumers.items():
        if len(sites) != 1:
            review.append(f"{file} 的 {target} 调用点为 {len(sites)} 个，复核职责和路径")
        for site in sites:
            if not use_axis or len(site["args"]) != 9:
                continue
            args = [re.sub(r"\s+", "", a) for a in site["args"]]
            # 同类型输出的交换、重叠可明确判错。未知表达式必须保留待审。
            if file == PI:
                valid = args[:8] == INPUTS + OUTPUTS and args[8].startswith("&")
            elif file == MOTOR:
                valid = args[5:] == ["State->Integral", "&State->Trq_Cmd", "&State->Integral", "&Raw"]
            else:
                valid = args[5:] == ["Integral_Old->X[i]", "&Volt", "&Out->Integral_Cand.X[i]", "&Out->Volt_PI_Pre_Sat.X[i]"]
            if not valid:
                swapped = args[7:] in (["&Raw", "&State->Integral"], ["&Out->Volt_PI_Pre_Sat.X[i]", "&Out->Integral_Cand.X[i]"])
                issues = fail if swapped or len(set(args[6:])) < 3 else review
                issues.append(f"{file}:{site['line']} 请复核 {site.get('caller')} 传入 {AXIS} 的参数和输出顺序")
    return consumers


def check_mapping(files, result, review):
    importer = IMPORTER
    # 检查导入脚本中的声明，实际生成结果由 BuildPeLibrary 另行验证。
    matlab = re.sub(r"(?m)^\s*%.*$", "", files.get(importer, ""))
    flat = re.sub(r"\.\.\.|\s+", "", matlab)
    mapped = re.search(r"\bexpected\s*=\s*\{(.*?)\}", matlab, re.S)
    names = re.findall(r"'(\w+)'", mapped[1]) if mapped else []
    result["mapping"] = {"file": importer, "argument_order": names}
    if names != INPUTS + OUTPUTS:
        review.append(f"{importer} 的 expected 参数顺序与 PI 约定不符")
    for part in ("source=fullfile(root,'A03_ControlLib','Common','Regulator')", "IncludePaths=source",
                 "InterfaceHeaders='PI_Reg.h'", "SourceFiles=fullfile(source,'PI_Reg.c')",
                 "getFunctions(importer.ParseInfo,'PI_Reg_Step')", "isequal({args.Name},expected)",
                 "forindex=7:8", "args(index).Scope='Output'", "args(index).Size='1'",
                 "ReturnArgument.Label='is_Valid'", "importer.import('Functions',{'PI_Reg_Step'})"):
        if part not in flat:
            review.append(f"{importer} 中未识别映射项 {part}")
    counts = re.search(r"isequal\s*\(\s*ports\(1:2\)\s*,\s*\[\s*(\d+)[,\s]+(\d+)\s*\]\s*\)", matlab)
    result["mapping"]["port_counts"] = list(map(int, counts.groups())) if counts else None
    if result["mapping"]["port_counts"] != [6, 3]:
        review.append(f"{importer} 未识别 6 个输入与 3 个输出的检查")


DISPATCH = Path(__file__).resolve().parents[1] / "references" / "dispatch.csv"
BOARD = "A01_BSW/Drivers/F28335/F28335_Main.c"


def dispatch_branches(body, file, review):
    """只识别当前测试库的直接分派。未解析的语句也要送审，防止前置分支截走用例。"""
    body = IGNORED.sub(lambda m: mask(m) if m[0].startswith("/") else m[0], body)
    body = re.sub(r'"(?:\\.|[^"\\])*"|\s+', lambda m: m[0] if m[0][0] == '"' else "", body)
    body = re.sub(r'(strcmp\(\w+,"\w+"\))==0', r'!\1', body)
    name = "Name" if file.endswith("/Test_DTP_Com.c") else "Case_Name"
    branches = {}
    if not body.endswith("return2;"):
        review.append(f"{file} 的分派末尾未识别未知用例返回 2")

    # 共用启动体的两个选择串必须按 clock_conflict 设置不同初态。
    board = ('#ifPE_INTEGRATION_TEST'
             'if(!strcmp(Case_Name,"board")||!strcmp(Case_Name,"clock_conflict")){'
             'is_Clk_Conflict=!strcmp(Case_Name,"clock_conflict");returnIT_Board_Start();}#endif')
    if board in body:
        branches["board"] = branches["clock_conflict"] = "IT_Board_Start"
        body = body.replace(board, "", 1)
    elif file.endswith("/Test_F28335_Drv.c"):
        review.append(f"{file} 需核对 board_start 和 board_clock_conflict 的 IT 条件、时钟初态和共用启动体")

    branch = re.compile(rf'if\(!strcmp\({name},"(\w+)"\)\)return(\w+\(\)(?:\|\|\w+\(\))*);')

    def add(match):
        selector, calls = match.groups()
        if selector in branches:
            review.append(f"{file} 选择串 {selector} 重复")
        branches[selector] = calls.replace("()", "")
        return ""

    body = branch.sub(add, body)
    if body != "return2;":
        review.append(f"{file} 的分派存在未识别语句或缺少未知用例返回 2")
    return branches


def test_implementations(cmake, cases, files, bodies, graph, review):
    """由独立预期核对登记、选择串、分派顺序，再从本库的实际源文件定位实现。"""
    expected = defaultdict(dict)
    if not DISPATCH.is_file():
        review.append("缺少分派预期 references/dispatch.csv")
        return {}
    with DISPATCH.open(encoding="utf-8-sig", newline="") as stream:
        for line, row in enumerate(csv.DictReader(stream), 2):
            if not all(row.get(field) for field in ("program", "case", "selector", "entry")):
                review.append(f"dispatch.csv 第 {line} 行缺少分派信息")
                continue
            program, case = row["program"], row["case"]
            if case in expected[program]:
                review.append(f"dispatch.csv 重复定义 {program} {case}")
            expected[program][case] = (row["selector"], row["entry"])
    for program in ("test_drive", "test_control", "test_f28335", "test_com", "pe_tests"):
        if program not in expected:
            review.append(f"dispatch.csv 缺少 {program} 分派预期")
    # 两个板端启动场景依赖 IT 替身。旋转系数通过正式逆变换在四种配置下运行。
    blocks = re.findall(r"\bif\(\s*PE_INTEGRATION_TEST\s*\)(.*?)endif\s*\(", cmake, re.S)
    for case in ("board_start", "board_clock_conflict"):
        if not any(re.search(rf"\bpe_case\(\s*{case}\b", block) for block in blocks):
            review.append(f"{CMAKE} {case} 未找到 PE_INTEGRATION_TEST 条件登记")
    depth = 0
    for item in re.finditer(r"\b(if|endif)\s*\(|\bpe_case\(\s*phase_coefficients\b", cmake, re.I):
        if item[1]:
            depth += 1 if item[1].lower() == "if" else -1
        elif depth:
            review.append(f"{CMAKE} phase_coefficients 应无条件登记")
    programs = {}
    for item in re.finditer(r"\bpe_test_program\(\s*(\w+)\s+([^)]*)\)", cmake):
        if item[1] in programs:
            review.append(f"{CMAKE} 重复定义测试库 {item[1]}")
        programs[item[1]] = ["A07_Tests/" + name for name in item[2].split() if name.endswith(".c")]

    found = {}
    for program, routes in expected.items():
        sources = programs.get(program, [])
        first = sources[0] if sources else ""
        key = (first, "Test_Case_Step")
        if key not in bodies:
            review.append(f"{program} 缺少首源或 Test_Case_Step 定义")
            continue
        start, end = bodies[key]
        branches = dispatch_branches(files[first][start:end], first, review)
        for case, (selector, entry) in routes.items():
            command = cases.get(case, {}).get("command", "").split()
            if len(command) == 1:
                command.append(case)
            if command != [program, selector]:
                review.append(f"{CMAKE} {case} 应由 {program} 选择 {selector}")
            if branches.get(selector) != entry:
                review.append(f"{first} {case} 的选择串 {selector} 应按 {entry} 分派")
                continue
            for fn in entry.split("||"):
                if fn == "IT_Board_Start":
                    # main 的别名仅在 IT 寄存器替身下成立，函数定义仍在启动源中。
                    if not (re.search(r"if\(\s*PE_INTEGRATION_TEST\s*\)\s*target_sources\("
                                      r"\s*test_f28335\s+PRIVATE\s+\.\./" + re.escape(BOARD) + r"\s*\)", cmake)
                            and (BOARD, "main") in bodies
                            and re.search(r"#if\s+PE_INTEGRATION_TEST\s*&&\s*defined\(PE_TEST_REGISTERS_H\)"
                                          r"\s*#define\s+main\s+IT_Board_Start\b",
                                          IGNORED.sub(mask, files[BOARD]))):
                        review.append(f"{case} 需核对 {BOARD} 的 IT 链接和 main 别名")
                    continue
                linked = [file for file in sources if (file, fn) in bodies]
                if len(linked) != 1 or not any(dst == (linked[0], fn) for dst, _ in graph[key]):
                    review.append(f"{CMAKE} 核对 {program} {case} 中 {fn} 的唯一实现、链接和分派")
                    continue
                found[program, fn] = linked[0]
        extra = set(branches) - {selector for selector, _ in routes.values()}
        for selector in sorted(extra):
            review.append(f"{first} 的 {selector} 缺少分派预期")
        for case, info in cases.items():
            if info["command"].split()[:1] == [program] and case not in routes:
                review.append(f"{CMAKE} 的 {program} {case} 缺少分派预期")
    return found


def check_tests(files, bodies, graph, result, review):
    cmake = re.sub(r"(?m)#.*$", "", files.get(CMAKE, ""))
    plants = re.search(r"foreach\(\s*plant\s+IN\s+ITEMS\s+([^)]*)\)", cmake)
    cases = {}
    pattern = r'pe_case\(\s*(\S+)\s+(\w+)\s+"([^"]+)"\s+([^)]*)\)'
    for m in re.finditer(pattern, cmake):
        case, level, tags, cmd = m.groups()
        entries = plants[1].split() if case == "${plant}" and plants else [case]
        for name in entries:
            if name in cases:
                review.append(f"{CMAKE} 重复登记 {name}")
            cases[name] = dict(command=" ".join(cmd.split()).replace("${plant}", name),
                               labels=tags.split(";"), level=level, line=cmake.count("\n", 0, m.start()) + 1)
    implementations = test_implementations(cmake, cases, files, bodies, graph, review)
    result["pi_cases"] = [dict(name=k, command=v["command"]) for k, v in cases.items() if "PI" in v["labels"]]
    groups = {"pi_unit": ["signal", "pi", "invalid"], "loop": ["lifecycle", "independent", "adapter"],
              "plant": ["winding", "buck"], "speed": ["speed", "dynamic_limits"], "current": ["current"], "drive": ["isolation"]}
    result["test_scope"] = {}
    for group, names in groups.items():
        label = {"drive": "Drive", "speed": "Drive", "current": "ControlLib"}.get(group, "PI")
        result["test_scope"][group] = []
        for name in names:
            if name not in cases or label not in cases[name]["labels"]:
                review.append(f"{CMAKE} 未识别 {label} 标签下的 {name} 用例")
            else:
                result["test_scope"][group].append(name)

    # 保留单环查询的旧字段。两级测试分别核对 CTest、程序分派和实际状态变量。
    result["multi_instance"] = dict(file=RTE_TEST, function="Test_Two_Ch", case="independent")
    result["multi_instance_cases"] = []
    for case, program, entry, fn in (("independent", "pe_tests", RTE_TEST, "Test_Two_Ch"),
                                     ("isolation", "test_drive", DRIVE_TEST, "Test_Isolation")):
        registration = cases.get(case, {})
        if registration.get("level") != "Integration":
            review.append(f"{CMAKE} 未找到 {program} {case} 的集成测试调度")
        file = implementations.get((program, fn))
        if not file:
            review.append(f"{CMAKE} 未找到 {program} 的测试函数 {fn}")
            continue
        text = files[file]
        start, end = bodies.get((file, fn), (0, 0))
        body = re.sub(r"\s+", "", IGNORED.sub(mask, text[start:end]))
        evidence = dict(case=case, file=file, entry=entry, function=fn, command=registration.get("command"),
                        labels=registration.get("labels", []), cmake_line=registration.get("line"),
                        body_line=text.count("\n", 0, start) + 1 if start else None)
        result["multi_instance_cases"].append(evidence)
        if case == "independent":
            pairs = re.findall(r"Loop_RTE_Step\(&(\w+),&(\w+),", body)
            states = sorted({state for _, state in pairs})
            evidence["instances"] = states
            if len(states) < 2 or len({board for board, _ in pairs}) < 2:
                review.append(f"{file} 的 {fn} 未识别两组独立的板级对象和 Struct_Loop_State 实例")
            if ".Fbk=NAN" not in body or not any(
                    f"CHECK({a}.is_Flt_Latched&&!{b}.is_Flt_Latched" in body
                    for a in states for b in states if a != b):
                review.append(f"{file} 的 {fn} 需核对无效反馈注入和故障隔离断言")
        else:
            init = dict(re.findall(r"Drive_RTE_Init\(&(\w+),[^,]+,(\w+),", body))
            stepped = set(re.findall(r"\bTest_Step\(&(\w+),", body))
            peers = sorted(stepped.intersection(init))
            baseline = sorted(stepped.difference(init))
            evidence.update(instances=peers, reference=baseline)
            # 要求两实例比较同一积分成员、同一轴。中间结构名从用例取证。
            integral = r"((?:\.\w+)*\.Integral\.X\[\w+\])"
            if len({init[s] for s in peers}) < 2 or not any(
                    f"{ref}={peer};" in body and re.search(
                        rf"\b{peer}{integral}=={ref}\1", body)
                    for ref in baseline for peer in peers):
                review.append(f"{file} 的 {fn} 需核对不同实例 ID、独立运行对照与四轴积分比较")
            if not all(term in body for term in (".Trip_Bridge_Mask=", ".Drive_Cmd.is_Rst=", ".is_Spd_Ctrl_Called==")):
                review.append(f"{file} 的 {fn} 需核对故障注入、单路复位与速度环调度断言")
    return implementations.get(("test_drive", "Test_Isolation"))


def check_control_headers(files, review):
    """只检查控制库的字面包含路径。引号可就近查找同目录头，跨目录从 A03 根解析。"""
    root = "A03_ControlLib/"
    names = {}
    for path in files:
        if path.startswith(root) and path.endswith((".c", ".h")):
            key = Path(path).name.casefold()
            if key in names:
                review.append(f"控制库文件同名 {names[key]}、{path}")
            names[key] = path

    old = {"DTP_Ctrl.h", "DTP_Ctrl_Internal.h", "Cur_Cmd_Gen.h", "PWM_Mod.h"}
    required = {PUBLIC: root + "Common/Regulator/PI_Reg.h", AXIS: AXIS_HEADER,
                "LPF_Step": root + "Common/Filter/LPF.h"}
    include = re.compile(r'(?m)^[ \t]*(#)[ \t]*include[ \t]*(?:"([^"\n]+)"|<([^>\n]+)>)')
    for path, text in files.items():
        if not path.endswith((".c", ".h")):
            continue
        code = IGNORED.sub(mask, text)
        found = set()
        for match in include.finditer(text):
            if code[match.start(1)] != "#":  # 块注释内的示例不算包含指令。
                continue
            name = match[2] or match[3]
            base = Path(name).name
            local = path.rsplit("/", 1)[0] + "/" + name
            if match[2] and "/" not in name and local in files:
                found.add(local)
            elif root + name in files:
                found.add(root + name)
            elif (base.casefold() in names or base in old
                  or name.startswith(("Common/", "DTP/", "DTP_PMSM/", root))):
                line = text.count("\n", 0, match.start()) + 1
                review.append(f"{path}:{line} 无法从控制库包含根解析 {name}")
        if path.endswith(".c"):
            for fn, header in required.items():
                if header not in found and re.search(rf"\b{fn}\s*\(", code):
                    review.append(f"{path} 使用 {fn}，缺少直接引用 {header}")


def inspect(files, symbol=PUBLIC):
    review, fail = [], []
    refs, bodies, graph = scan(files, symbol, review)
    result = {"symbol": symbol, "references": refs[symbol]}
    if not refs[symbol]:
        review.append("公开源码目录中未找到该标识符，请核对名称和检出范围")
    if symbol == PUBLIC:
        for file in (IMPORTER, CMAKE, RTE_TEST, DRIVE_TEST):
            if not files.get(file):
                review.append(f"{file} 缺失或为空")
        result[AXIS] = refs[AXIS]
        check_control_headers(files, review)
        # 只要共享轴实现留下任一标志，就检查完整声明、定义和两处调用，避免半迁移退回旧规则。
        use_axis = (AXIS_HEADER in files or any(r["kind"] != "matlab" for r in refs[AXIS])
                    or any(re.search(r'(?m)^\s*#\s*include\s*[<"](?:Common/Regulator/)?PI_Reg_Internal\.h[>"]', files.get(f, ""))
                           for f in (PI, DTP)))
        result["pi_path"] = "shared_axis" if use_axis else "direct"
        consumers = check_pi(refs, review, fail, use_axis)
        isolation = check_tests(files, bodies, graph, result, review)
        check_paths(graph, result, review, use_axis, consumers, isolation)
        check_mapping(files, result, review)
    result["review"] = list(dict.fromkeys(review))
    result["fail"] = list(dict.fromkeys(fail))
    result["status"] = "FAIL" if fail else "REVIEW" if review else "INFO"
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--symbol", default=PUBLIC, help="C 标识符，区分大小写")
    symbol = cli.parse_args().symbol
    if not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", symbol):
        cli.error("需要单个 C 标识符")
    report = inspect(sources(), symbol)
    print(json.dumps(report, ensure_ascii=True, indent=2))
    raise SystemExit(1 if report["fail"] or report["review"] else 0)
