// SPDX-License-Identifier: Apache-2.0
// 使用匹配 CCS 的 tools/node/node.exe。只附加到现有调试器，不创建目标配置。
const path = require("node:path");
const expected = process.argv[2];
const handle = process.argv[3];
const readRam = process.argv[4] === "--read-l6";
const readNames = process.argv[4] === "--read-names";
const persistent = process.argv[4] === "--client";
const inspectPolite = process.argv[4] === "--check-polite";
const running = process.argv[4] === "--running-l6";

// 每个请求在访问目标前整批校验。GEL 支持赋值和函数调用，只按清单读取普通成员。
function readPlan(plan, byName) {
    if (!Number.isInteger(plan.repeat) || plan.repeat < 1 ||
        !Number.isInteger(plan.timeoutSec) || plan.timeoutSec < 1 || plan.timeoutSec > 3600 ||
        !Array.isArray(plan.requests) || !plan.requests.length) {
        throw new Error("批量读取参数无效。");
    }
    if (byName) {
        const fields = new Set(require("../../pectrl-hw-debug/scripts/fields.json"));
        for (const name of plan.requests) {
            if (!fields.has(name) || !/^(?:Target|Raw)(?:\.[A-Za-z_]\w*)+$/.test(name)) {
                throw new Error("只允许观测清单内的标量名称。");
            }
        }
        return plan;
    }
    for (const item of plan.requests) {
        if (item.name !== "readMemory" || item.type !== "16" || item.format !== "CSTYLEHEX" ||
            typeof item.location !== "string" || !/^0xE[0-9A-F]{3}@DATA$/.test(item.location) ||
            !Number.isInteger(item.numberOfBytes) || item.numberOfBytes < 1 || item.numberOfBytes > 1024 ||
            parseInt(item.location, 16) + item.numberOfBytes > 0xF000) {
            throw new Error("只支持 F28335 RAML6 内的 16 位读取。");
        }
    }
    return plan;
}

function readNamed(session, name) {
    const value = session.expressions.evaluate(name);
    // TI 整型返回 bigint，清单中有符号量为 16 位。浮点按单精度位模式传输以保留负零。
    if (typeof value === "bigint" && value >= -32768n && value <= 0xffffffffn) {
        return { name, integer: Number(value) };
    }
    if (typeof value === "number") {
        const floatBits = new Uint32Array(new Float32Array([value]).buffer)[0];
        return { name, floatBits };
    }
    throw new Error("未读到支持的数值，请核对符号和类型。字段 " + name);
}

function checkState(session) {
    if (!session.target.isConnected() || !session.target.isHalted()) {
        throw new Error("无法确认内核连接且暂停，舍弃整批。");
    }
}

// 先排除访问前自动暂停。固定的 GEL 查询只确认实时模式，Polite 必须另外回读。
function inspectMode(session) {
    const legacy = session.settings.get("UseLegacyStopMode");
    const realtime = session.settings.get("AllowInterruptsWhenHalted");
    const polite = session.settings.get("PoliteRealtimeMode");
    if (![legacy, realtime, polite].every(v => typeof v === "boolean")) {
        throw new Error("无法确认 CCS 实时调试设置。");
    }
    const connected = legacy ? null : session.target.isConnected();
    const active = connected === true && realtime && polite
        ? session.expressions.evaluate("GEL_IsInRealtimeMode()") === 1n : null;
    const halted = connected === true ? session.target.isHalted() : null;
    return { legacy, realtime, polite, active, connected, halted, ready: active === true && halted === false };
}

function requireRunning(session) {
    const state = inspectMode(session);
    if (!state.ready) throw new Error("未确认内核正在运行且启用 Polite 实时访问，舍弃整批。请用 polite 核查。");
    return state;
}

function identity() {
    return { coreName: expected, instanceHandle: ds.getInstanceHandle(), clientPid: process.pid };
}

function readBatch(session, plan, byName) {
    const deadline = performance.now() + plan.timeoutSec * 1000;
    ds.setScriptingTimeout(plan.timeoutSec * 1000);
    if (!running) checkState(session);
    const rounds = [];
    for (let i = 0; i < plan.repeat; i++) {
        const start = performance.now();
        const values = plan.requests.map(item => {
            if (running) requireRunning(session);
            const left = Math.ceil(deadline - performance.now());
            if (left <= 0) throw new Error("读取超时。");
            ds.setScriptingTimeout(left);
            if (byName) return readNamed(session, item);
            // Scripting 的 count 为值的个数。当前仅按 16 位字读取 RAML6。
            const { location, numberOfBytes: count } = item;
            const words = session.memory.read(location, count, 16);
            if (words.length !== count) throw new Error("RAM 返回字数不符。");
            return { addressInc: 1, values: words.map(w => "0x" + w.toString(16)) };
        });
        rounds.push({ elapsedMs: performance.now() - start, values });
    }
    let finalMode;
    if (running) finalMode = requireRunning(session);
    else checkState(session);
    if (performance.now() > deadline) throw new Error("读取超时。");
    return { ...identity(), rounds, finalMode };
}

// 只复用原实例的会话。每行是一次独立请求，不缓存读数。父进程关闭输入即退出。
async function serve(session) {
    checkState(session);
    const lines = require("node:readline").createInterface({ input: process.stdin, crlfDelay: Infinity });
    let id = 0;
    console.log(JSON.stringify({ ...identity(), id }));
    for await (const line of lines) {
        const plan = JSON.parse(line);
        if (plan.id !== ++id || !["named", "memory"].includes(plan.mode)) {
            throw new Error("请求序号或读取方式无效。");
        }
        const byName = plan.mode === "named";
        readPlan(plan, byName);
        const result = readBatch(session, plan, byName);
        console.log(JSON.stringify({ id, ...result }));
    }
}

let ds;
async function main() {
    if (![3, 4, 5].includes(process.argv.length) || !expected.endsWith("/C28xx") ||
        (process.argv.length === 5 && !readRam && !readNames && !persistent && !inspectPolite && !running) ||
        (handle !== undefined && (!/^[1-9][0-9]{0,4}$/.test(handle) || Number(handle) > 65535))) {
        throw new Error("请核对完整内核路径及调试器实例句柄。");
    }
    const plan = readRam || readNames || running ?
        readPlan(JSON.parse(require("node:fs").readFileSync(0, "utf8")), readNames) : null;
    const root = path.resolve(path.dirname(process.execPath), "../..");
    const { initScripting } = require(path.join(root, "scripting/node_modules/scripting"));
    // 零或缺失的数值句柄可导致 TI 启动独立调试器。批读必须显式附加到原实例。
    ds = initScripting({ attach: handle === undefined ? "auto" : Number(handle), timeout: 10000, suppressMessages: true });
    if (handle !== undefined && ds.getInstanceHandle() !== Number(handle)) throw new Error("实例已变化。");
    const { cores } = ds.listCores();
    if (cores.length !== 1 || cores[0] !== expected) {
        throw new Error("当前调试器的内核不唯一或与指定路径不符。");
    }
    const session = ds.openSession(expected);
    if (inspectPolite) {
        console.log(JSON.stringify({ ...identity(), ...inspectMode(session) }));
    } else if (persistent) {
        await serve(session);
    } else if (plan) {
        console.log(JSON.stringify(readBatch(session, plan, readNames)));
    } else {
        const connected = session.target.isConnected();
        console.log(JSON.stringify({
            core: expected,
            connected,
            halted: connected ? session.target.isHalted() : null,
            autoResetOnConnect: session.settings.get("AutoResetOnConnect"),
            haltOnConnect: session.settings.get("HaltOnConnect")
        }));
    }
}

main().catch(error => {
    console.error("CCS 只读附加失败。", error.message);
    process.exitCode = 1;
}).finally(() => {
    // 附加模式只关闭本脚本的客户端。初始化失败时 TI 的工作线程仍可能存活。
    if (persistent) process.stdin.destroy();
    if (ds) ds.shutdown();
    else process.exit(1);
});
