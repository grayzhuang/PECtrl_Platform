# SPDX-License-Identifier: Apache-2.0
# 默认运行全量回归并导出两组示例波形。指定标签或名称时仅运行选中的用例。
[CmdletBinding()]
param(
    [string[]]$Label,
    [string[]]$Case,
    [string]$PythonExe = $env:PE_TEST_PYTHON,
    [switch]$StateAudit
)

$ErrorActionPreference = 'Stop'
$filters = @()
if ($PSBoundParameters.ContainsKey('Label')) {
    # 兼容 PowerShell 数组与 pwsh -File 传入的逗号分隔字符串。
    if (!$Label) { throw '请指定至少一个 CTest 标签。' }
    foreach ($item in ($Label -split ',')) {
        $name = $item.Trim()
        if ($name -notmatch '^[A-Za-z0-9_]+$') { throw "无效的 CTest 标签：$name" }
        $filters += @('--pe-label', $name)
    }
}
if ($PSBoundParameters.ContainsKey('Case')) {
    if (!$Case) { throw '请指定至少一个用例名。' }
    foreach ($item in ($Case -split ',')) {
        $name = $item.Trim()
        if ($name -notmatch '^[A-Za-z0-9_]+$') { throw "无效的用例名 $name" }
        $filters += @('--pe-case', $name)
    }
}

# 显式解释器优先。未指定时优先用本机已登记的 pectrl 环境，再使用 PATH。
$registry = Join-Path $HOME '.conda/environments.txt'
if (!$PythonExe -and (Test-Path -LiteralPath $registry -PathType Leaf)) {
    $relative = if ($IsWindows) { 'python.exe' } else { 'bin/python' }
    $found = @(Get-Content -LiteralPath $registry | Where-Object { $_ -match '[/\\]pectrl$' } |
        ForEach-Object { Join-Path $_ $relative } |
        Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Sort-Object -Unique)
    if ($found.Count -gt 1) { throw '有多个 pectrl 环境，请用 -PythonExe 指定解释器。' }
    if ($found.Count) { $PythonExe = $found[0] }
}
if (!$PythonExe) { $PythonExe = 'python' }
$python = (Get-Command $PythonExe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
& $python -B -X utf8 -c "import pytest,sys;print('Python',sys.executable,'pytest',pytest.__version__)"
if ($LASTEXITCODE) { throw '请给指定 Python 安装 pytest，或用 -PythonExe 选择测试环境。' }

$root = Split-Path -Parent $PSScriptRoot
$auditResult = '按标签筛选，未运行'
if ($StateAudit -or !$filters.Count) {
    $clang = Get-Command clang -CommandType Application -ErrorAction SilentlyContinue
    if ($clang) {
        & $python -B -X utf8 "$PSScriptRoot/StateAudit.py"
        if ($LASTEXITCODE) { throw '状态审核未通过，先核对变更归属和退出路径。' }
        $auditResult = '声明和写入比对'
        if ($StateAudit) {
            & $python -B -X utf8 "$root/A07_Tests/Integration/Drive/Test_StateAudit.py"
            if ($LASTEXITCODE) { throw '状态审核反例测试失败。' }
            $auditResult = '声明和写入比对、反例'
        }
    } elseif ($StateAudit) {
        throw '状态审核需要 Python 3.9+ 和 Clang。'
    } else {
        $auditResult = '依赖缺失，未运行'
        Write-Warning '未找到 Clang。仅验证 PC 示例，状态审核未执行。'
    }
}
$out = Join-Path $root 'Build/pc'
$cmake = Get-Command cmake -CommandType Application -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty Source
if (-not $cmake -and $IsWindows) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    if (Test-Path -LiteralPath $vswhere) {
        $cmake = & $vswhere -latest -products '*' -find 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe' |
            Select-Object -First 1
    }
}
if (-not $cmake) {
    throw '找不到 CMake。请安装 CMake 3.20 或更新版本，或安装 Visual Studio 的 C++ CMake 工具。'
}
$options = @("-DPython3_EXECUTABLE=$python", '-DPE_BUILD_PC=ON', '-DBUILD_TESTING=ON', '-DPE_UNIT_TEST=OFF', '-DPE_INTEGRATION_TEST=OFF')
if (-not $IsWindows -or $env:CMAKE_GENERATOR -in 'Ninja', 'NMake Makefiles', 'MinGW Makefiles') {
    $options += '-DCMAKE_BUILD_TYPE=Release'
}
& $cmake -S $root -B $out @options
if ($LASTEXITCODE) { throw 'CMake 配置失败。' }
$cache = Get-Content -LiteralPath "$out/CMakeCache.txt"
foreach ($flag in 'PE_UNIT_TEST','PE_INTEGRATION_TEST') {
    if ($cache -cnotcontains "${flag}:BOOL=OFF") { throw "FAIL PC 回归配置不符 $flag" }
}
Write-Host "INFO PC 正式配置，CMake 缓存 UT=OFF IT=OFF。状态审核 $auditResult。专用配置另验。"
& $cmake --build $out --config Release --parallel
if ($LASTEXITCODE) { throw '编译失败。' }
$run = Join-Path $root ("Build/TestResults/{0:yyyyMMdd-HHmmss-fff}-{1}" -f (Get-Date), $PID)
$last = Join-Path $out 'TestResult.json'
# 运行中断或收集失败时，旧的全量通过记录不能代表本轮。
'{"success":false}' | Set-Content -LiteralPath $last -Encoding utf8NoBOM
& $python -B -X utf8 -m pytest -q -p no:cacheprovider "$root/A07_Tests/Framework/test_cases.py" --pe-build $out --pe-config Release --pe-profile 00 --pe-results $run @filters
$rc = $LASTEXITCODE
if (Test-Path -LiteralPath "$run/summary.json") {
    Copy-Item -LiteralPath "$run/summary.json" -Destination $last
}
$report = Get-Content -Raw -LiteralPath $last | ConvertFrom-Json
if ($rc -or !$report.success -or !$report.selected -or $report.counts.PASS -ne $report.selected) {
    throw "PC 测试未通过，核对本轮记录 $run"
}
if ($filters.Count) { return }
if ($report.selected -ne $report.registered) { throw '全量回归未执行全部登记用例。' }

$demo = if ($IsWindows) { 'pe_demo.exe' } else { 'pe_demo' }
$exe = @((Join-Path $out "Release/$demo"), (Join-Path $out $demo)) |
    Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
if (-not $exe) { throw '找不到 PC 示例程序。' }
& $exe
if ($LASTEXITCODE) { throw '闭环自检未通过。' }
foreach ($plant in 'winding', 'buck') {
    $csv = Join-Path $out "$plant.csv"
    $lines = & $exe $plant
    if ($LASTEXITCODE) { throw "$plant 波形导出失败。" }
    $lines | Set-Content -LiteralPath $csv -Encoding utf8NoBOM
    Write-Output $csv
}
