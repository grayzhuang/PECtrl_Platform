# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 复用公开构建入口。check 仅读取磁盘，不执行已有的产物。
[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('PC','Regression','Simulink','C28x','Probe')][string]$Target,
    [ValidateSet('check','build')][string]$Mode = 'check',
    [string[]]$Label,
    [string]$CompilerRoot,
    [string]$C2000WareRoot
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$tools = Join-Path $root 'A09_Tools'
$skills = Join-Path $root '.agents/skills'
$run = $Mode -eq 'build'
$ti = $Target -in 'C28x','Probe'
$sim = $Target -eq 'Simulink'
$test = $Target -eq 'Regression'
$switches = @()
if ($PSBoundParameters.ContainsKey('Label') -and (!$run -or !$test -or !$Label)) { throw '-Label 仅用于本轮 Regression 构建。' }
if ($C2000WareRoot -and $Target -ne 'Probe') { throw '只有 Probe 使用 SDK，C28x 只编译对象。' }
if ($CompilerRoot -and !$ti) { throw '仅 C28x 和 Probe 接受 -CompilerRoot。' }
$expected = @()
$renew = @()
$inputs = @()
$log = $null
$testCount = $null
$compiler = $null

if ($ti) {
    $dir = Join-Path $root 'Build/c28'
    $entry = Join-Path $tools 'TestC28x.ps1'
    # 从离线脚本自己的 foreach 清单取得预期对象，避开目录中的历史文件。
    $definition = Get-Content -Raw -LiteralPath $entry
    $list = [regex]::Match($definition,'(?s)foreach\s*\(\$unit\s+in\s+(.+?)\)\s*\{')
    $units = @([regex]::Matches($list.Groups[1].Value,"'([^']+\.c)'") | ForEach-Object { $_.Groups[1].Value })
    if (!$units.Count) { throw '请核对 TestC28x.ps1 的编译单元格式。' }
    foreach ($unit in $units) {
        $inputs += Join-Path $root $unit
        $renew += Join-Path $dir ([IO.Path]::GetFileNameWithoutExtension($unit) + '.obj')
    }
    if ($Target -eq 'Probe') {
        $inputs += Join-Path $root 'A07_Tests/Target/F28335/Test_DTP_Link.c'
        $renew += "$dir/Test_DTP_Link.obj","$dir/link_dtp.out","$dir/link_dtp.map"
    }
    if ($run) {
        $compiler = & "$skills/pectrl-env/scripts/c28x.ps1" -Mode check -CompilerRoot $CompilerRoot
        $options = @{ CompilerRoot = $compiler.CompilerRoot }
        if ($Target -eq 'Probe') {
            if (!$C2000WareRoot) { throw 'Probe 需要传入已经核对的 -C2000WareRoot。' }
            $options.C2000WareRoot = (Resolve-Path -LiteralPath $C2000WareRoot).Path
            foreach ($file in "$($options.C2000WareRoot)/device_support/f2833x/common/cmd/F28335.cmd","$($compiler.CompilerRoot)/lib/rts2800_fpu32.lib") {
                if (!(Test-Path -LiteralPath $file -PathType Leaf)) { throw "探针依赖缺失 $file" }
            }
        }
    }
} else {
    $project = if ($sim) { 'Simulink' } else { 'PC' }
    $inspect = Join-Path $skills 'pectrl-project/scripts/inspect.ps1'
    $info = & $inspect -Target $project
    if ($info.Issues) { throw ($info.Issues -join '，') }
    if ($info.Review) { Write-Warning "需确认新增文件的目标归属 $($info.Review -join ', ')" }
    $dir = $info.Output
    $inputs = @(foreach ($file in $info.SourceOwners.Keys) { Join-Path $root $file })
    $inputs += "$root/CMakeLists.txt"
    if ($sim) { $inputs += "$($info.Project)/CMakeLists.txt" }
    if (!$sim) {
        $inputs += "$root/A07_Tests/CMakeLists.txt","$root/A07_Tests/Common/Test_Intf.h"
    }
    if ($test) {
        $inputs += "$tools/TestPc.ps1"
        $inputs += @(Get-ChildItem -LiteralPath "$root/A07_Tests/Framework" -File -Filter '*.py' |
            Where-Object Name -ne 'test_framework.py' | Select-Object -ExpandProperty FullName)
    }
    if ($sim) {
        $bin = "$dir/bin/Release"
        $renew += @($info.Model.Snapshots.Values)
        $entry = "$tools/BuildPeDrive.ps1"
        foreach ($file in $info.Model.Libraries) { $expected += [IO.Path]::GetFullPath($file,$info.Project) }
    } else {
        $entry = if ($test) { "$tools/TestPc.ps1" } else { 'CMake' }
    }
    if ($test) {
        $testLog = "$dir/TestResult.json"
        $renew += $testLog
        if (!$Label) { $renew += "$dir/winding.csv","$dir/buck.csv" }
    }
}

# 同目录及接口头文件只用于提示可能的时效问题，不能替代编译器依赖分析。
$includeDirs = @(($inputs | ForEach-Object { Split-Path -Parent $_ }) + "$root/A04_Interface" | Sort-Object -Unique)
$headers = @(Get-ChildItem -LiteralPath $includeDirs -File -Filter '*.h' | Select-Object -ExpandProperty FullName)
if ($run) {
    $logDir = Join-Path $root 'Build/Logs'
    [void][IO.Directory]::CreateDirectory($logDir)
    $log = Join-Path $logDir ("{0}-{1:yyyyMMdd-HHmmss-fff}-{2}.log" -f $Target,[datetime]::Now,$PID)
    Write-Host "构建日志 $log"
    $start = [datetime]::UtcNow
    & {
        if ($ti) { & $entry @options }
        elseif ($sim) { & $entry }
        elseif ($test) {
            if ($Label) { & $entry -Label $Label } else { & $entry }
        } else {
            # 仅编译时不调用会执行 pytest、自检和波形导出的 TestPc.ps1。
            $cmake = Get-Command cmake -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source
            if (!$cmake -and $IsWindows) {
                $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
                $cmake = & $vswhere -latest -products '*' -find 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe' | Select-Object -First 1
            }
            if (!$cmake) { throw '请先用 pectrl-env 核实 CMake。' }
            $flags = @('-DPE_BUILD_PC=ON','-DBUILD_TESTING=ON','-DPE_UNIT_TEST=OFF','-DPE_INTEGRATION_TEST=OFF')
            if (!$IsWindows -or $env:CMAKE_GENERATOR -in 'Ninja','NMake Makefiles','MinGW Makefiles') { $flags += '-DCMAKE_BUILD_TYPE=Release' }
            & $cmake -S $root -B $dir @flags
            if ($LASTEXITCODE) { throw 'PC 配置失败。' }
            & $cmake --build $dir --config Release --parallel
            if ($LASTEXITCODE) { throw 'PC 编译失败。' }
        }
    } 2>&1 | Tee-Object -FilePath $log | Out-Host
}

if (!$ti) {
    $suffix = if ($IsWindows) { '.exe' } else { '' }
    if (!$sim) {
        $bin = if (Test-Path -LiteralPath "$dir/Release/pe_demo$suffix") { "$dir/Release" } else { $dir }
        $expected += "$bin/pe_demo$suffix"
        $ext = if ($IsWindows) { '.dll' } else { '.so' }
        foreach ($module in $info.TestModules.Values) { $expected += "$bin/$module$ext" }
    }
    $exporter = "$bin/pe_export_motor$suffix"
    $expected += $exporter,"$bin/pe_replay$suffix"
}
if ($sim) {
    # 只读模式复用工程检查。构建后重新检查新生成的快照和主机依赖。
    $model = if ($run) { & "$skills/pectrl-project/scripts/harness.ps1" } else { $info.Model }
    if ($model.Pending) { throw ($model.Pending -join '，') }
}
# 增量编译允许复用二进制。仿真快照、回归输出和非增量的 TI 产物须是本次生成的。
$artifacts = @(foreach ($file in $expected + $renew) {
    $item = Get-Item -LiteralPath $file
    if (!$item.Length) { throw "空产物 $file" }
    if ($run -and $file -in $renew -and $item.LastWriteTimeUtc -lt $start) { throw "未取得本轮产物 $file" }
    $item
})
if (!$run -and $Target -eq 'Probe') {
    $map = Get-Content -Raw -LiteralPath "$dir/link_dtp.map"
    $block = [regex]::Match($definition,'(?s)foreach\s*\(\$symbol\s+in\s+(.+?)\)\s*\{')
    $symbols = [regex]::Matches($block.Groups[1].Value,"'(_\w+)'")
    if (!$symbols.Count) { throw '请核对离线探针的 MAP 符号判据。' }
    foreach ($symbol in $symbols) {
        if (!$map.Contains($symbol.Groups[1].Value)) { throw "已有探针 MAP 缺少 $($symbol.Groups[1].Value)" }
    }
    $imageTime = (Get-Item -LiteralPath "$dir/link_dtp.out").LastWriteTimeUtc
    if ($artifacts | Where-Object { $_.Extension -eq '.obj' -and $_.LastWriteTimeUtc -gt $imageTime }) {
        Write-Warning '存在比探针更新的对象。当前对象与历史链接结果分开报告。'
    }
}
if (!$ti -and !$sim) {
    $cache = Get-Content -LiteralPath "$dir/CMakeCache.txt"
    $switches = @($cache -cmatch '^PE_(UNIT|INTEGRATION)_TEST:BOOL=')
    if ($switches -cnotcontains 'PE_UNIT_TEST:BOOL=OFF' -or $switches -cnotcontains 'PE_INTEGRATION_TEST:BOOL=OFF') {
        throw "REVIEW 请核实 PC 正式配置和库的编译选项。$switches"
    }
}
if ($test) {
    $results = Get-Content -Raw -LiteralPath $testLog | ConvertFrom-Json
    $testCount = $results.selected
    if (!$results.success -or !$testCount -or $results.profile -cne '00' -or $results.config -ine 'Release' -or
        $results.build -ne $dir -or $results.counts.PASS -ne $testCount -or $results.cases.Count -ne $testCount -or
        ($results.cases | Where-Object { $_.status -cne 'PASS' }) -or
        (!$Label -and ($results.labels.Count -or $results.names.Count -or $testCount -ne $results.registered))) {
        throw "检查 pytest 的配置、筛选和执行结果 $testLog"
    }
    $summary = Join-Path $results.folder 'summary.json'
    if ((Get-FileHash -LiteralPath $summary).Hash -ne (Get-FileHash -LiteralPath $testLog).Hash -or
        !(Test-Path -LiteralPath "$($results.folder)/junit.xml" -PathType Leaf)) {
        throw "回归记录缺失或不一致 $summary"
    }
    if (!$Label) {
        foreach ($csv in 'winding','buck') {
            $n = if ($csv -eq 'winding') { 1200 } else { 6000 }
            $header = if ($csv -eq 'winding') { 'time_s,target_a,current_a,voltage_v' } else { 'time_s,target_v,output_v,duty' }
            if ((Get-Item -LiteralPath "$dir/$csv.csv").LastWriteTimeUtc -lt (Get-Item -LiteralPath $testLog).LastWriteTimeUtc) {
                throw "波形 $csv.csv 早于最近的 pytest 记录，请区分标签回归和全量回归。"
            }
            $rows = Get-Content -LiteralPath "$dir/$csv.csv"
            if ($rows.Count -ne ($n+1) -or $rows[0] -cne $header) { throw "波形行数或表头异常 $csv.csv" }
        }
    }
}
if ($sim -and $run) {
    foreach ($id in $model.Snapshots.Keys) {
        $text = (Get-Content -Raw -LiteralPath $model.Snapshots[$id]).Replace([string][char]13,'')
        $reference = & $exporter $id
        if ($LASTEXITCODE -or $text -cne (($reference -join [char]10) + [char]10)) { throw "快照与导出器不一致 $id" }
    }
}
$latest = $artifacts | Sort-Object LastWriteTimeUtc -Descending | Select-Object -First 1
# 纯 PC 编译允许全部增量复用。只读检查没有必刷文件时，按最早的必需产物提示时效。
$threshold = if ($run) { $start } else {
    $dated = if ($renew.Count) { Get-Item -LiteralPath $renew } else { $artifacts }
    ($dated | Sort-Object LastWriteTimeUtc | Select-Object -First 1).LastWriteTimeUtc
}
$newer = @(Get-Item -LiteralPath ($inputs + $headers) | Where-Object { $_.LastWriteTimeUtc -gt $threshold } | Select-Object -ExpandProperty FullName)
if ($newer) {
    if ($run) { throw "构建期间输入发生变化，请复核 $($newer -join ', ')" }
    Write-Warning '检测到比已有产物更新的输入，请核对 NewerInputs。'
}
[pscustomobject]@{
    Target=$Target; Mode=$Mode; Root=$root; Entry=$entry; Log=$log
    Compiler=$compiler.CompilerRoot; Labels=$Label; TestsInLog=$testCount
    PcCache=$switches
    Files=$artifacts.FullName; LatestUtc=$latest.LastWriteTimeUtc; NewerInputs=$newer
}
