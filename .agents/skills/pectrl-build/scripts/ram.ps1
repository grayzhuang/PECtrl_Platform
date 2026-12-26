# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# check 仅验已有映像。preflight 仅查询。submit 和 wait 分开，超时不重复提交。
[CmdletBinding()]
param(
    [ValidateSet('check','preflight','submit','wait')][string]$Mode = 'check',
    [string]$CcsRoot = $env:CCS_ROOT,
    [string]$C2000WareRoot,
    [string]$TaskId,
    [string]$RamDir,
    [datetimeoffset]$SinceUtc
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$native = Join-Path $root 'A00_Products/DTP/F28335/CCS'
$project = 'PeDtpF28335'
$skills = Join-Path $root '.agents/skills'
$cli = "$skills/ccs-debug/scripts/ccs.ps1"
if (($Mode -eq 'wait') -ne [bool]$TaskId) { throw '只在 wait 时传入原 TaskId。' }
if ($Mode -ne 'check' -and ($RamDir -or $PSBoundParameters.ContainsKey('SinceUtc'))) { throw '只有 check 接受 -RamDir 和 -SinceUtc。' }
if (!$RamDir) { $RamDir = Join-Path $root "Build/ccs/$project/RAM" }

if ($Mode -eq 'check') {
    $dir = (Resolve-Path -LiteralPath $RamDir).Path
    $base = Join-Path $dir $project
    $files = @(Get-Item -LiteralPath "$base.out","$base.map","$($base)_linkInfo.xml")
    foreach ($file in $files) {
        if (!$file.Length) { throw "空映像产物 $($file.Name)" }
        if ($PSBoundParameters.ContainsKey('SinceUtc') -and $file.LastWriteTimeUtc -lt $SinceUtc.UtcDateTime) {
            throw "文件早于本次构建 $($file.Name)"
        }
    }
    & "$root/A09_Tools/TestF28335Image.ps1" -RamDir $dir | Out-Host
    $link = ([xml](Get-Content -Raw -LiteralPath "$($base)_linkInfo.xml")).link_info
    $epoch = [long]$link.link_time
    if ($PSBoundParameters.ContainsKey('SinceUtc') -and $epoch -lt $SinceUtc.ToUnixTimeSeconds()) {
        throw '链接 XML 记录的生成时间早于本次构建。'
    }
    $stamp = [datetimeoffset]::FromUnixTimeSeconds($epoch)
    $links = ([xml](Get-Content -Raw -LiteralPath "$native/.project")).projectDescription.linkedResources.link
    $sources = @("$native/.project","$native/.cproject")
    foreach ($entry in $links | Where-Object { $_.type -eq '1' -and $_.locationURI -like 'PE_ROOT/*' }) {
        $sources += Join-Path $root ($entry.locationURI -replace '^PE_ROOT/','')
    }
    $dirs = @(($sources | ForEach-Object { Split-Path -Parent $_ }) + "$root/A04_Interface" | Sort-Object -Unique)
    $sources += @(Get-ChildItem -LiteralPath $dirs -File -Filter '*.h' | Select-Object -ExpandProperty FullName)
    $newer = @(Get-Item -LiteralPath $sources | Where-Object { $_.LastWriteTimeUtc -gt $stamp.UtcDateTime.AddSeconds(1) })
    if ($newer) { Write-Warning '检测到比映像更新的本地输入，仅报告已有映像的结构检查结果。' }
    [pscustomobject]@{
        Mode=$Mode; RamDir=$dir; Files=$files.FullName; LinkUtc=$stamp; NewerInputs=@($newer | Select-Object -ExpandProperty FullName)
        SinceChecked=$PSBoundParameters.ContainsKey('SinceUtc')
    }
    return
}

$tools = & $cli project tools -CcsRoot $CcsRoot | ConvertFrom-Json
if ('waitForResult' -notin $tools) { throw '无法查询 CCS 任务状态。保留原任务，不重复提交。' }
if ($Mode -eq 'wait') {
    $json = ConvertTo-Json -InputObject @{ taskId=$TaskId } -Compress
    $raw = & $cli project call waitForResult -Json $json -TimeoutSec 150 -CcsRoot $CcsRoot
    if (!$raw) { throw "任务 $TaskId 结果未知。仅可继续查询原任务。" }
} else {
    if ('buildProject' -notin $tools -or 'getProjectDescriptors' -notin $tools) { throw 'CCS 工程服务未提供构建或工程查询接口。' }
    $requested = '{"nameFilter":"/^PeDtpF28335$/","properties":["name","location","activeBuildConfiguration","toolVersion"]}'
    $desc = & $cli project call getProjectDescriptors -Json $requested -CcsRoot $CcsRoot
    if (!$desc) { throw 'CCS 工程查询失败，未发起构建。' }
    if (!$C2000WareRoot) { throw '先用 pectrl-env 核对工程变量，传入实际 -C2000WareRoot。' }
    $sdk = (Get-Content -Raw -LiteralPath "$C2000WareRoot/.metadata/sdk.json" | ConvertFrom-Json).version
    if ($sdk -ne '5.02.00.00') { throw "请核对 RAM 工程 SDK $sdk" }
    $info = & "$skills/pectrl-project/scripts/inspect.ps1" -Target CCS -C2000WareRoot $C2000WareRoot -ProjectJson $desc
    if ($info.Issues -or $info.Pending) { throw (($info.Issues + $info.Pending) -join '，') }
    if ($info.Review) { Write-Warning "待确认的新增文件 $($info.Review -join ', ')" }
    $sessions = & $cli debug sessions -CcsRoot $CcsRoot
    if (!$sessions -or $sessions.Trim() -notmatch '^\[') { throw '调试会话状态未知，未发起构建。' }
    foreach ($session in ($sessions | ConvertFrom-Json)) {
        if (!$session.projectName -or $session.projectName -eq $project) { throw '存在相关或归属不明的调试会话，未发起构建。' }
    }
    if ($Mode -eq 'preflight') {
        [pscustomobject]@{
            Mode=$Mode; Project=$info.Project; Configuration=$info.IdeConfiguration; CGT=$info.IdeCompiler
            SDK=$sdk; Linked=$info.LinkedFiles; Output=$info.Output; Review=$info.Review
        }
        return
    }

    $started = [datetimeoffset]::UtcNow
    $logDir = Join-Path $root 'Build/Logs'
    [void][IO.Directory]::CreateDirectory($logDir)
    $log = Join-Path $logDir ("{0}-{1:yyyyMMdd-HHmmss-fff}-{2}.log" -f $project,$started,$PID)
    $json = ConvertTo-Json -InputObject @{
        projectName=$project; reloadProgram=$false; output=@{mode='FILE';path=$log}
    } -Depth 4 -Compress
    Write-Host "CCS 任务起点 $($started.ToString('o'))，日志 $log"
    $raw = & $cli project call buildProject -Json $json -TimeoutSec 270 -CcsRoot $CcsRoot
    if (!$raw) { throw "未取得构建结果。先核对 CCS 和日志 $log，不重复提交。" }
}
# 保留原返回值供核对诊断。提交成功或收到任务号均不能证明编译、链接成功。
$reply = $raw | ConvertFrom-Json -NoEnumerate
if ($reply.taskId) { $TaskId = $reply.taskId }
[pscustomobject]@{
    Mode=$Mode; Project=$project; TaskId=$TaskId; Reply=$reply
    SubmittedUtc=$(if ($Mode -eq 'submit') { $started.ToString('o') })
    Log=$(if ($Mode -eq 'submit') { $log })
}
