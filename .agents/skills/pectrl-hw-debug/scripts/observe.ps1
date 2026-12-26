# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 一次调用只请求一项信息。板端字段限于当前工程的已知标量，不透传表达式。
# 保留原始编号文本至校验通过，防止 PowerShell 将空值转为核 0 或把小数取整。
[CmdletBinding()]
param(
    [ValidateSet('sessions','cores','info','state','frames','read')][string]$Mode = 'sessions',
    [string]$SessionId,
    [ValidatePattern('\A(?:0|[1-9][0-9]{0,9})\z')][string]$CoreId,
    [ValidatePattern('\A(?:0|[1-9][0-9]{0,9})\z')][string]$FrameId,
    [string]$Field,
    [string]$Workspace,
    [string]$CcsRoot = $env:CCS_ROOT
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$cli = Join-Path $root '.agents/skills/ccs-debug/scripts/ccs.ps1'
if (-not $Workspace) { $Workspace = $root }
$Workspace = (Resolve-Path -LiteralPath $Workspace).Path
$needsCore = $Mode -notin 'sessions','cores'
if ($Mode -ne 'sessions' -and [string]::IsNullOrWhiteSpace($SessionId)) { throw '请显式指定已核实的 SessionId。' }
if ($Mode -eq 'sessions' -and $PSBoundParameters.ContainsKey('SessionId')) { throw '列举会话时无需 SessionId。' }
if ($needsCore -ne $PSBoundParameters.ContainsKey('CoreId')) { throw '只有 info、state、frames 和 read 需要显式 CoreId。' }
if ($Mode -ne 'read' -and ($PSBoundParameters.ContainsKey('FrameId') -or $PSBoundParameters.ContainsKey('Field'))) {
    throw '只有 read 接受 FrameId 和 Field。'
}
$tools = @{cores='listCores'; info='getTargetInfo'; state='getTargetState'; frames='getStackFrames'; read='evaluate'}
$data = @{}
if ($Mode -ne 'sessions') { $data.sessionId = $SessionId }
if ($needsCore) { $data.coreId = [int]$CoreId }
if ($Mode -eq 'read') {
    if (-not $PSBoundParameters.ContainsKey('FrameId')) { throw '请用 FrameId 指明已核实的栈帧。' }
    $fields = @(
        'target.input.event','target.input.sample','target.input.now_us','raw.irq_us',
        'target.status','target.entries','target.completed','target.reentries','target.busy',
        'target.input.present','target.input.inhibited','target.input.valid_mask',
        'target.input.bus_mask','target.input.position_valid','target.dc_current_valid',
        'target.zero.count','target.zero.pending','target.zero.ready','target.zero.reason',
        'target.zero.bad_channels','target.adc_misses','target.spi_errors',
        'target.rdc.fault','target.rdc.latched','target.rdc.bad_event','target.rdc.bad_us',
        'target.rdc.bad_word','target.rdc.bad_delta','target.rdc.bad_reason',
        'target.trip_phases','target.rte.drive.mode','target.output.faults','target.rte.pwm.inhibited'
    )
    # 只传表内的原始常量，避免把含赋值、调用或其他运算的文本送给 evaluate。
    $index = [Array]::IndexOf($fields,$Field)
    if ($index -lt 0) { throw 'Field 仅接受观测清单中的单个标量全名，区分大小写。' }
    $data.expression = $fields[$index]
    $data.frameId = [int]$FrameId
}
$location = @{Workspace=$Workspace; CcsRoot=$CcsRoot}
$start = [datetimeoffset]::UtcNow
if ($Mode -eq 'sessions') {
    $raw = & $cli debug sessions @location
} else {
    $json = ConvertTo-Json -InputObject $data -Compress
    $raw = & $cli debug call $tools[$Mode] -Json $json @location
}
if ([string]::IsNullOrWhiteSpace($raw)) { throw "CCS $Mode 查询未返回结果，状态未知。" }
$value = ConvertFrom-Json -InputObject $raw -NoEnumerate -AsHashtable
if ($null -eq $value -or ($Mode -eq 'sessions' -and $value -isnot [array])) {
    throw "CCS $Mode 响应结构不符，状态未知。"
}
[pscustomobject]@{
    Mode=$Mode; Workspace=$Workspace; Query=$data; StartedUtc=$start
    FinishedUtc=[datetimeoffset]::UtcNow; Result=$value
}
