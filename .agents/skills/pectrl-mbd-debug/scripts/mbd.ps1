# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只在独立批处理进程中执行，不操作桌面 MATLAB 的模型和工作区。
[CmdletBinding()]
param(
    [ValidateSet('inspect','replay','run','regression')][string]$Mode = 'inspect',
    [string]$Record, [string]$Reference,
    [ValidateSet('Ideal','F28335','speed','adcMissAt','rdcTimeoutAt','rdcFaultAt','badZeroAt','exitTripAt')]
    [string]$Case = 'F28335',
    [ValidateSet(1,2)][int]$MotorId = 1,
    [ValidateSet('Average','Switching')][string]$Bridge,
    [ValidateRange(0,4294967295)][long]$Event,
    [string]$MatlabExe
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$mode = $Mode.ToLowerInvariant()
if ($mode -in 'inspect','replay') {
    if (-not $Record -or $Record -notlike '*.mat' -or -not (Test-Path -LiteralPath $Record -PathType Leaf)) {
        throw '请用 -Record 指定本次工况的 MAT 文件。'
    }
    $Record = (Resolve-Path -LiteralPath $Record).Path
} elseif ($Record) { throw '-Record 仅用于 inspect 或 replay。' }
if ($Reference) {
    if ($mode -ne 'inspect' -or $Reference -notlike '*.isr.csv' -or -not (Test-Path -LiteralPath $Reference -PathType Leaf)) {
        throw '-Reference 仅用于 inspect，请指定同工况的 .isr.csv。'
    }
    $Reference = (Resolve-Path -LiteralPath $Reference).Path
}
if ($mode -ne 'run' -and ($PSBoundParameters.Keys | Where-Object { $_ -in 'Case','MotorId','Bridge' })) {
    throw '仅 run 可设置工况、电机和桥模型。回放使用原记录中的参数。'
}
if ($Case -notin 'F28335','Ideal' -and ($MotorId -ne 1 -or $Bridge -eq 'Switching')) {
    throw '速度和故障预设使用电机 1 与 Average。'
}
$eventId = if ($PSBoundParameters.ContainsKey('Event')) { $Event } else { -1 }
if ($mode -eq 'regression' -and $eventId -ge 0) { throw '请在回归结束后针对单份记录指定 -Event。' }
if (-not $Bridge) { $Bridge = if ($Case -eq 'F28335') { 'Switching' } else { 'Average' } }
if (-not $MatlabExe) { $MatlabExe = Get-Command matlab.exe -CommandType Application -All -ErrorAction Stop | Select-Object -First 1 -ExpandProperty Source }
$exe = (Resolve-Path -LiteralPath $MatlabExe).Path
$config = @{
    root=$root; scripts=$PSScriptRoot; mode=$mode; record=$Record; reference=$Reference
    scenario=$Case.ToLowerInvariant(); motor=$MotorId; bridge=$Bridge.ToLowerInvariant(); event=$eventId
}
# 文件名及工况按数据传递，批处理表达式不拼接用户输入。
$previous = $env:PECTRL_MBD_OPTIONS
try {
    $env:PECTRL_MBD_OPTIONS = ConvertTo-Json $config -Compress
    $query = "run(fullfile(jsondecode(getenv('PECTRL_MBD_OPTIONS')).scripts,'pe_mbd_debug.m'))"
    & $exe -wait -sd $root -batch $query 2>&1 | ForEach-Object {
        $line = "$_"
        if ($line -notmatch 'licen[cs]e|password|token|secret|许可证') { $line }
    }
    if ($LASTEXITCODE -ne 0) { throw "MBD $mode 未通过，MATLAB 退出码 $LASTEXITCODE。请查首个报错和已输出的结果路径。" }
} finally {
    $env:PECTRL_MBD_OPTIONS = $previous
}
