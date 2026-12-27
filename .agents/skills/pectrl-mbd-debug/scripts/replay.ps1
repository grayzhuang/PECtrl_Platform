# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 同一入口可供 MATLAB 和只有 PC 工具链的检出使用。参数顺序见 Replay_Main.c。
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Samples,
    [Parameter(Mandatory)][string]$Options,
    [Parameter(Mandatory)][string]$Output,
    [ValidateSet('PC','Simulink')][string]$Target = 'PC'
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$bin = if ($Target -eq 'PC') { 'Build/pc/Release' } else { 'Build/Simulink/Host/Win64/bin/Release' }
$exe = Join-Path $root $bin 'pe_replay.exe'
if (-not (Test-Path -LiteralPath $exe -PathType Leaf)) { throw "缺少 $exe，请先核对 $Target 构建。" }
$argv = $Options.Trim() -split '\s+'
if ($argv[0] -notin '1','2' -or -not (($argv[1] -ceq '--isr' -and $argv.Count -eq 5) -or
    ($argv[1] -ceq '--raw' -and $argv.Count -in 9,13))) {
    throw '请提供 Motor ID、--isr 和 3 个工况参数，或 Motor ID、--raw 和7 个工况参数，可另附 4 个 ADC 校正值。'
}
$dest = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
if ($dest -notlike '*.isr.csv' -or (Test-Path -LiteralPath $dest)) { throw '回放输出需为新的 .isr.csv 文件。' }
$frames = @(Get-Content -LiteralPath $Samples)
if (-not $frames.Count -or ($frames -match '(?i)nan|inf')) { throw '回放输入为空或包含非有限值。' }
$rows = @($frames | & $exe @argv)
if ($LASTEXITCODE -ne 0) { throw "pe_replay 退出码 $LASTEXITCODE，请检查参数、14 列原始输入及服务返回值。" }
if ($rows.Count -ne $frames.Count -or ($rows -match '(?i)nan|inf')) { throw '回放行数不符或输出包含非有限值。' }
$stream = [IO.File]::Open($dest,[IO.FileMode]::CreateNew,[IO.FileAccess]::Write)
try {
    $writer = [IO.StreamWriter]::new($stream,[Text.UTF8Encoding]::new($false))
    foreach ($row in $rows) { $writer.WriteLine($row) }
    $writer.Dispose()
} finally {
    $stream.Dispose()
}
[pscustomobject]@{Program=$exe; Options=$Options; Events=$rows.Count; Output=$dest}
