# SPDX-License-Identifier: Apache-2.0
# 同目录只读复核。只有固定的原生 CCS 输出且具备本轮构建记录，才核对当前检出的输入。
#requires -Version 7.2
[CmdletBinding()]
param(
    [string]$RamDir = (Join-Path $PSScriptRoot '../Build/ccs/PeDtpF28335/RAM'),
    [string]$CompilerRoot
)
$ErrorActionPreference = 'Stop'
$dir = [IO.Path]::TrimEndingDirectorySeparator((Get-Item -LiteralPath $RamDir).FullName)
$native = [IO.Path]::GetFullPath("$PSScriptRoot/../Build/ccs/PeDtpF28335/RAM")
$trace = Join-Path $dir 'PeDtpF28335.build.json'
$image = & "$PSScriptRoot/F28335/ReadImage.ps1" -RamDir $dir -CompilerRoot $CompilerRoot
$label = '历史目录，仅核对映像结构，来源未登记'
if (Test-Path -LiteralPath $trace -PathType Leaf) {
    $record = Get-Content -Raw -LiteralPath $trace | ConvertFrom-Json -AsHashtable
    if ($record.Schema -ne 1 -or $record.Target -cne 'PeDtpF28335/RAM' -or !$record.Image.ReachableParts -or
        !$record.Commit -or !$record.Inputs.Files -or !$record.Image.CanReachableParts -or $record.Image.CanIsr -cne $image.CanIsr -or
        ($CompilerRoot -and ($record.Image.ReachableParts -ne $image.ReachableParts -or $record.Image.CanReachableParts -ne $image.CanReachableParts)) -or
        [datetimeoffset]$record.Image.LinkUtc -ne [datetimeoffset]$image.LinkUtc -or $record.Image.Isr -cne $image.Isr) {
        throw "构建清单与目标、链接时间或 ISR 不一致 $trace"
    }
    foreach ($key in $image.Artifacts.Keys) {
        if ($record.Image.Artifacts[$key] -cne $image.Artifacts[$key]) { throw "构建清单与产物摘要不符 $key" }
    }
    $label = '历史目录，产物与原记录一致，未核对当前源码'
    if ($dir -eq $native) {
        $current = & "$PSScriptRoot/F28335/Inputs.ps1" -RamDir $dir
        foreach ($key in @($current.Files.Keys) + @($record.Inputs.Files.Keys)) {
            if ($current.Files[$key] -cne $record.Inputs.Files[$key]) { throw "正式映像与当前构建输入不一致 $key，请重新构建。" }
        }
        if ($current.Compiler -cne $record.Inputs.Compiler -or $current.SDK -cne $record.Inputs.SDK -or
            (Compare-Object $current.Options $record.Inputs.Options -CaseSensitive)) { throw '编译器、SDK 或构建选项不符。' }
        $label = '正式目录，产物与当前构建输入一致'
    }
    Write-Output "构建记录 $trace"
    $version = if ($record.Commit -eq 'unavailable') { '没有 Git 版本信息' } else { "Git $($record.Commit)，变更输入 $($record.ChangedInputs.Count) 项" }
    Write-Output "$version，构建时 PWM 和 CAN 分别可达 $($record.Image.ReachableParts)、$($record.Image.CanReachableParts) 个代码输入节。"
} elseif ($dir -eq $native) {
    throw "正式目录缺少构建清单，请在 CCS 构建 RAM，不能为旧映像补录。$trace"
}
Write-Output "$label。$dir"
Write-Output "布局通过。链接 $($image.LinkUtc)，ISR $($image.Isr)，$($image.Objects) 个对象，$($image.CodeParts) 个代码输入节，$($image.Symbols) 个代码符号。"
if ($CompilerRoot) {
    Write-Output "反汇编检查 PWM 可达 $($image.ReachableParts) 个代码输入节，CAN $($image.CanIsr) 可达 $($image.CanReachableParts) 个。"
    Write-Output 'INFO 按节追踪直接转移，不判定分支条件、实际执行次数或必要性。'
}
$image.Memory
