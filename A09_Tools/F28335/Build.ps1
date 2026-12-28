# SPDX-License-Identifier: Apache-2.0
# 原生 RAM 构建的主机入口。只调用 CCS 生成的规则，不改写 makefile，不连接设备。
#requires -Version 7.2
[CmdletBinding()]
param([Parameter(Mandatory)][string]$Make)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
$dir = Join-Path $root 'Build/ccs/PeDtpF28335/RAM'
if ((Get-Location).Path -ne $dir) { throw "请从 CCS 原生 RAM 目录构建 $dir" }
$project = 'PeDtpF28335'
$trace = "$dir/$project.build.json"
$started = [datetimeoffset]::UtcNow
$lock = [IO.FileStream]::new("$trace.lock",'OpenOrCreate','ReadWrite','None',1,[IO.FileOptions]::DeleteOnClose)
try {
    $before = & "$PSScriptRoot/Inputs.ps1" -RamDir $dir
    $local = @($before.Files.Keys -clike 'PE_ROOT/*' | ForEach-Object { $_.Substring(8) })
    $commit = 'unavailable'
    $dirty = @()
    if ((Test-Path -LiteralPath "$root/.git") -and (Get-Command git -ErrorAction SilentlyContinue)) {
        $commit = git -C $root rev-parse HEAD
        if ($LASTEXITCODE) { throw '读取构建版本失败。' }
        $dirty = @(git --no-optional-locks -C $root status --porcelain=v1 --untracked-files=all -- $local)
        if ($LASTEXITCODE) { throw '读取构建输入的 Git 状态失败。' }
    }

    # 首轮、工程与工具变化、旧对象或产物混入时，整组重建。单个 C 源变更沿用增量编译。
    $previous = if (Test-Path -LiteralPath $trace) {
        try { Get-Content -Raw -LiteralPath $trace | ConvertFrom-Json -AsHashtable }
        catch { Write-Warning '旧构建清单不可读，将重建全部对象。' }
    }
    $rebuild = !$previous -or $previous.Schema -ne 1 -or $previous.Target -cne "$project/RAM" -or
               !$previous.Inputs.Files -or !$previous.Objects -or !$previous.Image.Artifacts -or !$previous.Image.ReachableParts -or
               !$previous.Image.CanReachableParts
    $force = @()
    $objects = @($before.Files.Keys -match '\.(c|asm)$' | ForEach-Object { [IO.Path]::GetFileNameWithoutExtension($_) + '.obj' })
    if (!$rebuild) {
        foreach ($key in (@($before.Files.Keys) + @($previous.Inputs.Files.Keys) | Sort-Object -Unique)) {
            if ($before.Files[$key] -ceq $previous.Inputs.Files[$key]) { continue }
            if ($key -notmatch '^PE_ROOT/(.+\.c)$' -or !$before.Files[$key]) { $rebuild = $true; break }
            $force += '--what-if=' + "$root/$($Matches[1])".Replace('\','/')
        }
        foreach ($key in $objects + @("$project.out","$project.map","$($project)_linkInfo.xml")) {
            $expected = if ($key.EndsWith('.obj')) { $previous.Objects[$key] } else { $previous.Image.Artifacts[$key] }
            if (!(Test-Path -LiteralPath $key) -or (Get-FileHash -LiteralPath $key).Hash -cne $expected) {
                $rebuild = $true
                break
            }
        }
    }
    $flags = @(if ($rebuild) { '-B' } else { $force })
    # 直接以原生链接目标为终点，避免 -B 时 all 中的递归 make 重复编译。
    & $Make -f makefile '--eval=-include *.d_raw' --no-print-directory @flags "$project.out"
    if ($LASTEXITCODE) { throw "CCS 编译或链接失败，gmake 返回 $LASTEXITCODE。" }
    $updated = if ($rebuild) { $objects } else {
        foreach ($item in $force) { [IO.Path]::GetFileNameWithoutExtension($item) + '.obj' }
    }
    foreach ($name in $updated) {
        if ((Get-Item -LiteralPath $name).LastWriteTimeUtc -lt $started.UtcDateTime) { throw "应重编的对象没有更新 $name" }
    }
    $after = & "$PSScriptRoot/Inputs.ps1" -RamDir $dir
    if (($before | ConvertTo-Json -Depth 4 -Compress) -cne ($after | ConvertTo-Json -Depth 4 -Compress)) {
        throw '构建期间输入发生变化，未发布构建清单。请重新构建。'
    }
    $compiler = ((Select-String -LiteralPath "$dir/makefile" -Pattern '^CG_TOOL_ROOT := (.+)$').Matches[0].Groups[1].Value).Trim()
    $image = & "$PSScriptRoot/ReadImage.ps1" -RamDir $dir -CompilerRoot $compiler
    $same = !$rebuild -and !$force
    foreach ($name in $image.Artifacts.Keys) {
        if ($same -and $image.Artifacts[$name] -cne $previous.Image.Artifacts[$name]) { $same = $false }
    }
    if ($same) {
        # 产物摘要一致不能证明清单里的链接时间与 ISR 记录仍然正确。
        if ([datetimeoffset]$previous.Image.LinkUtc -ne [datetimeoffset]$image.LinkUtc -or
            $previous.Image.Isr -cne $image.Isr -or $previous.Image.ReachableParts -ne $image.ReachableParts -or
            $previous.Image.CanIsr -cne $image.CanIsr -or $previous.Image.CanReachableParts -ne $image.CanReachableParts) {
            throw '构建清单与链接时间或 ISR 不一致，不能复用，请完整重建。'
        }
        Write-Host "RAM reused $($image.LinkUtc)"
    } else {
        if (([datetimeoffset]$image.LinkUtc).ToUnixTimeSeconds() -lt $started.ToUnixTimeSeconds()) {
            throw '链接时间早于本轮构建，不能登记旧映像。'
        }
        foreach ($name in $image.Artifacts.Keys) {
            if ((Get-Item -LiteralPath $name).LastWriteTimeUtc -lt $started.UtcDateTime) { throw "产物早于本轮构建 $name" }
        }
        $hashes = [ordered]@{}
        foreach ($file in Get-FileHash -LiteralPath $objects) { $hashes[[IO.Path]::GetFileName($file.Path)] = $file.Hash }
        $record = [ordered]@{
            Schema = 1; Target = "$project/RAM"; StartedUtc = $started.ToString('o')
            Commit = $commit; ChangedInputs = $dirty; Inputs = $before; Objects = $hashes; Image = $image
        }
        $record | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath "$trace.tmp" -Encoding utf8NoBOM
        [IO.File]::Move("$trace.tmp",$trace,$true)
        Write-Host "RAM recorded $($image.LinkUtc) $project.build.json"
    }
    Write-Host "RAM PWM $($image.Isr) / $($image.ReachableParts), CAN $($image.CanIsr) / $($image.CanReachableParts) reachable code sections, $($image.Symbols) code symbols."
} finally {
    $lock.Dispose()
}
