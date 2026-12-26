# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只选择并核验离线编译器。仅在要求持久化时写入当前用户的 C2000_CGT_ROOT。
[CmdletBinding()]
param(
    [ValidateSet('check','setup','repair')][string]$Mode = 'check',
    [string]$CompilerRoot,
    [switch]$UseCcs,
    [string]$CcsRoot = $env:CCS_ROOT,
    [switch]$PersistUser
)
$ErrorActionPreference = 'Stop'
if ($Mode -eq 'check' -and $PersistUser) { throw '只读检查不能写入用户变量。' }
if ($Mode -eq 'repair' -and -not $CompilerRoot) { throw '修复时请明确传入已核实的 -CompilerRoot。' }

$name = 'C2000_CGT_ROOT'
$process = $env:C2000_CGT_ROOT
$user = [Environment]::GetEnvironmentVariable($name, 'User')
$machine = [Environment]::GetEnvironmentVariable($name, 'Machine')
$platform = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$native = Join-Path $platform 'A00_Products/DTP/F28335/CCS'
$config = [xml](Get-Content -Raw -LiteralPath "$native/.cproject")
$target = $config.SelectSingleNode("//configuration[@name='RAM']//option[@superClass='com.ti.ccstudio.buildDefinitions.core.OPT_CODEGEN_VERSION']").value

# 已打开的终端可能尚未继承用户设置。显式路径和进程值与 TestC28x.ps1 的优先级一致。
if ($CompilerRoot) { $source = 'CompilerRoot' }
elseif ($process) { $source = 'Process'; $CompilerRoot = $process }
elseif ($user) { $source = 'User'; $CompilerRoot = $user }
elseif ($machine) { $source = 'Machine'; $CompilerRoot = $machine }
else {
    if ($target -notmatch '^\d+\.\d+\.\d+(\.LTS)?$') { throw '无法从 RAM 配置确定编译器版本。请传入 -CompilerRoot。' }
    if ($UseCcs) {
        $cli = Join-Path $PSScriptRoot '../../ccs-debug/scripts/ccs.ps1'
        $tools = & $cli project tools -CcsRoot $CcsRoot | ConvertFrom-Json
        if ('getProjectDescriptors' -notin $tools -or 'getCompilers' -notin $tools) { throw 'CCS 缺少工程或编译器查询接口。' }
        $filter = '{"nameFilter":"/^PeDtpF28335$/","properties":["name","location","activeBuildConfiguration","toolVersion"]}'
        $projects = @(& $cli project call getProjectDescriptors -Json $filter -CcsRoot $CcsRoot | ConvertFrom-Json)
        if ($projects.Count -ne 1 -or [IO.Path]::GetFullPath($projects[0].location) -ne $native -or
            $projects[0].activeBuildConfiguration -ne 'RAM' -or $projects[0].toolVersion.value -ne $target) {
            throw '请核对 CCS 中的 PeDtpF28335 工程位置、RAM 配置及 CGT 版本。未修改环境。'
        }
        $index = & $cli project call getCompilers -CcsRoot $CcsRoot | ConvertFrom-Json -AsHashtable
        $CompilerRoot = $index.toolIndex["C2000:$target"].location
        if (-not $CompilerRoot) { throw "CCS 未登记 C2000:$target。" }
        $source = 'CCS'
    } else {
        # 离线时只在已安装的 CCS 中按工程指定版本查找，不启动 IDE。
        $keys = 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall',
                'HKLM:\SOFTWARE\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall',
                'HKCU:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall'
        $installed = foreach ($key in $keys) {
            Get-ItemProperty -Path "$key\CCS *", "$key\Code Composer Studio *" -Name InstallLocation -ErrorAction SilentlyContinue |
                Select-Object -ExpandProperty InstallLocation
        }
        $matchesOnDisk = @($installed | Where-Object { $_ } | ForEach-Object {
            Join-Path $_ "ccs/tools/compiler/ti-cgt-c2000_$target"
        } | Where-Object { Test-Path -LiteralPath "$_/bin/cl2000.exe" -PathType Leaf } | Sort-Object -Unique)
        if ($matchesOnDisk.Count -ne 1) { throw "找到 $($matchesOnDisk.Count) 套 CGT $target。请指定 -CompilerRoot 或通过 -UseCcs 核实。" }
        $CompilerRoot = $matchesOnDisk[0]
        $source = 'Installed'
    }
}

$root = [IO.Path]::TrimEndingDirectorySeparator((Resolve-Path -LiteralPath $CompilerRoot).Path)
$exe = Join-Path $root 'bin/cl2000.exe'
if (-not (Test-Path -LiteralPath $exe -PathType Leaf) -or -not (Test-Path -LiteralPath "$root/include" -PathType Container)) {
    throw "编译器目录缺少 bin/cl2000.exe 或 include。请核对 $root"
}
$revision = (& $exe --compiler_revision | Out-String).Trim()
if ($LASTEXITCODE -ne 0 -or -not $revision) { throw "无法核实 $exe 的版本。" }
$matchesRam = $revision -eq ($target -replace '\.LTS$', '')
if (-not $matchesRam -and $source -in 'CCS','Installed') { throw "自动发现的 CGT $revision 与 RAM 要求的 $target 不符。" }

$changed = $false
if ($Mode -ne 'check') {
    if ($PersistUser) {
        if (-not $matchesRam) { throw "CGT $revision 与 RAM 要求的 $target 不符，未写入用户变量。" }
        if ($Mode -eq 'setup') {
            foreach ($old in $process,$user,$machine) {
                if ($old -and [IO.Path]::TrimEndingDirectorySeparator([IO.Path]::GetFullPath($old)) -ne $root) {
                    throw '现有 C2000_CGT_ROOT 与目标不同。请先核实各作用域，setup 不覆盖。'
                }
            }
        }
        if ($Mode -eq 'repair' -or (-not $user -and -not $machine)) {
            if ($user -ne $root) {
                [Environment]::SetEnvironmentVariable($name, $root, 'User')
                $changed = $true
            }
            if ([Environment]::GetEnvironmentVariable($name, 'User') -ne $root) { throw '用户变量回读失败。' }
        }
    }
    $env:C2000_CGT_ROOT = $root
}
[pscustomobject]@{
    Mode = $Mode; Source = $source; CompilerRoot = $root; Revision = $revision
    RamTarget = $target; MatchesRam = $matchesRam; UserChanged = $changed
    PreviousProcess = $process; ProcessRoot = $env:C2000_CGT_ROOT
    PreviousUser = $user; UserRoot = [Environment]::GetEnvironmentVariable($name, 'User'); MachineRoot = $machine
}
