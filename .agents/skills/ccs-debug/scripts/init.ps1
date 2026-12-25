# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
<#
.SYNOPSIS
检查 CCS 自带的 Node.js 和 MCP 代理，将安装目录保存到本机配置。不会启动代理或连接设备。
.PARAMETER CcsRoot
指定包含 ccs 子目录的安装根目录或 ccs 子目录本身。默认使用 CCS_ROOT。
.PARAMETER Workspace
用指定工作区匹配 CCS 版本。默认使用此 Skill 所在的项目根目录。
.PARAMETER CheckOnly
只解析环境并返回路径和已登记的服务名，不写文件。服务是否在线由实际查询判定。
#>
[CmdletBinding()]
param(
    [string]$CcsRoot = $env:CCS_ROOT,
    [string]$Workspace,
    [switch]$CheckOnly
)
$ErrorActionPreference = 'Stop'
$skill = Split-Path -Parent $PSScriptRoot
$config = Join-Path $skill 'local/config.json'
if (-not $Workspace) {
    # <工作区>/.agents/skills/ccs-debug/scripts
    $Workspace = Join-Path $skill '../../..'
}
$Workspace = (Resolve-Path -LiteralPath $Workspace).Path
if (-not (Test-Path -LiteralPath $Workspace -PathType Container)) { throw '工作区必须是目录。' }

# 工作区临时文件只用于匹配已知安装和检查服务，不从中直接选择可执行文件。
$serverFile = Join-Path $Workspace '.ccs-temp/.ccs-ai-servers'
$theia = $null
$roles = @()
if (Test-Path -LiteralPath $serverFile -PathType Leaf) {
    $info = Get-Content -Raw -LiteralPath $serverFile | ConvertFrom-Json
    if (-not $info.baseDirPath) { throw 'CCS 工作区服务文件不完整，请等待工作区加载完成。' }
    $theia = [IO.Path]::TrimEndingDirectorySeparator([IO.Path]::GetFullPath($info.baseDirPath))
    foreach ($name in 'project','debug','serial','sysconfig') {
        $url = [uri]$info.servers.$name.serverUrl
        if ($url.IsAbsoluteUri -and $url.IsLoopback -and $url.Scheme -in 'http','https') { $roles += $name }
    }
}

function Get-CcsPaths([string]$path) {
    if (-not $path -or -not (Test-Path -LiteralPath $path -PathType Container)) { return }
    $root = (Resolve-Path -LiteralPath $path).Path
    if (Test-Path -LiteralPath "$root/ccs/theia" -PathType Container) { $root = Join-Path $root 'ccs' }
    if ($theia -and (Join-Path $root 'theia') -ne $theia) { return }

    $node = Join-Path $root 'tools/node/node.exe'
    $proxy = Join-Path $root 'theia/resources/app/plugins/ccstudio-ai/extension/dist/mcp-server-proxy.js'
    if ((Test-Path -LiteralPath $node -PathType Leaf) -and (Test-Path -LiteralPath $proxy -PathType Leaf)) {
        [pscustomobject]@{ CcsRoot = $root; Node = $node; Proxy = $proxy; Workspace = $Workspace; Roles = $roles }
    }
}

function Find-CcsPaths {
    if ($CcsRoot) {
        $paths = Get-CcsPaths $CcsRoot
        if (-not $paths) { throw '指定的 CCS 安装缺少 Node.js 或 TI 代理，或与当前工作区不匹配。请检查 -CcsRoot 和 CCS_ROOT。' }
        Write-Verbose '使用 -CcsRoot 或 CCS_ROOT 指定的安装目录'
        return $paths
    }

    if (Test-Path -LiteralPath $config -PathType Leaf) {
        $saved = Get-Content -Raw -LiteralPath $config | ConvertFrom-Json
        if ($saved.ccsRoot -and [IO.Path]::IsPathFullyQualified($saved.ccsRoot)) {
            $paths = Get-CcsPaths $saved.ccsRoot
            if ($paths) {
                Write-Verbose '使用 Skill 的 local/config.json'
                return $paths
            }
        }
        Write-Verbose '本机配置已失效或与工作区不符，重新查找安装目录'
    }

    $running = Get-Process -Name ccstudio -ErrorAction SilentlyContinue |
        Where-Object Path | ForEach-Object { Split-Path (Split-Path $_.Path) }
    # 部分终端看不到桌面进程，此时从 Windows 安装记录中匹配。
    $keys = 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall',
            'HKLM:\SOFTWARE\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall',
            'HKCU:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall'
    $registered = foreach ($key in $keys) {
        Get-ItemProperty -Path "$key\CCS *", "$key\Code Composer Studio *" -Name InstallLocation -ErrorAction SilentlyContinue |
            Select-Object -ExpandProperty InstallLocation
    }
    $found = @(@($running) + @($registered) | ForEach-Object { Get-CcsPaths $_ } | Sort-Object CcsRoot -Unique)
    if ($found.Count -eq 0) { throw '找不到匹配的 CCS 安装。请指定 -CcsRoot 或设置 CCS_ROOT。' }
    if ($found.Count -gt 1) { throw '找到多个可用的 CCS 版本。请用 CCS 打开工作区或用 -CcsRoot 指定版本。' }
    Write-Verbose '已通过桌面进程或 Windows 安装记录定位 CCS'
    return $found[0]
}

$installation = Find-CcsPaths
if ($CheckOnly) { return $installation }

# 配置只保存安装目录，工作区和服务端口在每次调用时重新读取。
$content = ConvertTo-Json -InputObject @{ ccsRoot = $installation.CcsRoot }
if (-not (Test-Path -LiteralPath $config) -or ([string](Get-Content -Raw -LiteralPath $config)).Trim() -cne $content) {
    [void][IO.Directory]::CreateDirectory((Split-Path $config))
    Set-Content -LiteralPath $config -Value $content -Encoding utf8NoBOM
}
Write-Output "CCS 本机配置已就绪 $config"
if (-not $roles.Count) { Write-Warning '尚未发现工作区服务。查询前请用 CCS 打开工作区并启用 AI 服务。' }
