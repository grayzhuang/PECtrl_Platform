# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
<#
.SYNOPSIS
按需启动一个 TI CCS MCP 代理，完成一次查询或调用后退出。
.PARAMETER CcsRoot
CCS 安装根目录或其中的 ccs 子目录。默认使用 CCS_ROOT、本机配置或自动发现。
.PARAMETER Workspace
本次调用使用的 CCS 工作区，默认取项目级 Skill 所在仓库的根目录。
.EXAMPLE
./.agents/skills/ccs-debug/scripts/ccs.ps1 project list
.EXAMPLE
./.agents/skills/ccs-debug/scripts/ccs.ps1 debug sessions
.EXAMPLE
./.agents/skills/ccs-debug/scripts/ccs.ps1 project tools getProjectDescriptors
.EXAMPLE
./.agents/skills/ccs-debug/scripts/ccs.ps1 project call getProjectDescriptors -Json '{"properties":["name"]}'
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory, Position=0)]
    [ValidateSet('project','debug','serial','sysconfig')]
    [string]$Role,
    [Parameter(Mandatory, Position=1)]
    [ValidateSet('list','sessions','tools','call')]
    [string]$Action,
    [Parameter(Position=2)][string]$Tool,
    [string]$Json = '{}',
    [string]$CcsRoot = $env:CCS_ROOT,
    [string]$Workspace,
    [ValidateRange(1,3600)][int]$TimeoutSec = 15
)
$ErrorActionPreference = 'Stop'
$Role = $Role.ToLowerInvariant()
$queries = @{
    'project/list'   = 'getProjectDescriptors'
    'debug/sessions' = 'getDebugSessions'
    'serial/list'    = 'listSerialPorts'
    'sysconfig/list' = 'listFiles'
}

function Send-CcsMessage($message) {
    $proxy.StandardInput.WriteLine((ConvertTo-Json -InputObject $message -Depth 100 -Compress))
}

function Invoke-CcsRequest($method, $params) {
    $id = ++$script:requestId
    Send-CcsMessage @{ jsonrpc='2.0'; id=$id; method=$method; params=$params }
    while ($true) {
        $left = $TimeoutSec * 1000 - $timer.ElapsedMilliseconds
        if ($left -le 0) { throw [TimeoutException]::new() }
        $line = $proxy.StandardOutput.ReadLineAsync().WaitAsync([TimeSpan]::FromMilliseconds($left)).GetAwaiter().GetResult()
        if ($null -eq $line) { throw "代理在 $method 返回前退出。请确认 CCS 已打开本工作区并启用 AI 服务。" }
        $msg = ConvertFrom-Json -InputObject $line -AsHashtable
        if ($msg.method -eq 'ping') {
            Send-CcsMessage @{ jsonrpc='2.0'; id=$msg.id; result=@{} }
            continue
        }
        if ($msg.method -or $msg.id -ne $id) { continue }
        if ($msg.error) { throw "$method 失败 ($($msg.error.code)) $($msg.error.message)" }
        if (-not $msg.Contains('result')) { throw "$method 未返回 MCP 结果。" }
        return $msg.result
    }
}

function Invoke-CcsAction {
    $hello = Invoke-CcsRequest 'initialize' @{
        protocolVersion='2025-06-18'; capabilities=@{}; clientInfo=@{ name='pectrl-ccs-cli'; version='1.0.0' }
    }
    if ($hello.serverInfo.name -ne "ccs-mcp-$Role-proxy") { throw '连接到的 CCS 代理与指定角色不符。' }
    Send-CcsMessage @{ jsonrpc='2.0'; method='notifications/initialized' }
    if ($Action -eq 'tools') {
        $page = @{}
        $names = do {
            $result = Invoke-CcsRequest 'tools/list' $page
            foreach ($item in $result.tools) {
                if ($Tool -and $item.name -ceq $Tool) { return $item }
                $item.name
            }
            $page.cursor = $result.nextCursor
        } while ($page.cursor)
        if ($Tool) { throw "当前 $Role 服务未提供 $Tool。" }
        return ,@($names)
    }
    $result = Invoke-CcsRequest 'tools/call' @{ name=$Tool; arguments=$arguments }
    if ($result.isError) { throw "$Tool 失败 $($result.content.text -join ' ')" }
    if ($null -ne $result.structuredContent) { return $result.structuredContent }
    if ($result.content.Count -eq 1 -and $result.content[0].type -eq 'text') {
        $value = $result.content[0].text
        if ($value -match '^\s*[\[{]') { return ,(ConvertFrom-Json -InputObject $value -AsHashtable -NoEnumerate) }
        return $value
    }
    return $result
}

try {
    if ($Action -in 'list','sessions') {
        if ($Tool -or -not $queries["$Role/$Action"]) { throw '可用快捷命令为 project list、debug sessions、serial list、sysconfig list。' }
        $Tool = $queries["$Role/$Action"]
    }
    if ($Action -eq 'call' -and -not $Tool) { throw 'call 后需要指定工具名。' }
    if ($Action -eq 'tools' -and $PSBoundParameters.ContainsKey('Json')) { throw 'tools 不接受 -Json。' }
    $arguments = ConvertFrom-Json -InputObject $Json -AsHashtable -NoEnumerate
    if ($arguments -isnot [Collections.IDictionary]) { throw '-Json 必须是 JSON 对象。' }

    $installation = & "$PSScriptRoot/init.ps1" -CheckOnly -CcsRoot $CcsRoot -Workspace $Workspace
    if ($Role -notin $installation.Roles) {
        throw "未找到本工作区的本机 $Role 服务。请用 CCS 打开工作区并启用 AI 服务。"
    }

    $proxy = [Diagnostics.Process]::new()
    $start = $proxy.StartInfo
    $start.FileName = $installation.Node
    $start.ArgumentList.Add($installation.Proxy)
    $start.ArgumentList.Add($Role)
    $start.WorkingDirectory = $installation.Workspace
    $start.UseShellExecute = $false
    $start.CreateNoWindow = $true
    $start.RedirectStandardInput = $start.RedirectStandardOutput = $start.RedirectStandardError = $true
    $start.StandardInputEncoding = $start.StandardOutputEncoding = [Text.UTF8Encoding]::new($false)
    $script:requestId = 0
    $timer = [Diagnostics.Stopwatch]::StartNew()
    [void]$proxy.Start()
    try {
        Write-Verbose "启动 $Role 代理 PID $($proxy.Id)"
        $stderr = $proxy.StandardError.ReadToEndAsync()
        $output = Invoke-CcsAction
        ConvertTo-Json -InputObject $output -Depth 100 -Compress
    } finally {
        # 仅回收本次命令创建的代理，不结束 IDE、其他客户端或目标调试会话。
        $proxy.StandardInput.Close()
        if (-not $proxy.WaitForExit(800)) { $proxy.Kill(); $proxy.WaitForExit() }
        Write-Verbose "已回收 PID $($proxy.Id)，耗时 $($timer.ElapsedMilliseconds) ms"
        $proxy.Dispose()
    }
} catch [TimeoutException] {
    [Console]::Error.WriteLine("CCS $Role 超时（$TimeoutSec 秒）。请确认本工作区的 CCS 服务已就绪。")
    exit 1
} catch {
    [Console]::Error.WriteLine("CCS $Role 调用失败 $($_.Exception.Message)")
    exit 1
}
