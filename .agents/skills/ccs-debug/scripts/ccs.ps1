# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
<#
.SYNOPSIS
按需启动一个 TI CCS MCP 代理，完成单次调用或一批只读调试请求后退出。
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
    [ValidateSet('list','sessions','tools','call','batch')]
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
    if ($timer.ElapsedMilliseconds -ge $TimeoutSec * 1000) { throw [TimeoutException]::new() }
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

function Invoke-CcsTool($name, $data) {
    $result = Invoke-CcsRequest 'tools/call' @{ name=$name; arguments=$data }
    if ($result.isError) { throw "$name 失败 $($result.content.text -join ' ')" }
    if ($null -ne $result.structuredContent) { return ,$result.structuredContent }
    if ($result.content.Count -eq 1 -and $result.content[0].type -eq 'text') {
        $value = $result.content[0].text
        if ($value -match '^\s*[\[{]') { return ,(ConvertFrom-Json -InputObject $value -AsHashtable -NoEnumerate) }
        return $value
    }
    return $result
}

function Test-CcsIndex($value) {
    return ($value -is [long] -or $value -is [int]) -and $value -ge 0 -and $value -le [int]::MaxValue
}

function Get-CcsReadPlan($batch) {
    if ($batch.sessionId -isnot [string] -or [string]::IsNullOrWhiteSpace($batch.sessionId) -or
        !(Test-CcsIndex $batch.coreId) -or $batch.requests -isnot [array] -or !$batch.requests.Count) {
        throw 'batch 需要 sessionId、整数 coreId 和非空 requests 数组。'
    }
    if (!$batch.Contains('repeat')) { $batch.repeat = 1 }
    if (!(Test-CcsIndex $batch.repeat) -or !$batch.repeat) { throw 'repeat 必须是正整数。' }
    # 先检查整批。请求不能覆盖身份，不能向 evaluate 透传赋值、函数调用或指针运算。
    foreach ($item in $batch.requests) {
        if ($item -isnot [Collections.IDictionary] -or $item.name -isnot [string]) { throw '请求缺少工具名。' }
        $data = @{sessionId=$batch.sessionId; coreId=$batch.coreId}
        switch -CaseSensitive ($item.name) {
            'evaluate' {
                if ($item.expression -isnot [string] -or $item.expression -cnotmatch '\A[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*\z' -or
                    !(Test-CcsIndex $item.frameId)) { throw 'evaluate 仅接受变量成员路径及整数 frameId。' }
                $data.expression = $item.expression
                $data.frameId = $item.frameId
            }
            'readMemory' {
                if ($item.location -isnot [string] -or $item.location -notmatch '\A0x[0-9a-f]{1,8}(?:@data)?\z' -or
                    !(Test-CcsIndex $item.numberOfBytes) -or $item.numberOfBytes -lt 1 -or $item.numberOfBytes -gt 1024 -or
                    $item.type -isnot [string] -or $item.type -cnotin '8','16','32','64','float','double') {
                    throw 'readMemory 需要十六进制数据地址、无 u 后缀的 type 字符串和 1 到 1024 的 numberOfBytes。'
                }
                $data.location = $item.location
                $data.type = $item.type
                $data.numberOfBytes = $item.numberOfBytes
                if ($item.Contains('format')) {
                    if ($item.format -isnot [string] -or $item.format -cnotin 'TISTYLEHEX','CSTYLEHEX','SIGNEDINT','UNSIGNEDINT','TISTYLEBINARY','CSTYLEBINARY','REAL','SCIENTIFIC','CHARACTER','PACKEDCHAR','OCTAL') { throw '未知的 readMemory 格式。' }
                    $data.format = $item.format
                }
            }
            default {
                if ($item.name -cnotin 'getTargetState','getTargetInfo','getStackFrames','getProfileClockCount') {
                    throw "batch 不支持 $($item.name)。"
                }
            }
        }
        foreach ($key in $item.Keys) {
            if ($key -cne 'name' -and ($key -in 'sessionId','coreId' -or !$data.Contains($key))) {
                throw "请求不接受字段 $key。"
            }
        }
        [pscustomobject]@{ Name=$item.name; Data=$data }
    }
}

function Assert-CcsHalted($identity) {
    $state = Invoke-CcsTool 'getTargetState' $identity
    if ($state -isnot [Collections.IDictionary] -or
        ![object]::Equals($state.suspended,$true) -or ![object]::Equals($state.disconnected,$false) -or
        ![object]::Equals($state.disconnecting,$false)) { throw '未确认同一内核已连接且暂停，本批结果无效。' }
}

function Invoke-CcsReadBatch {
    $startup = $timer.Elapsed.TotalMilliseconds
    $identity = @{sessionId=$arguments.sessionId; coreId=$arguments.coreId}
    Assert-CcsHalted $identity
    $rounds = for ($i = 0; $i -lt $arguments.repeat; ++$i) {
        $clock = [Diagnostics.Stopwatch]::StartNew()
        $values = @(foreach ($request in $plan) {
            $value = Invoke-CcsTool $request.Name $request.Data
            if ($null -eq $value) { throw "$($request.Name) 未返回结果。" }
            if ($request.Name -eq 'evaluate' -and
                (![object]::Equals($value.success,$true) -or $null -eq $value.value)) {
                throw "未读到 $($request.Data.expression)，请核对符号和帧。$($value.message)"
            }
            if ($request.Name -eq 'readMemory') {
                # CCS 可在调用成功时返回部分数据。按目标地址步长核对整段，避免把短读计入吞吐量。
                $item = $request.Data
                $address = [Convert]::ToInt64($item.location.Split('@')[0],16)
                if ($value['values'] -isnot [array] -or $value.indexedErrors.Count -or
                    $null -eq $value.resolvedAddress -or $address -ne $value.resolvedAddress -or
                    ($item.location -match '@data$' -and $value.resolvedPage -ne 'DATA') -or
                    !(Test-CcsIndex $value.addressInc) -or $value.addressInc * $value['values'].Count -ne $item.numberOfBytes) {
                    throw "readMemory $($item.location) 的地址、步长、长度或逐项错误检查失败。"
                }
            }
            ,$value
        })
        [ordered]@{ elapsedMs=$clock.Elapsed.TotalMilliseconds; values=$values }
    }
    Assert-CcsHalted $identity
    [ordered]@{ sessionId=$arguments.sessionId; coreId=$arguments.coreId; startupMs=$startup
                totalMs=$timer.Elapsed.TotalMilliseconds; rounds=@($rounds) }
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
                if (-not $Tool) { $item.name }
                elseif ($item.name -ceq $Tool) { return $item }
            }
            $page.cursor = $result.nextCursor
        } while ($page.cursor)
        if ($Tool) { throw "当前 $Role 服务未提供 $Tool。" }
        return ,@($names)
    }
    if ($Action -eq 'batch') { return Invoke-CcsReadBatch }
    Invoke-CcsTool $Tool $arguments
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
    if ($Action -eq 'batch') {
        if ($Role -ne 'debug' -or $Tool) { throw '批量读取使用 debug batch -Json。' }
        foreach ($key in $arguments.Keys) {
            if ($key -cnotin 'sessionId','coreId','requests','repeat') { throw "batch 不接受字段 $key。" }
        }
        $plan = @(Get-CcsReadPlan $arguments)
    }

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
