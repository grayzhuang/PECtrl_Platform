# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只在当前 PowerShell 会话内保存本模块启动的子进程。调用者持有不包含读数的本地标识。
$ErrorActionPreference = 'Stop'
$script:clients = @{}

function Stop-TiReadClient([guid]$Client) {
    $entry = $script:clients[$Client]
    if (!$entry) { return }
    $script:clients.Remove($Client)
    $child = $entry.Process
    try {
        # 关闭私有管道，让脚本执行 ds.shutdown()。超时只回收本次创建的 Node。
        $child.StandardInput.Close()
        if (!$child.WaitForExit(5000)) {
            $child.Kill()
            $null = $child.WaitForExit(2000)
            throw 'TI 读取客户端关闭超时，已终止该客户端。'
        }
        if ($child.ExitCode) {
            $reason = $entry.Errors.GetAwaiter().GetResult().Trim()
            throw "TI 读取客户端异常退出。$reason"
        }
    } finally {
        $child.Dispose()
    }
}

function Receive-TiReadReply($Entry, [int]$TimeoutSec) {
    $child = $Entry.Process
    $line = $child.StandardOutput.ReadLineAsync().WaitAsync([timespan]::FromSeconds($TimeoutSec)).GetAwaiter().GetResult()
    if (!$line) { throw 'TI 读取客户端未返回完整响应。' }
    $reply = ConvertFrom-Json -InputObject $line -AsHashtable
    if ($reply.id -ne $Entry.Sequence -or $reply.clientPid -ne $child.Id -or
        $reply.instanceHandle -ne $Entry.Handle -or $reply.coreName -cne $Entry.Core) {
        throw 'TI 读取响应与当前进程、实例、核或请求序号不符。'
    }
    return $reply
}

function Start-TiReadClient($Install, [string]$CoreName, [string]$InstanceHandle, [int]$TimeoutSec) {
    $info = [Diagnostics.ProcessStartInfo]::new($Install.Node)
    $info.UseShellExecute = $false
    $info.CreateNoWindow = $true
    $info.RedirectStandardInput = $info.RedirectStandardOutput = $info.RedirectStandardError = $true
    $info.StandardInputEncoding = $info.StandardOutputEncoding = $info.StandardErrorEncoding = [Text.UTF8Encoding]::new($false)
    foreach ($arg in "$PSScriptRoot/attached-state.cjs",$CoreName,$InstanceHandle,'--client') {
        $info.ArgumentList.Add($arg)
    }
    $id = [guid]::NewGuid()
    $child = [Diagnostics.Process]::Start($info)
    $entry = @{
        Process=$child; Errors=$child.StandardError.ReadToEndAsync(); Sequence=0
        Handle=[int]$InstanceHandle; Core=$CoreName; Workspace=$Install.Workspace
    }
    $script:clients[$id] = $entry
    try {
        $null = Receive-TiReadReply $entry $TimeoutSec
        return $id
    } catch {
        Stop-TiReadClient $id
        throw
    }
}

function Invoke-TiReadClient([guid]$Client, [string]$Mode, $Requests, [int]$Repeat, [int]$TimeoutSec) {
    $entry = $script:clients[$Client]
    if (!$entry) { throw '读取客户端已关闭或不属于当前 PowerShell 会话。' }
    try {
        $entry.Sequence++
        $line = ConvertTo-Json -InputObject @{
            id=$entry.Sequence; mode=$Mode.ToLowerInvariant(); requests=$Requests
            repeat=$Repeat; timeoutSec=$TimeoutSec
        } -Depth 5 -Compress
        $inputStream = $entry.Process.StandardInput
        $null = $inputStream.WriteLineAsync($line).WaitAsync([timespan]::FromSeconds($TimeoutSec)).GetAwaiter().GetResult()
        $reply = Receive-TiReadReply $entry $TimeoutSec
        $reply.workspace = $entry.Workspace
        return $reply
    } catch {
        # 超时后响应可能迟到，废弃此管道，绝不重发或自动换实例。
        Stop-TiReadClient $Client
        throw
    }
}

Export-ModuleMember -Function Start-TiReadClient,Invoke-TiReadClient,Stop-TiReadClient
