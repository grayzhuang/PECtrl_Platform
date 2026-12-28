# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只有 running 读取运行中内核的标量，其他取数方式仍要求暂停。
# 保留原始编号文本至校验通过，防止 PowerShell 将空值转为核 0 或把小数取整。
[CmdletBinding()]
param(
    [ValidateSet('sessions','cores','info','state','frames','read','layout','memory','named','open','close','polite','running')][string]$Mode = 'sessions',
    [string]$SessionId,
    [ValidatePattern('\A[1-9][0-9]{0,4}\z')][string]$InstanceHandle,
    [ValidatePattern('\A.+/C28xx\z')][string]$CoreName,
    [ValidatePattern('\A(?:0|[1-9][0-9]{0,9})\z')][string]$CoreId,
    [ValidatePattern('\A(?:0|[1-9][0-9]{0,9})\z')][string]$FrameId,
    [string[]]$Field,
    [switch]$AllFields,
    [string]$Image,
    [ValidateRange(0,1023)][int]$MaxGapWords = 256,
    [ValidateRange(1,2147483647)][int]$Repeat = 1,
    [ValidateRange(1,3600)][int]$TimeoutSec = 15,
    [string]$Workspace,
    [string]$CcsRoot = $env:CCS_ROOT,
    [guid]$Client
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$cli = Join-Path $root '.agents/skills/ccs-debug/scripts/ccs.ps1'
if (-not $Workspace) { $Workspace = $root }
$Workspace = (Resolve-Path -LiteralPath $Workspace).Path
$reuse = $PSBoundParameters.ContainsKey('Client')
$explicit = $PSBoundParameters.ContainsKey('InstanceHandle')
$attached = $explicit -or $reuse
if ($explicit -ne $PSBoundParameters.ContainsKey('CoreName') -or
    ($explicit -and ($Mode -notin 'memory','named','open','polite','running' -or [int]$InstanceHandle -gt 65535)) -or
    ($Mode -in 'named','open','polite','running' -and !$attached)) {
    throw '请核对 TI Scripting 入口、已核实的 InstanceHandle 和完整 CoreName。'
}
if (($Mode -eq 'close' -and !$reuse) -or ($reuse -and ($Mode -notin 'named','memory','close' -or
    $explicit -or $PSBoundParameters.ContainsKey('Workspace') -or $PSBoundParameters.ContainsKey('CcsRoot')))) {
    throw '仅 named、memory 和 close 可用 Client。实例、核、工作区和 CCS 安装由 open 绑定。'
}
$needsSession = !$attached -and $Mode -notin 'sessions','layout'
$needsCore = $needsSession -and $Mode -ne 'cores'
$usesImage = $Mode -in 'layout','memory','running'
if ($Mode -eq 'running') {
    if ($PSBoundParameters.ContainsKey('MaxGapWords') -and $MaxGapWords -ne 0) {
        throw '运行中只读所选字段，不允许跨过空隙。'
    }
    $MaxGapWords = 0
}
if ($needsSession -and [string]::IsNullOrWhiteSpace($SessionId)) { throw '请显式指定已核实的 SessionId。' }
if (!$needsSession -and $PSBoundParameters.ContainsKey('SessionId')) { throw '当前方式不接受 SessionId。' }
if ($needsCore -ne $PSBoundParameters.ContainsKey('CoreId')) { throw '工作区代理按核查询时才需要显式 CoreId。' }
if (($Mode -eq 'read') -ne $PSBoundParameters.ContainsKey('FrameId')) { throw '只有 read 需要已核实的 FrameId。' }
if ($usesImage -and !$Image) { throw '请用 -Image 指定已核实的 .out。' }
if (!$usesImage -and ($PSBoundParameters.ContainsKey('Image') -or $PSBoundParameters.ContainsKey('MaxGapWords'))) {
    throw '只有 layout、memory 和 running 接受 Image 和 MaxGapWords。'
}
if ($Mode -notin 'memory','named','running' -and $PSBoundParameters.ContainsKey('Repeat')) { throw '只有 memory、named 和 running 接受 Repeat。' }
$tools = @{cores='listCores'; info='getTargetInfo'; state='getTargetState'}
$data = @{}
if ($needsSession) { $data.sessionId = $SessionId }
if ($needsCore) { $data.coreId = [int]$CoreId }
if ($Mode -in 'read','named' -or $usesImage) {
    $fields = Get-Content -LiteralPath "$PSScriptRoot/fields.json" -Raw | ConvertFrom-Json -NoEnumerate
    if ($AllFields -and $PSBoundParameters.ContainsKey('Field')) { throw 'Field 和 AllFields 不能同时指定。' }
    if ($AllFields) { $Field = $fields }
    if (!$Field.Count) { throw '请用 Field 或 AllFields 指定观测标量。' }
    foreach ($item in $Field) {
        if ([Array]::IndexOf($fields,$item) -lt 0) { throw 'Field 仅接受观测清单中的标量全名，区分大小写。' }
    }
    if ($Mode -eq 'named') {
        $requests = $Field
    } elseif ($Mode -eq 'read') {
        $requests = @(foreach ($item in $Field) {
            @{name='evaluate'; expression=$item; frameId=[int]$FrameId}
        })
    }
} elseif ($PSBoundParameters.ContainsKey('Field') -or $AllFields) {
    throw '只有 read、named、layout、memory 和 running 接受字段。'
}
if ($Mode -eq 'frames') { $requests = @(@{name='getStackFrames'}) }
$location = @{Workspace=$Workspace; CcsRoot=$CcsRoot; TimeoutSec=$TimeoutSec}
$start = [datetimeoffset]::UtcNow
if ($attached) {
    $toolsDir = Split-Path -Parent $cli
    if ($reuse -or $Mode -eq 'open') {
        Import-Module "$toolsDir/TiReadClient.psm1" -Scope Local
        if ($Mode -eq 'close') { Stop-TiReadClient $Client; return }
    }
    if (!$reuse) {
        $install = & "$toolsDir/init.ps1" -CheckOnly -Workspace $Workspace -CcsRoot $CcsRoot
        if ($Mode -eq 'open') { return Start-TiReadClient $install $CoreName $InstanceHandle $TimeoutSec }
    }
}
if ($usesImage) {
    Import-Module "$PSScriptRoot/F28335Ram.psm1" -Scope Local
    $layout = Get-F28335RamLayout -Image $Image -Field $Field -MaxGapWords $MaxGapWords
    if ($Mode -eq 'layout') { return $layout }
    $requests = $layout.Requests
}
if ($reuse) {
    $value = Invoke-TiReadClient $Client $Mode $requests $Repeat $TimeoutSec
    $Workspace = $value.workspace
    $CoreName = $value.coreName
    $data = @{instanceHandle=$value.instanceHandle; coreName=$CoreName; requestId=$value.id}
} elseif ($attached) {
    $data = @{instanceHandle=[int]$InstanceHandle; coreName=$CoreName}
    $action = @{named='--read-names'; memory='--read-l6'; polite='--check-polite'; running='--running-l6'}[$Mode]
    $json = if ($Mode -eq 'polite') { '' } else {
        ConvertTo-Json -InputObject @{requests=$requests; repeat=$Repeat; timeoutSec=$TimeoutSec} -Depth 5 -Compress
    }
    $raw = $json | & $install.Node "$toolsDir/attached-state.cjs" $CoreName $InstanceHandle $action
    if ($LASTEXITCODE) { throw 'TI Scripting 读取失败，舍弃整批。' }
} elseif ($Mode -eq 'sessions') {
    $raw = & $cli debug sessions @location
} elseif ($Mode -in 'frames','read','memory') {
    $json = ConvertTo-Json -InputObject ($data + @{requests=$requests; repeat=$Repeat}) -Depth 5 -Compress
    $raw = & $cli debug batch -Json $json @location
} else {
    $json = ConvertTo-Json -InputObject $data -Compress
    $raw = & $cli debug call $tools[$Mode] -Json $json @location
}
if (!$reuse) {
    if ([string]::IsNullOrWhiteSpace($raw)) { throw "CCS $Mode 查询未返回结果，状态未知。" }
    $value = ConvertFrom-Json -InputObject $raw -NoEnumerate -AsHashtable
}
if ($Mode -eq 'polite' -and
    ($value.instanceHandle -ne $data.instanceHandle -or $value.coreName -cne $CoreName)) {
    throw '实时调试实例或内核不符。'
}
if ($Mode -eq 'running' -and ![object]::Equals($value.finalMode.ready,$true)) {
    throw '未确认结束时的 Polite 模式和运行状态，舍弃整批。'
}
if ($Mode -in 'frames','read','memory','named','running') {
    $round = $value.rounds[0]
    if (($explicit -and ($value.instanceHandle -ne $data.instanceHandle -or $value.coreName -cne $CoreName)) -or
        (!$attached -and ($value.sessionId -cne $SessionId -or $value.coreId -ne $data.coreId)) -or
        $value.rounds.Count -ne $Repeat -or $round['values'] -isnot [array] -or $round['values'].Count -ne $requests.Count) {
        throw '批量读取结果与请求不符。'
    }
    if ($Mode -in 'memory','named','running') {
        if ($attached) { $data.clientPid = $value.clientPid }
        $rounds = @(foreach ($entry in $value.rounds) {
            if ($usesImage) {
                ConvertFrom-F28335Ram $layout $entry
                continue
            }
            $clock = [Diagnostics.Stopwatch]::StartNew()
            $items = $entry['values']
            if ($items.Count -ne $Field.Count) { throw '按名读取返回项数不符。' }
            $values = @(for ($i=0; $i -lt $Field.Count; ++$i) {
                $item = $items[$i]
                if ($item.name -cne $Field[$i]) { throw '按名读取字段顺序不符。' }
                if ($null -ne $item.floatBits) {
                    $bits = [uint32]$item.floatBits
                    $number = [BitConverter]::UInt32BitsToSingle($bits)
                } elseif ($null -ne $item.integer) {
                    $number = [long]$item.integer
                    $bits = if ($number -lt 0) { [uint32]($number + 65536) } else { [uint32]$number }
                } else { throw '按名读取未返回标量。' }
                [pscustomobject]@{Name=$item.name; Value=$number; Raw=$bits}
            })
            [pscustomobject]@{ReadMs=$entry.elapsedMs; DecodeMs=$clock.Elapsed.TotalMilliseconds; Values=$values}
        })
        $result = [pscustomobject]@{
            Mode=$Mode; Workspace=$Workspace; Query=$data; StartedUtc=$start
            FinishedUtc=[datetimeoffset]::UtcNow; Layout=$null; Result=$rounds
        }
        if ($usesImage) { $result.Layout = $layout } else { $data.expression = $Field }
        if ($Mode -eq 'running') { $data.finalMode = $value.finalMode }
        return $result
    }
    # 保留旧的单字段和栈帧查询结构。多字段按请求顺序返回。
    if ($Mode -eq 'read') {
        $data.frameId = [int]$FrameId
        $data.expression = $Field
        if ($Field.Count -eq 1) { $data.expression = $Field[0] }
    }
    $value = $round['values']
    if ($requests.Count -eq 1) { $value = $value[0] }
}
if ($null -eq $value -or ($Mode -eq 'sessions' -and $value -isnot [array])) {
    throw "CCS $Mode 响应结构不符，状态未知。"
}
[pscustomobject]@{
    Mode=$Mode; Workspace=$Workspace; Query=$data; StartedUtc=$start
    FinishedUtc=[datetimeoffset]::UtcNow; Result=$value
}
