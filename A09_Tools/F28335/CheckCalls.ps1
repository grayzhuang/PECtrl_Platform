# SPDX-License-Identifier: Apache-2.0
# 对 dis2000 -d -q 输出检查实际链接后的直接转移。以输入节为单位，包含节内全部分支。
[CmdletBinding()]
param([string[]]$Disassembly, $Code, $Sections, [int]$Isr,
      [ValidateSet('_ePWM_ISR','_eCAN0_ISR')][string]$Entry='_ePWM_ISR')
$ErrorActionPreference = 'Stop'
$owner = @{}
foreach ($part in $Code) {
    $start = [int]$part.run_address
    for ($pc = $start; $pc -lt $start + [int]$part.size; ++$pc) { $owner.Add($pc,$start) }
}
$found = @{}
$edges = @{}
foreach ($line in $Disassembly) {
    if ($line -match '^TEXT Section (\S+) .*?, (0x\w+) words at (0x\w+)') {
        $name = $Matches[1]
        if ($name -eq 'codestart') { continue }
        $section = $Sections[$name]
        if (!$section -or [int]$Matches[2] -ne [int]$section.size -or [int]$Matches[3] -ne [int]$section.run_address) {
            throw "OUT 与链接 XML 的代码段不一致 $name"
        }
        $found.Add($name,$true)
    }
    if ($line -match '^([0-9a-f]{8})\s+[0-9a-f]{4}\s+(LCR|LC|LB|FFC|CALL|FCALL|B|SB|BF|BANZ)\s+(.+?)\s*$') {
        $pc = [Convert]::ToInt32($Matches[1],16)
        if (!$owner.ContainsKey($pc)) { continue }
        $from = $owner[$pc]
        if (!$edges.ContainsKey($from)) { $edges[$from] = [Collections.Generic.List[object]]::new() }
        $edges[$from].Add(@{Pc=$pc; Op=$Matches[2]; Arg=$Matches[3]})
    }
}
if ($found.Count -ne $Sections.Count -or !$edges.ContainsKey($Isr) -or
    !($Disassembly -match ('^{0:x8}\s+{1}:$' -f $Isr,$Entry))) { throw "OUT 未找到完整代码段或 $Entry 入口。" }

$queue = [Collections.Generic.Queue[int]]::new()
$queue.Enqueue($Isr)
$seen = @{}
$fast = @{}
while ($queue.Count) {
    $from = $queue.Dequeue()
    if ($seen.ContainsKey($from)) { continue }
    $seen[$from] = $true
    foreach ($edge in $edges[$from]) {
        # TI SPRU430F 第 195 页。FFC 保存返回地址，当前 RTS 比较子程序用 LB *XAR7 返回。
        if ($edge.Op -eq 'LB' -and $edge.Arg -eq '*XAR7' -and $fast.ContainsKey($from)) { continue }
        if ($edge.Op -in 'B','SB','BF','BANZ' -and $edge.Arg -match '^(-?\d+),') {
            $target = $edge.Pc + [int]$Matches[1]
        } elseif ($edge.Arg -match '^(?:XAR7,\s*)?(0x[0-9a-f]+)$') {
            $target = [int]$Matches[1]
        } else {
            throw ('ISR 路径存在未解析转移 0x{0:X} {1} {2}' -f $edge.Pc,$edge.Op,$edge.Arg)
        }
        if (!$owner.ContainsKey($target)) {
            throw ('ISR 路径 0x{0:X} {1} 指向 RAM 代码之外的 0x{2:X}。' -f $edge.Pc,$edge.Op,$target)
        }
        $next = $owner[$target]
        if ($edge.Op -eq 'FFC') { $fast[$next] = $true }
        if ($next -ne $from) {
            Write-Verbose ('ISR 转移 0x{0:X} {1} -> 0x{2:X}' -f $edge.Pc,$edge.Op,$target)
            $queue.Enqueue($next)
        }
    }
}
return $seen.Count
