# SPDX-License-Identifier: Apache-2.0
# 用一轮已通过的原生构建作输入。所有反例只修改新建的测试副本。
#requires -Version 7.2
[CmdletBinding()]
param([string]$CompilerRoot, [string]$Make)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../..").Path
$tools = Join-Path $root 'A09_Tools'
$check = "$tools/TestF28335Image.ps1"
$ram = Join-Path $root 'Build/ccs/PeDtpF28335/RAM'
$project = 'PeDtpF28335'
$original = Join-Path $ram $project
$build = Join-Path $root 'Build'
$scratch = Join-Path $build ("RamImageTest-" + [guid]::NewGuid().ToString('N'))
$base = Join-Path $scratch $project
$xml = "$($base)_linkInfo.xml"
$trace = "$base.build.json"

function Assert-RamFailure([string]$Pattern, [scriptblock]$Action) {
    try { $null = & $Action } catch {
        if ($_.Exception.Message -notmatch $Pattern) { throw }
        Write-Output "已拒绝。$($_.Exception.Message)"
        return
    }
    throw "反例未被拒绝 $Pattern"
}

$formal = & $check -CompilerRoot $CompilerRoot
if (!($formal -match '正式目录，产物与当前构建输入一致')) { throw '未核实正式输入。' }
$null = New-Item -ItemType Directory -Path $scratch
try {
    Copy-Item -LiteralPath "$original.out","$original.map","$($original)_linkInfo.xml" -Destination $scratch
    $archive = & $check -RamDir $scratch
    if (!($archive -match '来源未登记') -or (Test-Path $trace)) { throw '把历史映像当成了正式构建。' }
    $sourceXml = Get-Content -Raw -LiteralPath $xml
    $badXml = [ordered]@{
        'FAIL 符号缺失或重复。_eCAN0_ISR' = {
            $link.SelectSingleNode("symbol_table/symbol[name='_eCAN0_ISR']/name").InnerText = '_MissingCan'
        }
        '代码符号 _eCAN0_ISR' = { $link.SelectSingleNode("symbol_table/symbol[name='_eCAN0_ISR']/value").InnerText = '0xe000' }
        'FAIL 符号缺失或重复。_ePWM_ISR' = {
            $link.SelectSingleNode("symbol_table/symbol[name='_ePWM_ISR']/name").InnerText = '_MissingIsr'
        }
        'FAIL 正式 RAM 意外链接测试访问代码或存储' = {
            $link.SelectSingleNode("symbol_table/symbol[name='_PI_Axis_Step']/name").InnerText = '_UT_probe'
        }
        'REVIEW 内部符号变化.*_PI_Axis_Step' = {
            $node = $link.SelectSingleNode("symbol_table/symbol[name='_PI_Axis_Step']")
            $null = $node.ParentNode.RemoveChild($node)
        }
        '代码段 .text' = { $link.SelectSingleNode("logical_group_list/logical_group[name='.text']/size").InnerText = '0x6001' }
        '代码段 .TI.ramfunc' = { $link.SelectSingleNode("logical_group_list/logical_group[name='.TI.ramfunc']/load_address").InnerText = '0x380080' }
        '输入节 .text:_ePWM_ISR' = { $link.SelectSingleNode("object_component_list/object_component[name='.text:_ePWM_ISR']/size").InnerText = '0x6000' }
        '代码符号 _ePWM_ISR' = { $link.SelectSingleNode("symbol_table/symbol[name='_ePWM_ISR']/value").InnerText = '0xe000' }
        '代码符号 _sinf' = { $link.SelectSingleNode("symbol_table/symbol[name='_sinf']/value").InnerText = '0x380080' }
        '关键符号未归入 RAM 代码段 _RTE_Path_Step' = {
            $link.SelectSingleNode("symbol_table/symbol[name='_RTE_Path_Step']/object_component_ref").idref =
                $link.SelectSingleNode("symbol_table/symbol[name='_ADC_cal']/object_component_ref").idref
        }
    }
    foreach ($case in $badXml.GetEnumerator()) {
        $doc = [xml]$sourceXml
        $link = $doc.link_info
        & $case.Value
        $doc.Save($xml)
        Assert-RamFailure $case.Key { & $check -RamDir $scratch }
    }
    Copy-Item -LiteralPath "$($original)_linkInfo.xml" -Destination $scratch
    $map = Get-Content -Raw -LiteralPath "$base.map"
    ($map -replace '(?m)^0[ \t]+\w+([ \t]+_ePWM_ISR\b)','0     0000e000$1') | Set-Content -LiteralPath "$base.map"
    Assert-RamFailure '代码符号 _ePWM_ISR' { & $check -RamDir $scratch }
    Copy-Item -LiteralPath "$original.map","$original.build.json" -Destination $scratch
    $archive = & $check -RamDir $scratch
    if (!($archive -match '历史目录，产物与原记录一致')) { throw '未区分归档与正式目录。' }
    foreach ($suffix in '.out','.map','_linkInfo.xml') {
        [IO.File]::AppendAllText("$base$suffix"," ")
        Assert-RamFailure "产物摘要不符 $project$suffix" { & $check -RamDir $scratch }
        Copy-Item -LiteralPath "$original$suffix" -Destination $scratch
    }
    $record = Get-Content -Raw -LiteralPath $trace | ConvertFrom-Json
    $record.Image.LinkUtc = '2000-01-01T00:00:00Z'
    $record | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath $trace
    Assert-RamFailure '链接时间' { & $check -RamDir $scratch }

    # 独立小向量。两级转移的第二级访问 ADC_CAL 必须报错，不能因启动代码可用而放行。
    $parts = @(@{run_address=0x8200;size=2},@{run_address=0x8202;size=2},@{run_address=0x8204;size=1})
    $sections = @{'.text'=@{run_address=0x8200;size=5}}
    $lines = @('TEXT Section .text (Little Endian), 0x5 words at 0x00008200','00008200   _ePWM_ISR:',
               '00008200   7640   LCR  0x008202','00008202   00c0   FFC  XAR7, 0x008204','00008204   3e67   LB  *XAR7')
    $walk = { & "$tools/F28335/CheckCalls.ps1" -Disassembly $lines -Code $parts -Sections $sections -Isr 0x8200 }
    if ((& $walk) -ne 3) { throw '合法的新位置或 FFC 返回处理错误。' }
    $lines[3] = '00008202   00f8   FFC  XAR7, 0x380080'
    Assert-RamFailure 'ISR 路径.*0x380080' $walk
    $lines[3] = '00008202   3e67   LCR  *XAR7'
    Assert-RamFailure '未解析转移' $walk
    $lines[1] = '00008200   _eCAN0_ISR:'
    $canWalk = { & "$tools/F28335/CheckCalls.ps1" -Disassembly $lines -Code $parts -Sections $sections -Isr 0x8200 -Entry _eCAN0_ISR }
    Assert-RamFailure '未解析转移' $canWalk
    $lines[3] = '00008202   00f8   FFC  XAR7, 0x380080'
    Assert-RamFailure 'ISR 路径.*0x380080' $canWalk
    $lines[3] = '00008202   00c0   FFC  XAR7, 0x008204'
    if ((& $canWalk) -ne 3) { throw 'CAN ISR 合法调用检查错误。' }
    Write-Output 'RAM 正式映像、历史目录、代码布局、直接调用及产物混用检查通过。'

    if ($Make) {
        # 仅复制本轮公开输入。把原生规则当测试模板，所有项目路径指向隔离副本。
        $copy = "$scratch/Public"
        $out = "$copy/Build/ccs/PeDtpF28335/RAM"
        $testCheck = "$copy/A09_Tools/TestF28335Image.ps1"
        $null = New-Item -ItemType Directory -Path $out
        $snapshot = Get-Content -Raw -LiteralPath "$original.build.json" | ConvertFrom-Json -AsHashtable
        $local = & "$tools/F28335/Inputs.ps1" -RamDir $ram
        foreach ($name in $local.Files.Keys -clike 'PE_ROOT/*') {
            $relative = $name.Substring(8)
            $null = [IO.Directory]::CreateDirectory((Split-Path -Parent "$copy/$relative"))
            Copy-Item -LiteralPath "$root/$relative" -Destination "$copy/$relative"
        }
        Copy-Item -LiteralPath $check -Destination $testCheck
        foreach ($name in $local.Files.Keys -clike 'RAM/*') {
            $rule = $name.Substring(4)
            $template = Get-Content -Raw -LiteralPath "$ram/$rule"
            [IO.File]::WriteAllText("$out/$rule",$template.Replace($root.Replace('\','/'),$copy.Replace('\','/')))
        }
        Copy-Item -LiteralPath "$original.out","$original.map","$($original)_linkInfo.xml" -Destination $out
        Assert-RamFailure '正式目录缺少构建清单' { & $testCheck }
        $run = {
            $log = & $Make -j 1 --no-print-directory -f ../../../../A09_Tools/F28335/Ram.mk all -r 2>&1
            if ($LASTEXITCODE) { throw ($log -join [Environment]::NewLine) }
            @($log -match 'building file:').Count
        }
        Push-Location -LiteralPath $out
        try {
            if ((& $run) -ne $snapshot.Objects.Count) { throw '首次构建没有生成全部对象。' }
            $proof = "$out/$project.build.json"
            $oldHash = (Get-FileHash -LiteralPath $proof).Hash
            if ((& $run) -ne 0 -or (Get-FileHash -LiteralPath $proof).Hash -ne $oldHash) { throw '复用时重编或改写了记录。' }
            $saved = [IO.File]::ReadAllBytes($proof)
            $damaged = Get-Content -Raw -LiteralPath $proof | ConvertFrom-Json
            $damaged.Image.LinkUtc = '2000-01-01T00:00:00Z'
            $damaged | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath $proof
            Assert-RamFailure '链接时间或 ISR 不一致，不能复用' { & "$copy/A09_Tools/F28335/Build.ps1" -Make $Make }
            [IO.File]::WriteAllBytes($proof,$saved)
            $source = "$copy/A01_BSW/Drivers/F28335/F28335_Main.c"
            $time = [IO.File]::GetLastWriteTimeUtc($source)
            [IO.File]::AppendAllText($source,"`n/* test */`n")
            [IO.File]::SetLastWriteTimeUtc($source,$time)
            Assert-RamFailure '当前构建输入不一致.*F28335_Main.c' { & $testCheck }
            if ((& $run) -ne 1) { throw '相同时间戳下没有只重编变化的源文件。' }
            $null = & $testCheck
            $previousHash = (Get-FileHash -LiteralPath $proof).Hash
            function Invoke-RamTestSourceChange { [IO.File]::AppendAllText($source,"`n/* mid-build */`n") }
            Assert-RamFailure '构建期间输入发生变化' { & "$copy/A09_Tools/F28335/Build.ps1" -Make Invoke-RamTestSourceChange }
            if ((Get-FileHash -LiteralPath $proof).Hash -ne $previousHash) { throw '失败后覆盖了上次构建记录。' }
            if (Test-Path -LiteralPath "$proof.lock") { throw '退出后仍有临时构建锁。' }
            Write-Output '隔离构建通过。首次全编、原样复用、相同时间戳单文件重编、构建期间输入变化。'
        } finally { Pop-Location }
    }
} finally {
    $target = (Resolve-Path -LiteralPath $scratch).Path
    if ((Split-Path -Parent $target) -eq $build -and (Split-Path -Leaf $target) -match '^RamImageTest-[a-f0-9]{32}$') {
        Remove-Item -LiteralPath $target -Recurse -Force
    }
}
