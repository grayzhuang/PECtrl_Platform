# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只解析指定映像的文件静态对象。所有地址、长度及偏移均为 C28x 的 16 位字。
$ErrorActionPreference = 'Stop'
$script:cache = $null

function Read-C28xDwarf($imagePath) {
    $compiler = & "$PSScriptRoot/../../pectrl-env/scripts/c28x.ps1" -Mode check
    $start = [Diagnostics.ProcessStartInfo]::new((Join-Path $compiler.CompilerRoot 'bin/ofd2000.exe'))
    $start.UseShellExecute = $false
    $start.CreateNoWindow = $true
    $start.RedirectStandardOutput = $start.RedirectStandardError = $true
    foreach ($arg in '-x','-g','--obj_display=none','--dwarf_display=none,dinfo,types','--xml_indent=0',$imagePath) {
        $start.ArgumentList.Add($arg)
    }
    $ofd = [Diagnostics.Process]::Start($start)
    try {
        $errorText = $ofd.StandardError.ReadToEndAsync()
        $doc = [xml]::new()
        $doc.XmlResolver = $null
        $doc.Load($ofd.StandardOutput.BaseStream)
        $ofd.WaitForExit()
        if ($ofd.ExitCode) { throw "ofd2000 失败。$($errorText.Result)" }
        if (!$doc.SelectSingleNode('/ofd/object_file/ti_coff')) { throw '仅支持本工程 C28x COFF 调试映像。' }
        return $doc
    } finally {
        $ofd.Dispose()
    }
}

function Get-C28xField($main, $index, [string]$field) {
    $path = $field.Split('.')
    $nodes = $main.SelectNodes("die[tag='DW_TAG_variable' and attribute[type='DW_AT_name']/value/string='$($path[0])']")
    if ($nodes.Count -ne 1) { throw "$field 的文件静态根对象缺失或不唯一。" }
    $node = $nodes[0]
    $where = $node.SelectSingleNode("attribute[type='DW_AT_location']/value/block").InnerText
    if ($where -cnotmatch '\ADW_OP_addr (0x[0-9a-fA-F]+|[0-9]+)\z') { throw "$field 缺少绝对地址。" }
    $address = [long]$Matches[1]
    for ($i = 1; $i -le $path.Count; ++$i) {
        # TI 的 typedef、限定符及 far 类型可引用其他编译单元。
        $seen = @{}
        do {
            $id = $node.SelectSingleNode("attribute[type='DW_AT_type']/value/ref").idref
            if (!$id -or !$index.ContainsKey($id) -or $seen.ContainsKey($id)) { throw "$field 类型引用无效。" }
            $seen[$id] = $true
            $node = $index[$id]
        } while ($node.tag -in 'DW_TAG_typedef','DW_TAG_volatile_type','DW_TAG_const_type','DW_TAG_TI_far_type')
        if ($i -eq $path.Count) { break }
        if ($node.tag -ne 'DW_TAG_structure_type') { throw "$field 路径经过非结构体成员。" }
        $members = $node.SelectNodes("die[tag='DW_TAG_member' and attribute[type='DW_AT_name']/value/string='$($path[$i])']")
        if ($members.Count -ne 1 -or $members[0].SelectSingleNode("attribute[type='DW_AT_bit_size']")) {
            throw "$field 成员缺失、不唯一或为位域。"
        }
        $node = $members[0]
        $offset = $node.SelectSingleNode("attribute[type='DW_AT_data_member_location']/value/block").InnerText
        if ($offset -cnotmatch '\ADW_OP_plus_uconst (0x[0-9a-fA-F]+|[0-9]+)\z') { throw "$field 成员偏移不可解析。" }
        $address += [long]$Matches[1]
    }
    $words = [int]$node.SelectSingleNode("attribute[type='DW_AT_byte_size']/value/const").InnerText
    if ($node.tag -eq 'DW_TAG_enumeration_type' -and $words -eq 1) {
        $kind = 'enum'
    } elseif ($node.tag -eq 'DW_TAG_base_type') {
        $kind = $node.SelectSingleNode("attribute[type='DW_AT_name']/value/string").InnerText
        $width = @{'unsigned int'=1; 'unsigned char'=1; 'int'=1; 'unsigned long'=2; 'float'=2}
        if (!$width.ContainsKey($kind) -or $words -ne $width[$kind]) { throw "$field 类型或宽度不支持。" }
    } else { throw "$field 不是支持的 C28x 标量。" }
    # DTP_RAM.cmd 的 .ebss 在 L6。拒绝读取区外地址，也不允许跨边界合并。
    if ($address -lt 0xE000 -or $address + $words -gt 0xF000) { throw "$field 超出 F28335 RAML6 数据区。" }
    [pscustomobject]@{
        Name=$field; Address=$address; Type=$kind; Words=$words; Block=0; Offset=0
    }
}

function Get-F28335RamLayout([string]$Image, [string[]]$Field, [int]$MaxGapWords) {
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $imagePath = (Resolve-Path -LiteralPath $Image).ProviderPath
    $stream = [IO.File]::OpenRead($imagePath)
    try {
        $hash = (Get-FileHash -InputStream $stream -Algorithm SHA256).Hash
        $key = $Field -join ','
        $hit = $script:cache.Hash -eq $hash -and $script:cache.Key -ceq $key
        if (!$hit) {
            $doc = Read-C28xDwarf $imagePath
            $main = @($doc.SelectNodes('//compile_unit/die') | Where-Object {
                $name = $_.SelectSingleNode("attribute[type='DW_AT_name']/value/string").InnerText
                $name -match '(^|[\\/])F28335_Main\.c$'
            })
            if ($main.Count -ne 1) { throw '未找到唯一的 F28335_Main.c 编译单元。' }
            $index = @{}
            foreach ($node in $doc.SelectNodes('//die')) { $index.Add($node.id,$node) }
            $items = @(foreach ($name in $Field) { Get-C28xField $main[0] $index $name })
            # 只保留最近一次解析的位置和类型。绝不缓存板上数值或调试会话。
            $script:cache = @{Hash=$hash; Key=$key; Items=$items}
        }
    } finally { $stream.Dispose() }

    $items = @(foreach ($item in $script:cache.Items) { $item.PSObject.Copy() })
    $requests = [Collections.Generic.List[object]]::new()
    foreach ($item in ($items | Sort-Object Address)) {
        $end = $item.Address + $item.Words
        if (!$requests.Count -or $item.Address - $limit -gt $MaxGapWords -or $end - $first -gt 1024) {
            $first = $limit = $item.Address
            $request = @{name='readMemory'; location=('0x{0:X}@DATA' -f $first)
                         type='16'; format='CSTYLEHEX'; numberOfBytes=0}
            $requests.Add($request)
        }
        $limit = [Math]::Max([long]$limit,[long]$end)
        $request.numberOfBytes = $limit - $first
        $item.Block = $requests.Count - 1
        $item.Offset = $item.Address - $first
    }
    [pscustomobject]@{ImageHash=$hash; CacheHit=$hit; Fields=$items; Requests=$requests.ToArray()
                      MaxGapWords=$MaxGapWords; LayoutMs=$clock.Elapsed.TotalMilliseconds}
}

function ConvertFrom-F28335Ram($Layout, $Round) {
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $blocks = $Round['values']
    if ($blocks.Count -ne $Layout.Requests.Count) { throw 'RAM 响应段数不符。' }
    # ccs.ps1 已核对地址、总字数及逐项错误。这里要求以单字为步长解码。
    for ($i=0; $i -lt $blocks.Count; ++$i) {
        if ($blocks[$i].addressInc -ne 1 -or $blocks[$i]['values'].Count -ne $Layout.Requests[$i].numberOfBytes) {
            throw 'RAM 响应的单字步长或字数不符。'
        }
    }
    $values = @(foreach ($item in $Layout.Fields) {
        $words = $blocks[$item.Block]['values']
        if ($words[$item.Offset] -notmatch '\A0x[0-9a-f]{1,4}\z' -or
            ($item.Words -eq 2 -and $words[$item.Offset + 1] -notmatch '\A0x[0-9a-f]{1,4}\z')) {
            throw "$($item.Name) 的 16 位原始字无效。"
        }
        $raw = [Convert]::ToUInt32($words[$item.Offset],16)
        if ($item.Words -eq 2) {
            $raw = $raw -bor ([Convert]::ToUInt32($words[$item.Offset + 1],16) -shl 16)
        }
        $number = $raw
        if ($item.Type -eq 'float') { $number = [BitConverter]::UInt32BitsToSingle($raw) }
        elseif ($item.Type -in 'int','enum' -and $raw -ge 32768) { $number = [int]$raw - 65536 }
        [pscustomobject]@{Name=$item.Name; Value=$number; Raw=$raw}
    })
    [pscustomobject]@{ReadMs=$Round.elapsedMs; DecodeMs=$clock.Elapsed.TotalMilliseconds; Values=$values}
}

Export-ModuleMember -Function Get-F28335RamLayout,ConvertFrom-F28335Ram
