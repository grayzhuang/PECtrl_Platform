# SPDX-License-Identifier: Apache-2.0
# 仅核对同目录映像的结构。正式构建另传入当前编译器，直接检查 OUT。
#requires -Version 7.2
[CmdletBinding()]
param([Parameter(Mandatory)][string]$RamDir, [string]$CompilerRoot)

$ErrorActionPreference = 'Stop'
$ccs = Join-Path $PSScriptRoot '../../A00_Products/DTP/F28335/CCS'
$project = ([xml](Get-Content -Raw -LiteralPath "$ccs/.project")).projectDescription
$settings = [xml](Get-Content -Raw -LiteralPath "$ccs/.cproject")
$cgt = $settings.SelectSingleNode("//configuration[@name='RAM']//option[@superClass='com.ti.ccstudio.buildDefinitions.core.OPT_CODEGEN_VERSION']")
$base = Join-Path $RamDir $project.name
$image = Get-Item -LiteralPath "$base.out"
$map = Get-Content -Raw -LiteralPath "$base.map"
$info = ([xml](Get-Content -Raw -LiteralPath "${base}_linkInfo.xml")).link_info
if (!$image.Length -or !$info.link_time -or $info.output_file -ne $image.Name -or $info.link_errors -ne '0x0' -or
    $info.banner -ne "TMS320C2000 Linker PC v$($cgt.value)" -or
    $info.entry_point.name -ne 'code_start' -or $info.entry_point.address -ne '0x0') {
    throw '检查映像、链接器版本、错误数和 RAM 启动入口。'
}

$inputs = $info.input_file_list.input_file
$objects = $inputs | Where-Object { $_.kind -eq 'object' -and $_.file -ne '<internal>' }
$expected = foreach ($file in $project.linkedResources.link) {
    if ($file.name -match '\.(c|asm)$') { [IO.Path]::GetFileNameWithoutExtension($file.name) + '.obj' }
}
$diff = Compare-Object $expected $objects.file
if ($diff) { throw "链接对象与工程清单不一致。$($diff | Out-String)" }
$fast = 'rts2800_fpu32_fast_supplement_coff.lib'
$rts = 'rts2800_fpu32.lib'
$libraries = @($inputs | Where-Object kind -eq 'archive' | Select-Object -ExpandProperty file -Unique)
if (Compare-Object @($fast,$rts) $libraries) { throw "运行库不匹配。$libraries" }

$symbols = $info.symbol_table.symbol
# 链接 XML 中归档成员出现的次序不代表解析优先级。按符号追溯到实际提供者。
$files = @{}
foreach ($file in $inputs) { $files[$file.id] = $file }
$components = @{}
foreach ($part in $info.object_component_list.object_component) { $components[$part.id] = $part }
$providers = @{
    'FS$$DIV' = @($fast,'div_f32.obj')
    _sinf = @($fast,'sin_f32.obj')
    _cosf = @($fast,'cos_f32.obj')
    _sqrtf = @($fast,'sqrt_f32.obj')
    _expf = @($fast,'exp_f32.obj')
    _c_int00 = @($rts,'boot28.asm.obj')
    _fmodf = @($rts,'e_fmodf.c.obj')
}
# 六相量化直接截断非负乘加结果，本版 RAM 不再需要取整库函数。
if ($symbols | Where-Object name -CEQ '_floorf') { throw 'RAM 量化路径重新引入了 floorf。' }
foreach ($name in $providers.Keys) {
    $symbol = @($symbols | Where-Object name -CEQ $name)
    if ($symbol.Count -ne 1) { throw "运行库符号缺失或重复。$name" }
    $part = $components[$symbol[0].object_component_ref.idref]
    $file = $files[$part.input_file_ref.idref]
    if ($file.file -cne $providers[$name][0] -or $file.name -cne $providers[$name][1]) {
        throw "$name 来源不符。$($file.file) / $($file.name)"
    }
}

# 本版 SDK 的三角与指数表随 RAM 映像装入，地址和大小均为 16 位字。
$tables = @{ 'FPUmathTables.obj' = 1676; 'exptable_f32.obj' = 190 }
foreach ($part in $info.object_component_list.object_component | Where-Object name -CEQ 'FPUmathTables') {
    $file = $files[$part.input_file_ref.idref]
    $address = [int]$part.run_address
    $size = [int]$part.size
    if ($file.file -cne $fast -or $size -ne $tables[$file.name] -or
        $address -ne [int]$part.load_address -or $address % 2 -ne 0 -or
        $address -lt 0x8000 -or $address + $size -gt 0xe000) {
        throw "FastRTS 表来源、长度或 RAM 地址不符。$($file.name)"
    }
    $tables.Remove($file.name)
}
if ($tables.Count -or $map -notmatch '(?m)^FPUmathTables\s+\*\s+0\s+[\da-f]+\s+0000074a[ \t]*\r?$') {
    throw '检查 FastRTS 两张表是否完整装入 RAML0_5，不能使用 NOLOAD。'
}
# 启动、硬件绑定和交付边界缺失属于错误。内部入口变化另审实际运算和调用关系。
$required = @('_main','_InitPll','_InitPieCtrl','_InitPieVectTable','_ePWM_ISR',
    '_eCAN0_ISR','_F28335_CAN_Init','_F28335_CAN_Read','_F28335_CAN_Send',
    '_DTP_Com_Rx_Step','_DTP_Com_Take','_DTP_Com_Publish','_DTP_Com_Pack',
    '_F28335_Target_Init','_F28335_Target_IO_Step','_F28335_Target_Finish','_F28335_Drv_Init',
    '_F28335_Drv_Acquire','_F28335_TZ_Read','_F28335_ePWM_Inhibit','_ePWM_Cmp_Write','_Param_Calib_Idle_Step')
$internal = @('_RTE_Path_Step','_ADC_Decode','_PWM_Cmp_Prepared_Step','_Drive_Ctrl_Active_Step',
    '_Mtr_Ctrl_Path_Step','_Cur_Cmd_Gen_Prepared_Step','_Cur_Ctrl_Prepared_Step','_PI_Axis_Step','_PWM_Mod_Prepared_Step')
$review = @()
foreach ($name in @('code_start') + $required + $internal) {
    $count = @($symbols | Where-Object name -CEQ $name).Count
    if ($count -eq 0 -and $name -cin $internal) { $review += $name; continue }
    if ($count -ne 1) { throw "FAIL 符号缺失或重复。$name" }
}
$testAccess = @($symbols.name -cmatch '^_?(?:UT_|IT_|Cur_Ctrl_Step$|Cur_Cmd_Gen_Step$)')
if ($testAccess) { throw "FAIL 正式 RAM 意外链接测试访问代码或存储 $testAccess" }
# 独立原始接口不参与本板 ISR，检查实际运算入口和被排除的包装。
foreach ($name in '_Drive_RTE_Step','_Drive_Ctrl_Param_Matches','_PI_Reg_Step',
         '_Cur_Cmd_Gen_Range_Step','_Cur_Gain_Valid','_PWM_Mod_Check') {
    if (@($symbols | Where-Object name -CEQ $name).Count) { throw "RAM 意外链接独立入口。$name" }
}
$registers = @{
    _CpuTimer2Regs = 0xc10; _PieCtrlRegs = 0xce0; _PieVectTable = 0xd00
    _ECanaRegs = 0x6000; _ECanaMboxes = 0x6100
    _AdcRegs = 0x7100; _SpiaRegs = 0x7040; _GpioCtrlRegs = 0x6f80; _GpioDataRegs = 0x6fc0
    _ADC_cal = 0x380080
}
foreach ($i in 1..6) { $registers["_EPwm${i}Regs"] = 0x6800 + ($i - 1) * 0x40 }
foreach ($key in $registers.Keys) {
    $symbol = $symbols | Where-Object name -CEQ $key
    if ([int]$symbol.value -ne $registers[$key]) { throw "外设寄存器地址错误。$key" }
}
if ($map -notmatch '(?m)^\.stack\s+1\s+0000f000\s+00000c00\s' -or
    $map -notmatch '(?m)^\.adc_cal\s+0\s+00380080\s+\w+\s+NOLOAD SECTION' -or
    $map -notmatch 'DSP2833x_CodeStartBranch\.obj \(codestart\)') {
    throw '检查 RAML7 栈、工厂 ADC 校准地址的 NOLOAD 属性和 TI 启动段。'
}

# 按 16 位字校验半开区间，不能只查函数首地址。codestart 和工厂 ADC_cal 独立定位。
$ram = @($info.placement_map.memory_area | Where-Object name -CEQ 'RAML0_5')
if ($ram.Count -ne 1 -or $ram[0].page_id -ne '0x0' -or [long]$ram[0].origin -ne 0x8000 -or
    [long]$ram[0].length -ne 0x6000 -or $map -notmatch '(?m)^\s*RAML0_5\s+00008000\s+00006000\s') {
    throw 'RAML0_5 必须位于 PAGE 0 的 0x8000 ～ 0xDFFF。'
}
$code = @{}
$sections = @{}
foreach ($name in '.text','.TI.ramfunc') {
    $groups = @($info.logical_group_list.logical_group | Where-Object name -CEQ $name)
    if ($groups.Count -ne 1) { throw "缺少或重复的代码段 $name" }
    $group = $groups[0]
    $start = [long]$group.run_address
    $size = [long]$group.size
    $allocation = @($ram[0].usage_details.allocated_space | Where-Object { $_.logical_group_ref.idref -ceq $group.id })
    if ($size -le 0 -or $start -lt 0x8000 -or $start + $size -gt 0xe000 -or [long]$group.load_address -ne $start -or
        $allocation.Count -ne 1 -or [long]$allocation[0].start_address -ne $start -or [long]$allocation[0].size -ne $size) {
        throw ('代码段 {0} 装载或运行区间与 RAML0_5 不符，起点 0x{1:X}，长度 {2} 字。' -f $name,$start,$size)
    }
    $row = '(?m)^{0}\s+(?:\*\s+)?0\s+{1:x8}\s+{2:x8}\b' -f [regex]::Escape($name),$start,$size
    if ($map -notmatch $row) { throw "MAP 与链接 XML 的代码段不一致 $name" }
    $sections[$name] = $group
    foreach ($ref in $group.contents.object_component_ref) {
        $part = $components[$ref.idref]
        $addr = [long]$part.run_address
        if (!$part -or [long]$part.size -le 0 -or $addr -lt $start -or [long]$part.load_address -ne $addr -or
            $addr + [long]$part.size -gt $start + $size) {
            throw ('输入节 {0} ({1}) 越出 {2} 或装载地址不同，运行地址 0x{3:X}。' -f $part.name,$ref.idref,$name,$addr)
        }
        $code.Add($ref.idref, $part)
    }
}
foreach ($part in $components.Values) {
    if ($part.name -cmatch '^\.(text|TI\.ramfunc)(:|$)' -and !$code.ContainsKey($part.id)) {
        throw "代码输入节未归入 RAM 代码段 $($part.name)"
    }
}
# MAP 同时有名称和地址排序两份表。逐个核对所有已链接代码符号，包括 RTS 别名。
$mapSymbols = [hashtable]::new([StringComparer]::Ordinal)
foreach ($match in [regex]::Matches($map,'(?m)^0[ \t]+([0-9a-fA-F]{8})[ \t]+(\S+)')) {
    $key = $match.Groups[2].Value
    $addr = [Convert]::ToInt64($match.Groups[1].Value,16)
    if ($mapSymbols.ContainsKey($key) -and $mapSymbols[$key] -ne $addr) { throw "MAP 符号地址冲突 $key" }
    $mapSymbols[$key] = $addr
}
$addresses = [hashtable]::new([StringComparer]::Ordinal)
foreach ($symbol in $symbols) {
    $name = $symbol.name
    if (!$symbol.object_component_ref) { continue }
    $part = $code[$symbol.object_component_ref.idref]
    if (!$part) { continue }
    $addr = [long]$symbol.value
    if ($addr -lt [long]$part.run_address -or $addr -ge [long]$part.run_address + [long]$part.size -or
        $mapSymbols[$name] -ne $addr) {
        throw ('代码符号 {0} 运行地址 0x{1:X} 与所属输入节或 MAP 不符。' -f $name,$addr)
    }
    $addresses.Add($name,$addr)
}
foreach ($name in $required + $internal + @($providers.Keys)) {
    if ($name -cin $review) { continue }
    if (!$addresses.ContainsKey($name)) { throw "关键符号未归入 RAM 代码段 $name" }
}
$isr = $addresses['_ePWM_ISR']
$canIsr = $addresses['_eCAN0_ISR']
$canReachable = $null
$reachable = if ($CompilerRoot) {
    $dis = & "$CompilerRoot/bin/dis2000.exe" -d -q $image.FullName
    if ($LASTEXITCODE) { throw "dis2000 读取映像失败 $($image.Name)" }
    $canReachable = & "$PSScriptRoot/CheckCalls.ps1" -Disassembly $dis -Code $code.Values -Sections $sections -Isr $canIsr -Entry _eCAN0_ISR
    & "$PSScriptRoot/CheckCalls.ps1" -Disassembly $dis -Code $code.Values -Sections $sections -Isr $isr
}
if ($review) {
    throw "REVIEW 内部符号变化 $review。核对调用替代、内联与反汇编，复审对应职责及基线。"
}
$hashes = [ordered]@{}
foreach ($file in Get-FileHash -Algorithm SHA256 -LiteralPath "$base.out","$base.map","$($base)_linkInfo.xml") {
    $hashes[[IO.Path]::GetFileName($file.Path)] = $file.Hash
}
[pscustomobject]@{
    LinkUtc = [datetimeoffset]::FromUnixTimeSeconds([long]$info.link_time).ToString('o')
    Linker = $info.banner
    Artifacts = $hashes
    Objects = $objects.Count
    CodeParts = $code.Count
    Symbols = $addresses.Count
    Isr = '0x{0:X6}' -f $isr
    ReachableParts = $reachable
    CanIsr = '0x{0:X6}' -f $canIsr
    CanReachableParts = $canReachable
    Memory = @(($map -split '\r?\n') | Where-Object { $_ -match '^\s+RAML(0_5|6|7)\s' })
}
