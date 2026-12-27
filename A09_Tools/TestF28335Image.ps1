# SPDX-License-Identifier: Apache-2.0
# 检查 CCS 完整重建的产物，不启动调试会话。
[CmdletBinding()]
param([string]$RamDir = (Join-Path $PSScriptRoot '../Build/ccs/PeDtpF28335/RAM'))

$ErrorActionPreference = 'Stop'
$ccs = Join-Path $PSScriptRoot '../A00_Products/DTP/F28335/CCS'
$project = ([xml](Get-Content -Raw -LiteralPath "$ccs/.project")).projectDescription
$settings = [xml](Get-Content -Raw -LiteralPath "$ccs/.cproject")
$cgt = $settings.SelectSingleNode("//configuration[@name='RAM']//option[@superClass='com.ti.ccstudio.buildDefinitions.core.OPT_CODEGEN_VERSION']")
$base = Join-Path $RamDir $project.name
$image = Get-Item -LiteralPath "$base.out"
$map = Get-Content -Raw -LiteralPath "$base.map"
$info = ([xml](Get-Content -Raw -LiteralPath "${base}_linkInfo.xml")).link_info
if (!$image.Length -or $info.output_file -ne $image.Name -or $info.link_errors -ne '0x0' -or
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
foreach ($name in 'code_start','_main','_InitPll','_InitPieCtrl','_InitPieVectTable',
         '_Isr_PwmIsr','_pe_target_init','_pe_target_io_step','_pe_target_finish','_Rte_Execute',
         '_pe_f28335_init','_pe_f28335_acquire','_pe_f28335_trips','_pe_f28335_inhibit',
         '_pe_f28335_write','_pe_adc_decode','_pe_pwm_compare_prepared','_CtrlSw_ExecActive',
         '_pe_cal_idle','_MtrCtrl_Run','_pe_command_prepared','_pe_current_prepared',
         '_PI_Axis_Calc','_pe_modulate_prepared') {
    if (@($symbols | Where-Object name -CEQ $name).Count -ne 1) { throw "符号缺失或重复。$name" }
}
# 独立原始接口不参与本板 ISR，检查实际运算入口和被排除的包装。
foreach ($name in '_pe_rte_fast_step','_CtrlSw_ParamValid','_pe_pi_step',
         '_Cur_Cmd_Check','_Cur_Gains_Check','_PWM_Mod_Check') {
    if (@($symbols | Where-Object name -CEQ $name).Count) { throw "RAM 意外链接独立入口。$name" }
}
$registers = @{
    _CpuTimer2Regs = 0xc10; _PieCtrlRegs = 0xce0; _PieVectTable = 0xd00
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
Write-Output "通过。$($image.FullName) 共 $($objects.Count) 个对象，$libraries"
($map -split '\r?\n') | Where-Object { $_ -match '^\s+RAML(0_5|6|7)\s' }
