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
$libraries = $inputs | Where-Object kind -eq 'archive' | Select-Object -ExpandProperty file -Unique
if (($libraries -join ',') -ne 'rts2800_fpu32.lib') { throw "运行库不匹配。$libraries" }

$symbols = $info.symbol_table.symbol
foreach ($name in 'code_start','_c_int00','_main','_InitPll','_InitPieCtrl','_InitPieVectTable',
         '_Isr_PwmIsr','_pe_target_init','_pe_target_io_step','_pe_target_record_isr','_pe_target_finish','_pe_rte_fast_step',
         '_pe_f28335_init','_pe_f28335_acquire','_pe_f28335_trips','_pe_f28335_inhibit',
         '_pe_f28335_write','_pe_adc_decode','_pe_pwm_compare_prepared','_CtrlSw_ExecActive',
         '_pe_cal_idle','_CtrlSw_ParamValid','_pe_command_prepared','_pe_current_prepared',
         '_pe_pi_step','_pe_modulate_prepared') {
    if (@($symbols | Where-Object name -CEQ $name).Count -ne 1) { throw "符号缺失或重复。$name" }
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
