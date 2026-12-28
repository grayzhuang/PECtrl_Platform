# SPDX-License-Identifier: Apache-2.0
# 编译 C28x 对象。可选 F28335 链接探针，不绑定设备，不操作开发板。
[CmdletBinding()]
param(
    [string]$CompilerRoot = $env:C2000_CGT_ROOT,
    [string]$C2000WareRoot
)

$ErrorActionPreference = 'Stop'
if (-not $CompilerRoot) { throw '请传入 -CompilerRoot 或设置 C2000_CGT_ROOT。' }
$compiler = Join-Path $CompilerRoot 'bin/cl2000.exe'
$include = Join-Path $CompilerRoot 'include'
if (-not (Test-Path -LiteralPath $compiler -PathType Leaf) -or
    -not (Test-Path -LiteralPath $include -PathType Container)) {
    throw '编译器目录应包含 bin/cl2000.exe 和 include。'
}
$root = Split-Path -Parent $PSScriptRoot
$dest = Join-Path $root 'Build/c28'
[void][IO.Directory]::CreateDirectory($dest)
$flags = @('--silicon_version=28', '--float_support=fpu32', '--abi=coffabi',
           '--c99', '--opt_level=2', '--compile_only', "--obj_directory=$dest",
           "--include_path=$include")
foreach ($dir in 'A00_Products/DTP', 'A01_BSW', 'A03_ControlLib', 'A02_ASW', 'A04_Interface', 'A05_RTE') {
    $flags += "--include_path=$(Join-Path $root $dir)"
}
$objects = @()
foreach ($unit in 'A03_ControlLib/Common/Regulator/PI_Reg.c', 'A02_ASW/Loop_Ctrl.c', 'A05_RTE/Loop_RTE.c',
    'A03_ControlLib/Common/Signal/Sig_Proc.c', 'A03_ControlLib/Common/Filter/LPF.c',
    'A03_ControlLib/Common/Diagnostic/Flt_Diag.c', 'A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c',
    'A03_ControlLib/DTP/DTP_PWM_Mod.c',
    'A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.c', 'A00_Products/DTP/Mtr_Param.c', 'A00_Products/DTP/Product_Cfg.c',
    'A01_BSW/BSW_Service.c', 'A02_ASW/Drive_Ctrl.c', 'A02_ASW/Motion_Fbk.c',
    'A02_ASW/Mtr_Ctrl.c', 'A05_RTE/Drive_RTE.c', 'A05_RTE/Param_Calib.c') {
    & $compiler @flags (Join-Path $root $unit)
    if ($LASTEXITCODE) { throw "$unit 编译失败。" }
    $obj = Join-Path $dest ([IO.Path]::GetFileNameWithoutExtension($unit) + '.obj')
    if (-not (Test-Path -LiteralPath $obj -PathType Leaf)) { throw "缺少对象文件 $obj" }
    Write-Output $obj
    if ($unit -notin 'A02_ASW/Loop_Ctrl.c','A05_RTE/Loop_RTE.c') { $objects += $obj }
}
if ($C2000WareRoot) {
    $layout = Join-Path $C2000WareRoot 'device_support/f2833x/common/cmd/F28335.cmd'
    $rts = Join-Path $CompilerRoot 'lib/rts2800_fpu32.lib'
    $map = Join-Path $dest 'link_dtp.map'
    $image = Join-Path $dest 'link_dtp.out'
    & $compiler @flags (Join-Path $root 'A07_Tests/Target/F28335/Test_DTP_Link.c')
    if ($LASTEXITCODE) { throw '链接探针编译失败。' }
    & $compiler --silicon_version=28 --float_support=fpu32 --abi=coffabi --run_linker --rom_model `
        --stack_size=0x380 "--map_file=$map" "--output_file=$image" `
        (Join-Path $dest 'Test_DTP_Link.obj') @objects $layout $rts
    if ($LASTEXITCODE) { throw 'F28335 离线链接失败。' }
    $symbols = Get-Content -Raw -LiteralPath $map
    foreach ($symbol in '_Drive_RTE_Step','_Drive_Ctrl_Active_Step','_Drive_Ctrl_Param_Matches',
             '_Cur_Cmd_Gen_Prepared_Step','_Cur_Ctrl_Prepared_Step','_PWM_Cmp_Prepared_Step',
             '_PI_Reg_Step','_PWM_Mod_Prepared_Step') {
        if (!$symbols.Contains($symbol)) { throw "MAP 缺少 $symbol" }
    }
    Write-Output $map
}
