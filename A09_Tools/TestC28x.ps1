# SPDX-License-Identifier: Apache-2.0
# 只做 C28x 对象文件编译，不链接固件或操作开发板。
[CmdletBinding()]
param(
    [string]$CompilerRoot = $env:C2000_CGT_ROOT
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
foreach ($dir in 'A03_ControlLib', 'A02_ASW', 'A04_Interface', 'A05_RTE') {
    $flags += "--include_path=$(Join-Path $root $dir)"
}
foreach ($unit in 'A03_ControlLib/pe_pi.c', 'A02_ASW/pe_loop.c', 'A05_RTE/pe_rte.c') {
    & $compiler @flags (Join-Path $root $unit)
    if ($LASTEXITCODE) { throw "$unit 编译失败。" }
    $obj = Join-Path $dest ([IO.Path]::GetFileNameWithoutExtension($unit) + '.obj')
    if (-not (Test-Path -LiteralPath $obj -PathType Leaf)) { throw "缺少对象文件 $obj" }
    Write-Output $obj
}
