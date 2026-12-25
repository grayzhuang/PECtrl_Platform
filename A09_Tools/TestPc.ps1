# SPDX-License-Identifier: Apache-2.0
# 运行 PC 测试并导出两组示例波形。可从任意工作目录执行。
[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$out = Join-Path $root 'Build/pc'
$cmake = Get-Command cmake -CommandType Application -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty Source
if (-not $cmake -and $IsWindows) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    if (Test-Path -LiteralPath $vswhere) {
        $cmake = & $vswhere -latest -products '*' -find 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe' |
            Select-Object -First 1
    }
}
if (-not $cmake) {
    throw '找不到 CMake。请安装 CMake 3.20 或更新版本，或安装 Visual Studio 的 C++ CMake 工具。'
}
$ctest = Join-Path (Split-Path -Parent $cmake) ('ctest' + [IO.Path]::GetExtension($cmake))
$options = @('-DPE_BUILD_PC=ON', '-DBUILD_TESTING=ON')
if (-not $IsWindows -or $env:CMAKE_GENERATOR -in 'Ninja', 'NMake Makefiles', 'MinGW Makefiles') {
    $options += '-DCMAKE_BUILD_TYPE=Release'
}
& $cmake -S $root -B $out @options
if ($LASTEXITCODE) { throw 'CMake 配置失败。' }
& $cmake --build $out --config Release --parallel
if ($LASTEXITCODE) { throw '编译失败。' }
& $ctest --test-dir $out -C Release --no-tests=error --output-on-failure
if ($LASTEXITCODE) { throw 'PC 测试未通过。' }

$demo = if ($IsWindows) { 'pe_demo.exe' } else { 'pe_demo' }
$exe = @((Join-Path $out "Release/$demo"), (Join-Path $out $demo)) |
    Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
if (-not $exe) { throw '找不到 PC 示例程序。' }
& $exe
if ($LASTEXITCODE) { throw '闭环自检未通过。' }
foreach ($plant in 'winding', 'buck') {
    $csv = Join-Path $out "$plant.csv"
    $lines = & $exe $plant
    if ($LASTEXITCODE) { throw "$plant 波形导出失败。" }
    $lines | Set-Content -LiteralPath $csv -Encoding utf8NoBOM
    Write-Output $csv
}
