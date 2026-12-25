# SPDX-License-Identifier: Apache-2.0
# 只构建 Simulink 主机依赖。CMake 负责跟踪头文件、控制库和参数导出器。

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$source = Join-Path $root 'A06_Simulation/Simulink'
$out = Join-Path $root 'Build/Simulink/Host/Win64'
$cmake = Get-Command cmake -CommandType Application -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty Source
if (-not $cmake) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    if (Test-Path -LiteralPath $vswhere) {
        $cmake = & $vswhere -latest -products '*' -find 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe' |
            Select-Object -First 1
    }
}
if (-not $cmake) { throw '找不到 CMake。请安装 Visual Studio 2022 的 C++ 桌面开发工具及 CMake 组件。' }
& $cmake -S $source -B $out -G 'Visual Studio 17 2022' -A x64
if ($LASTEXITCODE) { throw 'Simulink 主机构建配置失败。' }
& $cmake --build $out --config Release --target pe_sim_host --parallel
if ($LASTEXITCODE) { throw '控制器静态库或电机参数快照构建失败。' }
