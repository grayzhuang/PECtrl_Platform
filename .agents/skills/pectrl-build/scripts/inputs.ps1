# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 供构建和 RAM 检查比较时间戳。头文件范围是保守估计，实际依赖仍以编译器为准。
param([Parameter(Mandatory)][string[]]$Source)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$files = Get-Item -LiteralPath $Source
$dirs = $files.DirectoryName | Sort-Object -Unique
# 保留源文件同目录的本地头。包含根下可能只有头文件，不能从编译单元反推所有子目录。
$headers = @(
    Get-ChildItem -LiteralPath $dirs -File -Filter '*.h'
    Get-ChildItem -LiteralPath "$root/A03_ControlLib","$root/A04_Interface" -Recurse -File -Filter '*.h'
)
@($files.FullName) + $headers.FullName | Sort-Object -Unique
