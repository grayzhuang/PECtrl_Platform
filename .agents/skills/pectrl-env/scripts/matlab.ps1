# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# MCP 和批处理使用同一条查询。不创建 MATLAB 工作区变量，不打开工程或模型。
[CmdletBinding()]
param([switch]$QueryOnly, [string]$MatlabExe)
$ErrorActionPreference = 'Stop'
$query = @'
fprintf('PECTRL_ENV=%s\n',jsonencode(struct( ...
    'release',version('-release'),'arch',computer('arch'),'root',matlabroot, ...
    'products',intersect(string({ver().Name}),string({'MATLAB','Simulink','Simscape','Simscape Electrical'})), ...
    'mexC',strjoin({mex.getCompilerConfigurations('C','Selected').Name},', '))));
'@
if ($QueryOnly) { return $query }

# 同机有多套 MATLAB 时，优先选择基线版本，避免直接取 PATH 的第一项。
if (-not $MatlabExe) {
    $registered = Get-ItemPropertyValue -LiteralPath 'HKLM:\SOFTWARE\MathWorks\MATLAB\25.2' -Name MATLABROOT -ErrorAction SilentlyContinue
    $candidates = @(
        if ($registered) { Join-Path $registered 'bin/matlab.exe' }
        Get-Command matlab.exe -CommandType Application -All -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source
    )
    foreach ($file in $candidates) {
        if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { continue }
        $info = Join-Path (Split-Path -Parent $file) '../VersionInfo.xml'
        if ((Test-Path -LiteralPath $info -PathType Leaf) -and
            ([xml](Get-Content -Raw -LiteralPath $info)).MathWorks_version_info.release -eq 'R2025b') {
            $MatlabExe = $file
            break
        }
    }
}
if (-not $MatlabExe) { throw '未定位 MATLAB R2025b。可用 -MatlabExe 指定本机 matlab.exe。' }
$exe = (Resolve-Path -LiteralPath $MatlabExe).Path
$output = & $exe -wait -sd (Split-Path -Parent $exe) -batch $query 2>&1 | ForEach-Object { "$_" }
$code = $LASTEXITCODE
$lines = @($output | Where-Object { $_ -like 'PECTRL_ENV=*' })
if ($code -ne 0 -or $lines.Count -ne 1) {
    if ($output -match 'PrefdirNotWritable|预设项文件夹必须可写') { throw 'PrefdirNotWritable。MATLAB 无法写入用户偏好目录，请核对执行权限。' }
    $reason = $output | Where-Object { $_ -match 'Error|错误|出错|无法|未定义' -and $_ -notmatch 'licen[cs]e|token|password' } | Select-Object -First 1
    throw "MATLAB 批处理没有返回有效查询结果。退出码 $code。$reason"
}
$lines[0].Substring('PECTRL_ENV='.Length) | ConvertFrom-Json
