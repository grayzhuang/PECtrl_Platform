# SPDX-License-Identifier: Apache-2.0
# 生成本机 CCS 导入文件。既有 IDE 工程和源文件保持原样。
[CmdletBinding()]
param(
    [string]$CompilerRoot = $env:C2000_CGT_ROOT,
    [string]$C2000WareRoot = $env:C2000WARE_ROOT
)
$ErrorActionPreference = 'Stop'
if (!$CompilerRoot -or !$C2000WareRoot) { throw '请指定 CompilerRoot 和 C2000WareRoot。' }
$root = Split-Path -Parent $PSScriptRoot
$template = Join-Path $root 'A00_Products/DTP/F28335/PeDtpF28335.projectspec.in'
[xml]$spec = Get-Content -LiteralPath $template -Raw -Encoding utf8
$project = $spec.projectSpec.project
$compiler = Join-Path $CompilerRoot 'bin/cl2000.exe'
$revision = & $compiler --compiler_revision
if ($LASTEXITCODE -or "$revision.LTS" -ne $project.cgtVersion) {
    throw "需要 C2000 CGT $($project.cgtVersion)，实际为 $revision。"
}
$sdk = Get-Content -LiteralPath (Join-Path $C2000WareRoot '.metadata/sdk.json') -Raw | ConvertFrom-Json
if ($sdk.name -ne 'C2000WARE' -or $sdk.version -ne '5.02.00.00') {
    throw "需要 C2000Ware 5.02.00.00，实际为 $($sdk.name) $($sdk.version)。"
}
$paths = @{ PE_ROOT = $root; C2000WARE_ROOT = (Resolve-Path -LiteralPath $C2000WareRoot).Path }
foreach ($variable in $project.pathVariable) {
    $variable.path = $paths[$variable.name].Replace('\','/')
}
foreach ($file in $project.file) {
    $source = $file.path
    foreach ($variable in $project.pathVariable) {
        $source = $source.Replace('${' + $variable.name + '}', $variable.path)
    }
    if (!(Test-Path -LiteralPath $source -PathType Leaf)) { throw "缺少 $source" }
}
$dir = Join-Path $root 'Build/ccs'
[void][IO.Directory]::CreateDirectory($dir)
$path = Join-Path $dir "$($project.name).projectspec"
$spec.Save($path)
Write-Output $path
