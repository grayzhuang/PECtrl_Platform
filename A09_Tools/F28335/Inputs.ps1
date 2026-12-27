# SPDX-License-Identifier: Apache-2.0
# 以原生工程和本轮生成的规则为准。清单只保留相对路径、工具版本、选项及文件内容摘要。
#requires -Version 7.2
param([Parameter(Mandatory)][string]$RamDir)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path.Replace('\','/')
$ccs = 'A00_Products/DTP/F28335/CCS'
$project = ([xml](Get-Content -Raw -LiteralPath "$root/$ccs/.project")).projectDescription
$makefile = Get-Content -Raw -LiteralPath "$RamDir/makefile"
$rules = Get-Content -Raw -LiteralPath "$RamDir/subdir_rules.mk"
$vars = Get-Content -Raw -LiteralPath "$RamDir/subdir_vars.mk"
if ($makefile -notmatch '(?m)^CG_TOOL_ROOT := (.+?)\s*$') { throw '无法识别 CG_TOOL_ROOT。' }
$compiler = $Matches[1].Replace('\','/')
if ($vars -notmatch '(?m)^(.+?)/device_support/f2833x/headers/cmd/DSP2833x_Headers_nonBIOS\.cmd ') {
    throw '无法从 CCS 链接输入定位 C2000Ware。'
}
$sdk = $Matches[1].Replace('\ ',' ')
$paths = @{ PE_ROOT=$root; CG_TOOL_ROOT=$compiler; C2000WARE_ROOT=$sdk; RAM=$RamDir }
$files = @("PE_ROOT/$ccs/.project","PE_ROOT/$ccs/.cproject")
foreach ($entry in $project.linkedResources.link | Where-Object type -eq '1') {
    $key,$relative = $entry.locationURI -split '/',2
    $path = $paths[$key] + '/' + $relative
    if (!$vars.Replace('\ ',' ').Contains($path)) { throw "CCS 源清单与原生工程不一致 $relative" }
    $files += $entry.locationURI
}

# 编译与链接选项来自实际配方，路径还原为工程变量。所有源文件所在目录也可能含本地头文件。
$options = [regex]::Matches("$rules`n$makefile", '(?m)^\s*"[^"]+/cl2000(?:\.exe)?" (.+)$') |
    ForEach-Object { $_.Groups[1].Value.Trim().Replace($root,'PE_ROOT').Replace($sdk,'C2000WARE_ROOT').Replace($compiler,'CG_TOOL_ROOT') } |
    Sort-Object -Unique
if (!($options -match ' --preproc_with_compile ') -or !($options -match ' -z ')) { throw '缺少 CCS 编译或链接选项。' }
$directories = @($files | ForEach-Object { $_.Substring(0,$_.LastIndexOf('/')) })
foreach ($option in $options) {
    foreach ($match in [regex]::Matches($option,'--include_path="([^"]+)"')) {
        $directories += $match.Groups[1].Value
    }
}
# 子目录也可能出现在 #include 中，如 sys/stdint.h。父目录已覆盖的路径只扫描一次。
$scanned = @()
foreach ($dir in $directories | Sort-Object -Unique) {
    if ($scanned | Where-Object { $dir.StartsWith("$_/") }) { continue }
    $scanned += $dir
    $key,$relative = $dir -split '/',2
    if (!$paths[$key]) { throw "无法归属头文件目录 $dir" }
    foreach ($header in Get-ChildItem -File -Recurse -LiteralPath (Join-Path $paths[$key] $relative) -Filter '*.h') {
        $files += "$key/" + [IO.Path]::GetRelativePath($paths[$key],$header.FullName).Replace('\','/')
    }
}
$files += 'PE_ROOT/A09_Tools/F28335/Ram.mk','PE_ROOT/A09_Tools/F28335/Build.ps1','PE_ROOT/A09_Tools/F28335/Inputs.ps1',
          'PE_ROOT/A09_Tools/F28335/CheckCalls.ps1','PE_ROOT/A09_Tools/F28335/ReadImage.ps1'
$files += 'C2000WARE_ROOT/.metadata/sdk.json','C2000WARE_ROOT/libraries/math/FPUfastRTS/c28/lib/rts2800_fpu32_fast_supplement_coff.lib',
          'CG_TOOL_ROOT/lib/rts2800_fpu32.lib','CG_TOOL_ROOT/bin/cl2000.exe','CG_TOOL_ROOT/bin/dis2000.exe',
          'RAM/makefile','RAM/subdir_rules.mk','RAM/subdir_vars.mk','RAM/sources.mk','RAM/objects.mk'
$hashes = [ordered]@{}
foreach ($item in $files | Sort-Object -Unique) {
    $key,$relative = $item -split '/',2
    $hashes[$item] = (Get-FileHash -LiteralPath (Join-Path $paths[$key] $relative) -Algorithm SHA256).Hash
}
[pscustomobject]@{
    Compiler = Split-Path -Leaf $compiler
    SDK = (Get-Content -Raw -LiteralPath "$sdk/.metadata/sdk.json" | ConvertFrom-Json).version
    Options = @($options)
    Files = $hashes
}
