# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只读检查本次检出的工程清单。Source 是任务要求编入该目标的文件，路径相对平台根。
[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('PC','Simulink','CCS')][string]$Target,
    [string[]]$Source,
    [string]$C2000WareRoot,
    [string]$ProjectJson
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$units = [ordered]@{}
$issues = @()
$pending = @()
$hostBuild = $Target -eq 'Simulink'
$details = [ordered]@{ Target = $Target; Root = $root }

if ($Target -eq 'CCS') {
    # PE_ROOT、SDK 宏的实际展开与 IDE 活动工程另由 pectrl-env 和 ccs-debug 核实。
    $dir = Join-Path $root 'A00_Products/DTP/F28335/CCS'
    $desc = ([xml](Get-Content -Raw -LiteralPath "$dir/.project")).projectDescription
    $config = [xml](Get-Content -Raw -LiteralPath "$dir/.cproject")
    $board = ([xml](Get-Content -Raw -LiteralPath "$dir/.ccsproject")).projectOptions.activeTargetConfiguration.value
    $ram = $config.SelectSingleNode("//configuration[@name='RAM']")
    if ($desc.name -ne 'PeDtpF28335' -or !$ram) { throw '原生工程名或 RAM 配置不匹配。' }
    $details.Project = $dir
    $details.Configuration = "$($desc.name) / RAM"
    $details.Output = 'Build/ccs/PeDtpF28335/RAM'
    $details.Board = $board
    if (!$board -or !(Test-Path -LiteralPath "$dir/$board" -PathType Leaf)) { $issues += "目标配置缺失 $board" }
    $links = $desc.linkedResources.link
    $folder = $links | Where-Object { $_.type -eq '2' -and $_.name -eq 'RAM' }
    if ($folder.locationURI -ne "PE_ROOT/$($details.Output)") { $issues += 'RAM 文件夹链接与构建输出目录不符' }
    $sdkFiles = @()
    foreach ($file in $links | Where-Object type -eq '1') {
        $base,$path = [Uri]::UnescapeDataString($file.locationURI) -split '/',2
        if ($base -eq 'PE_ROOT') {
            $units[$path] = 'RAM'
        } elseif ($base -eq 'C2000WARE_ROOT') {
            $sdkFiles += $path
            if ($C2000WareRoot -and !(Test-Path -LiteralPath (Join-Path $C2000WareRoot $path) -PathType Leaf)) {
                $issues += "SDK 文件缺失 $path"
            }
        } else { $pending += "需解析链接 $($file.locationURI)" }
    }
    if ($sdkFiles.Count -and !$C2000WareRoot) { $pending += '按 pectrl-env 解析 SDK 后传 -C2000WareRoot 核对文件' }
    $details.SdkFiles = $sdkFiles
    $details.LinkedFiles = @($links | Where-Object type -eq '1').Count
    $details.Entry = 'ccs-debug / project'
    # 只接受 ccs-debug 本次查询。本机服务失败不能当成未导入。
    if (!$ProjectJson) { $pending += 'IDE 工程状态未查询' }
    else {
        $projects = @($ProjectJson | ConvertFrom-Json)
        if ($ProjectJson.Trim() -notmatch '^\[') { throw 'CCS 查询结果应为工程数组。' }
        $same = @($projects | Where-Object name -eq $desc.name)
        if (!$same.Count) { $pending += 'IDE 列表没有该工程' }
        elseif ($same.Count -gt 1 -or [IO.Path]::GetFullPath($same[0].location) -ne $dir) {
            $issues += "同名工程位置冲突 $($same.location -join ', ')"
        } else {
            $details.IdeConfiguration = $same[0].activeBuildConfiguration
            $details.IdeCompiler = $same[0].toolVersion.value
            if ($details.IdeConfiguration -ne 'RAM') { $issues += 'IDE 活动配置不是 RAM' }
            $version = $ram.SelectSingleNode(".//option[@superClass='com.ti.ccstudio.buildDefinitions.core.OPT_CODEGEN_VERSION']").value
            if ($details.IdeCompiler -ne $version) { $issues += '工程与 IDE 的 CGT 版本不一致' }
        }
    }
} else {
    $src = if ($hostBuild) { Join-Path $root 'A06_Simulation/Simulink' } else { $root }
    $out = Join-Path $root $(if ($hostBuild) { 'Build/Simulink/Host/Win64' } else { 'Build/pc' })
    $details.Project = $src
    $details.Output = $out
    $details.Entry = if ($hostBuild) { 'A09_Tools/BuildPeDrive.ps1' } else { 'A09_Tools/TestPc.ps1' }
    $lists = @("$root/CMakeLists.txt")
    if ($hostBuild) { $lists += "$src/CMakeLists.txt" } else { $lists += "$root/A07_Tests/CMakeLists.txt" }

    # 仅提取本平台显式声明的源文件和目标依赖，不执行 CMake。
    $sources = @{}
    $edges = @{}
    $testModules = @{}
    $programs = @()
    foreach ($list in $lists) {
        $text = (Get-Content -Raw -LiteralPath $list) -replace '(?m)#.*$', ''
        foreach ($item in [regex]::Matches($text,'(?is)\b(add_library|add_executable|pe_test_program|target_link_libraries|add_custom_target)\s*\(\s*(\w+)\s+([^)]*)\)')) {
            $kind,$owner,$body = $item.Groups[1..3].Value
            $tokens = @($body.Trim() -split '\s+' -replace '"','')
            if ($kind -eq 'add_executable') {
                $programs += $owner
                if (!$hostBuild -and 'EXCLUDE_FROM_ALL' -notin $tokens) {
                    $issues += "PC 默认构建包含可执行目标 $owner"
                }
            }
            if ($kind -eq 'pe_test_program') {
                $testModules[$owner] = [IO.Path]::GetFileNameWithoutExtension($tokens[0])
            }
            if ($kind -in 'target_link_libraries','add_custom_target') {
                $edges[$owner] = @($edges[$owner]) + @($tokens -match '^pe_\w+$')
                continue
            }
            $sources[$owner] = @(foreach ($token in $tokens -match '\.c$') {
                $full = [IO.Path]::GetFullPath($token,(Split-Path -Parent $list))
                [IO.Path]::GetRelativePath($root,$full).Replace('\','/')
            })
        }
    }
    if ($hostBuild) {
        $targets = @('pe_sim_host')
        for ($i=0; $i -lt $targets.Count; $i++) {
            foreach ($dep in $edges[$targets[$i]]) {
                if ($dep -and $dep -notin $targets) { $targets += $dep }
            }
        }
        foreach ($needed in 'pe_replay','pe_snapshots','pe_export_motor','pe_drive_pc') {
            if ($needed -notin $targets) { $issues += "pe_sim_host 依赖缺项 $needed" }
        }
    } else {
        $targets = @($sources.Keys | Where-Object { $_ -notin $programs })
        $details.TestModules = $testModules
        if (!$testModules.Count) { $issues += '未找到 PC 测试模块' }
        foreach ($needed in 'pe_control','test_pc_tools') {
            if ($needed -notin $targets) { $issues += "PC 工程缺少目标 $needed" }
        }
    }
    foreach ($owner in $targets) {
        foreach ($path in $sources[$owner]) {
            if ($units.Contains($path)) { $units[$path] += ", $owner" } else { $units[$path] = $owner }
        }
    }
    foreach ($owner in $targets) {
        if (!$sources.ContainsKey($owner) -and !($owner -in 'pe_sim_host','pe_snapshots' -and $edges.ContainsKey($owner))) { $issues += "缺少目标定义 $owner" }
    }
    $details.Targets = @($targets | Sort-Object)
    if (!(Test-Path -LiteralPath "$out/CMakeCache.txt" -PathType Leaf)) {
        $pending += '尚无 CMake 缓存，需配置生成'
    } else {
        $cache = @{}
        foreach ($line in Get-Content -LiteralPath "$out/CMakeCache.txt") {
            if ($line -match '^(\w+):\w+=(.*)$') { $cache[$Matches[1]] = $Matches[2] }
        }
        $details.Generator = $cache.CMAKE_GENERATOR
        $details.Platform = $cache.CMAKE_GENERATOR_PLATFORM
        $paths = @{ CMAKE_HOME_DIRECTORY=$src; CMAKE_CACHEFILE_DIR=$out }
        if ($hostBuild) { $paths.PE_PARAMETER_DIR = "$out/Parameters" }
        foreach ($key in $paths.Keys) {
            if (!$cache[$key] -or [IO.Path]::GetFullPath($cache[$key]) -ne [IO.Path]::GetFullPath($paths[$key])) {
                $issues += "缓存路径需核对 $key=$($cache[$key])"
            }
        }
        $testing = if ($hostBuild) { 'OFF' } else { 'ON' }
        if ($cache.PE_BUILD_PC -ne 'ON' -or $cache.BUILD_TESTING -ne $testing) { $pending += 'CMake 选项与目标入口不一致' }
        if ($hostBuild -and ($cache.CMAKE_GENERATOR -ne 'Visual Studio 17 2022' -or $cache.CMAKE_GENERATOR_PLATFORM -ne 'x64')) {
            $issues += '仿真主机需要 VS 2022 x64，请核对缓存'
        }
        if ($cache.CMAKE_GENERATOR -like 'Visual Studio*') {
            foreach ($owner in $targets) {
                if ($owner -eq 'pe_interface') { continue }
                $base = $out
                if ($hostBuild -and $owner -ne 'pe_sim_host') { $base = "$out/platform" }
                if ($testModules.ContainsKey($owner)) { $base = "$out/A07_Tests" }
                $file = "$base/$owner.vcxproj"
                if (!(Test-Path -LiteralPath $file -PathType Leaf)) { $pending += "待生成 $owner"; continue }
                $xml = [xml](Get-Content -Raw -LiteralPath $file)
                if ($testModules.ContainsKey($owner)) {
                    $kinds = @($xml.SelectNodes("//*[local-name()='ConfigurationType']") | ForEach-Object { $_.InnerText })
                    if (!$kinds -or ($kinds -ne 'DynamicLibrary')) { $pending += "待生成测试动态库 $owner" }
                }
                $generated = @(foreach ($entry in $xml.SelectNodes("//*[local-name()='ClCompile' and @Include]")) {
                    $full = [IO.Path]::GetFullPath($entry.Include,$base)
                    [IO.Path]::GetRelativePath($root,$full).Replace('\','/')
                })
                if (Compare-Object -ReferenceObject @($sources[$owner] | Where-Object { $_ }) -DifferenceObject $generated) {
                    $pending += "VS 工程与声明清单有差异 $owner，需复核生成"
                }
            }
        } else { $pending += '非 VS 生成器，另核对实际编译单元' }
    }
    if ($hostBuild) {
        $details.Model = & "$PSScriptRoot/harness.ps1"
        $pending += $details.Model.Pending
    }
}
foreach ($path in $units.Keys) {
    if (!(Test-Path -LiteralPath (Join-Path $root $path) -PathType Leaf)) { $issues += "清单引用的文件缺失 $path" }
}
foreach ($required in $Source) {
    $key = [IO.Path]::GetRelativePath($root,[IO.Path]::GetFullPath($required,$root)).Replace('\','/')
    if (!$units.Contains($key)) { $issues += "$Target 未登记 $key" }
}
# 未指定归属的新增源文件只列作待确认项，避免把其他目标的专用源强行编入本工程。
if (Test-Path -LiteralPath "$root/.git") {
    $added = @(git -C $root -c core.quotePath=false diff --name-only --diff-filter=ARC HEAD -- 'A0*/*.c' 'A0*/*.asm' 'A0*/*.cmd')
    if ($LASTEXITCODE) { throw '无法读取新增的编译单元。' }
    $added += @(git -C $root -c core.quotePath=false ls-files --others --exclude-standard -- 'A0*/*.c' 'A0*/*.asm' 'A0*/*.cmd')
    if ($LASTEXITCODE) { throw '无法读取尚未跟踪的编译单元。' }
    $details.Review = @($added | Where-Object { !$units.Contains($_) } | Sort-Object -Unique)
}
$details.SourceOwners = $units
$details.Issues = $issues
$details.Pending = $pending
[pscustomobject]$details
