# SPDX-License-Identifier: Apache-2.0
#requires -Version 7.2
# 只读 SLX 包和已有快照，不加载 MATLAB，不执行模型回调或导出程序。
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../../../..").Path
$src = Join-Path $root 'A06_Simulation/Simulink'
$out = Join-Path $root 'Build/Simulink/Host/Win64'
$slx = Join-Path $src 'PeDualHarness.slx'
$zip = [IO.Compression.ZipFile]::OpenRead($slx)
try {
    $callers = @()
    foreach ($entry in $zip.Entries | Where-Object FullName -Match '^simulink/(blockdiagram|configSet0|systems/system_\w+)\.xml$') {
        $reader = [IO.StreamReader]::new($entry.Open())
        try { $xml = [xml]$reader.ReadToEnd() } finally { $reader.Dispose() }
        switch ($entry.FullName) {
            'simulink/blockdiagram.xml' {
                $preload = $xml.SelectSingleNode("//P[@Name='PreLoadFcn']").InnerText
                $initial = $xml.SelectSingleNode("//ModelWorkspace/P[@Name='WSMATLABCode']").InnerText
            }
            'simulink/configSet0.xml' {
                $adapter = $xml.SelectSingleNode("//P[@Name='SimUserSources']").InnerText
                $libraries = $xml.SelectSingleNode("//P[@Name='SimUserLibraries']").InnerText -split '\s+'
            }
            'simulink/systems/system_root.xml' {
                $plant = $xml.SelectSingleNode("//Block[@Name='Plant']/P[@Name='ReferencedSubsystem']").InnerText
            }
        }
        foreach ($block in $xml.SelectNodes("//Block[@BlockType='CCaller']")) {
            $callers += $block.SelectSingleNode("P[@Name='FunctionName']").InnerText
        }
    }
} finally { $zip.Dispose() }
if ($plant -ne 'PeDualPlant' -or $preload -notmatch 'InitPeDriveHost\(' -or $initial -notmatch 'InitPeDrive\(' -or
    $adapter -ne 'pe_sim_isr.c' -or $callers.Count -ne 1 -or $callers[0] -ne 'pe_sim_pwm_isr') {
    throw '请核对固定顶层的 Plant 引用、加载回调、模型工作区、仿真源和唯一的 PWM C Caller。'
}
foreach ($path in "$root/PECtrl_Platform.prj","$src/$plant.slx","$src/$adapter","$src/InitPeDrive.m","$src/InitPeDriveHost.m") {
    if (!(Test-Path -LiteralPath $path -PathType Leaf)) { throw "固定模型依赖缺失 $path" }
}
# 沿用 CMakeLists.txt 中的四个文件及顺序，仅核对参数来源。逐字符校验由 InitPeDrive 执行。
$hashes = foreach ($file in 'MtrParam.c','MtrParam.h','ProductConfig.c','ProductConfig.h') {
    (Get-FileHash -LiteralPath "$root/A00_Products/DTP/$file" -Algorithm SHA256).Hash.ToLowerInvariant()
}
$revision = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData([Text.Encoding]::ASCII.GetBytes($hashes -join ''))).ToLowerInvariant()
$pending = @()
foreach ($id in 'DTPPMSM_01','DTPPMSM_02') {
    $file = "$out/Parameters/$id/MotorParam.json"
    if (!(Test-Path -LiteralPath $file -PathType Leaf)) { $pending += "待生成 $id"; continue }
    $meta = (Get-Content -Raw -LiteralPath $file | ConvertFrom-Json).meta
    if ($meta.motorId -cne $id -or $meta.schemaVersion -ne 2 -or $meta.sourceRevision -cne $revision) {
        $pending += "快照需重新导出 $id"
    }
}
foreach ($file in @("$out/bin/Release/pe_replay.exe","$out/bin/Release/pe_export_motor.exe") + $libraries) {
    $path = [IO.Path]::GetFullPath($file,$src)
    if (!(Test-Path -LiteralPath $path -PathType Leaf)) { $pending += "待构建 $path" }
}
[pscustomobject]@{
    File = $slx; Plant = $plant; PreLoad = $preload; Workspace = $initial
    Caller = $callers[0]; SimulationSource = $adapter; Libraries = $libraries
    SourceRevision = $revision; Pending = $pending
}
