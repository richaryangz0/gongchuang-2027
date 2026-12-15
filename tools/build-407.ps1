[CmdletBinding()]
param([string]$Uv4Path = $env:GC_KEIL_UV4, [switch]$OpenProject, [switch]$Can6)
$ErrorActionPreference = 'Stop'
$gcRoot = Split-Path -Parent $PSScriptRoot
if (-not $Uv4Path) { $Uv4Path = 'D:\Keil5\UV4\UV4.exe' }
if (-not (Test-Path -LiteralPath $Uv4Path)) { throw 'Set GC_KEIL_UV4 or pass -Uv4Path to locate UV4.exe.' }
$gcProject = Join-Path $gcRoot '407\407_pj.uvprojx'
$gcBuildName = 'keil-build'
if ($Can6) {
    $gcConfig = [IO.File]::ReadAllText($gcProject)
    $gcDefine = '<Define>STM32F40_41xxx,USE_STDPERIPH_DRIVER</Define>'
    if (-not $gcConfig.Contains($gcDefine)) { throw 'CAN6: expected Target 1 preprocessor options not found.' }
    $gcConfig = $gcConfig.Replace($gcDefine, $gcDefine.Replace('</Define>', ',BOARD_USB_TEST=6,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=0,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=0</Define>'))
    $gcConfig = $gcConfig.Replace('<OutputName>F407_pj</OutputName>', '<OutputName>F407_CAN6</OutputName>')
    $gcConfig = $gcConfig.Replace('<OutputDirectory>.\Objects\', '<OutputDirectory>.\Objects\CAN6\')
    $gcConfig = $gcConfig.Replace('<ListingPath>.\Listings\', '<ListingPath>.\Listings\CAN6\')
    $gcProject = Join-Path $gcRoot '407\F407_CAN6_local.uvprojx'
    [IO.File]::WriteAllText($gcProject, $gcConfig)
    New-Item -ItemType Directory -Force -Path (Join-Path $gcRoot '407\Objects\CAN6'), (Join-Path $gcRoot '407\Listings\CAN6') | Out-Null
    $gcBuildName = 'keil-build-can6'
}
if ($OpenProject) {
    Start-Process -FilePath $Uv4Path -ArgumentList ('"' + $gcProject + '"')
    exit 0
}
$gcLogDir = Join-Path $gcRoot '.local\logs'
New-Item -ItemType Directory -Path $gcLogDir -Force | Out-Null
$gcLog = Join-Path $gcLogDir "$gcBuildName.log"
$gcArgs = @('-b', ('"' + $gcProject + '"'), '-t', '"Target 1"', '-j0', '-o', ('"' + $gcLog + '"'))
$gcBuild = Start-Process -FilePath $Uv4Path -ArgumentList $gcArgs -WindowStyle Hidden -Wait -PassThru
if (Test-Path -LiteralPath $gcLog) { Get-Content -LiteralPath $gcLog }
if ($gcBuild.ExitCode -ge 2) { throw "Keil build failed, exit=$($gcBuild.ExitCode); log=$gcLog" }
Write-Output "Keil exit=$($gcBuild.ExitCode); log=$gcLog. No download was requested."
