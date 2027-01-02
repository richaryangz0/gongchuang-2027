[CmdletBinding()]
param([string]$Uv4Path = $env:GC_KEIL_UV4, [switch]$OpenProject, [switch]$Can6, [switch]$WheelBench, [switch]$Can6Speed, [switch]$Chassis, [switch]$ImuDiag, [switch]$ChassisImuDiag, [switch]$ChassisFast, [switch]$ServoDiag, [switch]$BenchAll, [switch]$DualMode)
$ErrorActionPreference = 'Stop'
$gcRoot = Split-Path -Parent $PSScriptRoot
if (-not $Uv4Path) { $Uv4Path = 'D:\Keil5\UV4\UV4.exe' }
if (-not (Test-Path -LiteralPath $Uv4Path)) { throw 'Set GC_KEIL_UV4 or pass -Uv4Path to locate UV4.exe.' }
$gcProject = Join-Path $gcRoot '407\407_pj.uvprojx'
$gcBuildName = 'keil-build'
if (([int]$Can6.IsPresent + [int]$WheelBench.IsPresent + [int]$Can6Speed.IsPresent + [int]$Chassis.IsPresent + [int]$ImuDiag.IsPresent + [int]$ChassisImuDiag.IsPresent + [int]$ChassisFast.IsPresent + [int]$ServoDiag.IsPresent + [int]$BenchAll.IsPresent + [int]$DualMode.IsPresent) -gt 1) {
    throw 'Select one diagnostic build.'
}
if ($Can6 -or $WheelBench -or $Can6Speed -or $Chassis -or $ImuDiag -or $ChassisImuDiag -or $ChassisFast -or $ServoDiag -or $BenchAll -or $DualMode) {
    $gcConfig = [IO.File]::ReadAllText($gcProject)
    $gcDefine = '<Define>STM32F40_41xxx,USE_STDPERIPH_DRIVER</Define>'
    if (-not $gcConfig.Contains($gcDefine)) { throw 'CAN6: expected Target 1 preprocessor options not found.' }
    $gcTest = if ($Can6Speed) { '8' } elseif ($WheelBench) { '7' } elseif ($ServoDiag) { '2' } elseif ($BenchAll) { '9' } else { '6' }
    $gcOutput = if ($Can6Speed) { 'CAN6Speed' } elseif ($WheelBench) { 'CAN1wheel' } elseif ($ServoDiag) { 'ServoDiag' } elseif ($BenchAll) { 'BenchAll' } else { 'CAN6' }
    $gcFlags = ",BOARD_USB_TEST=$gcTest,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=0,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=0"
    if ($BenchAll) {
        $gcFlags = ',BOARD_USB_TEST=9,BOARD_CHASSIS_ENABLE=0,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=1,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=1,BOARD_LCD_ENABLE=1,BOARD_IMU_ENABLE=1'
    }
    if ($ServoDiag) {
        $gcFlags = ',BOARD_USB_TEST=2,BOARD_CHASSIS_ENABLE=0,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=1,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=0,BOARD_LCD_ENABLE=0,BOARD_IMU_ENABLE=0'
    }
    if ($ImuDiag) {
        $gcOutput = 'ImuDiag'
        $gcFlags = ',BOARD_USB_TEST=5,BOARD_CHASSIS_ENABLE=0,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=0,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=0,BOARD_LCD_ENABLE=0,BOARD_IMU_ENABLE=1'
    }
    if ($Chassis -or $ChassisImuDiag -or $ChassisFast) {
        $gcOutput = if ($ChassisFast) { 'ChassisFast' } elseif ($ChassisImuDiag) { 'ChassisImuDiag' } else { 'Chassis' }
        $gcFlags = ',BOARD_CHASSIS_ENABLE=1,BOARD_USB_TEST=0,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=0,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=1,BOARD_IMU_ENABLE=1,BOARD_LCD_ENABLE=1'
        if ($ChassisImuDiag) { $gcFlags += ',BOARD_IMU_TRACE=1' }
        if ($ChassisFast) { $gcFlags += ',CHASSIS_MAX_STEPS_S=2600' }
    }
    if ($DualMode) {
        $gcOutput = 'DualMode'
        $gcFlags = ',BOARD_DUAL_MODE=1,BOARD_CHASSIS_ENABLE=1,BOARD_USB_TEST=0,BOARD_CAN_SCHED_ENABLE=0,BOARD_SERVO_ENABLE=1,BOARD_BT_ENABLE=0,BOARD_ENC_ENABLE=1,BOARD_IMU_ENABLE=1,BOARD_LCD_ENABLE=1'
    }
    $gcConfig = $gcConfig.Replace($gcDefine, $gcDefine.Replace('</Define>', "$gcFlags</Define>"))
    $gcConfig = $gcConfig.Replace('<OutputName>F407_pj</OutputName>', "<OutputName>F407_$gcOutput</OutputName>")
    $gcConfig = $gcConfig.Replace('<OutputDirectory>.\Objects\', "<OutputDirectory>.\Objects\$gcOutput\")
    $gcConfig = $gcConfig.Replace('<ListingPath>.\Listings\', "<ListingPath>.\Listings\$gcOutput\")
    $gcProject = Join-Path $gcRoot "407\F407_${gcOutput}_local.uvprojx"
    [IO.File]::WriteAllText($gcProject, $gcConfig)
    New-Item -ItemType Directory -Force -Path (Join-Path $gcRoot "407\Objects\$gcOutput"), (Join-Path $gcRoot "407\Listings\$gcOutput") | Out-Null
    $gcBuildName = "keil-build-$gcOutput"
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
