[CmdletBinding()]
param([string]$Uv4Path = $env:GC_KEIL_UV4, [switch]$OpenProject)
$ErrorActionPreference = 'Stop'
$gcRoot = Split-Path -Parent $PSScriptRoot
if (-not $Uv4Path) { $Uv4Path = 'D:\Keil5\UV4\UV4.exe' }
if (-not (Test-Path -LiteralPath $Uv4Path)) { throw 'Set GC_KEIL_UV4 or pass -Uv4Path to locate UV4.exe.' }
$gcProject = Join-Path $gcRoot '407\407_pj.uvprojx'
if ($OpenProject) {
    Start-Process -FilePath $Uv4Path -ArgumentList ('"' + $gcProject + '"')
    exit 0
}
$gcLogDir = Join-Path $gcRoot '.local\logs'
New-Item -ItemType Directory -Path $gcLogDir -Force | Out-Null
$gcLog = Join-Path $gcLogDir 'keil-build.log'
$gcArgs = @('-b', ('"' + $gcProject + '"'), '-t', '"Target 1"', '-j0', '-o', ('"' + $gcLog + '"'))
$gcBuild = Start-Process -FilePath $Uv4Path -ArgumentList $gcArgs -WindowStyle Hidden -Wait -PassThru
if (Test-Path -LiteralPath $gcLog) { Get-Content -LiteralPath $gcLog }
if ($gcBuild.ExitCode -ge 2) { throw "Keil build failed, exit=$($gcBuild.ExitCode); log=$gcLog" }
Write-Output "Keil exit=$($gcBuild.ExitCode); log=$gcLog. No download was requested."
