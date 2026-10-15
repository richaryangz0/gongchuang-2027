[CmdletBinding()]
param([switch]$InstallExtensions)
$ErrorActionPreference = 'Stop'
$gcRoot = Split-Path -Parent $PSScriptRoot
$gcBase = Join-Path $env:LOCALAPPDATA 'Gongchuang2027\VSCode'
$gcCodeArgs = @('--user-data-dir', "$gcBase\user-data", '--extensions-dir', "$gcBase\extensions")
New-Item -ItemType Directory -Path "$gcBase\user-data\User" -Force | Out-Null
$gcSettingsFile = "$gcBase\user-data\User\settings.json"
if (-not (Test-Path -LiteralPath $gcSettingsFile)) {
    $gcSettings = @{ 'KeilAssistant.MDK.Uv4Path' = 'D:\Keil5\UV4\UV4.exe'; 'chatgpt.openOnStartup' = $true; 'telemetry.telemetryLevel' = 'off' }
    $gcSettings | ConvertTo-Json | Set-Content -LiteralPath $gcSettingsFile -Encoding UTF8
}
if ($InstallExtensions) {
    foreach ($gcExt in @('openai.chatgpt','cl.keil-assistant','ms-vscode.cpptools','ms-python.python','ms-python.vscode-pylance','ms-ceintl.vscode-language-pack-zh-hans')) {
        & code @gcCodeArgs --install-extension $gcExt
        if ($LASTEXITCODE -ne 0) { throw "Extension installation failed: $gcExt" }
    }
}
& code @gcCodeArgs --new-window (Join-Path $gcRoot 'gongchuang.code-workspace')
