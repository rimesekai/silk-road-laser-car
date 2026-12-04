param(
    [switch]$Clone,
    [switch]$BuildOnly
)

$ErrorActionPreference = "Stop"
$FirmwareDir = Split-Path -Parent $MyInvocation.MyCommand.Path

$Candidates = @(
    (Join-Path $env:USERPROFILE ".local\bin\pio.exe"),
    (Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe")
)

$PioExe = $null
foreach ($c in $Candidates) {
    if (Test-Path $c) {
        $PioExe = $c
        break
    }
}

if (-not $PioExe) {
    $PioCmd = Get-Command pio -ErrorAction SilentlyContinue
    if ($PioCmd) {
        $PioExe = $PioCmd.Source
    } else {
        Write-Error "未找到 PlatformIO (pio.exe)，请确认已安装 VS Code PlatformIO 插件或 pio CLI。"
        exit 1
    }
}

$EnvName = if ($Clone) { "bluepill_clone" } else { "bluepill_f103c8" }
Write-Host ">>> 使用环境: $EnvName ($PioExe)" -ForegroundColor Cyan

if ($BuildOnly) {
    & $PioExe run -d $FirmwareDir -e $EnvName
} else {
    & $PioExe run -d $FirmwareDir -e $EnvName -t upload
}

exit $LASTEXITCODE
