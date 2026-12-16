<#
.SYNOPSIS
    Builds the Zephyr ECU applications for the ecu_f103 board into
    build/<app>, where flash_uart.py --node looks for them.

.EXAMPLE
    .\tools\zephyr_build_all.ps1
    .\tools\zephyr_build_all.ps1 -Apps abs -Debug     # bench build with the thread analyzer
    .\tools\zephyr_build_all.ps1 -ExtraPath "C:\tools\cmake\bin;C:\tools\ninja"

.NOTES
    Windows PowerShell 5.1 compatible. Needs west, the Zephyr SDK, cmake and
    ninja. Run from anywhere: the west workspace is the parent of this repo.
#>
param(
    [string[]] $Apps = @("abs", "eps", "airbag"),
    [switch] $Debug,
    [string] $SdkDir = $env:ZEPHYR_SDK_INSTALL_DIR,
    [string] $ExtraPath = ""
)

$repo = Split-Path -Parent $PSScriptRoot
$topdir = Split-Path -Parent $repo

if (-not $SdkDir) {
    $SdkDir = Join-Path $env:USERPROFILE "zephyr-sdk-1.0.1"
}
if (-not (Test-Path $SdkDir)) {
    Write-Error "Zephyr SDK not found at '$SdkDir' (set -SdkDir or ZEPHYR_SDK_INSTALL_DIR)"
    exit 1
}
$env:ZEPHYR_SDK_INSTALL_DIR = $SdkDir
if ($ExtraPath) {
    $env:PATH = "$ExtraPath;$env:PATH"
}
foreach ($tool in @("west", "cmake", "ninja")) {
    if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
        Write-Error "'$tool' is not on PATH (use -ExtraPath)"
        exit 1
    }
}

$failed = @()
$results = @()

Push-Location $topdir
try {
    foreach ($app in $Apps) {
        $src = Join-Path $repo "apps\$app"
        if (-not (Test-Path $src)) {
            Write-Warning "skipping unknown app '$app'"
            continue
        }
        $build = Join-Path $repo "build\$app"
        $cmakeArgs = @()
        if ($Debug) {
            $build = "$build`_debug"
            # Quoted: Windows PowerShell 5.1 otherwise splits -D...=... at '='
            $cmakeArgs = @("--", "-DEXTRA_CONF_FILE=../common/debug.conf")
        }

        Write-Host "=== $app -> $build ===" -ForegroundColor Cyan
        $log = "$build.log"
        New-Item -ItemType Directory -Force -Path (Split-Path -Parent $log) | Out-Null
        & west build -p always -b ecu_f103 -d $build $src @cmakeArgs *> $log
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path (Join-Path $build "zephyr\zephyr.bin"))) {
            Write-Host "[FAIL] $app, see $log" -ForegroundColor Red
            $failed += $app
            continue
        }

        $warnings = @(Select-String -Path $log -Pattern "warning:" | Where-Object { $_.Line -notmatch "__ASSERT" })
        $flash = (Select-String -Path $log -Pattern "^\s+FLASH:\s+(\d+) B").Matches | Select-Object -First 1
        $ram = (Select-String -Path $log -Pattern "^\s+RAM:\s+(\d+) B").Matches | Select-Object -First 1
        $results += [pscustomobject]@{
            App      = $app
            Flash    = $flash.Groups[1].Value
            RAM      = $ram.Groups[1].Value
            Warnings = $warnings.Count
            Image    = Join-Path $build "zephyr\zephyr.bin"
        }
    }
}
finally {
    Pop-Location
}

$results | Format-Table -AutoSize
if ($results.Count -eq 0) {
    Write-Host "Nothing was built" -ForegroundColor Red
    exit 1
}
if ($failed.Count -gt 0) {
    Write-Host "Failed: $($failed -join ', ')" -ForegroundColor Red
    exit 1
}
Write-Host "Flash each board (BOOT0 = 1, reset, then):" -ForegroundColor Green
foreach ($r in $results) {
    $node = @{ abs = "ABS"; eps = "EPS"; airbag = "Airbag" }[$r.App]
    if ($Debug) {
        Write-Host "  python flash_uart.py --build-dir build\$($r.App)_debug --port COMx"
    } elseif ($node) {
        Write-Host "  python flash_uart.py --node $node --port COMx"
    }
}
exit 0
