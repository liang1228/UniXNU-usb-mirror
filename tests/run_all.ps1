#!/usr/bin/env pwsh
<#
.SYNOPSIS
    Run UniXNU-usb-mirror verification suite (Python host tests, optional Chrome integration, and WSL C11 ASan/UBSan tests).
#>
param(
    [switch]$WithChrome,
    [switch]$SkipWsl,
    [string]$Python = 'python'
)

$ErrorActionPreference = 'Stop'
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path

Write-Host "=== [1/2] Python host unit tests ==="
if ($WithChrome) {
    $evidence = Join-Path ([IO.Path]::GetTempPath()) ("unixnu-usb-mirror-test-" + [Guid]::NewGuid().ToString('N'))
    $env:VIOLIN_MIRROR_EVIDENCE = $evidence
    Write-Host "Chrome integration enabled; evidence dir: $evidence"
} else {
    Remove-Item Env:VIOLIN_MIRROR_EVIDENCE -ErrorAction SilentlyContinue
}

try {
    & $Python -m unittest discover -s (Join-Path $RepoRoot 'host/tests') -p 'test_*.py' -v
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
} finally {
    if ($WithChrome -and $evidence -and (Test-Path $evidence)) {
        Remove-Item -Recurse -Force $evidence -ErrorAction SilentlyContinue
    }
    Remove-Item Env:VIOLIN_MIRROR_EVIDENCE -ErrorAction SilentlyContinue
}

if (-not $SkipWsl) {
    Write-Host "=== [2/2] WSL C11 ASan/UBSan + C->Python GSC1 interop ==="
    $wslPath = (wsl -e wslpath -a $RepoRoot).Trim()
    wsl -e bash -lc "bash '$wslPath/kernel/tests/run_tdd.sh'"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

Write-Host "ALL TESTS PASSED."
