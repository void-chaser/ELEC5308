<#
.SYNOPSIS
    Self-test for run_issue24_phase_c.ps1 using stub commands (never Webots).

.DESCRIPTION
    Each scenario spawns a fresh pwsh process for the runner with stub python
    and git executables that return a controlled exit code per step. The test
    asserts the outer exit code, the recorded per-step exit codes and the
    convergence mode that reached the analyzer.

    This is deliberately a plain PowerShell script (no Pester) so it adds no
    test dependency. It runs on Windows where the Webots runner is used; it is
    not part of pytest because the runner launches Webots and the CI job is
    Ubuntu.
#>
[CmdletBinding()]
param([string]$WorkDir = '')

$ErrorActionPreference = 'Stop'

if ($PSVersionTable.PSVersion.Major -lt 5) {
    Write-Output 'this self-test needs at least Windows PowerShell 5.1'
    exit 1
}
$runner = Join-Path $PSScriptRoot 'run_issue24_phase_c.ps1'
if (-not (Test-Path -LiteralPath $runner)) {
    Write-Output "runner not found: $runner"
    exit 1
}
$shellExe = (Get-Process -Id $PID).Path

if ([string]::IsNullOrWhiteSpace($WorkDir)) {
    $WorkDir = Join-Path ([System.IO.Path]::GetTempPath()) ('issue24-phase-c-selftest-' + [guid]::NewGuid().ToString('N'))
}
New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null
$WorkDir = (Resolve-Path $WorkDir).Path

$stub = Join-Path $WorkDir 'stub-python.cmd'
$stubLines = @(
    '@echo off',
    'if defined STUB_ARGS echo %*>>"%STUB_ARGS%"',
    'set "TARGET=%~nx1"',
    'if /i "%TARGET%"=="check_lane_change_map.py" exit /b %STUB_MAP%',
    'if /i "%TARGET%"=="verify_issue22_scenario.py" exit /b %STUB_VERIFY%',
    'if /i "%TARGET%"=="analyze_issue24_offset_trace.py" goto analyzer',
    'if /i "%TARGET%"=="run_issue22_scenario.py" goto runner',
    'exit /b 0',
    ':runner',
    'echo %*| findstr /c:"--check-only" >nul',
    'if not errorlevel 1 exit /b %STUB_CHECK%',
    'exit /b %STUB_RUN%',
    ':analyzer',
    'set "OUT="',
    ':loop',
    'if "%~1"=="" goto done',
    'if /i "%~1"=="--output" set "OUT=%~2"',
    'shift',
    'goto loop',
    ':done',
    'if not defined OUT exit /b %STUB_ANALYZE%',
    'for %%F in ("%OUT%") do set "OUTDIR=%%~dpF"',
    'if not exist "%OUTDIR%" mkdir "%OUTDIR%"',
    '>"%OUT%" echo {}',
    'exit /b %STUB_ANALYZE%'
)
Set-Content -LiteralPath $stub -Value $stubLines -Encoding ascii

$gitStub = Join-Path $WorkDir 'stub-git.cmd'
Set-Content -LiteralPath $gitStub -Encoding ascii -Value @(
    '@echo off',
    'if "%~1"=="rev-parse" echo 0000000000000000000000000000000000000000',
    'exit /b %STUB_GIT%'
)

$script:passed = 0
$script:failed = 0

function Reset-StubEnvironment {
    $env:STUB_MAP = '0'
    $env:STUB_CHECK = '0'
    $env:STUB_RUN = '0'
    $env:STUB_VERIFY = '0'
    $env:STUB_ANALYZE = '0'
    $env:STUB_GIT = '0'
    $env:STUB_ARGS = ''
}

function Invoke-Runner {
    param([string]$Name, [string]$RunRoot, [string[]]$RunnerArguments)
    $arguments = @('-NoProfile', '-File', $runner, '-PythonExe', $stub, '-GitExe', $gitStub, '-RunRoot', $RunRoot) + $RunnerArguments
    & $shellExe @arguments | Out-Null
    return [int]$LASTEXITCODE
}

function Assert-Equal {
    param([string]$Scenario, [string]$What, $Actual, $Expected)
    if ($Actual -ne $Expected) {
        throw "[$Scenario] $What expected [$Expected] but was [$Actual]"
    }
}

function Assert-Step {
    param([string]$Scenario, $Receipt, [string]$Step, [string]$Status, $ExitCode)
    if (-not ($Receipt.steps.PSObject.Properties.Name -contains $Step)) {
        throw "[$Scenario] receipt has no step $Step"
    }
    $recorded = $Receipt.steps.$Step
    Assert-Equal $Scenario "$Step.status" $recorded.status $Status
    Assert-Equal $Scenario "$Step.exitCode" $recorded.exitCode $ExitCode
}

function Read-Receipt {
    param([string]$Scenario, [string]$RunRoot, [string]$Case)
    $path = Join-Path $RunRoot "$Case.receipt.json"
    if (-not (Test-Path -LiteralPath $path)) { throw "[$Scenario] receipt missing: $path" }
    return (Get-Content -Raw -LiteralPath $path | ConvertFrom-Json)
}

function Test-Scenario {
    param([string]$Name, [scriptblock]$Body)
    Reset-StubEnvironment
    try {
        & $Body
        $script:passed++
        Write-Output "PASS  $Name"
    } catch {
        $script:failed++
        Write-Output "FAIL  $Name"
        Write-Output ('      ' + ($_.Exception.Message -replace "`n", ' '))
    }
}

Test-Scenario 'all steps succeed -> outer exit 0' {
    $root = Join-Path $WorkDir 'all-ok'
    $code = Invoke-Runner -Name 'all-ok' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_F_right')
    Assert-Equal 'all-ok' 'exit code' $code 0
    $receipt = Read-Receipt 'all-ok' $root 'open_lane_F_right'
    Assert-Equal 'all-ok' 'status' $receipt.status 'passed'
    Assert-Step 'all-ok' $receipt 'preflight-map' 'passed' 0
    Assert-Step 'all-ok' $receipt 'preflight-worktree' 'passed' 0
    Assert-Step 'all-ok' $receipt 'preflight-check-only' 'passed' 0
    Assert-Step 'all-ok' $receipt 'webots-run' 'passed' 0
    Assert-Step 'all-ok' $receipt 'verifier' 'passed' 0
    Assert-Step 'all-ok' $receipt 'analyzer' 'passed' 0
    Assert-Equal 'all-ok' 'convergence mode' $receipt.convergenceMode 'required'
}

Test-Scenario 'open-lane case refuses report mode' {
    $root = Join-Path $WorkDir 'open-lane-report'
    $code = Invoke-Runner -Name 'open-lane-report' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_F_left', '-ConvergenceMode', 'report')
    Assert-Equal 'open-lane-report' 'exit code' $code 2
    Assert-Equal 'open-lane-report' 'receipt written' (Test-Path -LiteralPath (Join-Path $root 'open_lane_F_left.receipt.json')) $false
}

Test-Scenario 'case 6 resolves to report mode and passes it to the analyzer' {
    $root = Join-Path $WorkDir 'case6-auto'
    $argsFile = Join-Path $WorkDir 'case6-args.txt'
    $env:STUB_ARGS = $argsFile
    $code = Invoke-Runner -Name 'case6-auto' -RunRoot $root -RunnerArguments @('-Case', 'publisher_pause_during_execution_B_left')
    Assert-Equal 'case6-auto' 'exit code' $code 0
    $receipt = Read-Receipt 'case6-auto' $root 'publisher_pause_during_execution_B_left'
    Assert-Equal 'case6-auto' 'convergence mode' $receipt.convergenceMode 'report'
    $invocations = Get-Content -LiteralPath $argsFile
    $analyzerCall = $invocations | Where-Object { $_ -like '*analyze_issue24_offset_trace.py*' }
    if (-not $analyzerCall) { throw '[case6-auto] analyzer was never invoked' }
    if ($analyzerCall -notlike '*--convergence-mode report*') { throw "[case6-auto] analyzer did not receive report mode: $analyzerCall" }
}

Test-Scenario 'case 6 refuses required mode' {
    $root = Join-Path $WorkDir 'case6-required'
    $code = Invoke-Runner -Name 'case6-required' -RunRoot $root -RunnerArguments @('-Case', 'publisher_pause_during_execution_B_left', '-ConvergenceMode', 'required')
    Assert-Equal 'case6-required' 'exit code' $code 2
}

Test-Scenario 'unknown case is rejected' {
    $root = Join-Path $WorkDir 'unknown-case'
    $code = Invoke-Runner -Name 'unknown-case' -RunRoot $root -RunnerArguments @('-Case', 'not_a_case')
    Assert-Equal 'unknown-case' 'exit code' $code 2
}

Test-Scenario 'map preflight failure stops every later step' {
    $root = Join-Path $WorkDir 'map-fail'
    $env:STUB_MAP = '4'
    $code = Invoke-Runner -Name 'map-fail' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_B_left')
    Assert-Equal 'map-fail' 'exit code' $code 4
    $receipt = Read-Receipt 'map-fail' $root 'open_lane_B_left'
    Assert-Equal 'map-fail' 'status' $receipt.status 'failed'
    Assert-Step 'map-fail' $receipt 'preflight-map' 'failed' 4
    Assert-Step 'map-fail' $receipt 'preflight-check-only' 'not_run' 0
    Assert-Step 'map-fail' $receipt 'webots-run' 'not_run' 0
    Assert-Step 'map-fail' $receipt 'verifier' 'not_run' 0
    Assert-Step 'map-fail' $receipt 'analyzer' 'not_run' 0
}

Test-Scenario 'worktree guard failure stops every later step' {
    $root = Join-Path $WorkDir 'worktree-fail'
    $env:STUB_GIT = '1'
    $code = Invoke-Runner -Name 'worktree-fail' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_B_right')
    Assert-Equal 'worktree-fail' 'exit code' $code 1
    $receipt = Read-Receipt 'worktree-fail' $root 'open_lane_B_right'
    Assert-Step 'worktree-fail' $receipt 'preflight-worktree' 'failed' 1
    Assert-Step 'worktree-fail' $receipt 'webots-run' 'not_run' 0
}

Test-Scenario 'check-only failure stops the run' {
    $root = Join-Path $WorkDir 'check-fail'
    $env:STUB_CHECK = '6'
    $code = Invoke-Runner -Name 'check-fail' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_F_right')
    Assert-Equal 'check-fail' 'exit code' $code 6
    $receipt = Read-Receipt 'check-fail' $root 'open_lane_F_right'
    Assert-Step 'check-fail' $receipt 'preflight-check-only' 'failed' 6
    Assert-Step 'check-fail' $receipt 'webots-run' 'not_run' 0
    Assert-Step 'check-fail' $receipt 'analyzer' 'not_run' 0
}

Test-Scenario 'Webots runner failure stops verifier and analyzer' {
    $root = Join-Path $WorkDir 'run-fail'
    $env:STUB_RUN = '5'
    $code = Invoke-Runner -Name 'run-fail' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_F_right')
    Assert-Equal 'run-fail' 'exit code' $code 5
    $receipt = Read-Receipt 'run-fail' $root 'open_lane_F_right'
    Assert-Step 'run-fail' $receipt 'webots-run' 'failed' 5
    Assert-Step 'run-fail' $receipt 'verifier' 'not_run' 0
    Assert-Step 'run-fail' $receipt 'analyzer' 'not_run' 0
}

Test-Scenario 'verifier failure stops the analyzer' {
    $root = Join-Path $WorkDir 'verify-fail'
    $env:STUB_VERIFY = '2'
    $code = Invoke-Runner -Name 'verify-fail' -RunRoot $root -RunnerArguments @('-Case', 'publisher_pause_before_edge_execution_F')
    Assert-Equal 'verify-fail' 'exit code' $code 2
    $receipt = Read-Receipt 'verify-fail' $root 'publisher_pause_before_edge_execution_F'
    Assert-Step 'verify-fail' $receipt 'verifier' 'failed' 2
    Assert-Step 'verify-fail' $receipt 'analyzer' 'not_run' 0
}

Test-Scenario 'analyzer failure propagates its own exit code' {
    $root = Join-Path $WorkDir 'analyzer-fail'
    $env:STUB_ANALYZE = '1'
    $code = Invoke-Runner -Name 'analyzer-fail' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_B_left')
    Assert-Equal 'analyzer-fail' 'exit code' $code 1
    $receipt = Read-Receipt 'analyzer-fail' $root 'open_lane_B_left'
    Assert-Step 'analyzer-fail' $receipt 'analyzer' 'failed' 1
    Assert-Equal 'analyzer-fail' 'status' $receipt.status 'failed'
}

Test-Scenario 'existing evidence is never overwritten' {
    $root = Join-Path $WorkDir 'overwrite'
    $first = Invoke-Runner -Name 'overwrite' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_B_right')
    Assert-Equal 'overwrite' 'first exit code' $first 0
    $second = Invoke-Runner -Name 'overwrite' -RunRoot $root -RunnerArguments @('-Case', 'open_lane_B_right')
    Assert-Equal 'overwrite' 'second exit code' $second 3
}

Write-Output ''
Write-Output ('passed=' + $script:passed + ' failed=' + $script:failed)
if ($script:failed -gt 0) { exit 1 }
exit 0
