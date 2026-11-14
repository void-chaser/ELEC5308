<#
.SYNOPSIS
    Reproducible phase-C runner for one issue-#24 Webots acceptance case.

.DESCRIPTION
    Runs the fixed phase-C pipeline for a single case:

        preflight (map check, worktree guard)
        -> check-only scenario validation
        -> Webots run
        -> verifier
        -> issue-#24 analyzer (with the case's required convergence mode)

    Every external command's real exit code is captured immediately and stored
    in the receipt. The script fails closed:

    * an unknown case is rejected before anything runs;
    * an explicit -ConvergenceMode that contradicts the case's acceptance class
      is rejected, so report mode can never skip convergence for an open-lane run;
    * a failing step stops the dependent steps, which are recorded as not_run;
    * the process exit code is the first failing step's exit code, so a caller
      can never see 0 for a run whose verifier or analyzer failed.

    The phase-C script this replaces
    (docs/issue24-evidence/issue24-r1-20261024-c1/run_c1_case.ps1) ended with an
    unconditional 'exit 0'.

.PARAMETER Case
    Scenario id in the issue-#22 city matrix. Only the six issue-#24 acceptance
    cases are accepted.

.PARAMETER ConvergenceMode
    auto (default), required or report. auto resolves to the case's acceptance
    class; an explicit value must agree with it.

.PARAMETER PythonExe
    Python interpreter used for every tool invocation. (Controllers use their
    own interpreter: see run_issue22_scenario.py --controller-python.)

.PARAMETER RunRoot
    Parent directory for the run. Defaults to a dated directory under
    docs/issue24-evidence.

.EXAMPLE
    pwsh -File examples/webots_demo/tools/run_issue24_phase_c.ps1 -Case open_lane_F_right

.EXAMPLE
    pwsh -File examples/webots_demo/tools/run_issue24_phase_c.ps1 -Case publisher_pause_during_execution_B_left -ConvergenceMode report
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string]$Case,
    [ValidateSet('auto', 'required', 'report')][string]$ConvergenceMode = 'auto',
    [string]$PythonExe = 'python',
    [string]$GitExe = 'git',
    [string]$RunRoot = '',
    [string]$Scenario = 'examples/webots_demo/scenarios/issue22_city_matrix.json',
    [string]$MapCheck = 'examples/webots_demo/tools/check_lane_change_map.py',
    [string]$Runner = 'examples/webots_demo/tools/run_issue22_scenario.py',
    [string]$Verifier = 'examples/webots_demo/tools/verify_issue22_scenario.py',
    [string]$Analyzer = 'examples/webots_demo/tools/analyze_issue24_offset_trace.py',
    [string[]]$WorktreeGuardPath = @('src', 'examples/webots_demo/controllers')
)

$ErrorActionPreference = 'Stop'
$env:GIT_TERMINAL_PROMPT = '0'

# The acceptance class fixes the analyzer mode. The four open-lane cases and the
# pre-execution pause complete the manoeuvre, so convergence is required. The
# during-execution pause is interrupted mid-manoeuvre: acceptance requires
# analyzer checks 3 and 5, so convergence is reported (and kept as FAIL) but
# must not gate the run.
$modeTable = [ordered]@{
    'open_lane_F_right'                       = 'required'
    'open_lane_F_left'                        = 'required'
    'open_lane_B_left'                        = 'required'
    'open_lane_B_right'                       = 'required'
    'publisher_pause_before_edge_execution_F' = 'required'
    'publisher_pause_during_execution_B_left' = 'report'
}

if (-not $modeTable.Contains($Case)) {
    Write-Output "unknown case: $Case"
    Write-Output ('accepted cases: ' + (($modeTable.Keys | Sort-Object) -join ', '))
    exit 2
}
$expectedMode = $modeTable[$Case]
$resolvedMode = if ($ConvergenceMode -eq 'auto') { $expectedMode } else { $ConvergenceMode }
if ($resolvedMode -ne $expectedMode) {
    Write-Output ('illegal convergence mode for {0}: requested {1}, acceptance class requires {2}' -f $Case, $resolvedMode, $expectedMode)
    exit 2
}

if ([string]::IsNullOrWhiteSpace($RunRoot)) {
    $RunRoot = Join-Path 'docs/issue24-evidence' ('issue24-r1-' + (Get-Date -Format 'yyyyMMdd') + '-run')
}
$checkOut = Join-Path $RunRoot "$Case-check"
$out = Join-Path $RunRoot $Case
$receiptPath = Join-Path $RunRoot "$Case.receipt.json"
$codesPath = Join-Path $RunRoot "$Case.codes.json"

foreach ($existing in @($out, $checkOut, $receiptPath, $codesPath)) {
    if (Test-Path -LiteralPath $existing) {
        Write-Output "refusing to overwrite existing evidence: $existing"
        exit 3
    }
}

$startedAt = (Get-Date).ToUniversalTime().ToString('o')
$steps = [ordered]@{}
$firstFailure = $null
$head = ''

try {
    $head = (& $GitExe rev-parse HEAD 2>$null | Select-Object -First 1)
} catch {
    $head = ''
}

function Record-Step {
    param([string]$Name, [int]$ExitCode, [string]$Status, [string]$Note = '')
    $script:steps[$Name] = [ordered]@{
        exitCode = $ExitCode
        status   = $Status
        note     = $Note
    }
    if ($Status -eq 'failed' -and $null -eq $script:firstFailure) {
        $script:firstFailure = $ExitCode
    }
}

function Step-Code {
    param([string]$Name)
    if ($script:steps.Contains($Name)) { return $script:steps[$Name].exitCode }
    return $null
}

function Invoke-External {
    param(
        [string]$LogPath,
        [string]$Executable,
        [string[]]$Arguments
    )
    $global:LASTEXITCODE = 0
    $launchFailed = $false
    try {
        & $Executable @Arguments *> $LogPath
        $launchFailed = -not $?
    } catch {
        ($_ | Out-String) | Set-Content -LiteralPath $LogPath -Encoding utf8
        $launchFailed = $true
    }
    $code = $LASTEXITCODE
    if ($launchFailed -and ($null -eq $code -or $code -eq 0)) { $code = 127 }
    return [int]$code
}

function Write-TextFile {
    param([string]$Path, [string]$Text)
    $encoding = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Path, $Text, $encoding)
}

function Write-Receipt {
    param([string]$Status)
    $exitCode = 0
    if ($null -ne $script:firstFailure) { $exitCode = $script:firstFailure }
    $receipt = [ordered]@{
        artifact        = 'issue24_phase_c_receipt'
        case            = $Case
        status          = $Status
        exitCode        = $exitCode
        convergenceMode = $resolvedMode
        expectedMode    = $expectedMode
        head            = $head
        pythonExe       = $PythonExe
        scenario        = $Scenario
        runRoot         = $RunRoot
        startedAt       = $startedAt
        finishedAt      = (Get-Date).ToUniversalTime().ToString('o')
        steps           = $script:steps
    }
    Write-TextFile -Path $receiptPath -Text ($receipt | ConvertTo-Json -Depth 6)
    # The flat record keeps the phase-C file name and keys so old evidence and
    # new receipts can be compared field by field.
    $codes = [ordered]@{
        case            = $Case
        check           = Step-Code 'preflight-check-only'
        run             = Step-Code 'webots-run'
        verify          = Step-Code 'verifier'
        analyzer        = Step-Code 'analyzer'
        convergenceMode = $resolvedMode
        status          = $Status
    }
    Write-TextFile -Path $codesPath -Text ($codes | ConvertTo-Json)
}

New-Item -ItemType Directory -Force -Path $RunRoot | Out-Null
$checkLog = Join-Path $RunRoot "$Case-check.log"
$runLog = Join-Path $RunRoot "$Case.log"
$verifyLog = Join-Path $RunRoot "$Case.verify.log"
$analyzerLog = Join-Path $RunRoot "$Case.analyzer.log"
$mapLog = Join-Path $RunRoot 'map_check.log'
$guardLog = Join-Path $RunRoot 'worktree_guard.log'

# --- preflight ------------------------------------------------------------
$mapCode = Invoke-External -LogPath $mapLog -Executable $PythonExe -Arguments @($MapCheck)
if ($mapCode -ne 0) {
    Record-Step 'preflight-map' $mapCode 'failed' 'lane-change map self-check failed'
    Record-Step 'preflight-worktree' 0 'not_run' 'blocked by preflight-map'
    Record-Step 'preflight-check-only' 0 'not_run' 'blocked by preflight-map'
    Record-Step 'webots-run' 0 'not_run' 'blocked by preflight-map'
    Record-Step 'verifier' 0 'not_run' 'blocked by preflight-map'
    Record-Step 'analyzer' 0 'not_run' 'blocked by preflight-map'
    Write-Receipt 'failed'
    exit $mapCode
}
Record-Step 'preflight-map' 0 'passed'

$guardArguments = @('diff', '--quiet', 'HEAD', '--') + $WorktreeGuardPath
$guardCode = Invoke-External -LogPath $guardLog -Executable $GitExe -Arguments $guardArguments
if ($guardCode -ne 0) {
    Record-Step 'preflight-worktree' $guardCode 'failed' 'tracked source differs from HEAD'
    Record-Step 'preflight-check-only' 0 'not_run' 'blocked by preflight-worktree'
    Record-Step 'webots-run' 0 'not_run' 'blocked by preflight-worktree'
    Record-Step 'verifier' 0 'not_run' 'blocked by preflight-worktree'
    Record-Step 'analyzer' 0 'not_run' 'blocked by preflight-worktree'
    Write-Receipt 'failed'
    exit $guardCode
}
Record-Step 'preflight-worktree' 0 'passed'

# --- check-only -----------------------------------------------------------
$checkArguments = @($Runner, '--scenario', $Scenario, '--case', $Case, '--output', $checkOut, '--check-only')
$checkCode = Invoke-External -LogPath $checkLog -Executable $PythonExe -Arguments $checkArguments
if ($checkCode -ne 0) {
    Record-Step 'preflight-check-only' $checkCode 'failed' 'scenario validation failed'
    Record-Step 'webots-run' 0 'not_run' 'blocked by preflight-check-only'
    Record-Step 'verifier' 0 'not_run' 'blocked by preflight-check-only'
    Record-Step 'analyzer' 0 'not_run' 'blocked by preflight-check-only'
    Write-Receipt 'failed'
    exit $checkCode
}
Record-Step 'preflight-check-only' 0 'passed'

# --- Webots run -----------------------------------------------------------
$runArguments = @($Runner, '--scenario', $Scenario, '--case', $Case, '--output', $out, '--rendering', '--batch')
$runCode = Invoke-External -LogPath $runLog -Executable $PythonExe -Arguments $runArguments
if ($runCode -ne 0) {
    Record-Step 'webots-run' $runCode 'failed' 'Webots run failed; verifier and analyzer have no valid input'
    Record-Step 'verifier' 0 'not_run' 'blocked by webots-run'
    Record-Step 'analyzer' 0 'not_run' 'blocked by webots-run'
    Write-Receipt 'failed'
    exit $runCode
}
Record-Step 'webots-run' 0 'passed'

# --- verifier -------------------------------------------------------------
$verifyCode = Invoke-External -LogPath $verifyLog -Executable $PythonExe -Arguments @($Verifier, '--run-dir', $out)
if ($verifyCode -ne 0) {
    Record-Step 'verifier' $verifyCode 'failed' 'scenario verifier did not pass'
    Record-Step 'analyzer' 0 'not_run' 'blocked by verifier'
    Write-Receipt 'failed'
    exit $verifyCode
}
Record-Step 'verifier' 0 'passed'

# --- analyzer -------------------------------------------------------------
$analysisPath = Join-Path $out 'issue24_offset_analysis.json'
$analyzerArguments = @($Analyzer, $out, '--output', $analysisPath, '--convergence-mode', $resolvedMode)
$analyzerCode = Invoke-External -LogPath $analyzerLog -Executable $PythonExe -Arguments $analyzerArguments
if ($analyzerCode -ne 0) {
    Record-Step 'analyzer' $analyzerCode 'failed' ('analyzer overall != PASS (mode ' + $resolvedMode + ')')
    Write-Receipt 'failed'
    exit $analyzerCode
}
if (-not (Test-Path -LiteralPath $analysisPath)) {
    Record-Step 'analyzer' 0 'failed' 'analyzer exited 0 but wrote no analysis JSON'
    Write-Receipt 'failed'
    exit 1
}
Record-Step 'analyzer' 0 'passed' ('mode ' + $resolvedMode)
Write-Receipt 'passed'
exit 0
