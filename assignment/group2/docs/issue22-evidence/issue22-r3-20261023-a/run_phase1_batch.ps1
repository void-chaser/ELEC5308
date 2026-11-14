$ErrorActionPreference = 'Continue'
$repo = 'D:\Projects\26-S2-Assignment2-Group2'
Set-Location -LiteralPath $repo
$py = 'C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
$evRel = 'docs/issue22-evidence/issue22-r3-20261023-a'
$ev = Join-Path $repo ($evRel -replace '/', '\')
$matrix = 'examples/webots_demo/scenarios/issue22_city_matrix.json'
$cases = @(
    'front_and_rear_far_F_left',
    'front_and_rear_far_B_right',
    'front_gap_below_15_B_right',
    'rear_gap_below_15_F_right',
    'publisher_pause_during_execution_B_left'
)

function Get-Sha([string]$path) {
    (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLower()
}

function Get-RunStatus([string]$dir) {
    $p = Join-Path $dir 'acceptance_summary.json'
    if (-not (Test-Path -LiteralPath $p)) {
        return @{ status = 'MISSING'; wall = $null; timed_out = $null }
    }
    try { $s = Get-Content -LiteralPath $p -Raw | ConvertFrom-Json } catch {
        return @{ status = 'UNREADABLE'; wall = $null; timed_out = $null }
    }
    $wall = $null
    $to = $null
    if ($s.webots_process) { $wall = $s.webots_process.wall_time_s; $to = $s.webots_process.timed_out }
    return @{ status = [string]$s.status; wall = $wall; timed_out = $to }
}

function Invoke-Issue22([string]$case, [string]$outRel, [string]$logName, [bool]$checkOnly) {
    $cli = @(
        'examples/webots_demo/tools/run_issue22_scenario.py',
        '--scenario', $matrix,
        '--case', $case,
        '--output', $outRel,
        '--mode', 'fast',
        '--batch',
        '--rendering',
        '--controller-python', $py
    )
    if ($checkOnly) { $cli += '--check-only' }
    & $py @cli *>&1 | Tee-Object -FilePath (Join-Path $ev $logName) | Out-Null
    return $LASTEXITCODE
}

$status = [ordered]@{
    started_utc = (Get-Date).ToUniversalTime().ToString('o')
    head_start = (& git rev-parse HEAD).Trim()
    matrix_sha256 = (Get-Sha $matrix)
    world_sha256 = (Get-Sha 'examples/webots_demo/worlds/group2_city_demo.wbt')
    policy_sha256 = (Get-Sha 'examples/webots_demo/worlds/group2_city_demo.lane_change_policy.json')
    graph_sha256 = (Get-Sha 'examples/webots_demo/waypoints/group2_city_navigation_waypoints.json')
    python = (& $py -c "import sys; print(sys.version.split()[0])").Trim()
    cases = @()
    normal_F_left = $null
    scan_exit = $null
    aborted = $false
}

foreach ($case in $cases) {
    $checkDirRel = "$evRel/$case-check"
    $runDirRel = "$evRel/$case"
    $caseRecord = [ordered]@{
        case = $case
        check_exit = $null
        check_status = $null
        run_dir = $runDirRel
        run_exit = $null
        status = $null
        wall_time_s = $null
        timed_out = $null
        retry_used = $false
        webots_processes_after = $null
        lock_after = $null
    }
    Write-Output "=== CHECK $case ==="
    $checkExit = Invoke-Issue22 $case $checkDirRel "$case-check.console.log" $true
    $caseRecord.check_exit = $checkExit
    $checkSummary = Join-Path $ev "$case-check\acceptance_summary.json"
    if (Test-Path -LiteralPath $checkSummary) {
        try { $caseRecord.check_status = [string](Get-Content -LiteralPath $checkSummary -Raw | ConvertFrom-Json).preflight_check_result } catch {}
    }
    if ($checkExit -ne 0) {
        Write-Output "CHECK FAILED $case exit=$checkExit"
        $caseRecord.status = 'CHECK_FAILED'
        $status.cases += $caseRecord
        $status.aborted = $true
        break
    }
    Write-Output "=== RUN $case ==="
    $runExit = Invoke-Issue22 $case $runDirRel "$case.console.log" $false
    $caseRecord.run_exit = $runExit
    $runInfo = Get-RunStatus (Join-Path $ev $case)
    $caseRecord.status = $runInfo.status
    $caseRecord.wall_time_s = $runInfo.wall
    $caseRecord.timed_out = $runInfo.timed_out
    if ($runInfo.status -ne 'PASS') {
        Write-Output "RUN NOT PASS $case status=$($runInfo.status); retrying once"
        $retryRel = "$evRel/$case-retry1"
        $retryExit = Invoke-Issue22 $case $retryRel "$case-retry1.console.log" $false
        $retryInfo = Get-RunStatus (Join-Path $ev "$case-retry1")
        $caseRecord.retry_used = $true
        $caseRecord.retry_run_dir = $retryRel
        $caseRecord.retry_exit = $retryExit
        $caseRecord.retry_status = $retryInfo.status
        $caseRecord.retry_wall_time_s = $retryInfo.wall
        $caseRecord.retry_timed_out = $retryInfo.timed_out
        if ($retryInfo.status -eq 'PASS') {
            $caseRecord.status = 'PASS'
            $caseRecord.run_dir = $retryRel
            $caseRecord.wall_time_s = $retryInfo.wall
            $caseRecord.timed_out = $retryInfo.timed_out
        } else {
            $caseRecord.status = $retryInfo.status
            $caseRecord.run_dir = $retryRel
            $caseRecord.wall_time_s = $retryInfo.wall
            $caseRecord.timed_out = $retryInfo.timed_out
        }
    }
    $caseRecord.webots_processes_after = @(Get-Process -Name webots* -ErrorAction SilentlyContinue).Count
    $caseRecord.lock_after = (Test-Path -LiteralPath (Join-Path $repo '.webots_workstation.lock'))
    $status.cases += $caseRecord
    Write-Output "RESULT $case status=$($caseRecord.status) exit=$($caseRecord.run_exit) wall=$($caseRecord.wall_time_s)"
    if ($caseRecord.status -ne 'PASS') {
        Write-Output "ABORT: $case did not PASS"
        $status.aborted = $true
        break
    }
}

if (-not $status.aborted) {
    Write-Output '=== RUN normal_F_left ==='
    $normalRel = "$evRel/normal_F_left"
    $normalLog = Join-Path $ev 'normal_F_left.console.log'
    & $py examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left --output $normalRel --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300 *>&1 | Tee-Object -FilePath $normalLog | Out-Null
    $normalExit = $LASTEXITCODE
    $normalRecord = [ordered]@{
        exit = $normalExit
        run_dir = $normalRel
        status = $null
        wall_time_s = $null
        timed_out = $null
        check_json = "$evRel/normal_F_left_check.json"
    }
    $adapterReport = Join-Path $ev 'normal_F_left\adapter_report.json'
    if (Test-Path -LiteralPath $adapterReport) {
        try { $normalRecord.status = [string](Get-Content -LiteralPath $adapterReport -Raw | ConvertFrom-Json).status } catch {}
    }
    $processJson = Join-Path $ev 'normal_F_left\webots\process.json'
    if (Test-Path -LiteralPath $processJson) {
        try {
            $p = Get-Content -LiteralPath $processJson -Raw | ConvertFrom-Json
            $normalRecord.wall_time_s = $p.wall_time_s
            $normalRecord.timed_out = $p.timed_out
        } catch {}
    }
    & $py docs/issue29-evidence/issue29-round4-20261023-d1/phase4_check.py --normal $normalRel --out "$evRel/normal_F_left_check.json" *>&1 | Tee-Object -FilePath (Join-Path $ev 'normal_F_left_check.console.log') | Out-Null
    $normalRecord.check_exit = $LASTEXITCODE
    $status.normal_F_left = $normalRecord
    Write-Output "RESULT normal_F_left status=$($normalRecord.status) exit=$normalExit wall=$($normalRecord.wall_time_s)"

    Write-Output '=== SCAN ==='
    $scanArgs = @(
        'docs/issue22-evidence/issue22-r3-20261023-a/scan_unsafe_authorizations_r3.py',
        "$evRel/$($status.cases[0].run_dir.Split('/')[-1])",
        "$evRel/$($status.cases[1].run_dir.Split('/')[-1])",
        "$evRel/$($status.cases[2].run_dir.Split('/')[-1])",
        "$evRel/$($status.cases[3].run_dir.Split('/')[-1])",
        "$evRel/$($status.cases[4].run_dir.Split('/')[-1])",
        $normalRel
    )
    & $py @scanArgs *>&1 | Tee-Object -FilePath (Join-Path $ev 'unsafe_authorization_scan_r3.console.log') | Out-Null
    $status.scan_exit = $LASTEXITCODE
}

$status.finished_utc = (Get-Date).ToUniversalTime().ToString('o')
$status.head_end = (& git rev-parse HEAD).Trim()
$status.webots_processes_final = @(Get-Process -Name webots* -ErrorAction SilentlyContinue).Count
$status.lock_final = (Test-Path -LiteralPath (Join-Path $repo '.webots_workstation.lock'))
$status | ConvertTo-Json -Depth 8 | Set-Content -LiteralPath (Join-Path $ev 'phase1_batch_status.json') -Encoding utf8
Write-Output '=== BATCH DONE ==='
Write-Output ($status | ConvertTo-Json -Depth 4 -Compress)
