param(
    [Parameter(Mandatory = $true)][string]$Case
)
$py = 'C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
$run = 'docs\issue24-evidence\issue24-r1-20261024-c1'
$check = Join-Path $run "$Case-check"
$out = Join-Path $run $Case
if (Test-Path $out) { throw "output already exists: $out" }
if (Test-Path $check) { throw "check output already exists: $check" }

& $py examples\webots_demo\tools\run_issue22_scenario.py --scenario examples\webots_demo\scenarios\issue22_city_matrix.json --case $Case --output $check --check-only *> "$check.log"
$checkCode = $LASTEXITCODE
if ($checkCode -ne 0) {
    [pscustomobject]@{case=$Case; check=$checkCode; run=$null; verify=$null; analyzer=$null} |
        ConvertTo-Json | Set-Content "$out.codes.json"
    exit $checkCode
}

& $py examples\webots_demo\tools\run_issue22_scenario.py --scenario examples\webots_demo\scenarios\issue22_city_matrix.json --case $Case --output $out --rendering --batch *> "$out.log"
$runCode = $LASTEXITCODE

& $py examples\webots_demo\tools\verify_issue22_scenario.py --run-dir $out *> "$out.verify.log"
$verifyCode = $LASTEXITCODE

& $py examples\webots_demo\tools\analyze_issue24_offset_trace.py $out --output "$out\issue24_offset_analysis.json" *> "$out.analyzer.log"
$analyzerCode = $LASTEXITCODE

[pscustomobject]@{case=$Case; check=$checkCode; run=$runCode; verify=$verifyCode; analyzer=$analyzerCode} |
    ConvertTo-Json | Set-Content "$out.codes.json"
exit 0
