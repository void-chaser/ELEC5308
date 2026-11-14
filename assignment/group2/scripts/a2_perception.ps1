param(
    [ValidateSet("check", "gtsrb", "preview", "replay", "scenarios", "train")]
    [string]$Action = "check",
    [string]$Image = "test_city.jpg",
    [string]$Video,
    [string]$Manifest,
    [string]$Output,
    [int]$ImageSize = 1280,
    [double]$Confidence = 0.30,
    [int]$MaxFrames = 0,
    [switch]$SaveFrames,
    [string]$Model = "yolo26n.pt",
    [ValidateSet("colour", "hybrid", "yolo")][string]$SignSource = "hybrid",
    [string]$ClassMap,
    [string]$Data,
    [int]$Epochs = 50,
    [string]$Device = "cpu"
)
$ErrorActionPreference = "Stop"
$repoRoot = Split-Path $PSScriptRoot -Parent
$previousPath = $env:PYTHONPATH
$previousYolo = $env:YOLO_CONFIG_DIR
$oldLocation = Get-Location
try {
    Set-Location -LiteralPath $repoRoot
    $env:PYTHONPATH = "$repoRoot\src;$repoRoot\.venv\Lib\site-packages;$previousPath"
    $env:YOLO_CONFIG_DIR = Join-Path $repoRoot "artifacts\a2\ultralytics-config"
    New-Item -ItemType Directory -Path $env:YOLO_CONFIG_DIR -Force | Out-Null
    $candidates = @(
        (Join-Path $repoRoot ".venv\Scripts\python.exe"),
        (Join-Path $env:USERPROFILE ".cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe")
    )
    $systemPython = Get-Command python -ErrorAction SilentlyContinue
    if ($systemPython) { $candidates += $systemPython.Source }
    $pythonPath = $null
    foreach ($candidate in $candidates) {
        if (Test-Path -LiteralPath $candidate) {
            & $candidate -c "import cv2, numpy, torch, pytest" 2>$null | Out-Null
            if ($LASTEXITCODE -eq 0) { $pythonPath = $candidate; break }
        }
    }
    if (-not $pythonPath) {
        throw "No working Python with project dependencies. Install Python 3.12 and the project's dev,ml extras."
    }
    if (-not $Output) { $Output = Join-Path $repoRoot "artifacts\a2\$Action" }
    switch ($Action) {
        "check" {
            $ruffPath = Join-Path $repoRoot ".venv\Scripts\ruff.exe"
            if (Test-Path -LiteralPath $ruffPath) {
                & $ruffPath check --no-cache .
            } else { & $pythonPath -m ruff check --no-cache . }
            if ($LASTEXITCODE -ne 0) { throw "Ruff failed" }
            & $pythonPath -m pytest -q -p no:cacheprovider
        }
        "gtsrb" {
            & $pythonPath scripts/evaluate_traffic_sign_mvp.py --output (Join-Path $Output "report.json")
        }
        "scenarios" {
            & $pythonPath scripts/validate_a2_scenarios.py --output (Join-Path $Output "report.json")
        }
        "train" {
            if (-not $Data) { throw "Provide -Data with a local labelled YOLO dataset YAML" }
            & $pythonPath scripts/train_unified_detector.py --data $Data --model $Model --epochs $Epochs --image-size $ImageSize --device $Device --output $Output
        }
        "preview" {
            $previewArgs = @("scripts/run_a2_perception.py", "--image", $Image, "--output", $Output, "--save-frames", "--image-size", $ImageSize, "--confidence", $Confidence, "--model", $Model, "--sign-source", $SignSource)
            if ($ClassMap) { $previewArgs += @("--class-map", $ClassMap) }
            & $pythonPath @previewArgs
        }
        "replay" {
            if ((-not $Video) -eq (-not $Manifest)) { throw "Provide exactly one of -Video or -Manifest" }
            $replayArgs = @("scripts/run_a2_perception.py", "--output", $Output, "--image-size", $ImageSize, "--confidence", $Confidence, "--max-frames", $MaxFrames, "--model", $Model, "--sign-source", $SignSource)
            if ($Video) { $replayArgs += @("--video", $Video) }
            if ($Manifest) { $replayArgs += @("--manifest", $Manifest) }
            if ($ClassMap) { $replayArgs += @("--class-map", $ClassMap) }
            if ($SaveFrames) { $replayArgs += "--save-frames" }
            & $pythonPath @replayArgs
        }
    }
    if ($LASTEXITCODE -ne 0) { throw "Perception command failed" }
} finally {
    $env:PYTHONPATH = $previousPath
    $env:YOLO_CONFIG_DIR = $previousYolo
    Set-Location -LiteralPath $oldLocation.Path
}
