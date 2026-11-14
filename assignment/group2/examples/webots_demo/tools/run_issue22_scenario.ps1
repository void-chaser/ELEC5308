param(
    [Parameter(Mandatory = $true)][string]$Scenario,
    [Parameter(Mandatory = $true)][string]$Case,
    [Parameter(Mandatory = $true)][string]$Output,
    [string]$RunnerPython = '',
    [string]$ControllerPython = '',
    [bool]$Rendering = $true,
    [ValidateSet('fast', 'realtime')][string]$Mode = 'fast',
    [bool]$Batch = $true,
    [switch]$CheckOnly
)

$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path
$runner = Join-Path $PSScriptRoot 'run_issue22_scenario.py'

# Interpreter resolution order: explicit parameter, GROUP2_PYTHON, the active
# Conda environment, then python on PATH. No workstation-specific default is
# committed, so the shared runner works on any machine that provides one.
function Resolve-PythonInterpreter {
    param(
        [string]$Requested,
        [string]$Purpose
    )

    if (-not [string]::IsNullOrWhiteSpace($Requested)) {
        if (-not (Test-Path -LiteralPath $Requested -PathType Leaf)) {
            throw "$Purpose Python interpreter not found: '$Requested'."
        }
        return (Resolve-Path -LiteralPath $Requested).Path
    }
    if (-not [string]::IsNullOrWhiteSpace($env:GROUP2_PYTHON)) {
        if (-not (Test-Path -LiteralPath $env:GROUP2_PYTHON -PathType Leaf)) {
            throw "$Purpose Python interpreter from GROUP2_PYTHON not found: '$env:GROUP2_PYTHON'."
        }
        return (Resolve-Path -LiteralPath $env:GROUP2_PYTHON).Path
    }
    if (-not [string]::IsNullOrWhiteSpace($env:CONDA_PREFIX)) {
        $condaPython = Join-Path $env:CONDA_PREFIX 'python.exe'
        if (Test-Path -LiteralPath $condaPython -PathType Leaf) {
            return (Resolve-Path -LiteralPath $condaPython).Path
        }
    }
    $onPath = Get-Command python -CommandType Application -ErrorAction SilentlyContinue |
        Select-Object -First 1
    if ($null -ne $onPath) {
        return $onPath.Source
    }
    throw ("No $Purpose Python interpreter found. Pass the path explicitly, or set " +
        'GROUP2_PYTHON, or activate the Conda environment, or add python to PATH.')
}

$RunnerPython = Resolve-PythonInterpreter -Requested $RunnerPython -Purpose 'Runner'
if ([string]::IsNullOrWhiteSpace($ControllerPython)) {
    # The controller runs inside Webots with the same environment by default.
    $ControllerPython = $RunnerPython
}
else {
    $ControllerPython = Resolve-PythonInterpreter -Requested $ControllerPython -Purpose 'Controller'
}

$arguments = @($runner, '--scenario', $Scenario, '--case', $Case, '--output', $Output,
    '--controller-python', $ControllerPython, '--mode', $Mode)
if ($Batch) {
    $arguments += '--batch'
}
else {
    $arguments += '--no-batch'
}
if ($Rendering) {
    $arguments += '--rendering'
}
else {
    $arguments += '--no-rendering'
}
if ($CheckOnly) {
    $arguments += '--check-only'
}
Push-Location $repoRoot
try {
    & $RunnerPython @arguments
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}
