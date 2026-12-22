param([switch]$Preflight, [switch]$Headless, [string]$Instruction = '', [switch]$QuitWhenDone, [double]$MaxSeconds = 0, [switch]$ShowCode, [switch]$TraceCode, [string]$CodeVideo = '', [string]$FfmpegExecutable = '')
$ErrorActionPreference = 'Stop'
$settings = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'project_settings.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$pythonBat = Join-Path $settings.isaac_root 'python.bat'
if (-not (Test-Path -LiteralPath $pythonBat -PathType Leaf)) { throw 'Isaac Sim python.bat is missing; edit project_settings.json.' }
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
$env:OPENBLAS_NUM_THREADS = '1'
$arguments = @('-B', '-X', 'utf8', (Join-Path $PSScriptRoot 'run_conveyor.py'))
if ($Preflight) { $arguments += '--preflight' }
if ($Headless) { $arguments += '--headless' }
if ($ShowCode) { $arguments += '--show-code' }
if ($TraceCode) { $arguments += '--trace-code' }
if ($CodeVideo) { $arguments += @('--code-video', $CodeVideo) }
if ($FfmpegExecutable) { $arguments += @('--ffmpeg-executable', $FfmpegExecutable) }
if ($Instruction) { $arguments += @('--instruction', $Instruction) }
if ($QuitWhenDone) { $arguments += '--quit-when-done' }
if ($MaxSeconds -gt 0) { $arguments += @('--max-seconds', $MaxSeconds) }
Push-Location -LiteralPath $settings.isaac_root
try { & $pythonBat @arguments; $factoryExit = $LASTEXITCODE } finally { Pop-Location }
exit $factoryExit
