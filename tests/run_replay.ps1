param([switch]$Full, [switch]$RequireMinute, [int]$ExtraSeed = -1, [int]$ShortSeed = -1)
# The normal low-speed suite checks smoothness and completion. Timing is still recorded.
if ($RequireMinute -or $ExtraSeed -ge 0 -or $ShortSeed -ge 0) { $Full = $true }
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
New-Item -ItemType Directory -Force Objects | Out-Null
$flags=@('-w','-DSTM32F10X_MD','-DUSE_STDPERIPH_DRIVER','-IStart','-ILibrary','-IUser','-ISystem','-IHardware','-ffunction-sections','-fdata-sections','-Wl,--gc-sections')
gcc @flags -O2 -flto tests/oled_replay.c -o Objects/oled_test.exe
if ($LASTEXITCODE) { throw 'OLED build failed' }
.\Objects\oled_test.exe
if ($LASTEXITCODE) { throw 'OLED replay failed' }
gcc @flags -O2 -flto tests/servo_sweep_replay.c -o Objects/sweep.exe
if ($LASTEXITCODE) { throw 'Servo build failed' }
.\Objects\sweep.exe
if ($LASTEXITCODE) { throw 'Servo replay failed' }
gcc @flags tests/pace_replay.c User/pace.c -o Objects/pace_unit.exe
if ($LASTEXITCODE) { throw 'Speed calibration build failed' }
.\Objects\pace_unit.exe
if ($LASTEXITCODE) { throw 'Speed calibration regression' }
$common = @('tests/replay_stubs.c','User/avoid.c','User/sensor.c','User/tracklogic.c','User/pace.c','User/pid.c','User/odometry.c')
gcc @flags tests/track_replay.c @common -o Objects/route.exe
if ($LASTEXITCODE) {throw 'Route build failed'}
$cases=([regex]::Matches((Get-Content tests/track_replay.c -Raw),'strcmp\(argv\[1\],\s*"([\w-]+)"') | ForEach-Object {$_.Groups[1].Value} | Sort-Object -Unique) + @('video-early','return-test-7','return-test-28','return-test-14','return-test-5','return-test-20','both-wheel-distance')
$cases = @($cases | Sort-Object -Unique)
foreach ($case in $cases) {
    # Keep native assertion details and the failing scenario visible in Windows PowerShell.
    & .\Objects\route.exe $case | Out-Null
    if ($LASTEXITCODE) { throw "Route replay failed in $case (exit $LASTEXITCODE)" }
}
Write-Output "PASS OLED + servo + $($cases.Count) route cases"
if ($Full) {
    gcc @flags tests/lap_replay.c @common -o Objects/lap.exe
    if ($LASTEXITCODE) { throw 'Lap simulation build failed' }
    gcc @flags tests/bend_replay.c @common -o Objects/bend.exe
    if ($LASTEXITCODE) { throw 'Bend simulation build failed' }
    gcc @flags -O2 -flto tests/tangent_replay.c @common -o Objects/tangent.exe
    if ($LASTEXITCODE) { throw 'Roundabout geometry build failed' }
    gcc @flags -O2 -flto -DREPLAY_SERVO tests/lap_replay.c @common -o Objects/servo_lap.exe
    if ($LASTEXITCODE) { throw 'Combined servo and encoder build failed' }
    $matrixOptions = @()
    if ($RequireMinute) { $matrixOptions += '--require-minute' }
    if ($ExtraSeed -ge 0) { $matrixOptions += @('--extra-seed', $ExtraSeed) }
    if ($ShortSeed -ge 0) { $matrixOptions += @('--short-seed', $ShortSeed) }
    python -X utf8 tests/speed_matrix.py @matrixOptions
    if ($LASTEXITCODE) { throw 'Motion simulation failed. Inspect Objects/pace_results.csv' }
}
} finally { Pop-Location }
