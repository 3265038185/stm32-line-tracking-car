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
gcc @flags tests/track_replay.c tests/replay_stubs.c User/avoid.c User/sensor.c User/tracklogic.c User/pid.c User/odometry.c -o Objects/route.exe
if ($LASTEXITCODE) {throw 'Route build failed'}
$cases=([regex]::Matches((Get-Content tests/track_replay.c -Raw),'strcmp\(argv\[1\],\s*"([\w-]+)"') | ForEach-Object {$_.Groups[1].Value} | Sort-Object -Unique) + @('video-early','return-test-7','return-test-28','return-test-14','return-test-5','return-test-20','both-wheel-distance')
$cases = @($cases | Sort-Object -Unique)
foreach ($case in $cases) { $o=.\Objects\route.exe $case 2>&1; if ($LASTEXITCODE) {throw "$case $o"} }
Write-Output "PASS OLED + servo + $($cases.Count) route cases"
} finally { Pop-Location }
