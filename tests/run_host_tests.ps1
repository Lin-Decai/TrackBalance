$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$testExe = Join-Path ([IO.Path]::GetTempPath()) ('balancecar-control-' + [guid]::NewGuid().ToString('N') + '.exe')
Push-Location $projectDir
try {
    $includeDirs = @(
        'App/config', 'App/control', 'App/drivers', 'App/communication',
        'App/parameters', 'App/storage', 'App/tracking/line',
        'App/tracking/map', 'App/tracking/map/data',
        'App/tracking/segmented', 'App/tracking/segmented/data'
    )
    $gccArgs = @('-std=c11', '-Wall', '-Wextra', '-Werror', '-I', 'tests/stubs')
    foreach ($dir in $includeDirs) { $gccArgs += @('-I', $dir) }
    $gccArgs += @(
        'tests/test_control.c',
        'App/control/pid.c', 'App/parameters/param.c',
        'App/control/balance.c', 'App/drivers/photoelectric.c',
        'App/tracking/line/line_track.c', 'App/tracking/map/map_track.c',
        'App/tracking/segmented/segmented_track.c',
        'App/communication/telemetry_format.c', '-lm', '-o', $testExe
    )
    & gcc @gccArgs
    if ($LASTEXITCODE -ne 0) { throw 'Host compilation failed.' }
    & $testExe
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed.' }
} finally {
    Pop-Location
    if (Test-Path -LiteralPath $testExe) { Remove-Item -LiteralPath $testExe }
}
