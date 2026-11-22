$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$testExe = Join-Path ([IO.Path]::GetTempPath()) ('balancecar-control-' + [guid]::NewGuid().ToString('N') + '.exe')
Push-Location $projectDir
try {
    & gcc -std=c11 -Wall -Wextra -Werror -I tests/stubs -I App tests/test_control.c App/pid.c App/param.c App/balance.c App/photoelectric.c App/line_track.c App/map_track.c -lm -o $testExe
    if ($LASTEXITCODE -ne 0) { throw 'Host compilation failed.' }
    & $testExe
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed.' }
} finally {
    Pop-Location
    if (Test-Path -LiteralPath $testExe) { Remove-Item -LiteralPath $testExe }
}
