$ErrorActionPreference = 'Stop'
$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$snapshotRoot = Split-Path -Parent $testRoot
$mockRoot = Join-Path $testRoot 'mocks'
$sourceRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Src'
$includeRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Inc'
$output = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_s_curve_test.exe'

& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mockRoot -I $includeRoot `
  (Join-Path $sourceRoot 'motor_s_curve_test.c') `
  (Join-Path $testRoot 'test_motor_s_curve.c') -o $output
if ($LASTEXITCODE -ne 0) { throw "motor S-curve compilation failed" }
& $output
if ($LASTEXITCODE -ne 0) { throw "motor S-curve test failed" }

$telemetryOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_s_curve_telemetry_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mockRoot -I $includeRoot `
  (Join-Path $sourceRoot 'motor_s_curve_telemetry.c') `
  (Join-Path $testRoot 'test_motor_s_curve_telemetry.c') -o $telemetryOutput
if ($LASTEXITCODE -ne 0) { throw "motor S-curve telemetry compilation failed" }
& $telemetryOutput
if ($LASTEXITCODE -ne 0) { throw "motor S-curve telemetry test failed" }
