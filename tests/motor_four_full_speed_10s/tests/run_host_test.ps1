$ErrorActionPreference = 'Stop'
$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$snapshotRoot = Split-Path -Parent $testRoot
$mockRoot = Join-Path $testRoot 'mocks'
$sourceRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Src'
$includeRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Inc'
$output = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_four_test.exe'

& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mockRoot -I $includeRoot `
  (Join-Path $sourceRoot 'motor_four_wheel_test.c') `
  (Join-Path $testRoot 'test_motor_four.c') -o $output
if ($LASTEXITCODE -ne 0) { throw "motor four compilation failed" }
& $output
if ($LASTEXITCODE -ne 0) { throw "motor pair test failed" }

$telemetryOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_four_telemetry_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mockRoot -I $includeRoot `
  (Join-Path $sourceRoot 'motor_four_wheel_telemetry.c') `
  (Join-Path $testRoot 'test_motor_four_telemetry.c') -o $telemetryOutput
if ($LASTEXITCODE -ne 0) { throw "motor pair telemetry compilation failed" }
& $telemetryOutput
if ($LASTEXITCODE -ne 0) { throw "motor pair telemetry test failed" }

$batteryOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_four_full_speed_10s_battery_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DBATTERY_LOW_VOLTAGE_HOST_TEST=1' `
  -I $includeRoot `
  (Join-Path $sourceRoot 'battery_low_voltage.c') `
  (Join-Path $testRoot 'test_battery_low_voltage.c') -o $batteryOutput
if ($LASTEXITCODE -ne 0) { throw "battery low-voltage compilation failed" }
& $batteryOutput
if ($LASTEXITCODE -ne 0) { throw "battery low-voltage test failed" }
