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

$sweepOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_four_pwm_sweep_65mm_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -DMOTOR_FOUR_PWM_SWEEP_65MM=1 `
  -I $mockRoot -I $includeRoot `
  (Join-Path $sourceRoot 'motor_four_wheel_test.c') `
  (Join-Path $testRoot 'test_motor_four_pwm_sweep_65mm.c') -o $sweepOutput
if ($LASTEXITCODE -ne 0) { throw "65 mm PWM sweep compilation failed" }
& $sweepOutput
if ($LASTEXITCODE -ne 0) { throw "65 mm PWM sweep test failed" }

$sweepTelemetryOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_four_pwm_sweep_65mm_telemetry_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -DMOTOR_FOUR_PWM_SWEEP_65MM=1 `
  -I $mockRoot -I $includeRoot `
  (Join-Path $sourceRoot 'motor_four_wheel_telemetry.c') `
  (Join-Path $testRoot 'test_motor_four_telemetry.c') -o $sweepTelemetryOutput
if ($LASTEXITCODE -ne 0) { throw "65 mm PWM sweep telemetry compilation failed" }
& $sweepTelemetryOutput
if ($LASTEXITCODE -ne 0) { throw "65 mm PWM sweep telemetry test failed" }
