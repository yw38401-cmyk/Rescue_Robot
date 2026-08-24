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

$monitor = Join-Path $snapshotRoot 'rdk\vibration_uart_monitor.py'
python3 -m py_compile $monitor
if ($LASTEXITCODE -ne 0) { throw "RDK monitor syntax check failed" }
