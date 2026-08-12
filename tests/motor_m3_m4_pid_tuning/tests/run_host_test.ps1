$ErrorActionPreference = 'Stop'

$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$snapshotRoot = Split-Path -Parent $testRoot
$mockRoot = Join-Path $testRoot 'mocks'
$sourceRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Src'
$includeRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Inc'
$output = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_m3_m4_pid_tuning_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'pid_controller.c') `
    (Join-Path $sourceRoot 'motor_pid_tuning.c') `
    (Join-Path $sourceRoot 'pb3_buzzer.c') `
    (Join-Path $sourceRoot 'motor_pid_remote.c') `
    (Join-Path $testRoot 'test_motor_pid_tuning.c') `
    -o $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor PID host compilation failed with exit code $LASTEXITCODE"
}

& $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor PID host test failed with exit code $LASTEXITCODE"
}

$python = Get-Command python.exe -ErrorAction Stop
& $python.Source -m unittest -v (Join-Path $testRoot 'test_pid_tuner.py')
if ($LASTEXITCODE -ne 0)
{
    throw "RDK PID tuner tests failed with exit code $LASTEXITCODE"
}
