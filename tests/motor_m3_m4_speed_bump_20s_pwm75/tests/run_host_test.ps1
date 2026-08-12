$ErrorActionPreference = 'Stop'

$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$snapshotRoot = Split-Path -Parent $testRoot
$mockRoot = Join-Path $testRoot 'mocks'
$sourceRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Src'
$includeRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Inc'
$output = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_forward_20s_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'motor_forward_20s_test.c') `
    (Join-Path $sourceRoot 'pb3_buzzer.c') `
    (Join-Path $testRoot 'test_motor_forward_20s.c') `
    -o $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor_forward_20s compilation failed with exit code $LASTEXITCODE"
}

& $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor_forward_20s test failed with exit code $LASTEXITCODE"
}
