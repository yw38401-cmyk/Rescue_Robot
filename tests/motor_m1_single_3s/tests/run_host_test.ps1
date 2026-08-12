$ErrorActionPreference = 'Stop'

$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$snapshotRoot = Split-Path -Parent $testRoot
$mockRoot = Join-Path $testRoot 'mocks'
$sourceRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Src'
$includeRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Inc'
$output = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_m1_single_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'motor_m1_single_test.c') `
    (Join-Path $testRoot 'test_motor_m1_single.c') `
    -o $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor_m1_single compilation failed with exit code $LASTEXITCODE"
}

& $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor_m1_single test failed with exit code $LASTEXITCODE"
}

$telemetryOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_m1_telemetry_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'motor_m1_telemetry.c') `
    (Join-Path $testRoot 'test_motor_m1_telemetry.c') `
    -o $telemetryOutput
if ($LASTEXITCODE -ne 0)
{
    throw "motor_m1_telemetry compilation failed with exit code $LASTEXITCODE"
}

& $telemetryOutput
if ($LASTEXITCODE -ne 0)
{
    throw "motor_m1_telemetry test failed with exit code $LASTEXITCODE"
}
