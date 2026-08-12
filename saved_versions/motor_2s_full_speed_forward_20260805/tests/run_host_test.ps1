$ErrorActionPreference = 'Stop'

$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$snapshotRoot = Split-Path -Parent $testRoot
$mockRoot = Join-Path $testRoot 'mocks'
$sourceRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Src'
$includeRoot = Join-Path $snapshotRoot 'stm32_firmware\Core\Inc'
$output = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_2s_full_speed_forward_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'motor_forward_20s_test.c') `
    (Join-Path $testRoot 'test_motor_forward_20s.c') `
    -o $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor_2s_full_speed_forward compilation failed with exit code $LASTEXITCODE"
}

& $output
if ($LASTEXITCODE -ne 0)
{
    throw "motor_2s_full_speed_forward test failed with exit code $LASTEXITCODE"
}

$telemetryOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'motor_2s_telemetry_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'motor_2s_telemetry.c') `
    (Join-Path $testRoot 'test_motor_2s_telemetry.c') `
    -o $telemetryOutput
if ($LASTEXITCODE -ne 0)
{
    throw "motor_2s_telemetry compilation failed with exit code $LASTEXITCODE"
}

& $telemetryOutput
if ($LASTEXITCODE -ne 0)
{
    throw "motor_2s_telemetry test failed with exit code $LASTEXITCODE"
}

python (Join-Path $testRoot 'test_read_motor_telemetry.py')
if ($LASTEXITCODE -ne 0)
{
    throw "RDK telemetry parser test failed with exit code $LASTEXITCODE"
}

$buzzerOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'pb3_buzzer_test.exe'

& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $includeRoot `
    (Join-Path $sourceRoot 'pb3_buzzer.c') `
    (Join-Path $testRoot 'test_pb3_buzzer.c') `
    -o $buzzerOutput
if ($LASTEXITCODE -ne 0)
{
    throw "pb3_buzzer compilation failed with exit code $LASTEXITCODE"
}

& $buzzerOutput
if ($LASTEXITCODE -ne 0)
{
    throw "pb3_buzzer test failed with exit code $LASTEXITCODE"
}
