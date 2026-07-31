$ErrorActionPreference = 'Stop'

$testRoot = $PSScriptRoot
$rdkRoot = Join-Path $testRoot 'rdk'
$stm32Root = Join-Path $testRoot 'stm32'
$hostRoot = Join-Path $testRoot 'host'
$outputRoot = Join-Path ([System.IO.Path]::GetTempPath()) 'rdk_stm32_uart4_checks'

$python = Get-Command python.exe -ErrorAction Stop
$gcc = Get-Command gcc.exe -ErrorAction Stop
New-Item -ItemType Directory -Path $outputRoot -Force | Out-Null
$env:PYTHONDONTWRITEBYTECODE = '1'

Push-Location $rdkRoot
try
{
    & $python.Source -B -m unittest -v test_link_protocol.py
    if ($LASTEXITCODE -ne 0)
    {
        throw "Python protocol tests failed with exit code $LASTEXITCODE"
    }
}
finally
{
    Pop-Location
}

$cOutput = Join-Path $outputRoot 'uart_link_test_protocol.exe'
& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $stm32Root `
    (Join-Path $stm32Root 'uart_link_test_protocol.c') `
    (Join-Path $hostRoot 'test_uart_link_test_protocol.c') `
    -o $cOutput
if ($LASTEXITCODE -ne 0)
{
    throw "C protocol compilation failed with exit code $LASTEXITCODE"
}

& $cOutput
if ($LASTEXITCODE -ne 0)
{
    throw "C protocol tests failed with exit code $LASTEXITCODE"
}

$moduleOutput = Join-Path $outputRoot 'uart_link_test_module.exe'
$mockRoot = Join-Path $hostRoot 'mocks'
& $gcc.Source `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -pedantic `
    -I $mockRoot `
    -I $stm32Root `
    (Join-Path $stm32Root 'uart_link_test_protocol.c') `
    (Join-Path $stm32Root 'uart_link_test.c') `
    (Join-Path $hostRoot 'test_uart_link_test_module.c') `
    -o $moduleOutput
if ($LASTEXITCODE -ne 0)
{
    throw "UART HAL module compilation failed with exit code $LASTEXITCODE"
}

& $moduleOutput
if ($LASTEXITCODE -ne 0)
{
    throw "UART HAL module tests failed with exit code $LASTEXITCODE"
}

Write-Output 'All RDK-STM32 UART4 host checks passed.'
