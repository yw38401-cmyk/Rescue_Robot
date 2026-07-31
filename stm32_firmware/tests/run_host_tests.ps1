# 电脑端测试入口：
# 1. 使用严格警告选项编译纯逻辑启动门控测试；
# 2. 使用 tests/mocks 中的 HAL 替身编译 robot_app 集成测试；
# 3. 可执行文件只写入系统临时目录，不污染 STM32 工程。

$ErrorActionPreference = 'Stop'

$gcc = Get-Command gcc.exe -ErrorAction Stop
$testRoot = $PSScriptRoot
$firmwareRoot = Split-Path -Parent $testRoot
$includeRoot = Join-Path $firmwareRoot 'Core\Inc'
$sourceRoot = Join-Path $firmwareRoot 'Core\Src'
$mockRoot = Join-Path $testRoot 'mocks'
$outputRoot = Join-Path ([System.IO.Path]::GetTempPath()) 'rescue_robot_host_tests'

New-Item -ItemType Directory -Path $outputRoot -Force | Out-Null

function Invoke-C11Test
{
    param(
        [Parameter(Mandatory = $true)]
        [string]$Name,
        [Parameter(Mandatory = $true)]
        [string[]]$Sources,
        [Parameter(Mandatory = $true)]
        [string[]]$IncludePaths
    )

    # 每个测试生成独立临时可执行文件，编译失败或断言失败立即停止。
    $output = Join-Path $outputRoot ($Name + '.exe')
    $arguments = @(
        '-std=c11',
        '-Wall',
        '-Wextra',
        '-Werror',
        '-pedantic'
    )

    # 按调用方给出的顺序添加包含目录，HAL 集成测试让 mocks 优先。
    foreach ($includePath in $IncludePaths)
    {
        $arguments += @('-I', $includePath)
    }

    $arguments += $Sources
    $arguments += @('-o', $output)

    & $gcc.Source @arguments
    if ($LASTEXITCODE -ne 0)
    {
        throw "$Name compilation failed with exit code $LASTEXITCODE"
    }

    & $output
    if ($LASTEXITCODE -ne 0)
    {
        throw "$Name failed with exit code $LASTEXITCODE"
    }
}

Invoke-C11Test `
    -Name 'robot_start_gate' `
    -Sources @(
        (Join-Path $sourceRoot 'robot_start_gate.c'),
        (Join-Path $testRoot 'test_robot_start_gate.c')
    ) `
    -IncludePaths @($includeRoot)

Invoke-C11Test `
    -Name 'robot_app_host' `
    -Sources @(
        (Join-Path $sourceRoot 'robot_start_gate.c'),
        (Join-Path $sourceRoot 'robot_app.c'),
        (Join-Path $testRoot 'test_robot_app.c')
    ) `
    -IncludePaths @($mockRoot, $includeRoot)

Write-Output 'All STM32 host tests passed.'
