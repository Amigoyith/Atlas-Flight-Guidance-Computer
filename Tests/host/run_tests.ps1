<#
.SYNOPSIS
Builds and runs deterministic Atlas host protocol tests.

.DESCRIPTION
Major functions:
- Resolve a host GCC compiler.
- Compile project-owned protocol/math sources against the minimal HAL mock.
- Run the resulting temporary executable and propagate its exit code.
#>

$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-protocol-tests.exe'
$samplePathOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-sample-path-tests.exe'
$canardOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-canard-tests.exe'
$canardFusionOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-canard-fusion-tests.exe'

$sources = @(
    'Tests/host/test_protocols.c',
    'Tests/host/test_hal_stubs.c',
    'App/Src/atlas_adxl375.c',
    'App/Src/atlas_ble.c',
    'App/Src/atlas_clock_map.c',
    'App/Src/atlas_buzzer.c',
    'App/Src/atlas_gnss.c',
    'App/Src/atlas_led.c',
    'App/Src/atlas_lsm6dsv16b.c',
    'App/Src/atlas_mmc5983ma.c',
    'App/Src/atlas_ms5611.c',
    'App/Src/atlas_rfd900x.c',
    'App/Src/atlas_rtos_policy.c',
    'App/Src/atlas_spi_device.c',
    'App/Src/atlas_status.c',
    'App/Src/atlas_time.c',
    'App/Src/atlas_uart_transport.c'
) | ForEach-Object { Join-Path $repoRoot $_ }

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'Tests/host/mocks') `
    -I (Join-Path $repoRoot 'App/Inc') -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    @sources -o $testOutput
if ($LASTEXITCODE -ne 0) {
    throw "Host test compilation failed with exit code $LASTEXITCODE."
}

& $testOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'Tests/host/mocks') `
    -I (Join-Path $repoRoot 'App/Inc') `
    (Join-Path $repoRoot 'Tests/host/test_sample_path.c') `
    (Join-Path $repoRoot 'Tests/host/test_hal_stubs.c') `
    (Join-Path $repoRoot 'App/Src/atlas_clock_map.c') `
    (Join-Path $repoRoot 'App/Src/atlas_lsm6dsv16b.c') `
    (Join-Path $repoRoot 'App/Src/atlas_mmc5983ma.c') `
    (Join-Path $repoRoot 'App/Src/atlas_ms5611.c') `
    (Join-Path $repoRoot 'App/Src/atlas_sample_ring.c') `
    (Join-Path $repoRoot 'App/Src/atlas_spi_device.c') `
    (Join-Path $repoRoot 'App/Src/atlas_status.c') `
    (Join-Path $repoRoot 'App/Src/atlas_time.c') -lm -o $samplePathOutput
if ($LASTEXITCODE -ne 0) {
    throw "Sample-path test compilation failed with exit code $LASTEXITCODE."
}

& $samplePathOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/Inc') `
    (Join-Path $repoRoot 'Tests/host/test_canard.c') `
    (Join-Path $repoRoot 'App/Src/atlas_canard.c') -lm -o $canardOutput
if ($LASTEXITCODE -ne 0) {
    throw "Canard test compilation failed with exit code $LASTEXITCODE."
}

& $canardOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/Inc') `
    -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    (Join-Path $repoRoot 'Tests/host/test_canard_fusion.c') `
    (Join-Path $repoRoot 'App/Src/atlas_canard_fusion.c') `
    (Join-Path $repoRoot 'App/Src/atlas_canard.c') `
    (Join-Path $repoRoot 'App/Src/atlas_stabilization.c') `
    (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion/FusionAhrs.c') -lm -o $canardFusionOutput
if ($LASTEXITCODE -ne 0) {
    throw "Canard Fusion chain test compilation failed with exit code $LASTEXITCODE."
}

& $canardFusionOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$navigationOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas_test_navigation'
& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/Inc') `
    -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    (Join-Path $repoRoot 'Tests/host/test_navigation.c') `
    (Join-Path $repoRoot 'App/Src/atlas_navigation.c') `
    (Join-Path $repoRoot 'App/Src/atlas_canard_fusion.c') `
    (Join-Path $repoRoot 'App/Src/atlas_canard.c') `
    (Join-Path $repoRoot 'App/Src/atlas_stabilization.c') `
    (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion/FusionAhrs.c') -lm -o $navigationOutput
if ($LASTEXITCODE -ne 0) {
    throw "Navigation test compilation failed with exit code $LASTEXITCODE."
}

& $navigationOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$verticalOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas_test_vertical_filter'
& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/Inc') `
    (Join-Path $repoRoot 'Tests/host/test_vertical_filter.c') `
    (Join-Path $repoRoot 'App/Src/atlas_vertical_filter.c') -lm -o $verticalOutput
if ($LASTEXITCODE -ne 0) {
    throw "Vertical filter test compilation failed with exit code $LASTEXITCODE."
}

& $verticalOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$estimatorOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas_test_estimator'
& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/Inc') `
    -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    (Join-Path $repoRoot 'Tests/host/test_estimator.c') `
    (Join-Path $repoRoot 'App/Src/atlas_estimator.c') `
    (Join-Path $repoRoot 'App/Src/atlas_vertical_filter.c') `
    (Join-Path $repoRoot 'App/Src/atlas_navigation.c') `
    (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion/FusionAhrs.c') -lm -o $estimatorOutput
if ($LASTEXITCODE -ne 0) {
    throw "Estimator test compilation failed with exit code $LASTEXITCODE."
}

& $estimatorOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

