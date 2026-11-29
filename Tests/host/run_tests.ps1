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
$sh2Output = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-sh2-timeout-tests.exe'
$bnoCevaOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-bno-ceva-tests.exe'
$samplePathOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-sample-path-tests.exe'
$canardOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-canard-tests.exe'
$canardFusionOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-canard-fusion-tests.exe'
$flightOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-flight-tests.exe'
$flightEstimatorOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-flight-estimator-tests.exe'
$finControlOutput = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas-host-fin-control-tests.exe'

$sources = @(
    'Tests/host/test_protocols.c',
    'Tests/host/test_hal_stubs.c',
    'Tests/host/test_bno085_sh2_stubs.c',
    'App/drivers/sensors/atlas_adxl375.c',
    'App/drivers/peripherals/atlas_ble.c',
    'App/drivers/sensors/atlas_bno085.c',
    'App/common/atlas_clock_map.c',
    'App/drivers/peripherals/atlas_buzzer.c',
    'App/drivers/sensors/atlas_gnss.c',
    'App/drivers/peripherals/atlas_led.c',
    'App/drivers/sensors/atlas_lsm6dsv16b.c',
    'App/drivers/sensors/atlas_mmc5983ma.c',
    'App/drivers/sensors/atlas_ms5611.c',
    'App/drivers/peripherals/atlas_rfd900x.c',
    'App/platform/atlas_rtos_policy.c',
    'App/drivers/transport/atlas_spi_device.c',
    'App/common/atlas_status.c',
    'App/common/atlas_time.c',
    'App/drivers/transport/atlas_uart_transport.c'
) | ForEach-Object { Join-Path $repoRoot $_ }

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'Tests/host/mocks') `
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    -I (Join-Path $repoRoot 'ThirdParty/CEVA/sh2') `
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
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    -I (Join-Path $repoRoot 'ThirdParty/CEVA/sh2') `
    (Join-Path $repoRoot 'Tests/host/test_bno085_ceva.c') `
    (Join-Path $repoRoot 'Tests/host/test_hal_stubs.c') `
    (Join-Path $repoRoot 'App/drivers/sensors/atlas_bno085.c') `
    (Join-Path $repoRoot 'App/common/atlas_time.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/sh2.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/sh2_SensorValue.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/sh2_util.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/shtp.c') -o $bnoCevaOutput
if ($LASTEXITCODE -ne 0) {
    throw "Atlas/CEVA integration test compilation failed with exit code $LASTEXITCODE."
}

& $bnoCevaOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'Tests/host/mocks') `
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') `
    (Join-Path $repoRoot 'Tests/host/test_sample_path.c') `
    (Join-Path $repoRoot 'Tests/host/test_hal_stubs.c') `
    (Join-Path $repoRoot 'App/common/atlas_clock_map.c') `
    (Join-Path $repoRoot 'App/drivers/sensors/atlas_lsm6dsv16b.c') `
    (Join-Path $repoRoot 'App/drivers/sensors/atlas_mmc5983ma.c') `
    (Join-Path $repoRoot 'App/drivers/sensors/atlas_ms5611.c') `
    (Join-Path $repoRoot 'App/common/atlas_sample_ring.c') `
    (Join-Path $repoRoot 'App/drivers/transport/atlas_spi_device.c') `
    (Join-Path $repoRoot 'App/common/atlas_status.c') `
    (Join-Path $repoRoot 'App/common/atlas_time.c') -lm -o $samplePathOutput
if ($LASTEXITCODE -ne 0) {
    throw "Sample-path test compilation failed with exit code $LASTEXITCODE."
}

& $samplePathOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') `
    (Join-Path $repoRoot 'Tests/host/test_canard.c') `
    (Join-Path $repoRoot 'App/flight/atlas_canard.c') -lm -o $canardOutput
if ($LASTEXITCODE -ne 0) {
    throw "Canard test compilation failed with exit code $LASTEXITCODE."
}

& $canardOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') `
    -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    (Join-Path $repoRoot 'Tests/host/test_canard_fusion.c') `
    (Join-Path $repoRoot 'App/flight/atlas_canard_fusion.c') `
    (Join-Path $repoRoot 'App/flight/atlas_canard.c') `
    (Join-Path $repoRoot 'App/bench/atlas_stabilization.c') `
    (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion/FusionAhrs.c') -lm -o $canardFusionOutput
if ($LASTEXITCODE -ne 0) {
    throw "Canard Fusion chain test compilation failed with exit code $LASTEXITCODE."
}

& $canardFusionOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') `
    (Join-Path $repoRoot 'Tests/host/test_flight.c') `
    (Join-Path $repoRoot 'App/flight/atlas_flight.c') -lm -o $flightOutput
if ($LASTEXITCODE -ne 0) {
    throw "Flight state machine test compilation failed with exit code $LASTEXITCODE."
}

& $flightOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/common') -I (Join-Path $repoRoot 'App/drivers/transport') -I (Join-Path $repoRoot 'App/drivers/sensors') -I (Join-Path $repoRoot 'App/drivers/peripherals') -I (Join-Path $repoRoot 'App/platform') -I (Join-Path $repoRoot 'App/link') -I (Join-Path $repoRoot 'App/flight') -I (Join-Path $repoRoot 'App/bench') `
    -I (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion') `
    (Join-Path $repoRoot 'Tests/host/test_flight_estimator.c') `
    (Join-Path $repoRoot 'App/flight/atlas_flight_estimator.c') `
    (Join-Path $repoRoot 'ThirdParty/Fusion/Fusion/FusionAhrs.c') -lm -o $flightEstimatorOutput
if ($LASTEXITCODE -ne 0) {
    throw "Flight estimator test compilation failed with exit code $LASTEXITCODE."
}

& $flightEstimatorOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'App/control') `
    (Join-Path $repoRoot 'Tests/host/test_fin_control.c') `
    (Join-Path $repoRoot 'Tests/host/test_ekf.c') `
    (Join-Path $repoRoot 'Tests/host/sim_rocket.c') `
    (Join-Path $repoRoot 'App/control/atlas_fin_control.c') `
    (Join-Path $repoRoot 'App/control/atlas_attitude_controller.c') `
    (Join-Path $repoRoot 'App/control/atlas_ekf.c') -lm -o $finControlOutput
if ($LASTEXITCODE -ne 0) {
    throw "Fin control test compilation failed with exit code $LASTEXITCODE."
}

& $finControlOutput
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& gcc -std=c11 -Wall -Wextra -Werror `
    -I (Join-Path $repoRoot 'ThirdParty/CEVA/sh2') `
    (Join-Path $repoRoot 'Tests/host/test_sh2_timeout.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/sh2.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/sh2_util.c') `
    (Join-Path $repoRoot 'ThirdParty/CEVA/sh2/shtp.c') -o $sh2Output
if ($LASTEXITCODE -ne 0) {
    throw "CEVA timeout test compilation failed with exit code $LASTEXITCODE."
}

& $sh2Output
exit $LASTEXITCODE
