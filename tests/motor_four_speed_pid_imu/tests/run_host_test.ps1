$ErrorActionPreference = 'Stop'
$gcc = Get-Command gcc.exe -ErrorAction Stop
$root = Split-Path -Parent $PSScriptRoot
$projectRoot = Split-Path -Parent (Split-Path -Parent $root)
$mock = Join-Path $PSScriptRoot 'mocks'
$inc = Join-Path $root 'stm32_firmware\Core\Inc'
$src = Join-Path $root 'stm32_firmware\Core\Src'

$processedYaw = Join-Path ([System.IO.Path]::GetTempPath()) 'processed_imu_yaw_c_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $inc `
  (Join-Path $src 'processed_imu_yaw.c') `
  (Join-Path $PSScriptRoot 'test_processed_imu_yaw_c.c') -o $processedYaw
if ($LASTEXITCODE -ne 0) { throw 'processed IMU yaw C compilation failed' }
& $processedYaw
if ($LASTEXITCODE -ne 0) { throw 'processed IMU yaw C tests failed' }

$buzzerPatterns = Join-Path ([System.IO.Path]::GetTempPath()) 'buzzer_patterns_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mock -I $inc `
  (Join-Path $src 'buzzer_test.c') `
  (Join-Path $PSScriptRoot 'test_buzzer_patterns.c') -o $buzzerPatterns
if ($LASTEXITCODE -ne 0) { throw 'buzzer pattern compilation failed' }
& $buzzerPatterns
if ($LASTEXITCODE -ne 0) { throw 'buzzer pattern tests failed' }

$rdkV1 = Join-Path ([System.IO.Path]::GetTempPath()) 'rdk_v1_active_link_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mock -I $inc `
  (Join-Path $src 'rdk_v1_active_link.c') `
  (Join-Path $PSScriptRoot 'test_rdk_v1_active_link.c') -o $rdkV1
if ($LASTEXITCODE -ne 0) { throw 'RDK V1 active link compilation failed' }
& $rdkV1
if ($LASTEXITCODE -ne 0) { throw 'RDK V1 active link tests failed' }

$rdkMotor = Join-Path ([System.IO.Path]::GetTempPath()) 'rdk_active_motor_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_RDK_ACTIVE_VARIANT=1' `
  '-DSPEED_PID_REMOTE_AUTO_ARM_VARIANT=1' `
  '-DSPEED_PID_CONTINUOUS_REMOTE_VARIANT=1' `
  '-DSPEED_PID_IMU_RAW_LATERAL_TELEMETRY_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' '-DSPEED_PID_YAW_RATE_VARIANT=1' `
  '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' '-DSPEED_PID_TARGET_COUNTS=0.0f' `
  '-DSPEED_PID_TARGET_X100=0' '-DSPEED_PID_KI=4.0f' `
  '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=190000U' '-DSPEED_PID_MODE_ID=72' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_KI_X100=100' '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=22.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'processed_imu_yaw.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_rdk_active_motor.c') -o $rdkMotor
if ($LASTEXITCODE -ne 0) { throw 'RDK active motor compilation failed' }
& $rdkMotor
if ($LASTEXITCODE -ne 0) { throw 'RDK active motor tests failed' }

$sideslip = Join-Path ([System.IO.Path]::GetTempPath()) 'imu_sideslip_observer_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $inc `
  (Join-Path $src 'imu_sideslip_observer.c') `
  (Join-Path $PSScriptRoot 'test_imu_sideslip_observer.c') -o $sideslip
if ($LASTEXITCODE -ne 0) { throw 'IMU sideslip observer compilation failed' }
& $sideslip
if ($LASTEXITCODE -ne 0) { throw 'IMU sideslip observer tests failed' }

$motor = Join-Path ([System.IO.Path]::GetTempPath()) 'speed_pid_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $motor
if ($LASTEXITCODE -ne 0) { throw 'speed PID compilation failed' }
& $motor
if ($LASTEXITCODE -ne 0) { throw 'speed PID tests failed' }

$feedforwardModel = Join-Path ([System.IO.Path]::GetTempPath()) 'pwm_feedforward_model_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $inc `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $PSScriptRoot 'test_pwm_feedforward_model.c') -o $feedforwardModel
if ($LASTEXITCODE -ne 0) { throw 'PWM feedforward model compilation failed' }
& $feedforwardModel
if ($LASTEXITCODE -ne 0) { throw 'PWM feedforward model tests failed' }

$feedforwardValidation = Join-Path ([System.IO.Path]::GetTempPath()) 'feedforward_validation_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_FEEDFORWARD_VALIDATION_VARIANT=1' `
  '-DSPEED_PID_RUN_MS=11000U' '-DSPEED_PID_MODE_ID=41' `
  '-DSPEED_PID_KP=0.0f' '-DSPEED_PID_KP_X100=0' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $feedforwardValidation
if ($LASTEXITCODE -ne 0) { throw 'feedforward validation compilation failed' }
& $feedforwardValidation
if ($LASTEXITCODE -ne 0) { throw 'feedforward validation tests failed' }

$feedforwardPiValidation = Join-Path ([System.IO.Path]::GetTempPath()) 'feedforward_pi_validation_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_FEEDFORWARD_VALIDATION_VARIANT=1' `
  '-DSPEED_PID_FEEDFORWARD_PI_VARIANT=1' `
  '-DSPEED_PID_RUN_MS=16000U' '-DSPEED_PID_MODE_ID=42' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $feedforwardPiValidation
if ($LASTEXITCODE -ne 0) { throw 'feedforward plus PI validation compilation failed' }
& $feedforwardPiValidation
if ($LASTEXITCODE -ne 0) { throw 'feedforward plus PI validation tests failed' }

$hybridSpeedValidation = Join-Path ([System.IO.Path]::GetTempPath()) 'hybrid_speed_validation_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_FEEDFORWARD_VALIDATION_VARIANT=1' `
  '-DSPEED_PID_FEEDFORWARD_PI_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_RUN_MS=23000U' '-DSPEED_PID_MODE_ID=43' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $hybridSpeedValidation
if ($LASTEXITCODE -ne 0) { throw 'hybrid speed validation compilation failed' }
& $hybridSpeedValidation
if ($LASTEXITCODE -ne 0) { throw 'hybrid speed validation tests failed' }

$hybridSafeValidation = Join-Path ([System.IO.Path]::GetTempPath()) 'hybrid_safe_validation_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_FEEDFORWARD_VALIDATION_VARIANT=1' `
  '-DSPEED_PID_FEEDFORWARD_PI_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SAFE_VARIANT=1' `
  '-DSPEED_PID_RUN_MS=17000U' '-DSPEED_PID_MODE_ID=44' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $hybridSafeValidation
if ($LASTEXITCODE -ne 0) { throw 'hybrid safe-minimum validation compilation failed' }
& $hybridSafeValidation
if ($LASTEXITCODE -ne 0) { throw 'hybrid safe-minimum validation tests failed' }

$sCurveDistance = Join-Path ([System.IO.Path]::GetTempPath()) 's_curve_distance_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_FORWARD_REVERSE_VARIANT=1' `
  '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=30.0f' '-DSPEED_PID_TARGET_X100=3000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=2100L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=1000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_RUN_MS=20000U' '-DSPEED_PID_MODE_ID=45' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $sCurveDistance
if ($LASTEXITCODE -ne 0) { throw 'S-curve distance compilation failed' }
& $sCurveDistance
if ($LASTEXITCODE -ne 0) { throw 'S-curve distance tests failed' }

$highSpeedStop = Join-Path ([System.IO.Path]::GetTempPath()) 'high_speed_s_curve_stop_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=50.0f' '-DSPEED_PID_TARGET_X100=5000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=7000L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=15000U' '-DSPEED_PID_MODE_ID=48' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $highSpeedStop
if ($LASTEXITCODE -ne 0) { throw 'high-speed S-curve stop compilation failed' }
& $highSpeedStop
if ($LASTEXITCODE -ne 0) { throw 'high-speed S-curve stop tests failed' }

$crabHeading4m = Join-Path ([System.IO.Path]::GetTempPath()) 'crab_heading_4m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=140U' `
  '-DSPEED_PID_CRAB_HEADING_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=50.0f' '-DSPEED_PID_TARGET_X100=5000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=28270L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=25000U' '-DSPEED_PID_MODE_ID=51' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=2000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $crabHeading4m
if ($LASTEXITCODE -ne 0) { throw '4 m crab-heading compilation failed' }
& $crabHeading4m
if ($LASTEXITCODE -ne 0) { throw '4 m crab-heading tests failed' }

$crabHeading4deg4m = Join-Path ([System.IO.Path]::GetTempPath()) 'crab_heading_4deg_4m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=150U' `
  '-DSPEED_PID_CRAB_HEADING_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=50.0f' '-DSPEED_PID_TARGET_X100=5000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=28270L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=25000U' '-DSPEED_PID_MODE_ID=52' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=4000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $crabHeading4deg4m
if ($LASTEXITCODE -ne 0) { throw '4 m 4-degree crab-heading compilation failed' }
& $crabHeading4deg4m
if ($LASTEXITCODE -ne 0) { throw '4 m 4-degree crab-heading tests failed' }

$crabHeading35deg4m = Join-Path ([System.IO.Path]::GetTempPath()) 'crab_heading_35deg_4m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=160U' `
  '-DSPEED_PID_CRAB_HEADING_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=50.0f' '-DSPEED_PID_TARGET_X100=5000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=28270L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=25000U' '-DSPEED_PID_MODE_ID=53' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=3500L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $crabHeading35deg4m
if ($LASTEXITCODE -ne 0) { throw '4 m 3.5-degree crab-heading compilation failed' }
& $crabHeading35deg4m
if ($LASTEXITCODE -ne 0) { throw '4 m 3.5-degree crab-heading tests failed' }

$sideslipShadow4m = Join-Path ([System.IO.Path]::GetTempPath()) 'sideslip_shadow_4m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=170U' `
  '-DSPEED_PID_CRAB_HEADING_VARIANT=1' '-DSPEED_PID_IMU_SIDESLIP_VARIANT=1' `
  '-DSPEED_PID_TERMINAL_HEADING_TAPER_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=50.0f' '-DSPEED_PID_TARGET_X100=5000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=28270L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=25000U' '-DSPEED_PID_MODE_ID=54' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=2000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'imu_sideslip_observer.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $sideslipShadow4m
if ($LASTEXITCODE -ne 0) { throw '4 m sideslip-shadow compilation failed' }
& $sideslipShadow4m
if ($LASTEXITCODE -ne 0) { throw '4 m sideslip-shadow tests failed' }

$sideslipPersistentActive5m = Join-Path ([System.IO.Path]::GetTempPath()) 'sideslip_distance_floor_active_5m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=240U' `
  '-DSPEED_PID_CRAB_HEADING_VARIANT=1' '-DSPEED_PID_IMU_SIDESLIP_VARIANT=1' `
  '-DSPEED_PID_IMU_SIDESLIP_ACTIVE_VARIANT=1' `
  '-DSPEED_PID_SIDESLIP_DISTANCE_FLOOR_VARIANT=1' `
  '-DSPEED_PID_SIDESLIP_MIN_HEADING_MDEG=2000L' `
  '-DSPEED_PID_TERMINAL_HEADING_TAPER_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=50.0f' '-DSPEED_PID_TARGET_X100=5000' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=35338L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3000L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=30000U' '-DSPEED_PID_MODE_ID=61' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=2000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'imu_sideslip_observer.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $sideslipPersistentActive5m
if ($LASTEXITCODE -ne 0) { throw '5 m persistent-sideslip active compilation failed' }
& $sideslipPersistentActive5m
if ($LASTEXITCODE -ne 0) { throw '5 m persistent-sideslip active tests failed' }

$imuLateralRepairShadow5m = Join-Path ([System.IO.Path]::GetTempPath()) 'imu_roll_compensation_shadow_5m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=280U' `
  '-DSPEED_PID_CRAB_HEADING_VARIANT=1' '-DSPEED_PID_IMU_SIDESLIP_VARIANT=1' `
  '-DSPEED_PID_DISTANCE_HEADING_SCHEDULE_VARIANT=1' `
  '-DSPEED_PID_IMU_LATERAL_UNTRUSTED_VARIANT=1' `
  '-DSPEED_PID_SIDESLIP_RUNNING_BIAS_ALPHA=0.013f' `
  '-DSPEED_PID_SIDESLIP_RUNNING_BIAS_LIMIT_MG=120.0f' `
  '-DSPEED_PID_SIDESLIP_ROLL_CORRECTION_ALPHA=0.002f' `
  '-DSPEED_PID_SIDESLIP_VELOCITY_LEAK_TIME_S=0.8f' `
  '-DSPEED_PID_SIDESLIP_MAX_VELOCITY_MM_S=30.0f' `
  '-DSPEED_PID_TERMINAL_HEADING_TAPER_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=52.0f' '-DSPEED_PID_TARGET_X100=5200' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=35338L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=3300L' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=30000U' '-DSPEED_PID_MODE_ID=65' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=2000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'imu_sideslip_observer.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $imuLateralRepairShadow5m
if ($LASTEXITCODE -ne 0) { throw 'Mode 63 IMU roll-compensation shadow compilation failed' }
& $imuLateralRepairShadow5m
if ($LASTEXITCODE -ne 0) { throw 'Mode 63 IMU roll-compensation shadow tests failed' }

$beffLowLeft = Join-Path ([System.IO.Path]::GetTempPath()) 'beff_low_left_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_B_EFF_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=15.0f' '-DSPEED_PID_TARGET_X100=1500' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=12000U' '-DSPEED_PID_MODE_ID=46' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $beffLowLeft
if ($LASTEXITCODE -ne 0) { throw 'B_eff low-speed left-arc compilation failed' }
& $beffLowLeft
if ($LASTEXITCODE -ne 0) { throw 'B_eff low-speed left-arc tests failed' }

$beffLowRight = Join-Path ([System.IO.Path]::GetTempPath()) 'beff_low_right_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_B_EFF_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_B_EFF_PHASE=101U' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=15.0f' '-DSPEED_PID_TARGET_X100=1500' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=12000U' '-DSPEED_PID_MODE_ID=47' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=-30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=-8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=-9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $beffLowRight
if ($LASTEXITCODE -ne 0) { throw 'B_eff low-speed right-arc compilation failed' }
& $beffLowRight
if ($LASTEXITCODE -ne 0) { throw 'B_eff low-speed right-arc tests failed' }

$beffMediumLeft = Join-Path ([System.IO.Path]::GetTempPath()) 'beff_medium_left_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_B_EFF_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_B_EFF_PHASE=290U' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=30.0f' '-DSPEED_PID_TARGET_X100=3000' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=12000U' '-DSPEED_PID_MODE_ID=66' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $beffMediumLeft
if ($LASTEXITCODE -ne 0) { throw 'B_eff medium-speed left-arc compilation failed' }
& $beffMediumLeft
if ($LASTEXITCODE -ne 0) { throw 'B_eff medium-speed left-arc tests failed' }

$beffMediumRight = Join-Path ([System.IO.Path]::GetTempPath()) 'beff_medium_right_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_B_EFF_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_B_EFF_PHASE=300U' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=30.0f' '-DSPEED_PID_TARGET_X100=3000' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=12000U' '-DSPEED_PID_MODE_ID=67' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=-30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=-8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=-9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $beffMediumRight
if ($LASTEXITCODE -ne 0) { throw 'B_eff medium-speed right-arc compilation failed' }
& $beffMediumRight
if ($LASTEXITCODE -ne 0) { throw 'B_eff medium-speed right-arc tests failed' }

$beffHighLeft = Join-Path ([System.IO.Path]::GetTempPath()) 'beff_high_left_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_B_EFF_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_B_EFF_PHASE=310U' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=40.0f' '-DSPEED_PID_TARGET_X100=4000' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=12000U' '-DSPEED_PID_MODE_ID=68' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $beffHighLeft
if ($LASTEXITCODE -ne 0) { throw 'B_eff high-speed left-arc compilation failed' }
& $beffHighLeft
if ($LASTEXITCODE -ne 0) { throw 'B_eff high-speed left-arc tests failed' }

$beffHighRight = Join-Path ([System.IO.Path]::GetTempPath()) 'beff_high_right_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_B_EFF_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_B_EFF_PHASE=320U' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=40.0f' '-DSPEED_PID_TARGET_X100=4000' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_RUN_MS=12000U' '-DSPEED_PID_MODE_ID=69' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=-30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=-8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=-9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $beffHighRight
if ($LASTEXITCODE -ne 0) { throw 'B_eff high-speed right-arc compilation failed' }
& $beffHighRight
if ($LASTEXITCODE -ne 0) { throw 'B_eff high-speed right-arc tests failed' }

$motorPi = Join-Path ([System.IO.Path]::GetTempPath()) 'speed_pi_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=0.5f' '-DSPEED_PID_KI_X100=50' '-DSPEED_PID_VARIANT_PI=1' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $motorPi
if ($LASTEXITCODE -ne 0) { throw 'speed PI compilation failed' }
& $motorPi
if ($LASTEXITCODE -ne 0) { throw 'speed PI tests failed' }

$motorPi10 = Join-Path ([System.IO.Path]::GetTempPath()) 'speed_pi_ki10_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=1.0f' '-DSPEED_PID_KI_X100=100' '-DSPEED_PID_VARIANT_PI=1' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $motorPi10
if ($LASTEXITCODE -ne 0) { throw 'speed PI Ki=1.0 compilation failed' }
& $motorPi10
if ($LASTEXITCODE -ne 0) { throw 'speed PI Ki=1.0 tests failed' }

$motorPi20 = Join-Path ([System.IO.Path]::GetTempPath()) 'speed_pi_ki20_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=2.0f' '-DSPEED_PID_KI_X100=200' '-DSPEED_PID_VARIANT_PI=1' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $motorPi20
if ($LASTEXITCODE -ne 0) { throw 'speed PI Ki=2.0 compilation failed' }
& $motorPi20
if ($LASTEXITCODE -ne 0) { throw 'speed PI Ki=2.0 tests failed' }

$motorPi40 = Join-Path ([System.IO.Path]::GetTempPath()) 'speed_pi_ki40_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $motorPi40
if ($LASTEXITCODE -ne 0) { throw 'speed PI Ki=4.0 compilation failed' }
& $motorPi40
if ($LASTEXITCODE -ne 0) { throw 'speed PI Ki=4.0 tests failed' }

$yawIdentify = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_identify_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_DIFFERENTIAL_VARIANT=1' `
  '-DSPEED_PID_LEFT_TARGET_COUNTS=25.0f' '-DSPEED_PID_RIGHT_TARGET_COUNTS=35.0f' `
  '-DSPEED_PID_LEFT_TARGET_X100=2500' '-DSPEED_PID_RIGHT_TARGET_X100=3500' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawIdentify
if ($LASTEXITCODE -ne 0) { throw 'yaw identification compilation failed' }
& $yawIdentify
if ($LASTEXITCODE -ne 0) { throw 'yaw identification tests failed' }

$yawIdentifyStrong = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_identify_strong_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_DIFFERENTIAL_VARIANT=1' `
  '-DSPEED_PID_LEFT_TARGET_COUNTS=20.0f' '-DSPEED_PID_RIGHT_TARGET_COUNTS=40.0f' `
  '-DSPEED_PID_LEFT_TARGET_X100=2000' '-DSPEED_PID_RIGHT_TARGET_X100=4000' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawIdentifyStrong
if ($LASTEXITCODE -ne 0) { throw 'strong yaw identification compilation failed' }
& $yawIdentifyStrong
if ($LASTEXITCODE -ne 0) { throw 'strong yaw identification tests failed' }

$yawRateController = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_rate_controller_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $inc `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $PSScriptRoot 'test_yaw_rate_controller.c') -lm -o $yawRateController
if ($LASTEXITCODE -ne 0) { throw 'yaw-rate controller compilation failed' }
& $yawRateController
if ($LASTEXITCODE -ne 0) { throw 'yaw-rate controller tests failed' }

$yawAngleController = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_angle_controller_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $inc `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $PSScriptRoot 'test_yaw_angle_controller.c') -o $yawAngleController
if ($LASTEXITCODE -ne 0) { throw 'yaw-angle controller compilation failed' }
& $yawAngleController
if ($LASTEXITCODE -ne 0) { throw 'yaw-angle controller tests failed' }

$yawRateClosedLoop = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_rate_closed_loop_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawRateClosedLoop
if ($LASTEXITCODE -ne 0) { throw 'yaw-rate closed-loop compilation failed' }
& $yawRateClosedLoop
if ($LASTEXITCODE -ne 0) { throw 'yaw-rate closed-loop tests failed' }

$yawRateRetuned = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_rate_retuned_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=6.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawRateRetuned
if ($LASTEXITCODE -ne 0) { throw 'retuned yaw-rate compilation failed' }
& $yawRateRetuned
if ($LASTEXITCODE -ne 0) { throw 'retuned yaw-rate tests failed' }

$yawRatePi = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_rate_pi_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=6.0f' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=0.5f' '-DSPEED_PID_YAW_KI_X100=50' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawRatePi
if ($LASTEXITCODE -ne 0) { throw 'yaw-rate PI compilation failed' }
& $yawRatePi
if ($LASTEXITCODE -ne 0) { throw 'yaw-rate PI tests failed' }

$yawRateAggressive = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_rate_aggressive_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_YAW_TARGET_MDPS=8000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=12.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawRateAggressive
if ($LASTEXITCODE -ne 0) { throw 'aggressive yaw-rate compilation failed' }
& $yawRateAggressive
if ($LASTEXITCODE -ne 0) { throw 'aggressive yaw-rate tests failed' }

$yawRateHighAuthority = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_rate_high_authority_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_TARGET_MDPS=8000L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=12.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawRateHighAuthority
if ($LASTEXITCODE -ne 0) { throw 'high-authority yaw-rate compilation failed' }
& $yawRateHighAuthority
if ($LASTEXITCODE -ne 0) { throw 'high-authority yaw-rate tests failed' }

$yawAngle = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_angle_closed_loop_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_RUN_MS=6000U' `
  '-DSPEED_PID_YAW_TARGET_MDPS=8000L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=12.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawAngle
if ($LASTEXITCODE -ne 0) { throw 'yaw-angle closed-loop compilation failed' }
& $yawAngle
if ($LASTEXITCODE -ne 0) { throw 'yaw-angle closed-loop tests failed' }

$yawAngleRight = Join-Path ([System.IO.Path]::GetTempPath()) 'yaw_angle_right_closed_loop_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_RUN_MS=6000U' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=-30000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=-8000L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=-12.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $yawAngleRight
if ($LASTEXITCODE -ne 0) { throw 'right yaw-angle closed-loop compilation failed' }
& $yawAngleRight
if ($LASTEXITCODE -ne 0) { throw 'right yaw-angle closed-loop tests failed' }

$headingHold = Join-Path ([System.IO.Path]::GetTempPath()) 'heading_hold_closed_loop_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=40.0f' '-DSPEED_PID_TARGET_X100=4000' `
  '-DSPEED_PID_RUN_MS=5000U' '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' '-DSPEED_PID_ANGLE_KP_X100=200' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $headingHold
if ($LASTEXITCODE -ne 0) { throw 'heading-hold compilation failed' }
& $headingHold
if ($LASTEXITCODE -ne 0) { throw 'heading-hold tests failed' }

$distanceProfile = Join-Path ([System.IO.Path]::GetTempPath()) 'distance_profile_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $inc `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $PSScriptRoot 'test_distance_profile_controller.c') `
  -o $distanceProfile
if ($LASTEXITCODE -ne 0) { throw 'distance profile compilation failed' }
& $distanceProfile
if ($LASTEXITCODE -ne 0) { throw 'distance profile tests failed' }

$distanceStop = Join-Path ([System.IO.Path]::GetTempPath()) 'distance_stop_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=30.0f' '-DSPEED_PID_TARGET_X100=3000' `
  '-DSPEED_PID_RUN_MS=10000U' '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' '-DSPEED_PID_ANGLE_KP_X100=200' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=7000L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=1800L' `
  '-DSPEED_PID_DISTANCE_ACCELERATION_MS=400U' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=10.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $distanceStop
if ($LASTEXITCODE -ne 0) { throw 'distance-stop compilation failed' }
& $distanceStop
if ($LASTEXITCODE -ne 0) { throw 'distance-stop tests failed' }

$reverseDistance = Join-Path ([System.IO.Path]::GetTempPath()) 'reverse_distance_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_REVERSE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=25.0f' '-DSPEED_PID_TARGET_X100=2500' `
  '-DSPEED_PID_RUN_MS=8000U' '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' '-DSPEED_PID_ANGLE_KP_X100=200' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=3500L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=1200L' `
  '-DSPEED_PID_DISTANCE_ACCELERATION_MS=400U' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=8.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $reverseDistance
if ($LASTEXITCODE -ne 0) { throw 'reverse-distance compilation failed' }
& $reverseDistance
if ($LASTEXITCODE -ne 0) { throw 'reverse-distance tests failed' }

$forwardReverse = Join-Path ([System.IO.Path]::GetTempPath()) 'forward_reverse_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_FORWARD_REVERSE_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=25.0f' '-DSPEED_PID_TARGET_X100=2500' `
  '-DSPEED_PID_RUN_MS=15000U' '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' '-DSPEED_PID_ANGLE_KP_X100=200' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=3500L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=1200L' `
  '-DSPEED_PID_DISTANCE_ACCELERATION_MS=400U' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=8.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $forwardReverse
if ($LASTEXITCODE -ne 0) { throw 'forward-reverse compilation failed' }
& $forwardReverse
if ($LASTEXITCODE -ne 0) { throw 'forward-reverse tests failed' }

$lPath = Join-Path ([System.IO.Path]::GetTempPath()) 'l_path_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_L_PATH_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=25.0f' '-DSPEED_PID_TARGET_X100=2500' `
  '-DSPEED_PID_RUN_MS=25000U' '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' '-DSPEED_PID_ANGLE_KP_X100=200' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  '-DSPEED_PID_DISTANCE_TARGET_COUNTS=2100L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=800L' `
  '-DSPEED_PID_DISTANCE_ACCELERATION_MS=400U' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=8.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $lPath
if ($LASTEXITCODE -ne 0) { throw 'L-path compilation failed' }
& $lPath
if ($LASTEXITCODE -ne 0) { throw 'L-path tests failed' }

$arcReturn = Join-Path ([System.IO.Path]::GetTempPath()) 'medium_arc_return_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_ARC_RETURN_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=30.0f' '-DSPEED_PID_TARGET_X100=3000' `
  '-DSPEED_PID_RUN_MS=30000U' '-DSPEED_PID_MODE_ID=70' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=90000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.0f' '-DSPEED_PID_ANGLE_KP_X100=100' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=8000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=8000L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=9.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.5f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $arcReturn
if ($LASTEXITCODE -ne 0) { throw 'medium arc-return compilation failed' }
& $arcReturn
if ($LASTEXITCODE -ne 0) { throw 'medium arc-return tests failed' }

$pivot360 = Join-Path ([System.IO.Path]::GetTempPath()) 'pivot_left_360_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' '-DSPEED_PID_VARIANT_PI=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_PIVOT_LEFT_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=25.0f' '-DSPEED_PID_TARGET_X100=2500' `
  '-DSPEED_PID_RUN_MS=60000U' '-DSPEED_PID_ANGLE_TARGET_MDEG=360000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=2000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.5f' '-DSPEED_PID_ANGLE_KP_X100=150' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=45000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=45000L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=50.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.11f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=0.4f' '-DSPEED_PID_YAW_KP_X100=40' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=0.2f' '-DSPEED_PID_YAW_KI_X100=20' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=5.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=5.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=50.0f' '-DSPEED_PID_PIVOT_INNER_RATIO=0.0f' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $pivot360
if ($LASTEXITCODE -ne 0) { throw 'pivot 360 compilation failed' }
& $pivot360
if ($LASTEXITCODE -ne 0) { throw 'pivot 360 tests failed' }

$identification = Join-Path ([System.IO.Path]::GetTempPath()) 'feedforward_identification_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_IDENTIFICATION_VARIANT=1' '-DSPEED_PID_RUN_MS=25000U' `
  '-DSPEED_PID_MODE_ID=40' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_speed_pid.c') -o $identification
if ($LASTEXITCODE -ne 0) { throw 'feedforward identification compilation failed' }
& $identification
if ($LASTEXITCODE -ne 0) { throw 'feedforward identification tests failed' }

$lowVoltage = Join-Path ([System.IO.Path]::GetTempPath()) 'battery_low_voltage_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DBATTERY_LOW_VOLTAGE_HOST_TEST=1' `
  -I $inc `
  (Join-Path $src 'battery_low_voltage.c') `
  (Join-Path $PSScriptRoot 'test_battery_low_voltage.c') -o $lowVoltage
if ($LASTEXITCODE -ne 0) { throw 'battery low-voltage compilation failed' }
& $lowVoltage
if ($LASTEXITCODE -ne 0) { throw 'battery low-voltage tests failed' }

$mode74 = Join-Path ([System.IO.Path]::GetTempPath()) 'mode74_single_side_left_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_RDK_ACTIVE_VARIANT=1' `
  '-DSPEED_PID_SINGLE_SIDE_LEFT_VARIANT=1' `
  '-DSPEED_PID_OFFLINE_BUTTON_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_REPEATABLE_BUTTON_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=15.0f' '-DSPEED_PID_TARGET_X100=1500' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' '-DSPEED_PID_RUN_MS=12000U' `
  '-DSPEED_PID_MODE_ID=74' '-DSPEED_PID_SINGLE_SIDE_PHASE=350U' `
  '-DSPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS=15.0f' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=30000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=1000L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=1.5f' '-DSPEED_PID_ANGLE_KP_X100=150' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=15000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=15000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=15.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=0.4f' '-DSPEED_PID_YAW_KP_X100=40' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=0.2f' '-DSPEED_PID_YAW_KI_X100=20' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=5.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=5.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=15.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'processed_imu_yaw.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_mode74_single_side_left.c') -o $mode74
if ($LASTEXITCODE -ne 0) { throw 'Mode74 compilation failed' }
& $mode74
if ($LASTEXITCODE -ne 0) { throw 'Mode74 tests failed' }

$mode75 = Join-Path ([System.IO.Path]::GetTempPath()) 'mode75_button_straight_turn_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_RDK_ACTIVE_VARIANT=1' `
  '-DSPEED_PID_BUTTON_MODE_SELECTOR_VARIANT=1' `
  '-DSPEED_PID_OFFLINE_BUTTON_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_REPEATABLE_BUTTON_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=0.0f' '-DSPEED_PID_TARGET_X100=0' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' '-DSPEED_PID_RUN_MS=30000U' `
  '-DSPEED_PID_MODE_ID=75' '-DSPEED_PID_SINGLE_SIDE_PHASE=350U' `
  '-DSPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS=50.0f' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=90000L' `
  '-DSPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG=94000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=3.0f' '-DSPEED_PID_ANGLE_KP_X100=300' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=40000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=40000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=40.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=0.4f' '-DSPEED_PID_YAW_KP_X100=40' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=0.2f' '-DSPEED_PID_YAW_KI_X100=20' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=5.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=5.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=50.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'processed_imu_yaw.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_mode75_button_straight_turn.c') -o $mode75
if ($LASTEXITCODE -ne 0) { throw 'Mode75 compilation failed' }
& $mode75
if ($LASTEXITCODE -ne 0) { throw 'Mode75 tests failed' }

$mode76 = Join-Path ([System.IO.Path]::GetTempPath()) 'mode76_reverse_left90_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_RDK_ACTIVE_VARIANT=1' `
  '-DSPEED_PID_BUTTON_MODE_SELECTOR_VARIANT=1' `
  '-DSPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT=1' `
  '-DSPEED_PID_OFFLINE_BUTTON_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_REPEATABLE_BUTTON_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_YAW_ANGLE_VARIANT=1' `
  '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=0.0f' '-DSPEED_PID_TARGET_X100=0' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' '-DSPEED_PID_RUN_MS=12000U' `
  '-DSPEED_PID_BUTTON_ROUTE_RUN_MS=12000U' `
  '-DSPEED_PID_MODE_ID=76' '-DSPEED_PID_SINGLE_SIDE_PHASE=370U' `
  '-DSPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS=50.0f' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=90000L' `
  '-DSPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG=94000L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=250L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=3.0f' '-DSPEED_PID_ANGLE_KP_X100=300' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=40000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=40000L' `
  '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=40.0f' `
  '-DSPEED_PID_YAW_FEEDFORWARD_PER_DPS=1.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=0.4f' '-DSPEED_PID_YAW_KP_X100=40' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=0.2f' '-DSPEED_PID_YAW_KI_X100=20' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=5.0f' `
  '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=5.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=50.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'processed_imu_yaw.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_mode76_reverse_left90.c') -o $mode76
if ($LASTEXITCODE -ne 0) { throw 'Mode76 compilation failed' }
& $mode76
if ($LASTEXITCODE -ne 0) { throw 'Mode76 tests failed' }

$imu = Join-Path ([System.IO.Path]::GetTempPath()) 'imu_window_test.exe'

$offline4m = Join-Path ([System.IO.Path]::GetTempPath()) 'offline_encoder_heading_4m_test.exe'
& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  '-DSPEED_PID_DISTANCE_VARIANT=1' '-DSPEED_PID_S_CURVE_DISTANCE_VARIANT=1' `
  '-DSPEED_PID_HIGH_SPEED_STOP_VARIANT=1' '-DSPEED_PID_HIGH_SPEED_STOP_PHASE=342U' `
  '-DSPEED_PID_STATE_BUZZER_VARIANT=1' `
  '-DSPEED_PID_ENCODER_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_OFFLINE_BUTTON_CALIBRATION_VARIANT=1' `
  '-DSPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT=1' `
  '-DSPEED_PID_HYBRID_SPEED_VARIANT=1' `
  '-DSPEED_PID_YAW_RATE_VARIANT=1' '-DSPEED_PID_HIGH_AUTHORITY_VARIANT=1' `
  '-DSPEED_PID_YAW_ANGLE_VARIANT=1' '-DSPEED_PID_HEADING_HOLD_VARIANT=1' `
  '-DSPEED_PID_TARGET_COUNTS=42.4f' '-DSPEED_PID_TARGET_X100=4240' `
  '-DSPEED_PID_KI=4.0f' '-DSPEED_PID_KI_X100=400' `
  '-DSPEED_PID_CORRECTION_LIMIT=110.0f' '-DSPEED_PID_RUN_MS=25000U' `
  '-DSPEED_PID_MODE_ID=73' '-DSPEED_PID_DISTANCE_TARGET_COUNTS=28268L' `
  '-DSPEED_PID_DISTANCE_SLOWDOWN_COUNTS=2200L' `
  '-DSPEED_PID_DISTANCE_ACCELERATION_MS=400U' `
  '-DSPEED_PID_DISTANCE_MIN_SPEED_COUNTS=6.0f' `
  '-DSPEED_PID_ANGLE_TARGET_MDEG=0L' `
  '-DSPEED_PID_ANGLE_TOLERANCE_MDEG=150L' `
  '-DSPEED_PID_ANGLE_KP_MDPS_PER_MDEG=2.0f' '-DSPEED_PID_ANGLE_KP_X100=200' `
  '-DSPEED_PID_ANGLE_MAX_RATE_MDPS=2000L' `
  '-DSPEED_PID_YAW_TARGET_MDPS=0L' '-DSPEED_PID_YAW_FEEDFORWARD_DIFF=0.0f' `
  '-DSPEED_PID_YAW_KP_COUNTS_PER_DPS=2.0f' '-DSPEED_PID_YAW_KP_X100=200' `
  '-DSPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND=1.0f' '-DSPEED_PID_YAW_KI_X100=100' `
  '-DSPEED_PID_YAW_INTEGRAL_LIMIT=3.0f' '-DSPEED_PID_YAW_INTEGRAL_ZONE_DPS=2.0f' `
  '-DSPEED_PID_YAW_MAX_DIFF_COUNTS=9.0f' `
  -I $mock -I $inc `
  (Join-Path $src 'pid_controller.c') `
  (Join-Path $src 'yaw_rate_controller.c') `
  (Join-Path $src 'yaw_angle_controller.c') `
  (Join-Path $src 'distance_profile_controller.c') `
  (Join-Path $src 's_curve_velocity_profile.c') `
  (Join-Path $src 'hybrid_speed_estimator.c') `
  (Join-Path $src 'pwm_feedforward_model.c') `
  (Join-Path $src 'processed_imu_yaw.c') `
  (Join-Path $src 'motor_four_speed_pid.c') `
  (Join-Path $PSScriptRoot 'test_offline_distance_encoder_heading.c') -o $offline4m
if ($LASTEXITCODE -ne 0) { throw 'offline encoder-heading 4 m compilation failed' }
& $offline4m
if ($LASTEXITCODE -ne 0) { throw 'offline encoder-heading 4 m tests failed' }

& $gcc.Source -std=c11 -Wall -Wextra -Werror -pedantic `
  -I $mock -I $inc `
  (Join-Path $src 'imu_window_stats.c') `
  (Join-Path $PSScriptRoot 'test_imu_window.c') -o $imu
if ($LASTEXITCODE -ne 0) { throw 'IMU window compilation failed' }
& $imu
if ($LASTEXITCODE -ne 0) { throw 'IMU window tests failed' }

python3 -m py_compile (Join-Path $root 'rdk\speed_pid_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'RDK monitor syntax check failed' }

python3 -m py_compile (Join-Path $root 'rdk\feedforward_identification_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'feedforward monitor syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_feedforward_identification_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'feedforward monitor tests failed' }

python3 -m py_compile (Join-Path $root 'rdk\beff_calibration_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'B_eff monitor syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_beff_calibration_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'B_eff monitor tests failed' }

python3 -m py_compile (Join-Path $root 'rdk\manual_yaw_scale_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'manual yaw scale monitor syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_manual_yaw_scale_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'manual yaw scale monitor tests failed' }

python3 -m py_compile `
  (Join-Path $root 'rdk\adaptive_sideslip_mpc.py') `
  (Join-Path $root 'rdk\adaptive_sideslip_mpc_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'adaptive sideslip MPC syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_adaptive_sideslip_mpc.py')
if ($LASTEXITCODE -ne 0) { throw 'adaptive sideslip MPC tests failed' }

python3 -m py_compile `
  (Join-Path $root 'rdk\bounded_pose_nmpc_shadow.py') `
  (Join-Path $root 'rdk\bounded_pose_nmpc_monitor.py')
if ($LASTEXITCODE -ne 0) { throw 'bounded pose NMPC syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_bounded_pose_nmpc_shadow.py')
if ($LASTEXITCODE -ne 0) { throw 'bounded pose NMPC tests failed' }

python3 -m py_compile `
  (Join-Path $root 'rdk\processed_imu_yaw.py') `
  (Join-Path $root 'rdk\v1_active_link_test.py')
if ($LASTEXITCODE -ne 0) { throw 'V1 active-link script syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_processed_imu_yaw.py')
if ($LASTEXITCODE -ne 0) { throw 'processed IMU yaw tests failed' }

python3 (Join-Path $PSScriptRoot 'test_v1_active_link_test.py')
if ($LASTEXITCODE -ne 0) { throw 'V1 active-link Python tests failed' }

python3 -m py_compile `
  (Join-Path $projectRoot 'pc_remote_control\rdk\pc_remote_bridge.py') `
  (Join-Path $projectRoot 'pc_remote_control\windows\robot_remote_ui.py')
if ($LASTEXITCODE -ne 0) { throw 'PC remote-control syntax check failed' }

python3 (Join-Path $PSScriptRoot 'test_pc_remote_control.py')
if ($LASTEXITCODE -ne 0) { throw 'PC remote-control tests failed' }
