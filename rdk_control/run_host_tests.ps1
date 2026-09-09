$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path

python -m py_compile `
  (Join-Path $root 'protocol.py') `
  (Join-Path $root 'robot_gateway.py') `
  (Join-Path $root 'gateway_client.py') `
  (Join-Path $root 'run_mode.py') `
  (Join-Path $root 'modes\remote_control.py') `
  (Join-Path $root 'modes\gamepad_control.py') `
  (Join-Path $root 'modes\autonomous.py') `
  (Join-Path $root 'modes\materials_approach.py') `
  (Join-Path $root 'modes\servo_calibration_console.py') `
  (Join-Path $root 'modes\wheel_encoder_calibration.py') `
  (Join-Path $root 'modes\wheel_rolling_calibration.py') `
  (Join-Path $root 'modes\straight_forward_3s.py')
if ($LASTEXITCODE -ne 0) { throw 'RDK control syntax check failed' }

python (Join-Path $root 'tests\test_gateway.py')
if ($LASTEXITCODE -ne 0) { throw 'RDK control tests failed' }

python (Join-Path $root 'tests\test_gamepad_control.py')
if ($LASTEXITCODE -ne 0) { throw 'Gamepad control tests failed' }

python (Join-Path $root 'tests\test_materials_approach.py')
if ($LASTEXITCODE -ne 0) { throw 'Materials approach tests failed' }

python (Join-Path $root 'tests\test_servo_calibration_console.py')
if ($LASTEXITCODE -ne 0) { throw 'Servo calibration console tests failed' }

python (Join-Path $root 'tests\test_wheel_encoder_calibration.py')
if ($LASTEXITCODE -ne 0) { throw 'Wheel encoder calibration tests failed' }

python (Join-Path $root 'tests\test_wheel_rolling_calibration.py')
if ($LASTEXITCODE -ne 0) { throw 'Wheel rolling calibration tests failed' }

python (Join-Path $root 'tests\test_straight_forward_3s.py')
if ($LASTEXITCODE -ne 0) { throw 'Straight forward 3-second tests failed' }
