import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rdk"))

from manual_yaw_scale_monitor import calculate_yaw_scale, parse_line


row = parse_line("noise SPD4,tick=100,state=1,yaw=1234,i2c=0")
assert row["tick"] == 100
assert row["yaw"] == 1234

rows = []
for tick in range(0, 10100, 100):
    if tick <= 2500:
        yaw = 100
    elif tick >= 7500:
        yaw = 90100
    else:
        yaw = 100 + (tick - 2500) * 18
    rows.append({"tick": tick, "state": 1, "yaw": yaw})

start, end, measured, scale = calculate_yaw_scale(rows, 90.0)
assert abs(start - 0.1) < 1e-9
assert abs(end - 90.1) < 1e-9
assert abs(measured - 90.0) < 1e-9
assert abs(scale - 1.0) < 1e-9

half_scale_rows = [dict(sample) for sample in rows]
for sample in half_scale_rows:
    sample["yaw"] = int(sample["yaw"] / 2)
_, _, measured, scale = calculate_yaw_scale(half_scale_rows, 90.0)
assert abs(measured - 45.0) < 0.001
assert abs(scale - 2.0) < 0.001

motor_rows = [dict(sample) for sample in rows]
motor_rows[50]["state"] = 2
try:
    calculate_yaw_scale(motor_rows, 90.0)
except ValueError:
    pass
else:
    raise AssertionError("motor-running samples must be rejected")

print("manual yaw scale monitor tests passed")
