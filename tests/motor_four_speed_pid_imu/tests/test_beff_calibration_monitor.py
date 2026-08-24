import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rdk"))

from beff_calibration_monitor import (
    calculate_arc_metrics_mm,
    calculate_beff_mm,
    parse_line,
)


row = parse_line(
    "noise SPD4,mode=46,state=3,phase=100,arel=30000,"
    "d1=-700,d2=1050,d3=-700,d4=1050"
)
assert row["mode"] == 46
left, right, beff = calculate_beff_mm(row)
assert left == 700.0
assert right == 1050.0
expected = ((1050.0 - 700.0) / 7.0) / math.radians(30.0)
assert abs(beff - expected) < 1e-9
center_arc_mm, radius_mm = calculate_arc_metrics_mm(row)
expected_center_arc_mm = ((700.0 + 1050.0) / 2.0) / 7.0
assert abs(center_arc_mm - expected_center_arc_mm) < 1e-9
assert abs(radius_mm - expected_center_arc_mm / math.radians(30.0)) < 1e-9

right_row = {
    "arel": -30000,
    "d1": -1050,
    "d2": 700,
    "d3": -1050,
    "d4": 700,
}
left, right, beff = calculate_beff_mm(right_row)
assert left == 1050.0
assert right == 700.0
assert abs(beff - expected) < 1e-9
center_arc_mm, radius_mm = calculate_arc_metrics_mm(right_row)
assert abs(center_arc_mm - expected_center_arc_mm) < 1e-9
assert abs(radius_mm - expected_center_arc_mm / math.radians(30.0)) < 1e-9

try:
    calculate_beff_mm({"arel": 5000, "d1": -1, "d2": 1, "d3": -1, "d4": 1})
except ValueError:
    pass
else:
    raise AssertionError("small yaw must be rejected")

print("B_eff calibration monitor tests passed")
