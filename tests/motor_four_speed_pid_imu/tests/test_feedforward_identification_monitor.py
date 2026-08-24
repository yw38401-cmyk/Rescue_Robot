#!/usr/bin/env python3

import pathlib
import sys

RDK_DIR = pathlib.Path(__file__).resolve().parents[1] / "rdk"
sys.path.insert(0, str(RDK_DIR))

from feedforward_identification_monitor import fit_wheels


def build_rows() -> list[dict[str, int]]:
    rows: list[dict[str, int]] = []
    for phase in (40, 42):
        for pwm in (100, 140, 180, 220):
            voltage = 12.0 * pwm / 1000.0
            speed = (voltage - 0.6) / 0.06
            for sample in range(6):
                row = {
                    "tick": sample * 100,
                    "state": 2,
                    "phase": phase,
                    "p1": pwm,
                    "p2": pwm,
                    "p3": pwm,
                    "p4": pwm,
                }
                for wheel in range(1, 5):
                    row[f"s{wheel}"] = round(speed * 100.0)
                rows.append(row)
    return rows


def main() -> None:
    result = fit_wheels(build_rows(), pwm_period=1000)
    for wheel in result["wheels"].values():
        for direction in wheel.values():
            assert direction["valid"]
            assert abs(direction["ks_pwm"] - 50.0) < 0.001
            assert abs(direction["kv_pwm_per_count_per_20ms"] - 5.0) < 0.001
            assert direction["pwm_r_squared"] > 0.999
    print("feedforward identification monitor tests passed")


if __name__ == "__main__":
    main()
