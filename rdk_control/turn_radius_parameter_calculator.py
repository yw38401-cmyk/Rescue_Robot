#!/usr/bin/env python3
"""65 mm轮四轮滑移底盘的转弯半径参数初值计算器。

输出只用于生成下一轮有人值守标定的起始参数，不能代替实车闭环验收。
当前模型以前进Mode116～119和倒车Mode120的FF0.70实测为锚点，并把
“当前最小可靠圆弧”到“左右轮同速直行”之间近似为单调仿射关系。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass


@dataclass(frozen=True)
class DirectionCalibration:
    name: str
    anchor_radius_cm: float
    effective_track_cm: float
    anchor_actual_ratio: float
    anchor_command_ratio: float = 6.0 / 66.0


@dataclass(frozen=True)
class TurnRecommendation:
    motion: str
    direction: str
    requested_radius_cm: float
    required_actual_ratio: float
    recommended_command_ratio: float
    reference_outer_counts: float
    reference_inner_counts: float
    validated: bool
    warning: str


# 由Mode118/119四轮累计计数分段，并用实测S形前移/横移分配两段半径。
# 左向4段中位数：R=42.255 cm、实际内外轮比=0.42899；由二者一致反推
# B_eff=33.769 cm。右向对应R=42.085 cm、比值0.45256、B_eff=31.722 cm。
# 不把三个量分别取中位后混用，否则锚点代回时不能精确返回现有命令比。
CALIBRATIONS = {
    "left": DirectionCalibration("left", 42.255, 33.769344, 0.42899),
    "right": DirectionCalibration("right", 42.085, 31.721943, 0.45256),
}

# Mode120一次完成倒车左90度和倒车右90度。最终向后91.4 cm、向右69.1 cm，
# 理想圆弧模型的两个轴应相等，因此只取二者均值：两段半径和80.25 cm，
# 在“左右半径近似相等”的保守假设下每段40.125 cm。两段编码器实际
# 内/外轮程比分别为0.37937和0.37217；空间残差11.15 cm必须作为警告，
# 不能把本锚点称为精确圆轨迹。
REVERSE_CALIBRATIONS = {
    "left": DirectionCalibration("left", 40.125, 36.107, 0.37937),
    "right": DirectionCalibration("right", 40.125, 36.720, 0.37217),
}

# 倒车组合测试没有第一段物理停车点，只能可靠得到左右两段的平均半径。
# 因此左右共用三个“命令比 -> 名义平均半径”实测点，不伪造方向差异：
# Mode120: 0.09091 -> 40.125 cm
# Mode121: 0.32200 -> 57.750 cm
# Mode122: 0.46000 -> 85.800 cm
REVERSE_RADIUS_COMMAND_POINTS = (
    (40.125, 6.0 / 66.0),
    (57.750, 0.322),
    (85.800, 0.460),
)

REFERENCE_OUTER_COUNTS = 66.0
MIN_INNER_COUNTS = 6.0


def actual_ratio_for_radius(radius_cm: float, effective_track_cm: float) -> float:
    """按经验有效轮距计算所需实际内轮/外轮轮程比。"""
    if radius_cm <= effective_track_cm / 2.0:
        raise ValueError("目标半径必须大于经验有效轮距的一半")
    half_track = effective_track_cm / 2.0
    return (radius_cm - half_track) / (radius_cm + half_track)


def command_ratio_from_actual_ratio(
    required_actual_ratio: float,
    calibration: DirectionCalibration,
) -> float:
    """反解命令比；仿射模型同时通过实测锚点和直行点(1, 1)。"""
    actual_span = 1.0 - calibration.anchor_actual_ratio
    command_span = 1.0 - calibration.anchor_command_ratio
    return calibration.anchor_command_ratio + (
        (required_actual_ratio - calibration.anchor_actual_ratio)
        * command_span
        / actual_span
    )


def reverse_command_ratio_for_radius(radius_cm: float) -> float:
    """用三轮组合实测点反解倒车命令比，并保持单调和直行极限。"""
    if radius_cm <= 0.0:
        raise ValueError("目标半径必须大于0")
    first_radius, first_ratio = REVERSE_RADIUS_COMMAND_POINTS[0]
    if radius_cm <= first_radius:
        return first_ratio

    for index in range(1, len(REVERSE_RADIUS_COMMAND_POINTS)):
        lower_radius, lower_ratio = REVERSE_RADIUS_COMMAND_POINTS[index - 1]
        upper_radius, upper_ratio = REVERSE_RADIUS_COMMAND_POINTS[index]
        if radius_cm <= upper_radius:
            fraction = (
                (radius_cm - lower_radius) / (upper_radius - lower_radius)
            )
            return lower_ratio + fraction * (upper_ratio - lower_ratio)

    # 最后一个实测点到直行极限用曲率1/R插值：R趋于无穷时命令比趋于1。
    last_radius, last_ratio = REVERSE_RADIUS_COMMAND_POINTS[-1]
    return 1.0 - (1.0 - last_ratio) * last_radius / radius_cm


def recommend(
    radius_cm: float,
    direction: str,
    motion: str = "forward",
) -> TurnRecommendation:
    if direction not in CALIBRATIONS:
        raise ValueError("direction必须是left或right")
    if radius_cm <= 0.0:
        raise ValueError("目标半径必须大于0")
    if motion not in ("forward", "reverse"):
        raise ValueError("motion必须是forward或reverse")

    calibrations = CALIBRATIONS if motion == "forward" else REVERSE_CALIBRATIONS
    calibration = calibrations[direction]
    required_actual_ratio = actual_ratio_for_radius(
        radius_cm, calibration.effective_track_cm
    )
    if motion == "reverse":
        raw_command_ratio = reverse_command_ratio_for_radius(radius_cm)
    else:
        raw_command_ratio = command_ratio_from_actual_ratio(
            required_actual_ratio, calibration
        )

    validated = True
    warning = "仅为标定初值；至少重复3轮后才能冻结。"
    if motion == "reverse":
        warning = (
            "基于Mode120～122三组组合轨迹的单调分段插值；"
            "尚未取得中间停车物理点，左右共用平均半径模型。"
        )
    if radius_cm < calibration.anchor_radius_cm:
        validated = False
        warning = (
            f"目标小于当前{calibration.anchor_radius_cm:.1f} cm可靠基线；"
            "内轮已经受被动拖行限制，继续减小命令比不能保证缩小半径。"
        )
        raw_command_ratio = calibration.anchor_command_ratio

    command_ratio = min(1.0, max(calibration.anchor_command_ratio,
                                 raw_command_ratio))
    reference_inner_counts = max(
        MIN_INNER_COUNTS, REFERENCE_OUTER_COUNTS * command_ratio
    )
    return TurnRecommendation(
        motion=motion,
        direction=direction,
        requested_radius_cm=radius_cm,
        required_actual_ratio=required_actual_ratio,
        recommended_command_ratio=command_ratio,
        reference_outer_counts=REFERENCE_OUTER_COUNTS,
        reference_inner_counts=reference_inner_counts,
        validated=validated,
        warning=warning,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="计算65 mm轮前进或倒车滚动转向的实车标定参数初值"
    )
    parser.add_argument("radius_cm", type=float, help="目标车体中心半径，单位cm")
    parser.add_argument(
        "--direction",
        choices=("left", "right", "both"),
        default="both",
        help="转向方向，默认同时计算左右",
    )
    parser.add_argument(
        "--motion",
        choices=("forward", "reverse"),
        default="forward",
        help="行驶方向，默认forward",
    )
    return parser.parse_args()


def print_recommendation(result: TurnRecommendation) -> None:
    direction_name = "左转" if result.direction == "left" else "右转"
    motion_name = "前进" if result.motion == "forward" else "倒车"
    status = "可进入低风险标定" if result.validated else "超出当前可靠范围"
    print(
        f"[{motion_name}{direction_name}] "
        f"目标中心半径: {result.requested_radius_cm:.1f} cm"
    )
    print(f"  所需实际内/外轮比: {result.required_actual_ratio:.4f}")
    print(
        "  建议SPEED_PID_PIVOT_INNER_RATIO: "
        f"{result.recommended_command_ratio:.4f}"
    )
    print(
        "  以外轮66 counts/20 ms参考时，内轮目标约: "
        f"{result.reference_inner_counts:.1f} counts/20 ms"
    )
    print("  FF0.70、60 deg/s、PWM1049先保持不变，只改变内轮比例。")
    print(f"  状态: {status}")
    print(f"  注意: {result.warning}")


def main() -> None:
    args = parse_args()
    directions = ("left", "right") if args.direction == "both" else (
        args.direction,
    )
    for index, direction in enumerate(directions):
        if index:
            print()
        print_recommendation(recommend(args.radius_cm, direction, args.motion))


if __name__ == "__main__":
    main()
