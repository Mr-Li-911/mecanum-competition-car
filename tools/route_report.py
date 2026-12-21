"""Compare matching stationary-to-stationary legs. Offline only, no motor commands."""
import argparse
import csv
from pathlib import Path
from statistics import median

COLUMNS = ("leg,axis,held_ms,sample_ms,forward_dmm,left_dmm,yaw_cdeg,"
           "raw_forward_dmm,raw_left_dmm,brake_forward_dmm,brake_left_dmm,"
           "brake_yaw_cdeg,recheck").split(",")
NAMES = dict(zip("FBLRQE", ["前进", "后退", "左移", "右移", "左转", "右转"]))


def read_legs(path):
    rows = []
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != COLUMNS:
            raise ValueError(f"{path} 需要 Android 导出的 -legs.csv")
        for i, row in enumerate(reader, 1):
            if None in row or row["axis"] not in NAMES:
                raise ValueError(f"{path} 第 {i} 段格式有误")
            values = {k: int(v) if k != "axis" else v for k, v in row.items()}
            if values["leg"] != i or values["recheck"] not in (0, 1):
                raise ValueError(f"{path} 第 {i} 段缺失、重复或标记无效")
            rows.append(values)
    if not rows:
        raise ValueError(f"{path} 没有完整路段")
    return rows


def compare(runs):
    axes = [r["axis"] for r in runs[0]]
    if any([r["axis"] for r in run] != axes for run in runs):
        raise ValueError("多次测线的段数或方向不同，请先逐段对照")
    for i, group in enumerate(zip(*runs), 1):
        axis = axes[i - 1]
        turn = axis in "QE"
        key = "yaw_cdeg" if turn else "left_dmm" if axis in "LR" else "forward_dmm"
        scale = 100 if turn else 10
        values = [leg[key] / scale for leg in group]
        extent = max(values) - min(values)
        sign = -1 if axis in "BRE" else 1
        suspect = (any(leg["recheck"] for leg in group) or min(sign*x for x in values) <= 0
                   or extent > (1 if turn else 10))
        def mid(k):
            return median(leg[k] for leg in group)
        yield (i, axis, mid("forward_dmm")/10, mid("left_dmm")/10, mid("yaw_cdeg")/100,
               mid("brake_"+key)/scale, extent, suspect)


def report(rows):
    yield "段  动作    前进mm    左移mm   左转°    制动余程    主轴极差    建议"
    for i, axis, x, y, angle, tail, spread, flag in rows:
        unit = "°" if axis in "QE" else "mm"
        action = "复测" if flag else "对照标线"
        yield (f"{i:02d}  {NAMES[axis]}  {x:8.1f} {y:8.1f} {angle:7.2f} "
               f"{tail:+8.2f}{unit} {spread:8.2f}{unit}    {action}")


def header(rows):
    yield "/* IMU estimates only. Check each leg against field marks before use. */"
    yield "#pragma once"
    yield "typedef struct { char axis; float forward_mm, left_mm, yaw_deg; int recheck; } survey_leg_t;"
    yield "static const survey_leg_t survey_estimates[] = {"
    for _, axis, x, y, h, _, _, flag in rows:
        yield f"    {{'{axis}', {x:.2f}f, {y:.2f}f, {h:.3f}f, {int(flag)}}},"
    yield "};"


def main():
    parser = argparse.ArgumentParser(description="汇总一次或多次同路线的 IMU 路段测量")
    parser.add_argument("logs", type=Path, nargs="+")
    parser.add_argument("--header", type=Path, help="新建只含估算数据的 C 头文件")
    args = parser.parse_args()
    try:
        rows = list(compare([read_legs(f) for f in args.logs]))
        print(f"共 {len(args.logs)} 次。显示各段起步车体系的中位数，正号为前、左、逆时针。")
        print("\n".join(report(rows)))
        print("单次极差为零不代表准确。制动余程从主控收到松手指令时算起。")
        if args.header:
            with args.header.open("x", encoding="utf-8") as output:
                output.write("\n".join(header(rows))+"\n")
    except (OSError, ValueError, TypeError, csv.Error) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
