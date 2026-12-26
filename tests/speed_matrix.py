"""一键批量重放。先运行 tests/run_replay.ps1 -Full 编译对应的主机程序。
用时取自模拟的系统节拍，主机运行快慢不会改变车上的计时结果。
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from statistics import median
import csv
import re
from random import Random
import subprocess
import sys

# 这些是试验点，不能当成对实车电机的测量。
OUT = Path(__file__).resolve().parents[1] / "Objects"
LAP_GAINS = (.26, .28, .30, .31, .32, .33, .34, .35, .36, .38, .40, .45, .50, .60, .70, .80, .90, 1.)
BEND_GAINS = (.28, .32, .36, .50, .70, .90)
LAGS = (0, .04, .08, .12)  # 电机一阶响应时间，单位秒。


def run(case):
    group, args = case
    if group.startswith("tangent"):
        name = "tangent.exe"
    elif group.startswith("arc") or group == "servo":
        name = "servo_lap.exe"
    else:
        name = "lap.exe" if group == "lap" else "bend.exe"
    exe = OUT / name
    # 每条用例都重新启动进程，静态变量等同于单片机复位。
    result = subprocess.run([str(exe), *map(str, args)], capture_output=True,
                            text=True, errors="replace", timeout=10)
    text = result.stdout.strip().splitlines()
    line = text[-1] if text else (result.stderr or "no output").strip()
    time = re.search(r"\b(?:time|t)=([0-9.]+)", line)
    seconds = float(time[1]) if time else None
    # 按低速版验收路线与平顺性，60秒成绩单独列出，保留旧版可选计时判据。
    complete = result.returncode == 0 and seconds is not None
    minute = complete and seconds < 60.0 if group in ("lap", "servo") else None
    return group, " ".join(map(str, args)), complete, seconds, line, minute


def ring_cases():
    """模拟完整环岛和出入两处分叉。所有坐标均由实际轮令积分。"""
    yield from paired_ring_cases((300213, 300214))
    yield from product_cases("tangent", (.28, .32, .4, .6, .9), LAGS, (320,), (6, 8),
                             (0,), (0,), (0,), (0, 5))
    yield from product_cases("tangent_geometry", (.3, .5, .8), (.04, .10), (280, 320, 360),
                             (5.5, 7, 9), (-4, 0, 3), (0,), (0, 41), (0,))
    yield from product_cases("tangent_bias", (.27, .38, .75, .95), (0, .08, .14), (320,), (6, 8),
                             (0,), (-.04, 0, .04), (0, 37), (3,))
    # 额外一段假分叉，叠加左右编码器误差。0 为无干扰对照。
    yield from product_cases("tangent_false", (.32, .6, .86), (.04, .12), (320,), (6, 8),
                             (0,), (0,), (0,), (2,), (.94, 1, 1.06), (-.02, 0, .02), (0, 16, 20, 18))
    for seed in (124, 125):
        rng = Random(seed)
        for _ in range(320):
            yield "tangent_radius", (rng.randint(27, 96)/100, rng.randint(0, 13)/100,
                  rng.randint(275, 370), rng.randint(55, 90)/10, rng.randint(-4, 3),
                  rng.randint(-35, 35)/1000, rng.choice((0, 0, 37, 51)), rng.randrange(10))


def paired_ring_cases(seeds):
    # 两辆虚拟车有相同的几何、轮速与编码器误差，只改变额外黑线是否出现。
    for seed in seeds:
        rng = Random(seed)
        for _ in range(480):
            car = (rng.randint(28, 96)/100, rng.randint(0, 13)/100, rng.randint(285, 350),
                   rng.randint(57, 86)/10, rng.randint(-3, 2), rng.randint(-25, 25)/1000,
                   rng.choice((0, 0, 0, 53)), rng.randrange(10), rng.randint(95, 105)/100,
                   rng.randint(-17, 17)/1000)
            noise = rng.choice((16, 18, 20))
            window = (rng.randint(365, 530)/100, rng.randint(2, 7)/100)
            yield "tangent_control", (*car, 0, *window)
            yield "tangent_random", (*car, noise, *window)


def product_cases(group, *values):
    for arguments in product(*values):
        yield group, arguments


def burst_cases(seed, count):
    """同一模拟车进入后半圈后，一段时间只读到干扰线，部分用例再丢一帧编码器。"""
    rng = Random(seed)
    for _ in range(count):
        car = (rng.randint(28, 96)/100, rng.randint(0, 13)/100, rng.randint(285, 350),
               rng.randint(57, 86)/10, rng.randint(-3, 2), rng.randint(-25, 25)/1000,
               rng.choice((0, 0, 0, 53)), rng.randrange(10), rng.randint(95, 105)/100,
               rng.randint(-17, 17)/1000)
        noise = rng.choice((0, 8, 12, 16, 18, 20, 24, 28, 31))
        start = rng.randint(360, 530)/100
        ticks = rng.randint(2, 15)
        yield "tangent_burst", (*car, noise, start, ticks, rng.randint(0, 1))


def obstacle_cases():
    """改变障碍厚度与左边缘，叠加测距误差、角度误差、掉帧和前排漏读。"""
    yield from product_cases("arc_box", (.28, .38, .6, .9), (10,), (.04, .12), (1,), ("curve",),
                             (600,), (-1, 1), (150,), (6,), (0,), (0,), (0,), (-4, 0, 4),
                             (20, 50, 80, 110), (80, 100, 115), (0,), (0,))
    rng = Random(714912)
    for _ in range(240):
        yield "arc_shape", (rng.randint(27, 98)/100, 10, rng.randint(1, 13)/100, rng.randrange(7),
              "curve", 600, rng.choice((-1, 1)), rng.choice((150, 180, 230)), rng.randint(60, 80)/10,
              0, rng.choice((0, 0, 53)), rng.randint(-25, 25)/1000, rng.randint(-4, 4),
              rng.randrange(20, 111), rng.randrange(80, 116), 0, 0)
    yield from sonar_cases(((714326, 320),), paired=False)
    yield from sonar_cases(((712326, 112), (712327, 112)), paired=True)


def sonar_cases(batches, paired):
    for seed, count in batches:
        rng = Random(seed)
        for _ in range(count):
            car = (rng.randint(27, 98)/100, 10, rng.randint(1, 13)/100, rng.randrange(7),
                   "curve", rng.choice((550, 600, 670)), rng.choice((-1, 1)), rng.choice((150, 180, 230)),
                   rng.randint(55, 85)/10, 0, rng.choice((0, 0, 53)), rng.randint(-30, 30)/1000,
                   rng.randint(-4, 4), rng.randrange(20, 121), rng.randrange(80, 116),
                   rng.choice((0, -1, 1)), rng.randint(-3, 3))
            if not paired:
                yield "arc_sonar", car
            else:
                # 同场景依次跑无故障、五类单独干扰、漏包与漏波及前排遮挡同时出现。
                for fault, label in enumerate(("control", "encoder", "echo", "reflection", "missing", "blank", "combined")):
                    yield "arc_" + label, (*car, fault)


def short_exit_cases(seed, count=1200):
    """固定同一组车况，只变障碍到下一处弯的距离。每处再分别开关组合干扰。"""
    for group, args in sonar_cases(((seed, count),), paired=True):
        if group not in ("arc_control", "arc_combined"):
            continue
        for distance in (550, 600):
            yield f"{group}_short{distance}", (*args[:5], distance, *args[6:])


def boundary_cases():
    """曾暴露提前出环、错过切点或车尾净空不足的边界，保留原始测例。"""
    # 入环窄白缝、后方右侧短暂串线、中央与分叉重叠，以及全黑后重新压到窄线。
    for args in (
        (.81, .13, 349, 6, 2, .01, 0, 1, 1.04, -.009, 18, 3.84, .07),
        (.34, .10, 335, 6.3, -3, -.014, 0, 3, .98, -.017, 16, 4.83, .05),
        (.83, .04, 349, 6.2, 2, -.015, 0, 6, 1.05, -.017, 24, 4.31, .04),
        (.79, .11, 333, 5.9, 0, .023, 0, 8, .98, .008, 28, 4.11, 4, 1),
        (.61, .13, 340, 7.5, 1, -.015, 0, 0, 1.02, -.008, 20, 4.92, .07),
        (.80, .07, 350, 5.9, 0, -.007, 0, 9, 1, .002, 31, 3.95, 5, 0),
    ):
        yield "tangent_boundary", args
    # 障碍左缘靠近车尾。复核编码器丢包、漏波、异常反射与叠加干扰。
    for fault in (1, 6):
        yield "arc_boundary", (.96, 10, .07, 3, "curve", 670, -1, 230, 6.3, 0, 0,
                               -.005, -3, 77, 113, -1, 2, fault)
    for fault in (2, 3):
        yield "arc_boundary", (.95, 10, .02, 1, "curve", 600, -1, 150, 7.9, 0, 0,
                               -.025, -1, 72, 114, 0, 2, fault)


def main():
    parser = argparse.ArgumentParser(description="回放循迹、环岛分叉与绕障，检查路线、停顿、限幅及回线位置")
    parser.add_argument("--require-minute", action="store_true", help="额外执行原来全程小于60秒的要求")
    parser.add_argument("--extra-seed", type=int,
                        help="在基准回放之后追加随机工况，记录种子可以复现")
    parser.add_argument("--short-seed", type=int, help="追加两种短直道和联合干扰的成对回放")
    options = parser.parse_args()
    # 编码器每50或100 ms回一帧，初始相位偏移0、20或40 ms。
    cases = [("lap", a) for a in product(LAP_GAINS, (5, 10), LAGS, (0, 2, 4))]
    # 真实扫掠状态机和编码器查询判据。70 ms 测距周期的起始相位逐拍错开。
    cases += [("servo", a) for a in product(LAP_GAINS, (10,), LAGS, range(7))]
    # 绕障、回线和紧接的弯道共用同一辆模拟车，不能在阶段之间重新摆正。
    cases += [("arc", a) for a in product((.26, .28, .32, .36, .45, .70, .90, 1.), (10,),
              LAGS, (0, 2, 4), ("curve",), (600,), (1, -1), (150,), (6, 8), (0,), (0,))]
    # 第2批将直线缩到550或600 mm，每37拍漏读1拍。第3批持续清除速度标定。
    stress = ((.26, .32, .70, .90), (10,), (0, .08, .12), (0, 4), ("curve",))
    cases += [("arc_gap", a) for a in product(*stress, (550, 600), (1,), (150, 230), (6,), (0,), (37,))]
    cases += [("arc_uncal", a) for a in product(*stress, (600,), (1, -1), (150,), (6,), (1,), (0,))]
    # 额外注入左右轮反向的2%或4%偏差，另一组只给初始横向偏移，便于定位误差来源。
    skew = ((.28, .32, .50, .90), (10,), (.04, .08, .12))
    arc = (("curve",), (600,), (1, -1), (150,), (6,), (0,), (0,))
    cases += [("arc_bias", a) for a in product(*skew, (0, 3), *arc, (-.04, -.02, .02, .04), (0,))]
    cases += [("arc_offset", a) for a in product(*skew, (2, 5), *arc, (0,), (-5, 5))]
    # 喂给弯道模型的只有几何量与左右方向，位图由轮速积分后的车身姿态计算。
    cases += [("bend", a) for a in product(BEND_GAINS, LAGS, (1, -1), (150, 230, 320), (6, 8))]
    for sign, radii in ((1, (320,)), (-1, (190, 230))):
        cases += [("circle", (*a, "circle")) for a in product(BEND_GAINS, LAGS, (sign,), radii, (6, 8))]
    # 直道标定完成后，模拟入环和交叉小圈时的左右负荷不均和偶发漏检。
    for sign, radii in ((1, (320,)), (-1, (190, 230))):
        cases += [("circle_bias", a) for a in product((.28, .32, .70, .90), (.04, .08, .12),
                  (sign,), radii, (6, 8), ("circle",), (-.04, -.02, .02, .04), (0, 37))]
    # 同向或反向接第二个急弯。最短直道只有40 mm，不能一见中线就冲刺。
    cases += [("pair", a) for a in product((.26, *BEND_GAINS), LAGS, (1, -1),
                  (150, 230), (6, 8), ("S", "U"), (40, 100, 200))]
    cases.extend(ring_cases())
    cases.extend(burst_cases(586503, 1600))
    cases.extend(obstacle_cases())
    cases.extend(boundary_cases())
    if options.extra_seed is not None:
        # 保持基准集不变。新工况单列统计，未通过的行也写入 CSV。
        seed = options.extra_seed
        print(f"Extra seed {seed}")
        for suite in (paired_ring_cases((seed, seed+1)),
                      sonar_cases(((seed+2, 112), (seed+3, 112)), paired=True),
                      burst_cases(seed+4, 1600)):
            cases.extend((group+"_extra", args) for group, args in suite)
    if options.short_seed is not None:
        print(f"Short exit seed {options.short_seed}")
        cases.extend(short_exit_cases(options.short_seed))
    with ThreadPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(run, cases))
    # 保存所有原始结果，不能只报告成功样本。
    with (OUT / "pace_results.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(("group", "arguments", "pass", "seconds", "diagnostic", "complete", "under_60s"))
        for group, args, complete, seconds, line, minute in rows:
            passed = complete and (not options.require_minute or minute is not False)
            writer.writerow((group, args, passed, seconds, line, complete, minute))
    for group in dict.fromkeys(row[0] for row in rows):
        items = [r for r in rows if r[0] == group]
        arrived = [r[3] for r in items if r[2]]
        print(f"{group}: {len(arrived)}/{len(items)} complete", end="")
        if arrived:
            print(f"  completed min/median/max {min(arrived):.2f}/{median(arrived):.2f}/{max(arrived):.2f} s", end="")
        print()
    # 区分整趟没有有效回波和试验中人为擦除了一次回波，便于核实覆盖率。
    no_echo = sum(group.startswith("arc_echo") and "inj=0 " in log
                  for group, _, _, _, log, _ in rows)
    if no_echo:
        print(f"Echo fault had no valid side echo to remove in {no_echo} scenes")
    failures = [r for r in rows if not r[2]]
    laps = [r for r in rows if r[5] is not None]
    over = [r for r in laps if r[2] and not r[5]]
    for case in failures[:8]:
        print("INCOMPLETE", case, file=sys.stderr)
    print(f"Under 60 s: {sum(bool(r[5]) for r in laps)}/{len(laps)}",
          "(required)" if options.require_minute else "(reference only)")
    return int(bool(failures or (options.require_minute and over)))


if __name__ == "__main__":
    sys.exit(main())
