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
import subprocess
import sys

# 这些是试验点，不能当成对实车电机的测量。
OUT = Path(__file__).resolve().parents[1] / "Objects"
LAP_GAINS = (.26, .28, .30, .31, .32, .33, .34, .35, .36, .38, .40, .45, .50, .60, .70, .80, .90, 1.)
BEND_GAINS = (.28, .32, .36, .50, .70, .90)
LAGS = (0, .04, .08, .12)  # 电机一阶响应时间，单位秒。


def run(case):
    group, args = case
    name = "servo_lap.exe" if group.startswith("arc") or group == "servo" else (
        "lap.exe" if group == "lap" else "bend.exe")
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


def main():
    parser = argparse.ArgumentParser(description="回放低速循迹与避障，检查路线、停顿、限幅及回线位置")
    parser.add_argument("--require-minute", action="store_true", help="额外执行原来全程小于60秒的要求")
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
    with ThreadPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(run, cases))
    # 保存所有原始结果，不能只报告成功样本。
    with (OUT / "pace_results.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(("group", "arguments", "pass", "seconds", "diagnostic", "complete", "under_60s"))
        for group, args, complete, seconds, line, minute in rows:
            passed = complete and (not options.require_minute or minute is not False)
            writer.writerow((group, args, passed, seconds, line, complete, minute))
    for group in ("lap", "servo", "arc", "arc_gap", "arc_uncal",
                  "arc_bias", "arc_offset", "bend", "circle", "circle_bias", "pair"):
        items = [r for r in rows if r[0] == group]
        arrived = [r[3] for r in items if r[2]]
        print(f"{group}: {len(arrived)}/{len(items)} complete", end="")
        if arrived:
            print(f"  completed min/median/max {min(arrived):.2f}/{median(arrived):.2f}/{max(arrived):.2f} s", end="")
        print()
    failures = [r for r in rows if not r[2]]
    laps = [r for r in rows if r[5] is not None]
    over = [r for r in laps if r[2] and not r[5]]
    for case in failures[:8]:
        print("INCOMPLETE", case, file=sys.stderr)
    print(f"Under 60 s: {sum(bool(r[5]) for r in laps)}/{len(laps)}",
          "(required)" if options.require_minute else "(reference only, low-speed profile)")
    return int(bool(failures or (options.require_minute and over)))


if __name__ == "__main__":
    sys.exit(main())
