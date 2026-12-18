"""一键批量重放。先运行 tests/run_replay.ps1 -Full 编译对应的主机程序。
用时取自模拟的系统节拍，主机运行快慢不会改变车上的计时结果。
"""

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
    name = {"lap": "lap.exe", "servo": "servo_lap.exe"}.get(group, "bend.exe")
    exe = OUT / name
    # 每条用例都重新启动进程，静态变量等同于单片机复位。
    result = subprocess.run([str(exe), *map(str, args)], capture_output=True,
                            text=True, errors="replace", timeout=10)
    text = result.stdout.strip().splitlines()
    line = text[-1] if text else (result.stderr or "no output").strip()
    time = re.search(r"\b(?:time|t)=([0-9.]+)", line)
    seconds = float(time[1]) if time else None
    # 计时只给完整通过起步、圆环、障碍、小圈、返程和停车的用例打分。
    ok = result.returncode == 0 and seconds is not None
    if group in ("lap", "servo"):
        ok = ok and seconds < 60.0
    return group, " ".join(map(str, args)), ok, seconds, line


def main():
    # 编码器每50或100 ms回一帧，初始相位偏移0、20或40 ms。
    cases = [("lap", a) for a in product(LAP_GAINS, (5, 10), LAGS, (0, 2, 4))]
    # 真实扫掠状态机和编码器查询判据。70 ms 测距周期的起始相位逐拍错开。
    cases += [("servo", a) for a in product(LAP_GAINS, (10,), LAGS, range(7))]
    # 喂给弯道模型的只有几何量与左右方向，位图由轮速积分后的车身姿态计算。
    cases += [("bend", a) for a in product(BEND_GAINS, LAGS, (1, -1), (150, 230, 320), (6, 8))]
    for sign, radii in ((1, (320,)), (-1, (190, 230))):
        cases += [("circle", (*a, "circle")) for a in product(BEND_GAINS, LAGS, (sign,), radii, (6, 8))]
    # 同向或反向接第二个急弯。最短40 mm直道只需约0.16秒，不能一见中线就冲刺。
    cases += [("pair", a) for a in product((.26, *BEND_GAINS), LAGS, (1, -1),
                  (150, 230), (6, 8), ("S", "U"), (40, 100, 200))]
    with ThreadPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(run, cases))
    # 保存所有原始结果，不能只报告成功样本。
    with (OUT / "pace_results.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(("group", "arguments", "pass", "seconds", "diagnostic"))
        writer.writerows(rows)
    for group in ("lap", "servo", "bend", "circle", "pair"):
        items = [r for r in rows if r[0] == group]
        good = [r[3] for r in items if r[2]]
        print(f"{group}: {len(good)}/{len(items)} passed", end="")
        if good:
            print(f"  min/median/max {min(good):.2f}/{median(good):.2f}/{max(good):.2f} s", end="")
        print()
    failures = [r for r in rows if not r[2]]
    for case in failures[:8]:
        print("FAIL", case, file=sys.stderr)
    return int(bool(failures))


if __name__ == "__main__":
    sys.exit(main())
