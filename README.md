# stm32循迹避障小车

四轮差速小车，基于 STM32F103C8T6、前排五路灰度探头、中排四路循迹探头和 AT8236 四路编码器驱动板。前排选择路线，中排辅助对齐底盘，舵机带动 HC-SR04 测距。无需蓝牙即可运行。

## 短赛道版本

[短赛道循迹、避障与抗干扰验证](提速与计时.md) 说明环岛分叉、避障回线、车速标定和停车后查询 `MOTION` 的方法。标定前平均前进轮令上限为 160，标定后普通巡航上限为 285，稳态估速上限为 145 mm/s。环岛、路口和接近障碍时单独限速。控制程序以现有赛道顺序为前提。仿真用时和最小间距需要在实车上复核。

## 从这里开始

1. 对照 [接线说明](接线说明.md) 和 [引脚与参数](User/car_config.h) 检查接线。前排从左到右为 OUT5 至 OUT1，中排从左到右为 X1 至 X4。
2. 用 Keil µVision 打开 [Project.uvprojx](Project.uvprojx)，选择 Target 1，执行 Rebuild。验证环境为 ARM Compiler 5.06，工程使用 STM32F1 标准外设库。
3. 通过 SWD 下载生成的 `Objects/Project.hex`。固件会自动起步，第一次上电先架空车轮，检查方向、传感器极性和舵机正前方。
4. 直接用浏览器打开 [route.html](route.html) 预览赛道。实车停车后，USB 转 TTL 串口使用 115200、8N1，发送 `TRACE` 加换行，保存输出并导入页面。回放后需复位才能再次发车。

## 运行过程

发车 → 下方十字 → 环岛 → 连接段和避障 → 左上交叉小圈 → 下方十字 → 停止区。小圈出口保持中央见黑并记录左一、左二、右二、右一的扫线顺序。停止区确认后按两前轮平均行程再走 100 mm，距离由 `FINISH_RUN_MM` 决定。

| 模块 | 代码与用途 |
|---|---|
| 路线控制 | [main.c](User/main.c) 每 1 ms 采集交叉信号，每 10 ms 执行控制 |
| 循迹 | [sensor.c](User/sensor.c) 多数表决与选线，[pid.c](User/pid.c) Q8 定点控制 |
| 速度控制 | [pace.c](User/pace.c) 编码器标定、弯道差速、统一限速及发车计时 |
| 避障 | [avoid.c](User/avoid.c) 分段绕行与回线，[ultrasonic.c](User/ultrasonic.c) 测距与舵机 |
| 电机 | [at8236.c](User/at8236.c) USART1 命令和编码器反馈 |
| 调试 | [bluetooth.c](User/bluetooth.c) USART3 命令、[oled.c](User/oled.c) 状态显示、[MATLAB](matlab/) 调参 |

调试命令使用大写并以换行结束。用 `TIMING` 查看最长控制耗时、漏拍和串口丢行，用 `ENC` 查驱动板回包，用 `SONAR ON` 和 `SONAR OFF` 切换测距输出。

## 回放验证

Windows 安装 GCC 并加入 PATH 后，在工程根目录的 PowerShell 运行以下命令。

```powershell
.\tests\run_replay.ps1
```

安装 Python 3 后可以用以下命令增加整圈、连续短弯和舵机联动测试，结果保存在 `Objects/pace_results.csv`。

```powershell
.\tests\run_replay.ps1 -Full
```

还可以指定随机种子，追加环岛、组合干扰和障碍后 550 mm 与 600 mm 接弯的对照测试。

```powershell
.\tests\run_replay.ps1 -Full -ExtraSeed 407136 -ShortSeed 170709
```

全程回放单独记录 `under_60s`，如需额外执行旧版一分钟验收，加 `-RequireMinute`。基础用例覆盖 OLED、舵机、速度标定和路线控制。硬件回放使用简化模型，连续多障碍与不同编码器回传周期下仍可能丢线。更换轮胎或赛道需要重新验证。独立阶跃试验使用 test_main.c，与正式 main.c 分开编译。

[原理与调试记录](小车固件原理与调试手册.md) 和 [早期避障验收记录](避障检查与验收.md) 保留设计背景。请以当前源码为准。Library 和 Start 中的 ST、Arm 组件保留各自原始版权声明，未为这些文件另行授权。
