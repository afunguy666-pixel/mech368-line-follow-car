# MECH 368 巡线小车（三探头直角弯版，基于 v1.0-final）

MECH 368 期末项目：一辆由 Arduino Nano 33 BLE Sense Rev2 控制的双轮差速小车。小车用三对红外对管沿 50 mm 宽的黑线行驶（赛道只有直线和 90° 左/右直角弯），也可以用第二块 Nano 33 BLE 做成的倾斜遥控器通过蓝牙遥控。

> **当前状态（2026-12-06，独立巡线改版）**
> - 电机、编码器、蓝牙遥控：已在实物上测试通过（见 [测试记录](docs/bench-test-log-2026-12-06.md)）。
> - 独立巡线已通过 Nano 目标编译和旧地图六弯仿真，仍需实车验证。先看[上车与调参](docs/line-tuning.zh-CN.md)。BLE 两版保持原样。
> - 未完成：避障传感器、位姿估计（陀螺仪 + 里程计）、温度记录、电池电压监测（代码有，默认关闭）。

## 目录

| 路径 | 内容 |
|---|---|
| [`firmware/MECH368_LineFollow/`](firmware/MECH368_LineFollow/) | **主程序**：独立巡线（只烧小车，不需要遥控器）。最新、当前重点。 |
| [`firmware/ble-line-follow/`](firmware/ble-line-follow/) | 小车 + 遥控器版本：蓝牙遥控 + 巡线模式切换 + 人工接管计数。两块板都要烧。 |
| [`firmware/ble-drive-bench-tested/`](firmware/ble-drive-bench-tested/) | 只有蓝牙遥控（无巡线）的版本，已在实物上编译、上传并测试通过，作为基线保留。 |
| [`docs/wiring.md`](docs/wiring.md) | 全部 Arduino 引脚分配和接线方式（电源、DRV8833、编码器、红外对管）。 |
| [`docs/bench-test-log-2026-12-06.md`](docs/bench-test-log-2026-12-06.md) | 实物测试记录和改动说明（英文）。 |

独立巡线的[中文调参说明](docs/line-tuning.zh-CN.md)列出串口命令、状态和排查步骤。其他版本见各自目录的 README。

## 硬件

- 2 × Arduino Nano 33 BLE Sense Rev2（一块在车上，一块做遥控器）
- DRV8833 双路电机驱动
- 2 × 带霍尔编码器的减速电机（四倍频后每圈约 2780 计数，实测左 2798 / 右 2785）
- 3 × 红外对管 LTE-4206（发射）+ LTR-4206（接收），车前缘横排，左右各距中心约 35 mm
- 6 V 电池，100 µF 电容
- 独立巡线默认采用 [Rev4 前驱 CAD](https://github.com/afunguy666-pixel/mech368-final-project/blob/codex/rev4-front-drive/hardware/vehicle/rev4/geometry.json) 的 45 mm 轮径、估算轮距 103.47 mm。原车实测 44 / 80 mm 可设 `USE_REV4_GEOMETRY = false`
- 没有 PCB，全部为直接接线

## Arduino 引脚一览（小车）

| 引脚 | 用途 |
|---|---|
| D5 / D6 | 左电机 → DRV8833 AIN1 / AIN2（AO1/AO2 接左电机） |
| D9 / D10 | 右电机 → DRV8833 BIN1 / BIN2（BO1/BO2 接右电机） |
| D4 / D7 | 左编码器 A / B |
| D2 / D3 | 右编码器 A / B |
| A0 / A1 / A2 | 红外接收：左 / 中 / 右（黑线读数高） |
| A7、D8 | 电池分压检测和低电量 LED（预留，代码默认关闭） |
| 板载 RGB、橙色 LED | 状态显示 |
| 板载 APDS9960 | 挥手手势：启动 / 停止 / 解除急停 |

遥控器：D2 = 急停按钮（接 GND），D3 = 巡线模式按钮（接 GND，可选），板载 IMU 读倾角，板载 APDS9960 遮挡 = 急停。

详细接线（含电源和红外电路）见 [`docs/wiring.md`](docs/wiring.md)。

## 工作原理

- **独立巡线轮速闭环**每 20 ms 更新两轮 PI，限制加速度和最高轮速。堵转 1 s 或持续反向 0.5 s 会停车。
- **巡线**每 5 ms 读三路手动阈值。中黑时向前，左右轮最多各微调 9%。单侧连续 4 次黑只记方向，等中白才原地转。
- **回线**由中探头确认。默认用编码器忽略刚起转时扫回的旧边。无标记丢线则慢速搜索，左右同时黑默认直行。
- **验证**见[地图回放](tests/COURSE.md)与[状态测试](tests/states.cpp)。
- **蓝牙遥控**：遥控器为 BLE 主机，20 Hz 发送指令；俯仰 → 前进速度，横滚 → 转向。超过 500 ms 收不到有效数据包，小车立即停车（失联保护）。遮住遥控器传感器或按 D2 = 急停，在小车上方挥手解除。

## 使用方法（独立巡线）

1. Arduino IDE → 开发板管理器安装 **Arduino Mbed OS Nano Boards**，开发板选 **Arduino Nano 33 BLE**。库管理器安装 **Arduino_APDS9960**（遥控版本还需要 **ArduinoBLE** 和 **Arduino_BMI270_BMM150**）。
2. 打开 `firmware/MECH368_LineFollow/MECH368_LineFollow.ino`，架空车轮，在 115200 串口发 `s` 停车。按默认输出逐路填写文件顶部 `WHITE_ON` / `BLACK_ON`，重新上传。
3. 车居中时应读到白、黑、白。通电后中黑持续 3 秒自动启动。挥手或发 `a` 切换启停，`s` 停车。
4. 先检查两轮转向，再跑直线和左右弯。见[中文调参说明](docs/line-tuning.zh-CN.md)。

## 已知问题和后续工作

- 旧版实车曾在直线上立即左偏。新版需要核对实际黑白阈值、轮速与出弯姿态。
- 三探头沿车前缘横排。车前缘在轴前 54.5 mm。若装在支架上，光斑可能更靠前，装好后量取。
- 遥控器的接近传感器急停比较灵敏，手指靠近就会触发，握遥控器时拿边缘。
- 一次拔插 USB 后小车板曾无法上电，原因（线缆或短路）尚未查明。
- 避障、位姿估计、温度记录、电池监测尚未实现。

## 课程要求

项目要求见课程发布的 MECH 368 Final Project 说明（PDF 未放入本仓库）。
