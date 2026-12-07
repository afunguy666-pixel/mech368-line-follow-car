# MECH368 双探头 USB 串口协议 V1

本版沿用左右 PWM 驱动和陀螺仪转角找线。编码器提供轮速与里程测量。所有 PWM 均以车轮向前为正，单位为 8 位 PWM 计数。左探头接 A2，右探头接 A0，12 位 ADC 黑高白低。

参考实现见 [Python 编解码器](../tools/host/protocol/codec.py)、[命令、事件和错误字典](../tools/host/protocol/definitions.py)、[固件收发器](../firmware/MECH368_TwoProbe/HostLink.cpp) 和 [协议测试](../tools/host/tests/test_protocol.py)。

## 1. 建立连接

1. Windows 选择实际 COM 口，默认 COM9、115200、8N1。关闭同时占用该端口的串口监视器。
2. 首帧发送 HELLO，版本 1，seq 取 2。完整字节为 `AA 55 06 00 01 02 00 00 00 01 80`，避开旧固件的单字符控制指令。
3. 收到成功 RESULT 并核对版本后，发送 PARAM_LIST。按 ID 收集参数，收到最终 RESULT 时核对条数。
4. 发送 SET_TELEMETRY，开关 1，周期通常为 20 ms。遥测开关独立于事件。
5. 连接断开后重新握手、读取参数并建立新会话。

上电兼容文本命令。进入二进制模式后，旧指令独占一行，以 LF 或 CRLF 结束。发送 `h` 可切回文本模式。文本命令没有事务编号，不能依赖 ACK。输入 HEX 时应发送完整帧。

| 文本 | 动作 |
|---|---|
| `1` 或 `a` | 两路均判黑、校准完成且处于巡线待机时启动 |
| `0` 或 `s` | 停车 |
| `g` | 停车后校准陀螺仪，用于清除找线故障 |
| `v` | 切换文本状态输出 |
| `w` | 双轮以最高 55 PWM 运行 500 ms |
| `h` 或 `?` | 显示帮助，切回文本模式 |

## 2. 外层帧

多字节数值均为小端。下文 u8/u16/u32 表示无符号整数，i16/i32 表示有符号整数。表中命令码、事件码和错误码按十六进制书写。参数 ID 和状态编号按十进制书写。

| 类型 | 按发送顺序排列的字段 |
|---|---|
| 命令和返回 | `AA 55`、LEN:u16、CMD:u8、SEQ:u32、DATA、CRC:u8 |
| 主动上报 | `AA 55`、LEN:u16、CMD:u8、DATA、CRC:u8 |

- LEN 包括 CMD、存在时的 SEQ 和全部 DATA。最大 512，完整帧长为 LEN + 5。
- CMD 小于 90 时有 SEQ。主机使用 1 至 4294967295，0 留给车端内部调用。同一会话不能重用仍可能收到返回的编号。
- CRC-8/SMBUS 覆盖 LEN 两字节至 DATA 末尾，初值 00，多项式 07，高位先行，无反转，最终异或 00。ASCII `123456789` 的结果为 F4。
- DATA 中允许出现帧头或换行。解析器按长度切帧，遇到非法长度、错误 CRC 或半包停顿约 250 ms 时重新搜索帧头。CRC 失败时整帧的 SEQ 均不可信。
- 下文的 JSON 指 UTF-8 对象，直接占用 DATA 剩余部分，不含终止符。可选对象无字段时可省略。高频遥测采用固定长度二进制。

### 示例事务

```text
TX      AA 55 05 00 10 2A 00 00 00 CA
ACK     AA 55 06 00 80 2A 00 00 00 10 4F
RESULT  AA 55 0B 00 82 2A 00 00 00 10 00 10 27 00 00 82
```

这三帧对应 seq 42 的启动命令，在车端运行至 10000 ms 时返回成功。实际命令可附加 JSON，LEN 和 CRC 随内容变化。

## 3. 命令与返回

| CMD | 名称 | 中文 | DATA |
|---|---|---|---|
| 01 | HELLO | 握手 | version:u8，取 1 |
| 02 | PING | 回显 | 0 至 128 字节，RESULT 的 hex 字段回显 |
| 03 | GET_STATUS | 读取状态 | 空 |
| 10 | START | 启动巡线 | 空 |
| 11 | STOP | 停车 | 空 |
| 12 | ESTOP | 急停锁存 | 空 |
| 13 | CLEAR_ESTOP | 解除锁存，另行启动 | 空 |
| 14 | CAL_GYRO | 陀螺仪校准 | 空 |
| 15 | SAMPLE_BLACK | 黑线采样 | count:u16，1 至 1000 |
| 16 | SAMPLE_WHITE | 木板采样 | count:u16，1 至 1000 |
| 17 | SET_MODE | 模式 | mode:u8，0 巡线，1 手动 |
| 18 | MANUAL_PWM | 手动驱动 | left:i16、right:i16 |
| 19 | WHEEL_TEST | 轮子测试 | wheel:u8、pwm:i16、duration_ms:u16，轮子 0 左、1 右、2 双轮，持续 1 至 5000 ms |
| 1A | SET_TELEMETRY | 设置遥测 | enabled:u8 取 0 或 1、period_ms:u16 取 10 至 2000 |
| 20 | PARAM_LIST | 读取全表 | 空 |
| 21 | PARAM_GET | 读取单项 | id:u16 |
| 22 | PARAM_SET | 设置单项 | id:u16、type:u8、value:4 字节 |
| 23 | PARAM_SET_BATCH | 整组设置 | count:u8，后接 count 组完整的 PARAM_SET 数据 |
| 24 | PARAM_SAVE | 保存当前值至 Flash | 空，停车执行 |
| 25 | PARAM_DEFAULTS | 恢复 RAM 出厂值 | 空，停车执行 |
| 26 | PARAM_RELOAD | 从 Flash 重新加载 | 空，停车执行 |

手动模式下持续刷新轮子指令。松键发送两轮零值，超过约 300 ms 缺少更新时车端停车。手动及轮测指令的 PWM 绝对值须在 MAX_PWM 以内。校准、采样及轮测完成后才返回最终结果。采样间隔至少 5 ms。成功返回实际 count 以及左右两路的均值、最小值、最大值和标准差，例如 `left_mean`、`left_min`、`left_max`、`left_std`。

| CMD | 返回 | DATA |
|---|---|---|
| 80 | ACK | original_cmd:u8，表示已收到完整命令 |
| 81 | PROGRESS | original_cmd:u8、progress_type:u8、可选 JSON。0 为执行进度，1 为参数数据 |
| 82 | RESULT | original_cmd:u8、code:u8、t_ms:u32、可选 JSON。code 为 0 表示成功 |
| 90 | TELEMETRY | 固定 72 字节，见下表 |
| 91 | EVENT | t_ms:u32、event_id:u8、param_revision:u32、可选 JSON |
| 92 | DEVICE_INFO | 设备启动信息 JSON，预留 |
| 93 | PARAM_CHANGED | 参数生效 JSON，含 t_ms、param_revision、params |
| 94 | PROTOCOL_ERROR | 通信异常 JSON，含 code、t_ms，队列溢出时附 dropped |

主机按连接会话、SEQ、original_cmd 匹配事务。ACK 超时默认 1000 ms，执行超时独立计时。迟到、重复、缺少 ACK 的返回保留在同一事务中。运动命令超时后应先核对车况。HELLO 的 boot_id 是一次启动内的辅助标记，可能跨启动重复。

## 4. 参数编码与生效

当前固件所有参数均使用 type=1、i32。协议预留 type=2 的 IEEE 754 单精度和 type=3 的 i32 布尔值 0/1。主机根据设备返回的类型、范围及步长生成编辑控件。

PARAM_GET 和 PARAM_LIST 通过 PROGRESS 逐行传送。每个对象含快照时间、版本和一个 params 数组。整表结束时 RESULT 附 count。单个条目示例如下。

```json
{"t_ms":10000,"param_revision":1,"params":[{"id":1,"name":"LEFT_BLACK_ON","type":"int","value":3400,"min":0,"max":4095,"default":3400,"step":1,"unit":"ADC","group":"探头","editable":true}]}
```

批量写入先校验再整组生效。重复 ID、数值越界、同侧 WHITE_ON 或 SEARCH_DROP 大于或等于 BLACK_ON 等会使整批失败。写入成功的 RESULT 附 param_revision，车端按生效版本逐项发送 PARAM_CHANGED。上位机按版本和 t_ms 还原历史阈值。持久化需要单独执行 PARAM_SAVE。

| ID | 名称 | 默认值 | 单位 / 含义 |
|---:|---|---:|---|
| 1 | LEFT_BLACK_ON | 3400 | 左入黑 ADC |
| 2 | LEFT_WHITE_ON | 3300 | 左退白 ADC |
| 3 | RIGHT_BLACK_ON | 3350 | 右入黑 ADC |
| 4 | RIGHT_WHITE_ON | 3250 | 右退白 ADC |
| 5 | FORWARD_PWM | 80 | 直行 |
| 6 | CORRECTION_PWM | 80 | 修正外轮 |
| 7 | TURN_PWM | 80 | 转向 |
| 8 | SLOW_TURN_PWM | 55 | 慢转 |
| 9 | MAX_PWM | 190 | 输出上限 |
| 10 | ANGLE_TOLERANCE | 20 | 90° 附近双探头容差，度 |
| 11 | SINGLE_SENSOR_TOLERANCE | 50 | 90° 附近单探头容差，度 |
| 12 | LOST_LINE_MS | 50 | 双白持续时间，ms |
| 13 | SETTLE_MS | 100 | 90° 附近停稳等待，ms |
| 14 | TURN_TIMEOUT_MS | 10000 | 找线超时，ms |
| 15 | SEARCH_MAX_DEG | 310 | 最大转角，度 |
| 16、17 | LEFT_SEARCH_DROP、RIGHT_SEARCH_DROP | 0 | 找线时降低的 ADC 门槛 |
| 18 | FOUND_CONFIRM_COUNT | 1 | 连续命中次数 |
| 19 | COUNTS_PER_REV | 2790 | 每转计数 |
| 20 | WHEEL_DIAMETER_MM | 44 | 轮径，mm |
| 21、22 | LEFT_ENCODER_SIGN、RIGHT_ENCODER_SIGN | 1 | 编码器符号，取 −1 或 1 |
| 23 | BATTERY_FULL_SCALE_MV | 0 | A7 满量程对应电池电压，0 关闭 |
| 24 | OBSTACLE_THRESHOLD | 0 | 避障 ADC 阈值，0 关闭事件 |
| 25 | TELEMETRY_PERIOD_MS | 20 | 遥测周期，ms |

普通巡线使用迟滞判定。上次为白且当前值达到 BLACK_ON 时进入黑，上次为黑且当前值低于 WHITE_ON 时退白。找线期间另取本次迟滞门槛和 `BLACK_ON − SEARCH_DROP` 两者中的较低值作为命中门槛，并检查连续计数、角度和停稳条件。调低找线门槛后可能出现普通判定仍白、找线已命中的情况，回放可同时查 gate、hits 和 flags。

## 5. 遥测 90

字段偏移从 DATA 首字节算起。每帧含 72 字节 DATA，整帧 78 字节，50 Hz 时约 3900 字节/秒。无效测量应按 flags 隐藏。Python 已把角度和转速换算成度与 RPM。

| 偏移 | 字段 | 线上类型 | 定义 |
|---:|---|---|---|
| 0 | t_ms | u32 | 设备启动后毫秒数，按 2³² 回绕 |
| 4 | sample_id | u32 | 计划上报编号，独立于事务 SEQ |
| 8 | param_revision | u32 | 生效参数版本 |
| 12 | state | u8 | 状态编号 |
| 13 | mode | u8 | 0 巡线，1 手动 |
| 14 | flags | u16 | 状态位 |
| 16、18 | left_raw、right_raw | u16 × 2 | ADC |
| 20、22 | left_target、right_target | i16 × 2 | 预留目标转速，0.1 RPM，PWM 版填 0 |
| 24、26 | left_rpm、right_rpm | i16 × 2 | 编码器实测，0.1 RPM |
| 28、30 | left_pwm、right_pwm | i16 × 2 | 有符号驱动输出 |
| 32 | yaw | i32 | 航向，左正，0.01° |
| 36 | search_angle | i32 | 本次找线转角，0.01° |
| 40 | distance_mm | u32 | 累计里程，mm |
| 44 | loop_us | u32 | 最近主循环耗时，µs |
| 48 | battery_mv | u16 | A7 换算电压，mV，未启用为 0 |
| 50、52 | obstacle_l、obstacle_r | u16 × 2 | A3、A6 原始值 |
| 54、56 | left_peak、right_peak | u16 × 2 | 本上报窗口探头峰值 |
| 58、60 | left_gate、right_gate | u16 × 2 | 当前认线门槛 |
| 62、63 | left_hits、right_hits | u8 × 2 | 连续命中计数 |
| 64 | reject_flags | u16 | 找线受阻原因 |
| 66 | advance_mm | u16 | 预留前进阶段距离，本版填 0 |
| 68 | loop_max_us | u32 | 本窗口最大主循环耗时，µs |

flags 的 bit 0、1 分别表示左黑、右黑。bit 3 表示编码器转速有效，bit 4 表示 IMU 有效，bit 5 表示电池有效，bit 8 预留目标转速有效标志。拒绝位按 bit 0 至 7 分别表示左未过门槛、右未过门槛、角度窗口外、确认次数不足、达到最大角、等待稳定、方向条件未满足、IMU 无效。多个条件可同时成立。

| 状态号 | 含义 | 状态号 | 含义 |
|---:|---|---:|---|
| 0 | 待机 | 7 | 左转找线 |
| 1 | 校准或采样 | 8 | 右转找线 |
| 2 | 双黑直行 | 9 | 停稳认线 |
| 3 | 向左修正 | 10 | 手动 |
| 4 | 向右修正 | 11 | 轮测 |
| 5 | 丢线确认 | 12 | 急停 |
| 6 | 预留前进阶段 | 13 | 故障 |

发送拥塞时优先返回命令及事件，待发遥测保留最新快照。相邻 sample_id 按 2³² 求差，差值减一为中间缺少的样本数。重新连接、设备重启和遥测开关或周期调整后应重建统计基准。

## 6. 事件 91 与错误码

附加 JSON 的字段取决于事件。下面列出诊断可使用的信息。事件自身省略 SEQ，即使由刚收到的命令触发也独立记录。

| 事件码 | 名称 | 含义及常见字段 |
|---|---|---|
| 01 | LINE_LOST | 双白持续满足丢线条件，左右读数 |
| 02 | ADVANCE_DONE | 预留前进完成事件 |
| 03 | SEARCH_START | 开始找线，direction |
| 04 | LINE_FOUND | 找到线，angle |
| 05 | SEARCH_TIMEOUT | 搜索终止，angle、reason |
| 06 | STALL | 疑似堵转，wheel、pwm、rpm |
| 07 | STATE_CHANGE | 状态切换，from、to |
| 08 | START_REFUSED | 拒绝起步，reason、探头读数及判定 |
| 09 | OBSTACLE | 避障探头触发 |
| 0A | ESTOP_TRIGGERED | 急停 |
| 0B | GYRO_READY | 校准完成 |
| 0C | MANUAL_TIMEOUT | 手动指令过期 |
| 0D | SEARCH_REJECTED | 候选认线受阻，角度、峰值或 reject_flags |
| 0E | FAULT | 故障原因 |

| code | 中文 | code | 中文 |
|---|---|---|---|
| 00 | 成功 | 0B | Flash 读写失败 |
| 01 | 未知命令 | 0C | IMU 异常 |
| 02 | CRC8 校验失败 | 0D | 陀螺仪尚未校准 |
| 03 | 帧长度错误 | 0E | 电机堵转 |
| 04 | PDU 不完整或格式错误 | 0F | 急停锁存 |
| 05 | 当前状态不允许执行 | 10 | 设备忙 |
| 06 | 双黑起步条件未满足 | 11 | 找线超时 |
| 07 | 参数不存在 | 12 | 校准失败 |
| 08 | 参数越界 | 13 | 命令被中止 |
| 09 | 参数组合冲突 | 14 | 协议版本不兼容 |
| 0A | 参数类型错误 | | |

主机在本地记录串口异常、超时和迟到。固件仅通过已校验的命令帧关联事务。收到 CRC 错误或缺少完整编号的帧时，二进制模式下用 94 单独报告。

## 7. 复现

在 `tools/host` 下运行 `python -m unittest discover -s tests -p test_protocol.py`。用 `python main.py --simulate` 打开虚拟串口。先采样木板，再启动巡线，约 12 秒的预设时间轴会演示左右交替修正、斜扫、回线后再丢线、右轮转速偏低和角度超限。模拟器用脚本生成传感器轨迹，调车结果需要实测确认。

将 g++ 放入 PATH 或将环境变量 CXX 设为支持 C++17 的编译器路径，运行 `python -m unittest discover -s tests -p test_firmware_link.py`。测试会编译实际 HostLink.cpp 和 Params.cpp，通过模拟 USB 端点与 Python 交换帧，检查表快照、批量回滚、即时读回、错误恢复和发送拥塞时的停车。
