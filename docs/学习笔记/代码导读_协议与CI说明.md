# 代码导读：协议与 CI 说明（只读补充）

> 目的：给“忘了代码细节”的读者一份能独立看懂的材料。
> 约束：只读说明，**未改源码、未烧录、未连调试器、未执行电机动作**。
> 依据：`docs/接口契约.md`、`407/` 与 `pi4/Path Planning/` 现有代码、`.github/workflows/pi-checks.yml`。
> 相关报告：[代码审查与CI报告](代码审查与CI报告.md)。

---

## 0. 一句话结论

- Pi 侧仍按 **v1** 说话（发 `CMD 0x01`、等 `SENSOR 0x02`）；F407 台架只按 **v2** 说话（收 `CONTROL 0x10` / `SESSION_CMD 0x12`，发 `STATUS 0x11` / `IMU 0x13`）。
- F407 对 v1 只有一个例外：**精确 16B、mode=0、flags=0** 被当作“撤销使能/停车”；其它 v1（包括 Pi 正常行驶的 mode=1）全部拒绝。
- F407 不发 v1 `SENSOR`，不是忘了，而是：**没有编码器实现、没有磁力计，且契约禁止伪造轮速/里程计**；它改发“原始 IMU 20B”。
- 舵机确认 270° 后：**500–2500 µs 对应 0–270°，1500 µs = 135°**；契约里的“1500 = 150.0°”是 0.1° 单位下的算法，和 Pi 写进去的“1500（本意 µs）”不是同一个量纲。

---

## 1. 所有帧共用的“外壳”

**定义位置**：`docs/接口契约.md:24`，C 端 `407/Core/wire.h:5-21`，Pi 端 `pi4/Path Planning/include/vision/protocol.h:20-23`。

```
字节偏移   0     1     2      3      4      5      6 ................ 6+LEN-1   6+LEN  7+LEN
         +-----+-----+------+------+------+------+--------------------+------+------+
         |0xAA |0x55 |TYPE  |LEN   |SEQ lo|SEQ hi|   PAYLOAD (LEN B)  |CRC lo|CRC hi|
         +-----+-----+------+------+------+------+--------------------+------+------+
         帧头(2B)     类型   长度    序号 u16      载荷                 CRC-16
```

- 总长 = `6 + LEN + 2`（`LEN=16 → 24B`，`LEN=20 → 28B`，`LEN=32 → 40B`，`LEN=40 → 48B`）。
- 多字节字段**小端**；最大 payload 64B、总帧 72B。
- CRC 覆盖 `TYPE..PAYLOAD`：C 端 `wire.c:35`，Pi 端 `protocol.cpp:27`；CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF）。
- 解码：C 端 `wire_feed`（`wire.c:42-85`）；Pi 端 `FrameParser::extract`（`protocol.cpp:56-87`）。
- 注意：外壳相同不代表语义相同——v1 与 v2 靠 `TYPE` 区分，不能把旧 16B/32B 重新解释（`接口契约.md:56`）。

---

## 2. v1：Pi 现在发的 / 现在等的

### 2.1 v1 `CMD 0x01`，LEN=16，总帧 24B

**定义**：`docs/接口契约.md:28`；Pi 打包 `protocol.cpp:90-96`；Pi 发送 `serial_node.cpp:72-102`（100 Hz，`CMD_HZ`）。
**F407 接收**：`wire_feed` → `safety_receive` 的 `MSG_CMD` 分支（`safety.c:80-86`）。

```
PAYLOAD 16B：
偏移  0     1      2  3     4  5     6  7     8  9     10 11   12 13   14 15
     mode  flags  FL lo FL hi FR lo FR hi RL lo RL hi RR lo RR hi s0   s1   s2
     u8    u8     <------ wheel[4] i16，等效步/s ------>  < servo[3] u16 ->
                                                          单位：0.1°（契约）
```

| 字段 | 类型 | 含义 | 代码 |
|---|---|---|---|
| `mode` | u8 | 0=四轮零速/机构保持；1=目标行驶 | `messages.h:42`、`planner_node.cpp:176,298` |
| `flags` | u8 | 预留，当前发 0 | `messages.h:43` |
| `wheel[4]` | i16 | FL/FR/RL/RR **目标等效步/s**，不是实测 | `messages.h:44` |
| `servo[3]` | u16 | 契约声明 0.1°；Pi 现在写 1500 | `messages.h:45`、`planner_node.cpp:145` |

Pi 的调用链：

```
PlannerNode::step (100Hz)
  → publishCmd(mode, vx, vy, w)                    planner_node.cpp:114
      → mecanumIK → wheelToSteps → c.wheel[4]      planner_node.cpp:137-144
      → c.servo[0..2] = 1500                       planner_node.cpp:145
      → mb_cmd_.publish(c)                         planner_node.cpp:146
  → SerialNode::step / sendCmdTick                 serial_node.cpp:104-122
      → packCmd(out, payload 16B)                  protocol.cpp:90-96
      → buildFrame(TYPE_CMD=0x01, …, 16B)          serial_node.cpp:91
      → write(fd)                                  serial_node.cpp:94-100
  → UART 921600 → F407 USART1_IRQHandler           board.c:71
```

### 2.2 v1 `SENSOR 0x02`，LEN=32，总帧 40B（Pi 在等，F407 不发）

**定义**：`docs/接口契约.md:29`；Pi 解包 `protocol.cpp:116-123`；Pi 处理入口 `serial_node.cpp:55-70, 141`。

```
PAYLOAD 32B：
偏移  0..3      4..9        10..15       16..21      22..29       30..31
     ts_us u32  gyro[3]     accel[3]     mag[3]      wheel[4]     temp i16
                 i16          i16          i16         i16（实测轮速）
```

| 字段 | 类型 | 契约含义 |
|---|---|---|
| `ts_us` | u32 | F407 采样时刻 µs |
| `gyro[3]` | i16 | 陀螺原始值（`gyro/65.5` = °/s，见 `接口契约.md:83`） |
| `accel[3]` | i16 | 加速度原始值（`accel/8192` = g） |
| `mag[3]` | i16 | 磁力计原始值（默认不启用） |
| `wheel[4]` | i16 | **实测**四轮转速（FL/FR/RL/RR） |
| `temp` | i16 | 温度原始值（`temp/340 + 36.53` = °C） |

Pi 的接收链：

```
SerialNode::step → poll/read                    serial_node.cpp:124-143
  → FrameParser::feed（逐字节）                  serial_node.cpp:139-140
  → 仅当 lastType==TYPE_SENSOR && lastLen==32    serial_node.cpp:141
      → handleSensorFrame → unpackSensor         serial_node.cpp:55-70
      → mb_sensor_.publish(s)                    serial_node.cpp:69
  → FusionNode 消费 SensorMsg → PoseMsg          fusion_node.cpp
```

---

## 3. v2：F407 现在认的 / 现在发的

**定义**：`docs/接口契约.md:54-83`；C 端 `wire.h:7-11`；类型值见 `wire.h:7-11`。

### 3.1 `CONTROL 0x10`，LEN=8，总帧 16B

**代码**：`safety.c:44-79`。

```
PAYLOAD 8B：
偏移   0     1          2..3          4..7
     op    version=2   reserved=0   token u32
```

| op | 值 | 行为 | 代码 |
|---|---|---|---|
| HELLO | 1 | token 必须 0；设备生成新 token，进入 READY | `safety.c:51-62` |
| ARM | 2 | token 匹配；READY + 100ms 内有过零目标；进入 ARMED | `safety.c:70-77` |
| DISARM | 3 | 不检查 token；撤销 | `safety.c:47-50` |
| CLEAR | 4 | token=0、当前 FAULT、live_faults=0；清故障 | `safety.c:63-69` |

### 3.2 `SESSION_CMD 0x12`，LEN=20，总帧 28B

**代码**：`safety.c:88-124`；字段 `接口契约.md:61,67`。

```
PAYLOAD 20B：
偏移   0..3        4      5       6..13              14..19
     token u32   mode   flags   wheel[4] i16        servo[3] u16
                                 FL/FR/RL/RR          必须全 0（保留）
```

要点（`safety.c:90-124`）：

- `p = data + 4`：`p[0]=mode`、`p[1]=flags`、`p[2..9]=wheel`、`p[10..15]=servo/保留`。
- `mode` 只能是 0 或 1；`flags` 必须 0（`:91`）。
- 四轮 `|wheel| ≤ 4000`，否则**整帧拒绝**（`:93-96`，`CMD_LIMIT_STEPS_S` 在 `safety.h:7`）。
- `servo[3]` 必须全 0，否则整帧拒绝（`:100-103`）。
- `mode=0` 直接撤销/停车，不要求 token/序号（`:104-107`，安全优先）。
- `mode=1` 必须：token 匹配、`live==0`、无故障、状态 READY/ARMED、u16 序号严格前进；READY 只接受全零目标（`:108-121`）。
- 接受后刷新 200ms 指令看门狗（`:118`）。

### 3.3 F407 实际发出的两种帧

**代码**：`main.c:49-59`（STATUS 50Hz）、`main.c:61-79`（IMU 200Hz）；STATUS 打包 `safety.c:126-144`。

`STATUS 0x11`，LEN=40，总帧 48B：

```
0..1 version/state | 2..3 fault bits | 4..7 token | 8..11 boot_id
12..15 age_us | 16..17 last_seq | 18 caps | 19 reserved
20..23 rejected | 24..27 rx_errors | 28..31 stop_epoch | 32..39 wheel[4] 目标
```

`IMU 0x13`，LEN=20，总帧 28B：

```
0..3 ts_us u32 | 4..9 accel[3] i16 | 10..15 gyro[3] i16 | 16..17 temp i16 | 18..19 sample_seq u16
```

注意：

- `IMU` **不是** `SENSOR` 的截断版——字段顺序不同（accel 在前、gyro 在后）、没有 mag、没有 wheel。Pi 不能拿它当 SENSOR 用。
- **当前默认构建 `BOARD_IMU_ENABLE=0`**（`407/Board/board.h:9-10`），所以台架固件实际上**只发 STATUS**；只有显式把该宏打开，才会在 200Hz 发 `IMU`。

---

## 4. 为什么叫“协议不兼容”

### 4.1 非零 v1 指令为什么被拒

**代码**：`safety.c:80-86`。

```
if (f->type == MSG_CMD) {
    /* Legacy navigation must never accidentally arm real actuators. */
    if (f->len == 16u && f->data[0] == 0u && f->data[1] == 0u) {
        disarm(s); return 1;
    }
    return reject(s);
}
```

- 只有“精确 16B + mode=0 + flags=0”被允许；它只做 `disarm()`（撤销使能/停车），**不会执行 wheel 字段**。
- 其它 v1（包括 Pi 正常行驶的 `mode=0x01`）一律 `reject(s)`：`++s->rejected`、不刷新 `last_cmd_us`。
- 设计意图写在注释里：旧导航不能“意外”驱动真实执行器（`接口契约.md:56`）。
- Pi 的 `mode` 在 `planner_node.cpp:176,298` 是 `0x01`，所以**每 100ms 一条、每条都被拒**。若已 ARMED，200ms 后触发 `FAULT_TIMEOUT`（`safety.c:29-30`）。

补充：**即使 v2 `SESSION_CMD` 被接受，F407 也只是把目标存进 `Safety.wheel`**；当前 `main.c:1-2` 明确“No CAN/PWM output path”，没有任何执行器输出代码。所以“逻辑 ARMED”不等于电机上电（`接口契约.md:81`）。

### 4.2 F407 为什么不发 v1 `SENSOR`

三个事实：

1. **没有编码器实现**：407 工程里搜不到 encoder/quadrature 代码；`接口契约.md:45` 还写着“编码器定时器尚未分配”。
2. **v1 SENSOR 的 wheel 是“实测轮速”**：`接口契约.md:29`。没有编码器就没有实测值。
3. **契约禁止伪造**：`接口契约.md:81` 明确“没有填充 v1 SENSOR；没有伪造轮速、里程计、磁力计或姿态”。

所以 F407 只发它真正有的：`STATUS`（状态/计数/目标）与 `IMU`（原始 accel/gyro/temp）。其中 `IMU` 还要 `BOARD_IMU_ENABLE=1` 才会发，默认构建只发 `STATUS`。Pi 的 `serial_node.cpp:141` 只认 `TYPE_SENSOR && lastLen==32`，于是：

```
F407 发 STATUS 0x11 → Pi FrameParser 解出，但没有分支处理 → 丢弃
F407 发 IMU 0x13    → 同上 → 丢弃
Pi 的 mb_sensor_ 永远收不到 SensorMsg
  → FusionNode 无输入 → 不发布 PoseMsg
  → PlannerNode 认为位姿 stale → 只发 mode=0 急停
```

### 4.3 两侧一拍即合的“错位”

| 侧 | 发送 | 期待接收 | 结果 |
|---|---|---|---|
| Pi | v1 `CMD 0x01`（mode=1 行驶；mode=0 停车） | v1 `SENSOR 0x02` 32B | 行驶指令被拒；停车指令被接受为 disarm；永远收不到 SENSOR |
| F407 | v2 `STATUS 0x11` + `IMU 0x13` | v2 `CONTROL 0x10` + `SESSION_CMD 0x12` | 收到的 v1 全拒；发出的 v2 Pi 全不认 |

唯一的“相通点”是：Pi 的 `mode=0` 停车恰好符合 F407 的 v1 撤销白名单。也就是说，**现在这套组合能停，但不能动**。

---

## 5. 舵机 270° 专项核对

### 5.1 换算

270° 舵机、`500–2500 µs` 对应 `0–270°`：

```
角度 = (脉宽 - 500) / (2500 - 500) × 270
1500 µs → (1000/2000)×270 = 135°
0°   → 500 µs
270° → 2500 µs
```

换成契约的 0.1° 单位：

```
135° = 1350（0.1°）
150° = 1500（0.1°）→ 脉宽 = 500 + 150/270×2000 = 1611 µs
```

所以有两个**不同**的“1500”：

| 写法 | 含义 | 对应角度 | 对应脉宽 |
|---|---|---|---|
| `1500 µs` | PWM 脉宽 | **135°**（270° 舵机的几何中点） | 1500 µs |
| `1500`（0.1°） | 契约角度单位 | **150°** | 1611 µs |

### 5.2 三方现状

| 位置 | 现在写的 | 问题 |
|---|---|---|
| 契约 `接口契约.md:32` | “servo 单位 0.1°；规划器的 1500 是 150°” | 单位声明本身自洽；但没写舵机是 270°、没写 500–2500 映射，读者会误以为 1500 是 µs 中位 |
| Pi `planner_node.cpp:145` | `c.servo[i] = 1500; // 舵机中位` | 注释按 µs 理解（1500 µs=135°）；但字段按契约是 0.1°，实际变成 150°。**注释与数值语义不一致** |
| F407 `safety.c:100-103` | 要求 `servo[3]` 全 0，否则整帧拒绝 | 当前根本不执行舵机；`main.c:1-2` 无 PWM 输出路径。所以暂时没有物理风险，但也意味着“舵机协议”尚未实现 |

### 5.3 建议（只给方案，不改）

**第一步：契约先冻结“单位 + 型号 + 端点”**，二选一：

| 方案 | 字段范围 | 中位 | 优点 | 代价 |
|---|---|---|---|---|
| A. 保留 0.1° | 0–2700 | **1350** | 分辨率细；与现有字段宽度兼容 | Pi 的 1500 必须改 1350；F407 要做 `角度→脉宽` 映射 |
| B. 改成 µs | 500–2500 | **1500** | 直接对应定时器比较值；Pi 现值正好 | 契约要改单位；0.1° 的既有文档/工具要同步 |

推荐 **A**（保持 0.1° 作为协议单位，硬件层再映射），因为协议层用角度更直观，且 0.1° 比 1 µs 分辨率更细；但必须把 `500–2500 µs ↔ 0–2700` 的映射写进契约。

**第二步：Pi**
- 若选 A：`planner_node.cpp:145` 的 `1500` 改为 `1350`（若机构中位不是几何中点，则填实测中位），并把注释改成“0.1°，270° 舵机中点 1350”。
- 若选 B：`1500` 保留，注释改为“µs”。

**第三步：F407**
- 当前保持 `servo[3]==0` 的拒绝规则不变（未实现就不接受）。
- 实装时新增独立舵机模块，至少做：
  1. 范围校验（A: 0–2700；B: 500–2500），越界整帧拒绝或钳位并计数；
  2. 标定后的 `min/max` 脉宽，不硬编码 500/2500（不同批次舵机端点有偏差）；
  3. 上电/失联/FAULT 时输出安全位（建议舵机断电或回中，取决于机构）；
  4. 速率限制，避免 100Hz 目标跳变导致舵机堵转/过流；
  5. 与 200ms 指令看门狗联动：失联时回安全位，而不是保持最后目标。

注意：v1 `CMD` 里的 servo 字段即使被填了也不会执行（F407 对 v1 只走白名单撤销分支）。所以“改 Pi 的 1500”在 v1 链路上不会产生物理动作——这是当前唯一的好消息。

---

## 6. CI 到底干了什么

### 6.1 文件与触发条件

仓库只有 **1 个** workflow：

- `.github/workflows/pi-checks.yml`
- `name: Pi software checks`
- 触发：`on: [push, pull_request, workflow_dispatch]`（`:2`）——推分支、开/更新 PR、以及网页手动触发都会跑；**没有 paths 过滤**，任何改动都会跑两个 job。
- 权限：`contents: read`（`:3-4`）。

### 6.2 两个 job

| job | runner / 超时 | 执行的命令 | 实际覆盖 | 不覆盖 |
|---|---|---|---|---|
| `test` | `ubuntu-22.04` / 10 min | checkout；`apt-get install cmake g++ python3-opencv python3-numpy python3-yaml`；`bash tools/check-pi.sh`（`pi-checks.yml:6-14`） | Pi C++ 在 **x86 主机**上的 Release 构建；CTest 3 个（`base`、`m1`、`audit_regressions`）；Python unittest 4 个；`compileall` 语法检查（`tools/check-pi.sh:5-9`） | 不是 aarch64/Pi 实机构建；不运行 `vision_main`/`sim_f407`；不测遥测/串口/硬件；不测 ARM 固件 |
| `firmware-core` | `ubuntu-22.04` / 5 min | checkout；`bash tools/check-f407.sh`（`pi-checks.yml:15-21`） | **仅 `407/Core/*.c`** 在 x86 主机上 Debug + ASan/UBSan 编译；CTest 2 个：`firmware_core`（`core_tests`）、`firmware_stream`（`test_link.py` + `bench_peer`）；`-Wall -Wextra -Werror -Wpedantic`（`407/tests/CMakeLists.txt:8-9,20-22`） | **不编译** `407/Board/board.c`、`407/User/main.c`、启动文件、SPL 库；不验证 Keil 工程；不跑真实 UART/CAN/IMU |

`firmware_stream` 的实质：把 `safety.c`/`wire.c` 编进一个 Linux 小程序 `bench_peer`，Python 通过标准输入输出管道喂帧、读帧（`test_link.py:1-11`、`bench_peer.c:1-2`）。它是**主机上的协议流测试**，不是 ARM 固件，也不是真实串口。

### 6.3 为什么 ARM 固件不在 CI 内

1. CI runner 是 Ubuntu，**没有 Keil MDK**（Windows 商业工具链，需要 license）。
2. `407/tests/CMakeLists.txt` 的 CMake 目标只把 `Core/*.c` 当“可移植固件核心”编译；`board.c`/`main.c` 依赖 `stm32f4xx.h`、SPL、NVIC/DMA/USART 寄存器，**无法在 x86 主机上编**。
3. 工程真源是 `407/407_pj.uvprojx`，CI 既不解析它，也不检查源文件列表是否完整。
4. 要在 CI 里编 ARM，有两条路：
   - 用 `arm-none-eabi-gcc` + CMSIS/StdPeriph + 启动文件 + 链接脚本，做一个独立的 `firmware-arm` job（推荐，免 license）；
   - 或自托管一台 Windows runner，装 UV4，直接跑 `UV4 -b`（依赖 license 与机器）。
5. 因此，**目前“ARM 能不能编过”只有本地 `tools/build-407.ps1` 知道，CI 不知道**。这就是“CI 盲区”的最具体体现：改坏 `main.c`/`board.c`/`uvprojx`，CI 仍可能全绿。

### 6.4 这次本地实际执行了什么

| # | 命令 | 实际做了什么 | 结果 |
|---|---|---|---|
| 1 | `powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build-407.ps1` | 调用 `UV4.exe -b 407_pj.uvprojx -t "Target 1" -j0 -o .local\logs\keil-build.log`。`-b` 是 **Build**，不是 `-f` 下载/烧录；脚本末行明确输出 “No download was requested.”（`build-407.ps1:15-19`） | **0 error / 0 warning**；退出码 <2 即视为成功 |
| 2 | WSL Ubuntu 22.04：`bash tools/check-f407.sh` | `cmake -S 407/tests -B .local/build-f407-host -DENABLE_SANITIZERS=ON -DCMAKE_BUILD_TYPE=Debug` → 编译 → `ctest` | **2/2 通过**：`firmware_core` 0.04s、`firmware_stream` 1.06s |
| 3 | WSL：`bash tools/check-pi.sh` | `cmake -S "pi4/Path Planning" -B "pi4/Path Planning/build" -DCMAKE_BUILD_TYPE=Release` → 编译 → `ctest` → `python3 -m unittest discover -s pi4/tests -v` → `compileall` | CTest **3/3**（`base`、`m1`、`audit_regressions`）；unittest **4/4**；`compileall` 无错 |
| 4 | `fromelf --text -z -c 407/Objects/F407_pj.axf` | 读固件段大小（只读） | `Code 5948`、`RO 424`、`RW 64`、`ZI 2216`，ROM ≈ 6390 B |
| 5 | `gh auth status` | 查询 GitHub CLI 登录态 | **未登录**，所以无法查看远端 Actions 的实际 run；只能声明“本地等价 job 通过” |
| — | 未执行 | 真实串口、CAN、电机、HIL、`vision_main` 全链路、`sim_f407` 运行 | 均未验证 |

关于“是不是在我本地执行了全链路命令”：

- **不是**。这次没有跑 `vision_main` 端到端，也没有跑 `sim_f407` 仿真。
- 最接近“链路级”的是 `firmware_stream`：它用 `bench_peer`（链入真实 `Core` 代码）+ Python 客户端，通过管道收发字节。它验证的是 **帧/CRC/状态机**，不是真实 UART 电气层，也不是 ARM `main.c`。
- Keil 只编译，不下载；WSL 测试只在主机跑。

### 6.5 CI 盲区的具体清单

1. **ARM 编译/链接不在 CI**：`board.c`、`main.c`、`stm32f4xx_it.c`、启动文件、Keil 工程源列表。
2. **没有硬件/HIL**：真实 UART 921600、USART DMA、IWDG、CAN 收发器、PD42、MPU6050。
3. **没有 v1↔v2 互操作测试**：Pi 的 `CMD 16B`/`SENSOR 32B` 与 F407 的 `CONTROL 8B`/`SESSION_CMD 20B`/`STATUS 40B`/`IMU 20B` 没有交叉字节向量。
4. **没有量纲测试**：`GYRO_LSB_PER_RADPS` 的错误被 `sim_f407` 和 `test_m1` 共用常量掩盖（见审查报告 BUG-01）。
5. **没有跨端常量一致性检查**：Pi `MAX_WHEEL_STEPS=8000` vs F407 `CMD_LIMIT_STEPS_S=4000`。
6. **`vision_main`/`telemetry`/CLI 模式只编译不运行**：`vision_demo`、`vision_main` 没有 CTest。
7. **Pi 侧没有 `-Werror`/sanitizer**：`CMakeLists.txt:28` 只有 `-Wall -Wextra`；`check-pi.sh` 是 Release。
8. **没有栈/尺寸趋势**：Keil 的 map/最大栈只在本地生成，CI 不记录。

---

## 7. 快速索引（文件:行）

| 主题 | 位置 |
|---|---|
| 公共外壳/CRC/72B | `docs/接口契约.md:24`；`wire.h:5-21`；`wire.c:15-40`；`protocol.cpp:17-30` |
| v1 CMD 16B | `docs/接口契约.md:28`；`protocol.cpp:90-96`；`serial_node.cpp:88-101` |
| v1 SENSOR 32B | `docs/接口契约.md:29`；`protocol.cpp:116-123`；`serial_node.cpp:141` |
| v2 CONTROL 8B | `docs/接口契约.md:60,65`；`safety.c:44-79` |
| v2 SESSION_CMD 20B | `docs/接口契约.md:61,67`；`safety.c:88-124` |
| v2 STATUS 40B | `docs/接口契约.md:69-81`；`safety.c:126-144`；`main.c:49-59` |
| v2 IMU 20B | `docs/接口契约.md:63,83`；`main.c:61-79` |
| v1 非零为何被拒 | `safety.c:80-86`；`接口契约.md:56` |
| F407 无 SENSOR/无编码器 | `接口契约.md:45,81`；`main.c:1-2` |
| 舵机 1500 冲突 | `接口契约.md:32`；`planner_node.cpp:145`；`safety.c:100-103`；`messages.h:45` |
| CI workflow | `.github/workflows/pi-checks.yml:1-21` |
| CI 实际命令 | `tools/check-pi.sh:1-9`；`tools/check-f407.sh:1-6` |
| Keil 只编译不下载 | `tools/build-407.ps1:15-19` |
| 测试注册 | `407/tests/CMakeLists.txt:20,22`；`pi4/Path Planning/CMakeLists.txt` |
| 本次审查细节/缺陷 | `407/代码审查与CI报告.md` |
