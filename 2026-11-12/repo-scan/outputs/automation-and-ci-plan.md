# 自动化与 CI 落地方案

- 对象：`d:\gongchuang`（`richaryangz0/gongchuang-2027`）
- 编写日期：2026-11-12
- 前提：当前工作区干净，已有两个 CI job；本文件只给方案和可直接采用的配置，**不修改现有 workflow，不提交**。
- 关联：[仓库结构只读清点报告](repo-scan-report.md)、[项目推进机制建议](project-management-plan.md)

---

## 0. 现状核对

| 现有 job | 实际执行 | 覆盖 | 缺口 |
|---|---|---|---|
| `test` | `bash tools/check-pi.sh` | Pi C++ 构建、ctest、Python unittest、compileall | 没有 paths 过滤，文档 PR 也会全量构建；没有 `-Werror` 之外的质量门 |
| `firmware-core` | `bash tools/check-f407.sh` | 仅 `Core/wire.c`、`safety.c`、`pd42.c`、`mpu6050.c` 的 **host gcc** 编译与测试 | `User/main.c`、`Board/board.c`、`User/stm32f4xx_it.c`、`Hardware/*.c`、`System/*.c` **完全不编译**；没有 ARM 目标；Keil 工程引用是否失效无人检查 |
| 无 | 无 | 无 | 文档链接、参数冲突、生成块漂移、超大文件、重复文件、CAD 是否 LFS 均未检查 |
| 无 | 无 | 无 | 无 pre-commit / pre-push，问题只能等到 CI |
| 无 | 无 | 无 | 无定时结构扫描 |

补充事实（本方案的设计依据）：

1. `407/407_pj.uvprojx` 是唯一真实编译入口，编译器和启动文件是 ARMCC5 + `System/startup_stm32f40_41xxx.s`（ARM 汇编语法，GNU as 不能直接吃）。
2. `407/Hardware/mycan.c` 是厂家 CAN1 参考例程，**不在 Keil 工程文件列表里**；CI 不能按 `Hardware/*.c` 全量 glob，必须从 `uvprojx` 读取源文件列表。
3. 当前接口事实：CAN2 PB12/PB13、500 kbps；USART1 PA9/PA10、921600、DMA2 Stream7；MPU6050 软件 I2C PB8/PB9；`v2` CONTROL/STATUS/IMU/SESSION_CMD；6 电机（4×42 + 2×35）。
4. `sw模型/` 已有 84 个 CAD 文件进入 Git，但 `.gitattributes` 只把 pdf/docx/png/zip 标成 binary，SLDPRT/SLDASM/STEP 仍按文本处理。
5. `pcb/` 目前是空目录，仓库内没有板级设计文件；接口冻结仍必须有一个单一来源，不能靠“画板那边记得”。

---

## 1. 分层策略

| 层 | 触发 | 目标耗时 | 内容 |
|---|---|---|---|
| 编辑时 | 保存/暂存 | < 10 s | 空白、YAML/JSON 语法、参数生成块、变更文件内的文档链接 |
| pre-push | `git push` | 1–3 min | F407 host 核心测试、ARM 语法检查、文档一致性（不含 Pi 全量） |
| PR CI | push / PR | 5–8 min | Pi 构建测试、F407 核心测试、ARM 语法、文档与结构检查 |
| 定时 | 每周一 03:00（CST） | 2–5 min | 结构扫描、冗余/大文件/链接、与基线对比 |
| 硬件 | 手动 / 自托管 | 不计入 PR | Keil 真实编译、烧录、台架测量；永不在托管 runner 上做 |

原则：**能在 10 秒内拦住的问题不要留给 CI；需要硬件或专有工具链的问题不要伪装成 CI 绿。**

---

## 2. 单一真相源：`docs/params.yaml`

### 2.1 设计原则

- 只收“机器可判定”的事实：控制器、引脚、定时器、串口、帧长、节点数、状态。叙述性理由仍写在 md。
- 每个字段带 `status`：
  - `frozen`：已冻结，文档和代码必须一致，CI 强校验；
  - `provisional`：当前实现，允许变，但变更必须同 PR 改文档；
  - `tbd`：未定，CI 不校验值，只校验“文档里不能写成已定”；
  - `legacy`：历史协议，只允许出现在历史章节。
- 每条冻结项尽量带 `source`（用户确认日期/会议/issue），避免以后争论“谁说的”。
- 不追求全量建模。先覆盖最容易打架的五类：**CAN、引脚、定时器、串口、帧长**。

### 2.2 建议内容（按当前事实填写）

```yaml
# docs/params.yaml
schema: 1
updated: "2026-11-12"
owner: "project"

can:
  motor:
    controller: CAN2
    rx: PB12
    tx: PB13
    bitrate: 500000
    frame: extended
    filter_bank: 14
    status: frozen
    source: "2026-11-12 用户确认；commit 442305a"
  nodes:
    total: 6
    chassis_42: 4
    arm_35: 2
    chassis_driver: PD42S1
    arm_driver: TBD
    status: frozen          # 节点数与总线冻结；35 驱动器型号单独 tbd
    source: "2026-11-12 用户确认"

usb:
  pi_link:
    controller: USB_OTG_FS
    pins: [PA11, PA12]
    power: "升压/供电模块必须关断 USB 供电"
    status: provisional
    source: "2026-11-12 用户确认；USB 模式待主板冻结"

uart:
  log:
    instance: USART1
    tx: PA9
    rx: PA10
    baud: 921600
    dma: "DMA2_Stream7/Channel4"
    status: provisional    # 当前代码事实；“日志独立串口”的最终引脚待主板冻结
    source: "407/Board/board.c:52-65"

timers:
  timebase:
    instance: TIM5
    width: 32
    tick_hz: 1000000
    status: frozen
  encoder_left:  { instance: TBD, pins: TBD, status: tbd }
  encoder_right: { instance: TBD, pins: TBD, status: tbd }

i2c:
  imu:
    mode: software          # 当前实现；PCB/正式方案是否改硬件 I2C1 未决
    scl: PB8
    sda: PB9
    address: 0x68
    status: provisional
    source: "407/Board/board.h:10；docs/接口契约.md:49"

servo:
  count: TBD               # 当前只保留 servo[3] 字段，实际数量未定
  channels_reserved: 3
  range_deg: 270
  torque_kgcm: 15
  pulse_us: [500, 2500]
  status: provisional

frame:
  v1: { cmd_len: 16, sensor_len: 32, status: legacy }
  v2: { control_len: 8, status_len: 40, imu_len: 20, session_cmd_len: 20, status: frozen }

perception:
  obstacle: turntable_camera
  ultrasonic: removed
  start_zone: camera_landmark
  cameras: 2
  status: frozen
  source: "2026-11-12 用户确认"

pins:
  reserved:
    - { pin: PA11, role: USB_DM, status: frozen }
    - { pin: PA12, role: USB_DP, status: frozen }
    - { pin: PB12, role: CAN2_RX, status: frozen }
    - { pin: PB13, role: CAN2_TX, status: frozen }
    - { pin: PA9,  role: USART1_TX_LOG, status: provisional }
    - { pin: PA10, role: USART1_RX_LOG, status: provisional }
    - { pin: PB8,  role: I2C_SCL_IMU, status: provisional }
    - { pin: PB9,  role: I2C_SDA_IMU, status: provisional }
```

### 2.3 文档生成块（只生成表格，不生成正文）

在 `docs/接口契约.md` 的“硬件资源与安全行为”下放固定标记：

```markdown
<!-- BEGIN GENERATED: hardware_resources -->
（由 tools/params_check.py --render 生成，不要手改）
<!-- END GENERATED: hardware_resources -->
```

生成内容示例：

```markdown
| 资源 | 参数 | 状态 |
|---|---|---|
| 电机总线 | CAN2，PB12 RX / PB13 TX，500 kbps，扩展帧，滤波器 bank 14 | frozen |
| 电机节点 | 6 个：底盘 4×42（PD42S1）+ 机械臂 2×35（驱动器 TBD） | frozen |
| Pi 链路 | USB OTG FS，PA11/PA12；升压器须关断 USB 供电 | provisional |
| 日志串口 | USART1，PA9/PA10，921600，DMA2 Stream7（最终日志引脚待冻结） | provisional |
| 时间基准 | TIM5，32 位，1 MHz | frozen |
| 编码器 | 左/右均 TBD（定时器、引脚未分配） | tbd |
| IMU | 软件 I2C，PB8/PB9，0x68，±4g/±500°/s | provisional |
| 舵机 | 保留 3 路字段，数量 TBD；270°，15 kg·cm，500–2500 µs | provisional |
| 帧 | v1 16/32（legacy）；v2 8/40/20/20 | frozen |
| 感知 | 转盘相机 + 末端相机；超声波已弃用 | frozen |
```

这样改引脚只改 `params.yaml` + 重新生成，不再出现“三份文档各写一套”。

### 2.4 校验规则

`tools/params_check.py` 做四件事：

1. `--check`：重新渲染生成块，与文档中现有块逐字比较；不一致则失败并打印 diff。
2. `--code`：对 `407/Board/board.c`、`board.h` 做少量高信号断言（只做 5 条，不做全量解析）：
   - 必须出现 `#define MOTOR_CAN CAN2`，且 `board_can_init()` 内出现 `GPIO_Pin_12 | GPIO_Pin_13`；
   - 必须出现 `RCC_APB1Periph_CAN2`；
   - 日志串口必须出现 `USART1` 与 `921600`；
   - 若 `i2c.imu.mode == software`，`board.h` 必须出现 `PB8`/`PB9` 注释或对应 GPIO 定义；
   - 若 `frame.v2.status == frozen`，`407/Core/wire.h` 必须出现对应四个 TYPE 宏。
3. `--staged`：只检查暂存区涉及的 md 与 `params.yaml`，供 pre-commit 用。
4. `--render`：人工重新生成并写回文档块。

失败示例：

```
docs/params.yaml: can.motor.controller = CAN2
docs/接口契约.md:40 旧句仍写 "CAN1 接电机"
→ 请删除旧句或移到 docs/90-历史/ 并在标题标注日期
```

### 2.5 冲突关键词扫描（补充，不替代生成块）

生成块解决“表格类事实”，关键词扫描只兜住散落在正文里的旧结论。规则要少、要准、每条可豁免、带到期日：

| id | 正则 | 范围 | 豁免 | 说明 |
|---|---|---|---|---|
| `can1_motor` | `CAN1.{0,16}(电机|motor|驱动器)` | `docs/**/*.md`、`README.md` | `docs/项目审查-2026-10-15.md`、`docs/时间线与文档索引.md`、`docs/90-历史/**` | 11-12 后 CAN1 只做 USB |
| `pa11_motor` | `PA11.{0,16}(CAN|电机)` | 同上 | 同上 | 同上 |
| `ultrasonic_current` | `超声波` 且同一行不含 `弃用|历史|旧` | 同上 | `docs/90-历史/**` | 11-12 后已弃用 |
| `baud_old` | `460800|115200.*主链路` | `docs/**/*.md` | 历史目录 | 主链路是 921600 |
| `usb_uart_link` | `USB[- ]?UART.{0,12}(联调|主链路)` | `docs/**/*.md` | 历史目录 | 现为 USB OTG FS + 独立日志串口 |

**不要**给“4 个电机 / 6 个电机”做全局关键词禁止：底盘 4×42 是合法的。节点数由生成块唯一表达。

---

## 3. CI 改造

### 3.1 新的 `repo-checks.yml`（替换现有 `pi-checks.yml`）

```yaml
name: repo-checks

on:
  push:
    branches: [main]
  pull_request:
  workflow_dispatch:

permissions:
  contents: read

concurrency:
  group: repo-checks-${{ github.ref }}
  cancel-in-progress: true

jobs:
  changes:
    runs-on: ubuntu-22.04
    outputs:
      pi: ${{ steps.filter.outputs.pi }}
      f407: ${{ steps.filter.outputs.f407 }}
      docs: ${{ steps.filter.outputs.docs }}
    steps:
      - uses: actions/checkout@v4
      - uses: dorny/paths-filter@v3
        id: filter
        with:
          filters: |
            pi:
              - 'pi4/**'
              - 'tools/check-pi.sh'
              - 'tools/smoke_sim.py'
              - '.github/workflows/repo-checks.yml'
            f407:
              - '407/**'
              - 'tools/check-f407.sh'
              - 'tools/check-f407-arm.sh'
              - 'tools/fw_sources.py'
              - '.github/workflows/repo-checks.yml'
            docs:
              - 'docs/**'
              - '*.md'
              - 'README.md'
              - 'AGENTS.md'
              - 'tools/params_check.py'
              - 'tools/check_docs.py'
              - 'docs/params.yaml'
              - '.github/workflows/repo-checks.yml'

  pi:
    needs: changes
    if: needs.changes.outputs.pi == 'true'
    runs-on: ubuntu-22.04
    timeout-minutes: 12
    steps:
      - uses: actions/checkout@v4
      - name: Install dependencies (Ubuntu 22.04 baseline)
        run: |
          sudo apt-get update
          sudo apt-get install -y cmake g++ python3-opencv python3-numpy python3-yaml
      - name: Build and test
        run: bash tools/check-pi.sh

  f407_core:
    needs: changes
    if: needs.changes.outputs.f407 == 'true'
    runs-on: ubuntu-22.04
    timeout-minutes: 8
    steps:
      - uses: actions/checkout@v4
      - name: Host core tests with sanitizers
        run: bash tools/check-f407.sh

  f407_arm:
    needs: changes
    if: needs.changes.outputs.f407 == 'true'
    runs-on: ubuntu-22.04
    timeout-minutes: 8
    steps:
      - uses: actions/checkout@v4
      - name: Install ARM toolchain
        run: |
          sudo apt-get update
          sudo apt-get install -y gcc-arm-none-eabi python3
      - name: ARM syntax check of Keil source set
        run: bash tools/check-f407-arm.sh

  docs:
    needs: changes
    if: needs.changes.outputs.docs == 'true'
    runs-on: ubuntu-22.04
    timeout-minutes: 6
    steps:
      - uses: actions/checkout@v4
      - name: Install dependencies
        run: |
          sudo apt-get update
          sudo apt-get install -y python3-yaml
      - name: Params single-source check
        run: python3 tools/params_check.py --check --code
      - name: Markdown internal links
        run: python3 tools/check_docs.py --links --internal-only
      - name: Stale term scan
        run: python3 tools/check_docs.py --banned
      # 结构扫描（repo_scan.py）放在阶段 B 的周报 workflow，避免首次上线就因历史 CAD 大文件变红

  gate:
    if: always()
    needs: [changes, pi, f407_core, f407_arm, docs]
    runs-on: ubuntu-22.04
    steps:
      - name: Require green or intentionally skipped
        run: |
          for r in \
            "${{ needs.pi.result }}" \
            "${{ needs.f407_core.result }}" \
            "${{ needs.f407_arm.result }}" \
            "${{ needs.docs.result }}"; do
            if [ "$r" = "failure" ] || [ "$r" = "cancelled" ]; then
              echo "blocked by: $r"
              exit 1
            fi
          done
          echo "all required jobs passed or were skipped by paths"
```

要点：

- GitHub 的 required check 只勾 `gate`，避免“文档 PR 因 pi 被 skip 而卡住”。
- `paths-filter` 比 workflow 级 `paths` 更适合必需检查。
- Pi 依赖继续用 Ubuntu 22.04 的 `python3-opencv`，保持 4.5.4 基线，不混 pip OpenCV。

### 3.2 ARM 固件编译门（新增）

`tools/fw_sources.py`：从 Keil 工程取真实源文件列表，并检查引用是否失效。

```python
#!/usr/bin/env python3
"""Extract the C source set from a Keil uvprojx and verify every referenced path exists."""
import argparse
import pathlib
import re
import sys

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--project", default="407/407_pj.uvprojx")
    ap.add_argument("--ext", default="c")
    ap.add_argument("--check-exists", action="store_true")
    args = ap.parse_args()

    root = pathlib.Path(__file__).resolve().parents[1]
    proj = (root / args.project).resolve()
    text = proj.read_text(encoding="utf-8", errors="replace")
    refs = re.findall(r"<FilePath>([^<]+)</FilePath>", text)

    out, missing = [], []
    for raw in refs:
        rel = raw.strip().replace("\\", "/")
        while rel.startswith("./"):
            rel = rel[2:]
        if not rel.lower().endswith("." + args.ext.lower()):
            continue
        out.append(rel)
        if args.check_exists and not (root / rel).exists():
            missing.append(rel)

    for rel in out:
        print(rel)
    if missing:
        print("\n=== missing files referenced by Keil project ===", file=sys.stderr)
        for rel in missing:
            print(rel, file=sys.stderr)
        return 3
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
```

`tools/check-f407-arm.sh`：

```bash
#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
GCC="${ARM_GCC:-arm-none-eabi-gcc}"

mapfile -t SRC < <(python3 tools/fw_sources.py --project 407/407_pj.uvprojx --ext c --check-exists)

INC=(
  -I407/Library/CMSIS/Include
  -I407/Library/STM32F4xx_StdPeriph_Driver/inc
  -I407/System
  -I407/User
  -I407/Hardware
  -I407/Core
  -I407/Board
)
FLAGS=(
  -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
  -std=gnu99 -Wall -Wextra
  -DSTM32F40_41xxx -DUSE_STDPERIPH_DRIVER
)

fail=0
for f in "${SRC[@]}"; do
  echo "== syntax: $f"
  if ! "$GCC" "${FLAGS[@]}" "${INC[@]}" -fsyntax-only "$f"; then
    fail=1
  fi
done
exit "$fail"
```

落地节奏：

- **第一步先不加 `-Werror`**。现有代码和厂家头文件可能有警告；先把 `main.c/board.c/stm32f4xx_it.c/Hardware` 纳入编译，记录警告数。
- 稳定后再对 `Core/` 单独加 `-Werror`，不要一刀切。
- 个别使用 ARMCC 扩展的文件，若 GNU 语法检查确实不兼容，在 `fw_sources.py` 里加显式排除并写原因；不要因此放弃整个 ARM 门。
- 这一层只做 `-fsyntax-only`，不链接，因此不需要 GNU 启动文件，也不会和 Keil 的 scatter 文件打架。

### 3.3 可选：自托管 Keil 精确编译（不进 PR 必过项）

```yaml
name: keil-firmware

on:
  workflow_dispatch:
  schedule:
    - cron: "0 18 * * 0"   # 周一 02:00 CST

permissions:
  contents: read

jobs:
  keil:
    runs-on: [self-hosted, windows, keil]
    timeout-minutes: 20
    steps:
      - uses: actions/checkout@v4
      - name: Build with Keil UV4 (no download)
        shell: powershell
        run: |
          $env:GC_KEIL_UV4 = "D:\Keil5\UV4\UV4.exe"
          powershell -NoProfile -ExecutionPolicy Bypass -File tools/build-407.ps1
      - name: Upload Keil log
        if: always()
        uses: actions/upload-artifact@v4
        with:
          name: keil-build-log
          path: .local/logs/keil-build.log
          if-no-files-found: warn
```

约束：

- 只允许 `main` 分支和手动触发，**不要**在 `pull_request` 上跑自托管 runner（私有仓库也避免外部 PR 拿到你的机器）。
- 该 job 是“发布前真编译”，不是 PR 门；PR 门用 §3.2 的 ARM 语法检查。
- `tools/build-407.ps1` 已经明确不下载，继续保持。

---

## 4. 本地 pre-commit / pre-push

### 4.1 安装（Windows 侧 Git）

```powershell
python -m pip install pre-commit
pre-commit install --install-hooks
pre-commit install --hook-type pre-push
```

如果 Git 在 WSL 里使用，则把下面配置中的 `wsl -d Ubuntu-22.04 --cd /mnt/d/gongchuang --` 前缀去掉，直接写 `python3 ...`。

### 4.2 `.pre-commit-config.yaml`

```yaml
minimum_pre_commit_version: "3.5.0"
default_stages: [pre-commit]

repos:
  - repo: https://github.com/pre-commit/pre-commit-hooks
    rev: v4.6.0
    hooks:
      - id: check-yaml
      - id: check-json
      - id: check-merge-conflict
      - id: check-added-large-files
        args: ["--maxkb=2048"]
      - id: end-of-file-fixer
      - id: trailing-whitespace
        args: ["--markdown-linebreak-ext=md"]
      - id: detect-private-key
      - id: mixed-line-ending
        args: ["--fix=lf"]
        exclude: '\.(ps1|uvprojx|uvoptx)$'

  - repo: local
    hooks:
      - id: params-check
        name: params single-source (staged)
        entry: wsl -d Ubuntu-22.04 --cd /mnt/d/gongchuang -- python3 tools/params_check.py --staged
        language: system
        pass_filenames: false
        files: '^(docs/params\.yaml|docs/.*\.md|407/(Board|Core|User|Hardware)/.*\.[ch])$'

      - id: docs-links
        name: markdown internal links (staged)
        entry: wsl -d Ubuntu-22.04 --cd /mnt/d/gongchuang -- python3 tools/check_docs.py --links --internal-only --staged
        language: system
        pass_filenames: false
        files: '\.md$'

      - id: prepush
        name: pre-push firmware + docs
        entry: powershell -NoProfile -ExecutionPolicy Bypass -File tools/prepush.ps1
        language: system
        pass_filenames: false
        stages: [pre-push]
```

### 4.3 `tools/prepush.ps1`

```powershell
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$wslRoot = '/mnt/' + $root.Substring(0,1).ToLower() + $root.Substring(2).Replace('\','/')

Write-Host '== F407 host core tests'
wsl -d Ubuntu-22.04 --cd $wslRoot -- bash tools/check-f407.sh

Write-Host '== F407 ARM syntax'
wsl -d Ubuntu-22.04 --cd $wslRoot -- bash tools/check-f407-arm.sh

Write-Host '== docs consistency'
wsl -d Ubuntu-22.04 --cd $wslRoot -- python3 tools/params_check.py --check
wsl -d Ubuntu-22.04 --cd $wslRoot -- python3 tools/check_docs.py --links --internal-only
```

Pi 全量构建放到 CI 和手动 `Ctrl+Shift+B`，不挂 pre-push，否则每次推文档都要等 CMake。

### 4.4 格式

- 已有 `.editorconfig` 管换行/缩进/尾空行，pre-commit 的 `mixed-line-ending` 与 `trailing-whitespace` 足够。
- **暂不引入 clang-format 强制检查**：C 代码有厂家风格和 Keil 代码混排，一次性格式化会制造巨大 diff。若需要，先在 CI 加 `clang-format --dry-run --Werror` 的 advisory job（`continue-on-error: true`），只对 `407/Core` 和 `pi4/Path Planning/src` 生效，观察两周再决定是否升级为门禁。

---

## 5. 定时结构扫描

### 5.1 是否合理

合理，但要限定为“**只报增量、只扫已跟踪文件、基线可审计**”。否则每次都会把 `docs/f407vet6`、`docs/相关芯片数据手册`、`sw模型` 重新报一遍，很快没人看。

### 5.2 扫描规则

`tools/repo_scan.py`：

| 检查 | 规则 | 默认动作 |
|---|---|---|
| 大文件 | 已跟踪且 > 5 MB，排除 `docs/f407vet6/**`、`docs/相关芯片数据手册/**`、`docs/学习笔记/**` | 报告；基线可放宽到指定上限 |
| 重复文件 | 同大小且 > 1 MB 的已跟踪文件做 SHA-256，同哈希分组 | 报告；同组全部列入 |
| 空文件 | 已跟踪 0 字节 | 失败 |
| 空目录 | 仓库内空目录（Git 本来不跟踪，仅本地扫描） | 报告 |
| 命名 | 路径含 `副本|copy|新建文件夹|final|最终版` | 报告 |
| CAD 未 LFS | `*.SLDPRT|*.SLDASM|*.STEP|*.stp` 被跟踪且不是 LFS 指针 | 报告 |
| 文档链接 | 复用 `check_docs.py` | 失败 |
| 未跟踪大文件 | 仅本地 `--local`，未跟踪 > 10 MB | 报告 |

### 5.3 基线文件

`tools/repo_scan_baseline.json`（入库，人工维护）：

```json
{
  "version": 1,
  "generated_at": "2026-11-12",
  "ignore_globs": [
    "docs/f407vet6/**",
    "docs/相关芯片数据手册/**",
    "docs/学习笔记/**"
  ],
  "allowed": {
    "large_files": [
      {
        "path": "sw模型/asm/总装/总装.SLDASM",
        "max_mb": 40,
        "reason": "整机装配源文件，短期保留",
        "expires": "2027-01-31",
        "action": "评估 Git LFS 或外部归档"
      }
    ],
    "duplicate_hashes": [],
    "names": [
      {
        "path": "docs/新建文件夹",
        "reason": "待归档到 docs/90-历史",
        "expires": "2026-12-31"
      }
    ]
  }
}
```

规则：

- 基线里每条豁免必须有 `reason` 和 `expires`；过期即重新报出。
- CI **绝不自动更新基线**。人工确认后用 `python3 tools/repo_scan.py --update-baseline` 生成新文件并提交。
- 报告同时输出 Markdown 与 JSON；Markdown 给人看，JSON 给对比。

### 5.4 周报 workflow

```yaml
name: repo-scan

on:
  schedule:
    - cron: "0 19 * * 0"   # 周一 03:00 CST
  workflow_dispatch:

permissions:
  contents: read
  issues: write

jobs:
  scan:
    runs-on: ubuntu-22.04
    timeout-minutes: 10
    steps:
      - uses: actions/checkout@v4
        with:
          fetch-depth: 0
      - uses: actions/setup-python@v5
        with:
          python-version: "3.10"
      - name: Scan
        run: |
          python3 -m pip install --quiet pyyaml
          python3 tools/repo_scan.py --ci --report .local/repo-scan/report.md --json .local/repo-scan/report.json
      - name: Upload report
        if: always()
        uses: actions/upload-artifact@v4
        with:
          name: repo-scan-report
          path: .local/repo-scan/
          retention-days: 90
      - name: Maintain a single rolling issue
        if: always()
        env:
          GH_TOKEN: ${{ github.token }}
        run: |
          if [ ! -f .local/repo-scan/report.md ]; then exit 0; fi
          if grep -q '^new_findings: 0' .local/repo-scan/report.md; then
            echo "no new findings"
            exit 0
          fi
          n=$(grep -c '^### ' .local/repo-scan/report.md || true)
          title='[repo-scan] 结构与冗余周报'
          body="$(cat .local/repo-scan/report.md)"
          existing=$(gh issue list --state open --search "$title in:title" --json number --jq '.[0].number')
          if [ -n "$existing" ]; then
            gh issue edit "$existing" --body "$body"
          else
            gh issue create --title "$title" --body "$body" --label automation
          fi
```

去噪设计：

- 只有 `new_findings > 0` 才碰 issue；干净时 job 绿、无 issue。
- 始终只有一个滚动 issue，更新正文而不是追加评论。
- 已关闭的 issue 不自动重开；只有出现**新**条目才新建，避免“每周重开同一条”。
- 报告首行固定 `new_findings: N`，便于 workflow 判断。

### 5.5 本地每周扫描（可选）

Windows 任务计划程序，每周一 09:00：

```powershell
wsl -d Ubuntu-22.04 --cd /mnt/d/gongchuang -- python3 tools/repo_scan.py --local --report .local/repo-scan/local.md
```

本地扫描才包含“未跟踪大文件/空目录”；CI 做不到这部分。两者共用同一基线和同一输出格式。

---

## 6. 实施顺序与验收

### 阶段 A（先做，不改业务代码）

1. 新增 `docs/params.yaml`、`tools/params_check.py`、`tools/check_docs.py`，并在 `docs/接口契约.md` 放入生成块。
2. 用 `--render` 生成一次，人工对照当前事实；确认后再让 `--check` 进 CI。
3. 重建 CI workflow：paths 过滤、`gate`、ARM 语法 job、docs job。
4. 加 pre-commit / pre-push。

验收：

- 只改 `docs/**` 的 PR 不触发 Pi/F407 构建，`gate` 仍能绿。
- 故意把 `docs/接口契约.md` 的 CAN2 改成 CAN1，`docs` job 失败并给出文件:行号。
- 故意删掉 `407/Board/board.c` 的 `GPIO_Pin_12 | GPIO_Pin_13`，`--code` 失败。
- `407/User/main.c` 写一个语法错误，`f407_arm` 失败（现有 CI 不会）。
- 故意把 `407/407_pj.uvprojx` 指向不存在的 `Core/foo.c`，`fw_sources.py --check-exists` 失败。

### 阶段 B（稳定后）

1. `tools/repo_scan.py` + 基线 + 周报 workflow。
2. `sw模型` CAD 加 `.gitattributes` binary 标记；评估 LFS 或外部归档。
3. 对 `Core/` 启用 `-Werror`。
4. 外部链接检查改为每周一次，PR 不查外链（避免网络抖动）。

### 阶段 C（可选）

1. Keil 自托管 runner 做发布前真编译。
2. 从 `params.yaml` 生成 `407/Core/board_config.h`，让代码常量也只有一个来源（需要一次板级重构，单独 PR）。
3. 从 `params.yaml` 生成串口帧文档的表格；仍不生成正文。

### 明确不做

- 不把整篇文档自动生成（会产生大量不可读的机器文风）。
- 不在托管 runner 上跑 Keil。
- 不自动提交 `repo_scan_baseline.json`。
- 不对 `docs/f407vet6`、`docs/学习笔记` 做冲突关键词扫描（它们是资料，不是当前决策）。
- 不在第一版就强制 clang-format 全仓库。
- 不因为 CI 绿就宣称硬件已验证；CI 只覆盖编译、模型和文档一致性。
