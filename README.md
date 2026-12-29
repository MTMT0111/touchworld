# TouchWorld（触界）：具身可交互世界模型与主动触觉导盲系统

[![TouchWorld CI](https://github.com/MTMT0111/touchworld/actions/workflows/ci.yml/badge.svg)](https://github.com/MTMT0111/touchworld/actions/workflows/ci.yml) · [无需硬件，复现三个合成场景](#42-运行全套自动化测试与压测) · [回放测试](tests/test_replay.py)

**当前为仿真原型。** 可以离线检查台阶、行人横穿和玻璃门场景中的触觉输出。尚未验证实机表现或真实出行效果。

![离线回放台阶与斜坡场景。第 159 帧手部向左 19.8 度，下方显示远近两排的振幅。](docs/haptic-replay.png)

### 离线查看触觉波形

在仓库根目录用 Python 3.10+ 和 NumPy 运行以下命令。请为 HTML 选择新文件名。双击生成的 `stairs.html`，拖动时间轴或用方向键逐帧查看。页面包含整段回放数据，可断网使用。

```bash
python -m tools.benchmark_and_replay --scenario stairs --frames 500 --record stairs.jsonl
python -m tools.benchmark_and_replay --replay stairs.jsonl --html stairs.html
```

六条波形对应[固件使用的槽位](firmware/src/main.cpp#L30) 0–2 和 6–8。页面同时显示其余三个槽位、手部偏航角、交互模式和微颤标志。红线标出与录制值不同的帧，点击「首处差异」可查看录制值和引擎复算值。回放有差异时仍会生成页面，命令返回 1。输入缺帧或格式错误时返回 2，不生成新页面。

面向视障者前瞻出行（白杖探底前 0.8–3.0 m 决策真空）的软硬件全栈工程仓库，集成 **ESP32-S3 双硬件 I2C + 2×3 LRA 闭环触觉手套固件**、**Python 双尺度持久空间世界核（`WorldCore`）**、**一票否决反幻觉守护层（`TrustGuard`）**、**System-2 十字语义问答与 30 秒自适应校准引擎** 与 **数字孪生实时联调台（`TwinUI`）**。

---

## 1. 系统架构

```mermaid
flowchart LR
    S["Sensors (RealSense D435i / Record3D LiDAR / ScenarioStream)"] --> W["WorldCore 10cm PersistentVoxelWorld"]
    U["ESP32-S3 Glove (100Hz 24B UDP Uplink: BNO085 Quat + Btn + VBat)"] --> R["TouchWorldRuntimeEngine (50Hz)"]
    W --> R
    D["CounterfactualDynamicTracker (2.0s CPA)"] --> R
    B["SpatialBreadcrumbTrail (0.5m / 150m)"] --> R
    S2["SemanticQueryAssistant (<=10字语音 + 锚点)"] --> R
    R --> TG["EpistemicTrustGuard (9Hz 一票否决)"]
    TG --> HE["HapticWaveformEncoder (2x3 等功率插值 + 20B CRC8)"]
    HE -->|"50Hz 20B UDP (0xAA55 + CRC8)"| U
    R <-->|"15Hz WebSocket /ws/twin + REST /api/*"| UI["TwinUI 3D 数字孪生工作台"]
```

---

## 2. 工程目录说明

- `firmware/`：PlatformIO ESP32-S3 SuperMini 嵌入式固件与协议自检：
  - `src/main.cpp`：`Wire` (400 kHz) 驱动 `PCA9548A + 6× DRV2605L`，`Wire1` (400 kHz) 独立 100 Hz 读取 `GY-BNO085` 四元数，支持 **无符号 RTP 全量程线性映射**、**非阻塞 300 ms 硬件断连看门狗**、NVS Wi-Fi / Host IP 存储与 **SoftAP (`TouchWorld-Glove`) 自动兜底**，以及 USB-CDC 串口工程 CLI (`STATUS` / `RECAL` / `HOST` / `WIFI`)。
  - `src/lra_autocalib.h`：I2C 在线探测与 1030 LRA 首次上电自动谐振校准（结果持久化至 NVS）。
  - `src/protocol_crc8.h` & `test/test_protocol_host.cpp`：20B 下行 / 24B 上行定长结构体、CRC-8 (poly `0x07`) 与主机端 C++17 字节对齐单元测试。
- `server/`：上位机 Python 实时世界模型与交互引擎：
  - `config/default.yaml` & `config/loader.py`：统一集中参数加载（支持 `PyYAML` 及零依赖内置 YAML 子集回退）。
  - `world_core/voxel_memory.py`：10 cm 滑动持久三维体素世界核（转头不丢图）、观测掩码有限差分坡度解耦（台阶 vs 连续坡道 vs 硬障碍）、遮挡间隙防误报及孪生体素摘要导出。
  - `world_core/breadcrumbs.py`：0.5 m 间距自动落点、150 m 容量无信标空间面包屑逆向返航。
  - `world_core/dynamic_tracker.py`：卡尔曼动态速度追踪与 2.0 s 动作条件反事实最小会遇距离（CPA）推演。
  - `interaction/trust_guard.py`：红外低回波 / 玻璃语义 / 过期记忆认知不确定度建模与 9 Hz 沙沙微颤一票否决覆写。
  - `interaction/mode_fsm.py` & `haptic_encoder.py`：静默巡航 / 停步摸图 / 十字语音磁吸 / 双击返航 / 30 秒三列阶梯皮肤校准（`CALIB`）五态机与 2×3 远近等功率正余弦插值、20B/24B CRC8 编解码。
  - `interaction/semantic_assistant.py`：System-2 慢通路语义问答引擎（本地世界核几何解析 + 可选 OpenAI 兼容 VLM 协同 + 严格 10 字以内语音预算）。
  - `sensors/`：`RealSenseD435iSource`、`Record3DLiDARSource`（含 ARKit 6DoF 旋转变换）及 `ScenarioStreamSource`（三套标准工况流）。
  - `gateway/runtime.py` & `twin_ws_server.py` & `standalone_server.py`：50 Hz 双向 UDP 引擎 + 15 Hz WebSocket/REST 孪生网关（支持 FastAPI+Uvicorn 或零第三方依赖纯标准库独立启动）。
- `twin_ui/index.html`：Three.js 三维体素孪生工作台 + 2×3/3×3 手背热力图 + 6 路示波器 + 180 Hz Web Audio 听觉监听 + 30 秒交互校准向导（支持独立浏览器离线运行与连接 Python 网关实时同步双模式）。
- `tools/`：
  - `benchmark_and_replay.py`：500 帧 P50/P95/P99 时延压测、JSONL 工况录制、离线回放与单文件 HTML 导出。
  - `virtual_glove.py`：虚拟 ESP32-S3 手套 UDP 仿真器（无真机硬件即可全链路联调 20B/24B 收发与 300 ms 看门狗）。
- `tests/`：L1–L3 端到端自动化验证套件（协议对齐、反幻觉否决、跨视角持久记忆、CPA 避碰、P99 时延预算、双向 UDP 虚拟手套、HTTP/WS 网关与回放验证）。
- `AGENTS.md` & `docs/handoff/`：面向 Codex 与协作者的完整交接中心（含 [实时交接状态总览](docs/handoff/00_HANDOFF_STATUS.md)、[竞品与V1审计](docs/handoff/01_COMPETITIVE_AND_AUDIT.md)、[V2四周重构架构](docs/handoff/02_V2_ARCHITECTURE_AND_ROADMAP.md)、[硬件BOM清单](docs/handoff/03_HARDWARE_BOM_AND_WIRING.md) 与 [Codex启动指令模板](docs/handoff/04_CODEX_PROMPT.md)）。

---

## 3. 二进制协议规范 (Little-Endian + CRC-8 `0x07`)

| 方向 | 帧长 | Magic | 频率 | 载荷字段 |
| :--- | :--- | :--- | :--- | :--- |
| Host → Glove (`TwDownlinkFrame`) | **20 B** | `0xAA55` | 50 Hz | `seq(1B)`, `mode(1B)`, `rtp_amp[9](9B)`, `tremor_mask(1B)`, `pulse_flags(1B)`, `reserved(4B)`, `crc8(1B)` |
| Glove → Host (`TwUplinkFrame`) | **24 B** | `0x55AA` | 100 Hz | `seq(1B)`, `btn_event(1B)`, `qw,qx,qy,qz(16B)`, `vbat_mv(2B)`, `imu_accuracy(1B)`, `crc8(1B)` |

---

## 4. 快速运行与验证

### 4.1 安装依赖（核心仅需 Python 3.10+ 与 `numpy`）

```bash
pip install -r server/requirements.txt
# 或仅运行离线核心与内置零依赖网关：
pip install numpy
```

### 4.2 运行全套自动化测试与压测

```bash
# 1. 运行全套 L1-L3 系统单元测试
python -m unittest tests/run_all_tests.py -v

# 2. 运行 500 帧快通路 System-1 时延基准压测
python -m tools.benchmark_and_replay --frames 500

# 3. 录制并回放玻璃门场景。换成 stairs 或 ped 可测试台阶或行人横穿
python -m tools.benchmark_and_replay --scenario glass --frames 60 --record glass.jsonl
python -m tools.benchmark_and_replay --replay glass.jsonl --frames 60
```

回放逐帧比对交互模式、微颤掩码和 9 个 RTP 槽位。成功时 `mismatched_frames` 为 0。输出有差异时，`first_mismatch` 给出首个异常帧（从 1 开始）、时间和差异，退出码为 1。独立压测的计算耗时 P99 达到或超过 22 ms 也返回 1。

工具要求同一场景从 0 秒起每 20 ms 记录一帧。缺少预期值、时间断帧或总帧数不符会返回 2。新文件首行包含总帧数，旧文件可用 `--frames` 检查尾部截断。旧版录制时对时间和手部角度做过舍入，可能导致波形差异。CI 对每个场景录制并回放 500 帧，检查同版软件的复现性。

### 4.3 启动数字孪生网关与虚拟 ESP32-S3 手套联调

```bash
# 终端 1：启动孪生网关与双向 UDP 引擎（自动优先 uvicorn，未安装时自动启用零依赖内置 WS/HTTP 服务）
PYTHONPATH=. python -m server.gateway.twin_ws_server --host 127.0.0.1 --port 8765

# 终端 2（可选）：启动虚拟 ESP32-S3 手套与网关双向收发 100Hz/50Hz UDP 帧
PYTHONPATH=. python -m tools.virtual_glove --host 127.0.0.1 --host-port 5506 --listen-port 5505
```

打开浏览器访问 `http://127.0.0.1:8765`，页面将自动直连 Python 网关与 UDP 状态；也可直接双击打开 `twin_ui/index.html` 在纯浏览器离线物理核下演示。

### 4.4 烧录 ESP32-S3 固件

```bash
cd firmware
pio run -t upload
pio device monitor -b 115200
```

---

## 5. 黑客松 5 分钟舞台路演与评委 30 秒蒙眼互动剧本

1. **0:00–0:50 痛点破题**：展示传统测距手套“狂振麻木 + 转头即忘 + 透明玻璃门漏报静默”三大死穴，引出“安全即静默 + 持久三维可交互世界模型”。
2. **0:50–2:10 大屏孪生实演（工况一：正前台阶 vs 右侧坡道）**：演示者故意把胸前镜头扭向左侧移开视线，大屏显示三维体素依然驻留；左手平举从正前扫向右侧 30°，大屏 6 路马达波形从“高对比度双脉冲台阶”丝滑切换为“由近及远渐强坡道流水波”。
3. **2:10–3:20 反幻觉安全底线（工况三：透明亚克力玻璃门 + 十字语音磁吸）**：走向透明亚克力道具板，点云回波骤降，`TrustGuard` 瞬间点亮琥珀色盲区并触发 9 Hz 沙沙微颤；演示者伸出白杖轻敲核实，长按食指侧键说“找门把手”，系统仅回“玻璃门把手在右”并通过触觉磁吸锁定位置。
4. **3:20–4:30 邀请一位评委上台 30 秒蒙眼盲测**：先套一次性卫生内衬手套再戴 TouchWorld，花 10 秒感受“双顿挫=台阶、流水波=坡道”，随后让评委站在随机摆放的纸箱台阶与斜坡前自行挥手摸出无障碍坡道方向。
5. **4:30–5:00 一键面包屑返航收尾**：双击食指侧键，大屏高亮进场绿色面包屑走廊，触觉牵引退回起点；拔掉上位机电源线现场演示 0.3 秒“长—短—长”失效安全告警。
