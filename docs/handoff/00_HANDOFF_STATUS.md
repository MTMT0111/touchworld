# 00 · TouchWorld 项目交接总览与实时状态基准 (`HANDOFF STATUS`)

> **使用方式**：每次将仓库交给 Codex 或开启新一轮开发前，只需 `git pull` 最新推送，并先阅读本文件与仓库根目录 [AGENTS.md](../../AGENTS.md)。每次完成里程碑改动并推送前，请同步更新本文件的状态表与推送日志。

---

## 1. 当前版本基线（V1 全栈仿真原型已完成，准备向 V2 实战产品重构）

- **GitHub 仓库**：`https://github.com/MTMT0111/touchworld`（分支：`main`）
- **当前阶段**：**V1 概念全栈原型完成 → 待启动 V2（真地图 + 杖手一体 + 实机传感器 + 街头盲测）1 个月重构**
- **本地已验证状态**（基于 `tests/run_all_tests.py` 与 `tools/benchmark_and_replay.py`）：
  - `tests/run_all_tests.py`：**20 / 20** 项测试通过，包含原有 11 项 L1–L3 测试和 9 项[回放与命令行回归测试](../../tests/test_replay.py)。
  - System-1 实时链路耗时（200–500 帧压测）：`total_p50_ms ≈ 0.42 ms`，`total_p99_ms ≈ 0.79–1.09 ms`（远低于 `22.0 ms` 预算）。
  - `twin_ui/index.html`：支持浏览器离线仿真核 + Python 网关实时 WS/REST 双模式、`node --check` 语法校验通过。
- **未实地编译 / 未真机测试项**：
  - 本机缺少 `g++` 与 PlatformIO (`pio`)，[firmware/](../../firmware/) 尚未在本地完成实体 ESP32-S3 编译烧录（已配置 GitHub Actions [ci.yml](../../.github/workflows/ci.yml)）。
  - 当前尚未连接真实高德/Google/OSM 地图 API、真实手机端/D435i 街头数据、真实麦克风 ASR 与物理盲杖焊接样机。

---

## 2. 待项目负责人拍板的 4 个关键决策（Codex 开工前需先确认）

| 编号 | 决策事项 | 备选方案 | 默认建议（若未另行指定） | 状态 |
| :---: | :--- | :--- | :--- | :---: |
| **D1** | 物理形态 | A. 智能盲杖快拆握柄 + 虎口/手背 2×3 柔性触觉翼 + 敲击传感<br>B. 独立手背手套 + 普通白杖 | **方案 A**（不抢占第二只手、保留白杖手感） | ⏳ 待确认 |
| **D2** | 随身算力载体 | A. 胸挂手机（iPhone Pro / Android + 骨传导耳机 + BLE 连杖）<br>B. 随身边缘计算盒（RPi 5 / Jetson + D435i） | **方案 A**（轻量化真可日常上街） | ⏳ 待确认 |
| **D3** | 地图与定位优先级 | A. 高德开放平台（内地/香港）+ OSM Overpass（盲道/斑马线）<br>B. Google Maps + OSM Overpass | **方案 A+OSM 抽象接口**（优先高德/OSM 双源） | ⏳ 待确认 |
| **D4** | 团队现有装备盘点 | 已有 iPhone Pro / Android / 3D打印机 / 烙铁 / 盲杖清单 | 待采购清单见 [03_HARDWARE_BOM_AND_WIRING.md](./03_HARDWARE_BOM_AND_WIRING.md) | ⏳ 待确认 |

---

## 3. V2 重构 4 周里程碑 Checklist（供 Codex 按周领任务执行）

### Week 0（立即可做的 P0 底层修补，不依赖新硬件）
- [x] 保留合成输入精度，逐帧校验模式、微颤掩码与 9 个 RTP 槽位。断帧、输出不符或独立压测 P99 超出预算时，命令返回非零退出码。
- [x] 用 `--replay ... --html ...` 导出[独立回放页](../../README.md#离线查看触觉波形)，支持时间轴、逐帧查看和首处差异定位。仅限合成 JSONL。
- [ ] 将 9 Hz 微颤门控下沉到固件 `firmware/src/main.cpp` 本地 1 kHz 周期调制（消除上位机 50 Hz 发送周期导致的 40/60ms 拍频抖动）
- [ ] 实现手套与上位机局域网 UDP 广播自动发现握手（消除硬编码 `192.168.4.2`）
- [ ] 在 `.github/workflows/ci.yml` 增加 PlatformIO (`pio run`) 自动构建检查
- [ ] 将 `twin_ui/index.html` 的 Tailwind / Three.js / Lucide CDN 依赖本地化到 `twin_ui/vendor/`

### Week 1（架构解耦 + 真实地图与定位底座）
- [ ] 建立事件总线与统一坐标模块 `GeoVioFuser`（`WGS-84 ↔ GCJ-02 ↔ ENU ↔ WorldCore`）
- [ ] 实现 `adapters/maps/`（`AmapProvider` 高德步行/逆地理/路况 + `OSMOverpassProvider` 盲道/斑马线/路缘斜坡/台阶提取）
- [ ] `Map-Prior-Guided TrustGuard`：将路口斑马线/斜坡先验注入 `WorldCore`
- [ ] 升级 `twin_ui` 为「高德/OSM 真实 2D 路网地图 + 局部 3D 体素」联动控制台

### Week 2（户外鲁棒感知 + 真实街头数据包采集）
- [ ] 修复 `RealSenseD435iSource` / `PhoneCameraSource` 胸挂俯仰角（Pitch/Roll/Height）自动水平校准
- [ ] 接入户外多模态视觉分支（RGB 红绿灯/斑马线/玻璃门框架/非机动车检测 + 深度置信度融合，抗正午强光失效）
- [ ] 搭建手机端（iOS/Android）同步录制工具（RGB + 深度 + GPS + IMU），完成至少 3 条真实街道离线回放数据集

### Week 3（杖手一体硬件定型 + 语音闭环）
- [ ] 完成智能盲杖快拆握柄 + 2×3 柔性触觉翼（2 mm EVA 隔振）+ 杖身压电敲击传感器制作
- [ ] 固件新增 BLE 5.0 GATT 通道（直连手机出门）+ DRV2605L 静默超 3s 自动待机省电
- [ ] 接通长按按键 (`TW_BTN_LONG_PRESS/RELEASE`) 真麦录音 + ASR + 相机帧 VLM + TTS 播报

### Week 4（真实室外盲测与竞赛答辩包）
- [ ] 完成真实室外全流程测试（出门台阶 → 坡道 → 过红绿灯 → 玻璃门绕行/敲击确认 → 面包屑返航）
- [ ] 完成 A/B 对照盲测实验统计（通行速度、碰壁/漏报次数、无效震动时长、路口对准误差）

---

## 4. 交接文档索引

| 文档 | 内容说明 |
| :--- | :--- |
| [01_COMPETITIVE_AND_AUDIT.md](./01_COMPETITIVE_AND_AUDIT.md) | 竞品/学术项目优缺点横向对比（WeWALK 2、NOA、Glide、Unfolding Space 等）与 V1 架构硬伤审计 |
| [02_V2_ARCHITECTURE_AND_ROADMAP.md](./02_V2_ARCHITECTURE_AND_ROADMAP.md) | V2 目标软硬件架构、接口契约设计与 4 周逐周工程实施细节 |
| [03_HARDWARE_BOM_AND_WIRING.md](./03_HARDWARE_BOM_AND_WIRING.md) | 完整硬件 BOM 购买清单、分阶段预算、ESP32-S3 引脚定义与焊接/选型避坑指南 |
| [04_CODEX_PROMPT.md](./04_CODEX_PROMPT.md) | 可直接复制给 Codex 的启动提示词与每轮更新推进提示词 |

---

## 5. 最新推送同步日志（Latest Push Sync Log）

| 日期 | Commit / 阶段 | 完成内容 | 测试验证状态 | 下一步重点 |
| :--- | :--- | :--- | :--- | :--- |
| `2026-12-09` | `6a05e58` → `8199072` | 完善 V1 全栈：YAML 配置加载、体素遮挡保护、Record3D 姿态旋转、System-2 语义助手、CALIB 模式、零依赖 WS/HTTP 网关、修复 DRV2605L 无符号映射、新增虚拟手套与录制回放工具、建立 CI 与 GitHub 仓库 | 11/11 单测通过；500 帧 P99 = 1.085ms；WS/HTTP 联调通过；固件未本地编译 | 等待负责人确认 D1–D4 决策后启动 Week 0/1 改造 |
| `2026-12-12` | `66fc738` | 新增根目录 `AGENTS.md` 与 `docs/handoff/*` 完整 Codex 交接报告包，建立持续推送查阅规范 | 文档与仓库基线校验完毕 | 交给 Codex 按 `04_CODEX_PROMPT.md` 启动 V2 迭代 |
| `2026-12-29` | 离线回放 | 修复精度丢失、预期字段缺失仍通过、输出差异未阻断 CI 的问题 | Windows、Python 3.12.15、NumPy 2.6.0，本地 17/17 通过。三个场景各 500 帧，差异 0 帧。独立 500 帧计算压测 P99 为 1.029 ms | 合成数据仅验证软件复现性。D1–D4 和实机验证仍待完成 |
| `2026-12-29` | 单文件回放页 | Python 复算后导出六路波形、九槽数值、偏航角、模式和微颤标志。CI 为三个场景生成 HTML | Windows 本地 20/20 通过，三场景共 1,500 帧均一致。独立压测 500 帧 P99 为 1.097 ms。Playwright 桌面与手机宽度验证，故意改动的玻璃门样例定位到第 120 帧 | 浏览器验证使用本机 HTTP，未做真机或真实街道采集 |
