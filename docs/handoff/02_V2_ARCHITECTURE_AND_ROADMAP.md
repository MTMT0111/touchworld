# 02 · V2 一体化技术架构与 4 周工程重构路线图

> **核心目标**：用 1 个月时间把 TouchWorld 从“桌面 3D 沙盒演示台”重构成“**手机边缘中枢 + 智能盲杖手柄一体 + 高德/Google/OSM 地图融合 + 真实户外可用**”的实战系统，并在第 4 周产出真实街道定量对比盲测数据。

---

## 1. V2 目标总体架构（宏微融合 + 杖手一体）

```mermaid
flowchart TB
    subgraph Hardware["随身穿戴端 (日常零负担)"]
        Cane["模块化智能盲杖握柄 (<100g)\nESP32-S3 + BNO085 + 压电敲击传感\n+ 虎口/手背 2x3 柔性 LRA 翼"]
        Phone["胸前快拆磁吸手机 (iPhone Pro / Android)\nLiDAR/Camera + GNSS + 5G + BLE 5.0"]
        Audio["开放式骨传导耳机\n(保留环境听觉回声定位)"]
    end

    subgraph Core["边缘实时引擎 (Python/移动端服务)"]
        Maps["adapters/maps/\nAmapProvider + GoogleMapsProvider + OSMOverpassProvider"]
        Loc["adapters/localization/\nGeoVioFuser (GCJ02/WGS84 <-> ENU <-> WorldCore)"]
        Perc["adapters/perception/\nPhoneDepth/D435i + 外参Pitch矫正 + 红绿灯/玻璃/电单车视觉"]
        Bus["core/bus/\n标准化异步事件总线"]
        WC["WorldCore + TrustGuard + Breadcrumbs + DynamicTracker"]
    end

    Phone <-->|"BLE 5.0 (日常出门) / UDP (开发联调)"| Cane
    Phone -->|"<=10字语音 + 红绿灯提示"| Audio
    Maps --> Bus
    Loc --> Bus
    Perc --> Bus
    Cane -->|"IMU四元数 + 按键 + 杖尖敲击确认"| Bus
    Bus --> WC
    WC -->|"20B 触觉控制帧 (静音优先)"| Cane
```

### 1.1 目标仓库演进目录（建议 V2 重构结构）

保留现有 `firmware/`、`server/`、`twin_ui/`、`tools/`、`tests/` 兼容层的同时，逐步演进出清晰解耦的插件化目录：

```text
touchworld/
├── firmware/                      # ESP32-S3 智能盲杖手柄固件（UDP + BLE + 本地9Hz + 敲击检测）
├── server/
│   ├── core/
│   │   ├── bus.py                 # 统一异步发布订阅总线 & 标准数据契约 (GeoPose, MapPrior, TapEvent)
│   │   └── coordinates.py         # WGS-84 <-> GCJ-02 纠偏、ENU 局部投影、相机外参(Pitch/Roll/H)矫正
│   ├── adapters/
│   │   ├── maps/
│   │   │   ├── base.py            # MapProvider 抽象基类
│   │   │   ├── amap.py            # 高德步行规划 / 逆地理 / 周边无障碍POI / 实时路况
│   │   │   └── osm_overpass.py    # OSM 盲道(tactile_paving)、斑马线(crossing)、路缘斜坡(kerb)、台阶
│   │   ├── perception/
│   │   │   ├── phone_stream.py    # iOS Record3D / WebRTC 手机端 RGB+Depth+GPS 接收器
│   │   │   └── outdoor_vision.py  # 户外红绿灯/斑马线/玻璃门/电单车视觉校验 + 单目深度补盲
│   │   └── comms/
│   │       ├── udp_transport.py   # 局域网广播发现 + 50Hz/100Hz UDP 桥
│   │       └── ble_transport.py   # 低功耗蓝牙 BLE GATT 手机直连桥
│   ├── world_core/                # 保留并增强 PersistentVoxelWorld / Breadcrumbs / DynamicTracker
│   ├── interaction/               # TrustGuard (地图先验+敲击确认升级) / ModeFSM / SemanticAssistant (ASR+VLM)
│   ├── gateway/                   # 调度引擎与双屏 TwinUI 网关
│   └── config/                    # default.yaml + calibration.local.yaml + secret API key 环境变量模板
├── mobile_companion/              # 极简手机端采集与便携伴侣页面/App（推流 GPS + 相机 + 语音）
└── twin_ui/                       # 离线本地化依赖 + 「真实高德/OSM 2D 地图 + 3D 体素」双屏联调台
```

---

## 2. 标准化核心数据契约（解决“现在什么都接不进去”的根本方案）

所有传感器、地图源、执行器必须通过统一数据结构接入 `core/bus.py`：

1. **`GeoPoseSnapshot`**：`lat, lon, coord_sys ("WGS84"|"GCJ02"), gps_accuracy_m, local_xyz_enu, hand_quat_wxyz, cam_pitch_deg, walking_speed_mps, ts`
2. **`MapCorridorPrior`**：
   - `next_maneuver`（如 `"前方 8m 右转过斑马线"`）、`target_bearing_deg`
   - `crossings` / `tactile_paving_polylines` / `lowered_kerbs` / `steps_ahead`（来自高德 + OSM）
   - `traffic_light_state`（`"RED"|"GREEN"|"UNKNOWN"`, `countdown_sec`）
   - `road_incidents`（施工围挡、积水、占道提示）
3. **`CaneTapEvent`**：`ts, peak_g, confirmed_distance_m`（杖柄压电/IMU 检测到白杖敲击硬物时发出，允许 `TrustGuard` 将对应扇区盲区体素升级为已确认实体障碍）。
4. **`PerceptionConfidenceFrame`**：融合了深度回波率 `c_depth`、太阳强光饱和度抑制因子与视觉玻璃/红绿灯语义概率 `s_glass`、`traffic_signal`。

---

## 3. 分周工程实施清单与验收标准

### 第 1 周：中台解耦 + 真实高德/OSM 地图与定位融合
- **任务 1.1（Week 0 P0 收尾）**：将 9 Hz 微颤调制移至 `firmware/src/main.cpp` 本地执行；新增 UDP 广播自动握手；TwinUI 静态库本地化。
- **任务 1.2（坐标与地图接入）**：实现 `server/core/coordinates.py`（`WGS-84 ↔ GCJ-02 ↔ ENU`）与 `AmapProvider` + `OSMOverpassProvider`（支持本地缓存离线瓦片/Overpass 结果，避免街头断网崩溃）。
- **任务 1.3（双层导航融合）**：将高德/OSM 下一步转向锚点与斑马线坐标投影进 `PersistentVoxelWorld`，让 `CRUISE` 模式沿真实街道人行道与地图先验走廊纠偏。
- **任务 1.4（TwinUI 地图联动）**：在 `twin_ui` 接入实时电子地图底图，验证给定真实经纬度步行路线时，大屏同时展示宏观路口与局部 7m×7m 体素。
- **Week 1 验收标准**：输入真实起点与终点经纬度，可拉取真实步行路网与 OSM 盲道/斑马线节点，且在模拟/回放轨迹下实时输出正确的转向触觉牵引角。

### 第 2 周：户外强光感知修正 + 手机端实采数据包通道
- **任务 2.1（外参水平校准）**：在 `RealSenseD435iSource` / `Record3DLiDARSource` / `PhoneCamSource` 中加入开机 2 秒地面法向量自标定（补偿胸挂向下 `12°–20°` 俯仰角）。
- **任务 2.2（户外多模态融合）**：接入轻量视觉推理（红绿灯色+斑马线+玻璃门框架+电单车目标），并用视觉检测/单目深度在强阳光下校验 `c_depth`，避免普通柏油路在太阳下全屏误报警。
- **任务 2.3（手机端实采管线）**：构建极简手机推流/录制工具，实采包含 **楼梯、无障碍斜坡、路口红绿灯、商店透明玻璃门** 的真实户外同步数据包（RGB + 深度 + GPS + IMU），扩展 `tools/benchmark_and_replay.py` 支持回放真实街头数据集。
- **Week 2 验收标准**：用真实出门录制的 3 段街头数据离线回放，地面误报 `STEP_UP` 率 `< 2%`，玻璃门与红绿灯识别准确触发对应信号。

### 第 3 周：杖手一体硬件定型 + 敲击传感器 + 语音全链路
- **任务 3.1（结构与电控装机）**：3D 打印智能盲杖快拆握柄 + 制作虎口/手背 2×3 柔性硅胶触觉翼（2 mm EVA 泡棉圈隔振 + 双凸起物理盲操键）。
- **任务 3.2（白杖敲击传感与 BLE）**：接入压电片/IMU 敲击瞬态检测并上传 `CaneTapEvent`；固件打通 BLE 5.0 GATT 手机直连（保留 UDP 调试口）及 DRV2605L 静默超 3s 待机节能。
- **任务 3.3（真麦语音 + VLM 闭环）**：接通长按按键录音 → 本地 ASR 转文本 → `SemanticQueryAssistant`（携带当前 RGB 图像与高德周边 POI 上下文）→ 骨传导 <=10 字 TTS 播报。
- **Week 3 验收标准**：真机整套佩戴续航 >= 4 小时；脱离笔记本电脑仅用手机+骨传导+智能盲杖即可上街运行全部 5 种交互模式。

### 第 4 周：真实街头盲测实验与香港/剑桥黑客松答辩冲刺
- **任务 4.1（端到端街道实战）**：走完完整城市闭环路线（出门台阶 → 斜坡 → 人行道避让电单车 → 等红绿灯过斑马线 → 透明玻璃门敲击确认找门把手 → 双击原路返航）。
- **任务 4.2（A/B 对照量化实验）**：邀请受试者（蒙眼测试者 + 尽可能邀请真实视障伙伴）对比“纯白杖 / 连续超声报警 / TouchWorld”，统计：
  1. 平均通行速度（m/s）
  2. 上半身障碍与玻璃门碰壁/漏报次数
  3. 每 100 米手部无效震动累计时长（验证 `Silence-is-Safe` 对触觉疲劳的降低幅度）
  4. 斑马线对准偏航误差（度）
- **Week 4 验收标准**：输出实拍路测视频、实验统计图表与稳定可现场交互演示的工程样机。
