# AGENTS.md — TouchWorld (触界) Engineering & Codex Handoff Guide

This repository contains **TouchWorld**, an assistive spatial world model and active haptic navigation system for blind and low-vision (BLV) mobility.

**Always read `docs/handoff/00_HANDOFF_STATUS.md` first** before planning or editing code. It tracks the latest verified baseline, open product decisions, active sprint tasks, and push history.

---

## 1. Non-Negotiable Product & Safety Principles

1. **Silence-is-Safe (安全即静默)**
   - Never continuously buzz the user when walking cleanly along a safe corridor (`CRUISE` mode within `corridor_yaw_tol_deg`). Continuous vibration causes tactile fatigue and slows walking speed.
2. **Epistemic Anti-Hallucination Veto (`TrustGuard`)**
   - Low infrared/depth confidence (`c_depth`), glass/reflective surface priors (`s_glass`), or stale spatial memory (`age > tau_0`) MUST NEVER silently report `CLEAR`.
   - Whenever uncertainty `u_t >= u_thresh`, `TrustGuard` vetoes optimistic clear paths and outputs a 9 Hz tremor alert (`tremor_mask`), signaling the wearer to verify physically with their white cane.
3. **White Cane + Haptic Ergonomic Co-Design (V2 Direction)**
   - Do not replace the white cane or force both hands to be occupied. The physical cane remains the gold standard for 0–0.8 m ground contact; TouchWorld covers the 0.8–4.0 m look-ahead envelope, upper-body hazards, macro-map alignment, and physical tap confirmation.
4. **Zero Auditory Masking (`<= 10` Char Voice Budget)**
   - Voice responses (`enforce_ten_char_voice_budget` in `server/interaction/mode_fsm.py`) MUST stay `<= 10` effective characters so the wearer's ambient hearing (traffic echolocation) is never blocked.
5. **Real-Time Budget & Wire Alignment**
   - System-1 fast-path compute MUST stay well below `22.0 ms` P99 (`run_latency_benchmark`).
   - Binary UDP protocol (`TwDownlinkFrame` 20 bytes / `TwUplinkFrame` 24 bytes, little-endian, CRC-8 poly `0x07`) MUST remain byte-aligned across `firmware/src/protocol_crc8.h`, `firmware/test/test_protocol_host.cpp`, and `server/interaction/haptic_encoder.py`.

---

## 2. Repository Map

- `AGENTS.md`: Agent/Codex working contract (this file).
- `docs/handoff/`: Single source of truth for project handoff, competitive benchmarks, V2 roadmap, hardware BOM, and Codex prompts.
  - `00_HANDOFF_STATUS.md` — Current baseline, open decisions, task checklist, and sync log (**update this on every milestone push**).
  - `01_COMPETITIVE_AND_AUDIT.md` — Benchmark vs WeWALK 2, Biped NOA, Glidance Glide, ETH Unfolding Space, Soundscape, Project Guideline + V1 audit.
  - `02_V2_ARCHITECTURE_AND_ROADMAP.md` — 4-week V2 architecture (Cane+Haptic integration, Amap/Google/OSM maps, Geo-VIO fusion, real field tests).
  - `03_HARDWARE_BOM_AND_WIRING.md` — Full BOM, ESP32-S3 GPIO pinout, electrical safety rules, and procurement pitfalls.
  - `04_CODEX_PROMPT.md` — Ready-to-use kickoff and continuation prompts for Codex.
- `firmware/`: PlatformIO ESP32-S3 SuperMini firmware (`Wire` PCA9548A + 6x DRV2605L, `Wire1` GY-BNO085 100 Hz IMU, 300 ms non-blocking failsafe watchdog).
- `server/config/`: YAML default parameters (`default.yaml`) & stdlib-safe loader (`loader.py`).
- `server/world_core/`: 10 cm sliding `PersistentVoxelWorld`, `SpatialBreadcrumbTrail`, `CounterfactualDynamicTracker` (2.0 s CPA).
- `server/interaction/`: `EpistemicTrustGuard`, `TouchWorldModeFSM` & `AdaptiveCalibrationSession`, `SemanticQueryAssistant`, `HapticWaveformEncoder`.
- `server/sensors/`: `ScenarioStreamSource` (3 synthetic scenarios), `RealSenseD435iSource`, `Record3DLiDARSource`.
- `server/gateway/`: 50 Hz `TouchWorldRuntimeEngine` (`runtime.py`), FastAPI + pure-stdlib HTTP/WebSocket server (`twin_ws_server.py`, `standalone_server.py`).
- `twin_ui/index.html`: 3D Three.js digital twin workbench (standalone browser simulation + live WebSocket/REST sync).
- `tools/`: `benchmark_and_replay.py` (latency benchmark + JSONL record/replay), `virtual_glove.py` (UDP hardware emulator).
- `tests/`: L1–L3 automated test suite (`run_all_tests.py`, `test_touchworld_system.py`).

---

## 3. Standard Verification Commands

Run all commands from repository root with `PYTHONPATH=.`:

```bash
# 1. Full L1-L3 automated test suite (requires numpy)
PYTHONPATH=. python -m unittest tests/run_all_tests.py -v

# 2. System-1 500-frame latency benchmark (P99 must be < 22ms)
PYTHONPATH=. python tools/benchmark_and_replay.py --frames 500

# 3. Record & deterministic offline replay check
PYTHONPATH=. python tools/benchmark_and_replay.py --scenario glass --frames 60 --record /tmp/glass.jsonl
PYTHONPATH=. python tools/benchmark_and_replay.py --replay /tmp/glass.jsonl

# 4. Launch TwinUI + UDP/WS gateway (port 8765 default)
PYTHONPATH=. python -m server.gateway.twin_ws_server --host 127.0.0.1 --port 8765

# 5. Launch virtual ESP32-S3 glove simulator against gateway
PYTHONPATH=. python -m tools.virtual_glove --host 127.0.0.1 --host-port 5506 --listen-port 5505

# 6. Host C++ protocol byte-alignment check (when g++ is installed)
g++ -std=c++17 -Wall -Wextra -Werror firmware/test/test_protocol_host.cpp -o /tmp/test_protocol_host && /tmp/test_protocol_host
```

---

## 4. Handoff & Git Sync Protocol

Whenever Codex (or any contributor) completes a milestone or modifies architecture/hardware specs:

1. Run `tests/run_all_tests.py` and `tools/benchmark_and_replay.py` and verify all assertions pass.
2. Update `docs/handoff/00_HANDOFF_STATUS.md` ("Latest Push Sync Log", "Task Progress", and any resolved decisions/blockers).
3. Commit cleanly on `main` (or feature branch -> PR) and push to remote so the next agent/session immediately pulls the authoritative latest state.
