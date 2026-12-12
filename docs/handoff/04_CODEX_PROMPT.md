# 04 · 交给 Codex 的启动与持续协作 Prompt 模板

> **使用提示**：
> 1. 每次推送新进展后，直接把仓库地址（或解压后的项目包）交给 Codex；
> 2. Codex 会自动读取根目录 [AGENTS.md](../../AGENTS.md)，你只需复制下面对应的指令发送给它即可。

---

## 模板一：首次接手仓库 / 启动 V2 重构（中文版，直接复制）

```text
请先阅读仓库根目录的 `AGENTS.md` 以及 `docs/handoff/` 下的全部交接文档（尤其是 `00_HANDOFF_STATUS.md`、`01_COMPETITIVE_AND_AUDIT.md`、`02_V2_ARCHITECTURE_AND_ROADMAP.md` 和 `03_HARDWARE_BOM_AND_WIRING.md`），先运行一次 `PYTHONPATH=. python -m unittest tests/run_all_tests.py -v` 确认当前 V1 基线状态。

这是一个计划用 1 个月认真打磨、真实帮助视障人士上街出行的软硬件全栈项目（目标参加香港/剑桥系硬科技黑客松并做真机实地盲测）。

在我们动手大改前，请先和我确认以下 4 项产品决策（它们已在 `00_HANDOFF_STATUS.md` 第 2 节列出）：
1. 物理形态是否采用“盲杖快拆智能握柄 + 虎口/手背 2x3 柔性触觉翼 + 杖身敲击传感”一体化方案（D1）；
2. 随身算力载体是选“胸挂手机 + 骨传导 + BLE 连盲杖”还是边缘计算盒（D2）；
3. 地图优先对接“高德 + OSM”还是“Google Maps + OSM”（D3）；
4. 我方手头已有哪些硬件与 API Key（D4）。

在我回复确认后，请严格按照 `02_V2_ARCHITECTURE_AND_ROADMAP.md` 的 Week 0 -> Week 1 顺序推进，每次修改完成后：
- 运行全套单测与压测脚本验证；
- 更新 `docs/handoff/00_HANDOFF_STATUS.md` 的任务勾选状态和同步日志；
- 提交清晰 commit 并推送到远端仓库，以便我们随时拉取最新进展。
```

---

## 模板二：后续迭代（每次拉取最新推送后继续推进，直接复制）

```text
请先拉取最新代码（`git pull`），阅读 `AGENTS.md` 和 `docs/handoff/00_HANDOFF_STATUS.md` 了解当前最新推送基线、已完成任务和未决问题，并跑一遍 `PYTHONPATH=. python -m unittest tests/run_all_tests.py -v`。

然后告诉我当前处于哪一周的哪个里程碑，并继续完成下一项未勾选的任务。改动结束后请更新 `00_HANDOFF_STATUS.md` 的状态表与同步日志，跑通全部测试后再提交并推送。
```

---

## 模板三：英文精简版（English Codex Kickoff Prompt）

```text
Read `AGENTS.md` and all files under `docs/handoff/` (starting with `00_HANDOFF_STATUS.md` and `02_V2_ARCHITECTURE_AND_ROADMAP.md`), then run `PYTHONPATH=. python -m unittest tests/run_all_tests.py -v` to verify the current V1 baseline.

Before making architectural changes for V2, summarize the open decisions (D1-D4 in `00_HANDOFF_STATUS.md`) for confirmation, or proceed with Week 0 P0 fixes if approved. For every milestone you finish, update `docs/handoff/00_HANDOFF_STATUS.md`, verify all tests and benchmarks pass, and push cleanly so the latest commit always reflects the authoritative project state.
```
