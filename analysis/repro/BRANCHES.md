# 复现分支与触发条件（start.sh 工作流）

目标：**切 git 分支 → `./start.sh` → 选 Manual → 自己操作/观察**，不需要记任何参数。
每个复现分支相对 `feature/sim-realism-repro` 只改 `sim/run_hil.py` 里 `BRANCH_PRESET` 一行。

> 固件已在 2026-12-11 重新编译到 `skywalker_code` 当前 worktree（`031b740+worktree`），
> `build_fw/firmware_meta.json` 与 HEAD 一致，所以 `./start.sh` **不会再自动重编**，直接进启动器。
> 如果以后 `skywalker_code` HEAD 又变了，start.sh 会再次自动编译（原有行为），等它编完即可。

## 分支一览

| 分支 | 相对 base 的改动 | 复现什么 | start.sh 之后怎么操作 |
|---|---|---|---|
| `feature/sim-realism-repro` | 基础工具 + `BRANCH_PRESET="off"` | 正常仿真/自由驾驶 | 选 Manual，用面板/键盘正常开 |
| `sim-repro-bug1` | `BRANCH_PRESET="bug1"` | 现象 1：小 Yaw 慢漂 → 大 Yaw 自己越转越快 | 选 Manual，**启动后不要碰摇杆**，等约 26 s |
| `sim-repro-bug2` | `BRANCH_PRESET="bug2"` | 现象 2：右摇杆小幅摆头 → 停手后大 Yaw 来回震荡 | 选 Manual，用面板 `J/L` 或方向键小幅来回摆 5–10 s，松手看尾部 |
| `sim-repro-replay` | `BRANCH_PRESET="replay"` | 实车 MPC 轨迹（3.833 Hz 锯齿） | 启动即可，自动进 Nav 并回放 30 s 实车指令，只看 |
| `main` | 原始仓库 | 无复现 | 正常使用 |

切换：

```bash
cd ~/rm_sentry_sim
git checkout sim-repro-bug1 && ./start.sh
```

launcher 里建议选择：**HIL 双板实固件**、模型 `sentry_lite.xml`、**启动档位 Manual**、
不要勾 TinyMPC（复现分支会自动关掉它）。`BRANCH_PRESET` 还会强制正确的 start-mode，
即使 launcher 里选错档位也不影响复现。

-------------------------------------------------------------------------------

## 现象 1 的触发条件（当前 sim 已验证）

| 条件 | 是否必需 | 说明 |
|---|---|---|
| 大 Yaw 执行方向 + 编码器反馈符号与固件标定相反 | **必需（触发正反馈）** | bug1 分支把 `hw_bridge.BIG_YAW_DIR` 从 −1 翻成 +1。实车对应：J4310 安装方向 / 电机 ID / `reference_big_yaw.direction` 不一致 |
| 手动档 + RC 零输入 | 必需 | 场景锁零输入；**自己打杆会破坏复现** |
| 小 Yaw 先缓慢漂移约 0.013 rad | 触发前置 | 来自 IMU 差分 bias / 静止锁存泄漏，约 29 s（旧 build 26 s）积到回中/锁存释放带 |
| 约 29 s 后 1 s 内大 Yaw 加速到 −7.6 rad/s | 现象 | 当前固件（031b740）实测 29.2 s 起转、30.2 s 饱和；旧 build（0793a43）是 26.2 s。小 Yaw 被顶到 +0.889 rad 软限位，不自停 |

**单独加这些复现不出（都试过）**：噪声/量化、摩擦、回差、1 N·m 静摩擦、CAN 10 ms 延迟、
一致 head 漂移 ±0.01 rad/s、150 ms 转矩滞后跑 90 s——最多只得到 <0.07 rad/s 的缓慢跟随。

**未复现**：实车"最后自己停"。sim 里方向反了之后是饱和持续，实车停止需要另一路条件
（超时/失能/限位/手动打断），要固件内部日志才能定性。

## 现象 2 的触发条件（当前 sim 已验证）

| 条件 | 是否必需 | 说明 |
|---|---|---|
| 大 Yaw 转矩一阶滞后 150 ms | **必需（最小已试组合）** | bug2 分支默认加载 `analysis/repro/configs/big_lag_only.yaml`（其余非理想项为 0）。这是**等效参数，不是实车辨识值** |
| 手动档 + 右摇杆约 1 Hz、幅值约 0.2 归一化 | 必需激励 | 面板 `J/L`（或方向键左右）来回摆 5–10 s 后松手 |
| 停手后约 2 Hz 振荡 | 现象 | 当前固件上 0.2 幅值：尾部约 1.3 s；0.3 幅值约 1.8 s；面板 `J/L` 是 ±0.8，手动摆大一点更明显。旧 build 上是约 3 s |
| 无 realism 对照 | — | 0.2 s 内收敛，看不到尾部 |

**单独加这些复现不出**：0.6/0.3 N·m 大 Yaw 摩擦、CAN 10 ms、默认 realism（种子 123）；
0.5 Hz / 0.15 幅值输入时尾部只剩约 0.2 s，所以摆头频率别太低。
注意：把滞后继续加大（≥172 ms）会从"衰减振荡"变成**不衰减的极限环**，那不是实车"过一会稳定"的
形态，所以 bug2 分支保持 150 ms（可用 `--realism-scale` 自己试，但默认别加）。
实车 150 ms 应对应去实测 J4310 负载速度环带宽/滤波和板间总延迟。

## 实车轨迹复现的触发条件

replay 分支启动后自动：Nav 模式 + 100 Hz 回放 `data/real_runs/spinning_target_1796977276076.csv`
的 `yaw_mpc/pitch_mpc` + `configs/replay_damped.yaml`（realism + 小 Yaw 粘滞 0.30）+ 视觉延迟 0。

结果（实车 [2,20) s 对齐）：相关系数 0.966、主频 3.833 Hz、yaw std 1.292° vs 实车 1.320°、
yaw 速度 std 28.2 vs 31.6 °/s；ref−rx、cmd−rx 误差和 >10 Hz 高频仍比实车差。
**不是噪声越大越像**：默认 realism scale 1/2 反而把幅值放大 26–100%、相关掉到 0.87。

## 分支验证状态（2026-12-11 20:0x，新固件 031b740+worktree）

| 分支 | 验证方式 | 结果 |
|---|---|---|
| `sim-repro-bug1` | 无头 40 s，手动档、RC 恒零 | preset 生效；29.2 s 起转，30.2 s 达 −7.6 rad/s，小 Yaw 顶到 +0.889 rad |
| `sim-repro-bug2` | 无头 24 s + 1 Hz/0.2 摆头脚本 | preset 生效；停杆后尾部 1.3 s（0.3 幅值 1.8 s）；0.5 Hz 输入尾部很短 |
| `sim-repro-replay` | 无头 34 s | preset 生效；Nav 模式、delay 0、3000 帧回放完成 |
| base (`feature/sim-realism-repro`) | `BRANCH_PRESET="off"` | 行为与改造前一致，正常驾驶 |

`./start.sh` 的固件版本检查现在通过（`build_fw` 已对齐 031b740+worktree），不会再自动重编。
三个分支只差 `sim/run_hil.py` 里 `BRANCH_PRESET` 一行，固件/模型都没动。

## 备注

- 这些分支只改仿真侧（`sim/`、`configs/`、`analysis/`）；固件仓库、MuJoCo 模型 XML 未改。
- base 分支里 `BRANCH_PRESET="off"` 时行为与以前一致；`--realism` 不传就不开不确定性层。
- 想回正常仿真：`git checkout feature/sim-realism-repro`（或 `main`）再 `./start.sh`。
