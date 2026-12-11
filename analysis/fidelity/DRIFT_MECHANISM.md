# 任务 D：双 Yaw 单向漂移机制（只读，2026-12-11）

范围：按用户给定 HEAD `031b740` 读取固件当前 worktree，保留 shooter 未提交改动；未编译、测试、运行 HIL 或改源码。
固件根 `F=/home/shm-white/skywalker_ws/skywalker_code`，仿真根 `S=/home/shm-white/rm_sentry_sim`。
下文 `G=F/applications/sentry_gimbal/src/main.cpp`，`C=F/applications/sentry_chassis/src/main.cpp`；
`A=F/lib/robotics/dual_yaw_motion_allocator.cpp`，`H=F/lib/robotics/head_imu_vision_controller.cpp`，
`W=F/lib/robotics/big_yaw_heading_follower.cpp`，`M=F/include/robotics/vehicle/manual_profile.hpp`，
`K=F/include/robotics/vehicle/calibration.hpp`，`P=F/include/robotics/vehicle/big_yaw_profile.hpp`；其余路径相对 F/S 标明。
代码证明的是控制路径，传感器漂移大小和实车物理运动仍需测量。以下“合理档”均为辨识起点，不是器件规格。

## 1. 结论与符号约定

- 优先机制一：**头部 DM-IMU 世界 yaw 估计负向漂移，且漂移率可能随温度增大**。它能使物理小 Yaw 左漂，manual/cruise 经中心项叠加大 Yaw 左转，NAV 无目标时不产生中心请求（`H:81`、`G:539`、`A:295`、`A:330`）。常值漂移只能解释有限偏角/慢随动，不能直接解释持续增速。
- 优先机制二：**小 Yaw 编码器读数/相对机械零点正向漂移**。它能解释“测量 δ 增大 + manual/cruise 左向附加速度 + NAV 无中心请求”，但在健康 head-direct 下会使物理小 Yaw 向右补偿；若用户确认物理左漂，它不能单独符合全部规律（`G:520`、`G:558`、`H:115`、`A:330`）。
- **没有证据证明当前手动中心项存在固有正反馈**。正常执行下大 Yaw 左转会减小物理相对角；方向翻反导致的失控不属于这里的加性扰动（`A:368`、`H:115`、`F/lib/robotics/big_yaw_executor.cpp:139`）。
- 三个 IMU 不可混用：板载 BMI088 在载体上，CAN3 DM-IMU 在头部（`G:124`）；底盘 follower 的 `head` 实为前者（`G:771`、`C:203`）。

取俯视 CCW/左为正，B=底盘世界角，Cw=大 Yaw 载体世界角，Hw=头部世界角，V=Cẇ。
q=物理小 Yaw 编码器坐标，q0=0.35，d=+1，δp=d(q−q0)，Hw=Cw+δp+固定安装角。
固件测量 δm=δp+ε，ε̇=e；头部估计 Ĥ=Hw+β，β̇=b；carrier 估计 Ĉ=Cw+γ，γ̇=c；底盘 gyro=Ḃ+z。
u=主动世界速率（manual 为映射后摇杆，cruise 稳态 +0.6），r=云台发送的大 Yaw 世界速率；R=头部世界目标。
证据：`K:65`、`K:237`、`K:242`、`M:16`；原生大 Yaw 用 `reference_big_yaw.direction=−1`，仅作电机换向，不改变世界正方向（`K:153`、`P:78`）。
qmin≈0.0767、qmax≈1.2809，中心两侧几何余量约 −0.2733/+0.9309 rad；allocator 另扣 0.03+0.012，正侧有效制动余量约 0.889（`K:238`、`M:172`、`M:175`、`A:138`）。

## 2. 按模式追踪实际数据流

本表前提：授权、新鲜度、pitch/yaw 反馈有效，无有效视觉目标。AUTOAIM 是协议工作模式，**不等于 vision_active=true**。

| 环节 | MANUAL（含零杆） | NAV 不巡航 | CRUISE 无目标扫描 |
|---|---|---|---|
| 仲裁输入 | `Rate`，u 可为 0；`F/lib/robotics/command.cpp:21` | 本地 `Hold`；同文件 `:526`、`:528` | 无合法视觉接管且非 bad_vision 时本地 `Rate`；同文件 `:580`、`:586`，`F/include/robotics/command/cruise_scan.hpp:19` |
| yaw_motion_commanded | true，Rate；`G:539` | false，Hold 且 vision_active=false；`G:539` | true，Rate；`G:539` |
| alloc_input.enabled | gimbal_allowed；`G:541` | false，`A:122` 清计划、默认输出 r=0 | gimbal_allowed；`G:541` |
| big_yaw_available | motion && peer_feedback_valid && armed && heading_fresh && joint_valid；`G:545` | false，motion 条件先失败 | 同 MANUAL；启动先零请求使能，armed 后才推进计划（`G:544`、`G:764`） |
| 小 Yaw（head_ready） | manual_head_eligible=true → head-direct；`G:558` | **Hold 也 eligible → head-direct 世界角保持**，Ṙ=0；`G:561`、`G:585` | 同手动直控，Ṙ取 allocation.head_reference_rate；`G:587` |
| 小 Yaw（head 不可用等） | Rate 回退 allocator.joint_rate，失败再用 d(u−carrier)；`G:660` | 回退编码器 Hold；`F/lib/robotics/gimbal_executor.cpp:115`、`F/lib/robotics/gimbal_axis.cpp:150` | 同 MANUAL 的 Rate 回退 |
| FollowCenter 请求 | 通道授权即 FollowCenter；ready 时发送 allocation.big.rate；`G:766`、`G:767` | **仍可 FollowCenter，但 allocation r=0**，不是必然 Disabled | 同 MANUAL，r≈slow+center |

共同开关：gimbal_allowed=run_allowed||autonomous_allowed，autonomous 需导航授权、operator_authorized、setup_ready（`G:288`）。decision 必须匹配会话/模式/行为版本（`G:309`）。
通道授权需 setup/operator/gimbal/decision/peer/mounting，并有 center_joint_valid、yaw_running（短缺保持 100 ms）；ready 再需 heading_fresh（`G:694`、`G:705`）。请求 permission 另需 local/visual/manual authority（`G:757`）。
**NAV 不转的准确含义**：不输出中心项；零请求 follower 仍运行，gyro 偏置仍可能使电机慢转。不能用“allocator disabled”推导 V 严格为 0（`C:191`、`W:107`）。

有有效视觉时：仲裁给 AbsoluteAngle/Vision（`F/lib/robotics/command.cpp:569`），应用要求 head_ready、joint/pitch valid、参考匹配（`G:475`、`G:480`）；vision_active 使三个模式的运动门打开，且 head-direct 优先（`G:539`、`G:562`）。
因此有目标的 NAV 也能回中；实验必须记录 source/behavior/vision_active，不能只记录遥控开关。视觉回中死区为 0.10，而非 0.0087（`M:210`）。

传感器入口：`heading=planarYawHeading(carrier_snapshot)`（`G:353`）；head quaternion 归一化转 Euler，姿态/gyro 各需 20 ms 新鲜，质量 Tracking/Unknown、reference 非零、pitch<0.9 等（`G:356`、`G:365`、`G:368`）。
head Euler yaw rate=`(sin roll*gyro.y+cos roll*gyro.z)/cos pitch`（`G:380`），不总等于 raw z；参考变化会使 head_ready 暂退（`G:387`、`G:393`）。
allocator 取 q 测量、joint_rate=d(head_rate−carrier_rate)、carrier_rate、head_euler.yaw，后者主要供播种/超前保护（`G:520`、`G:522`、`G:527`、`G:532`）；随后 `dual_yaw.update`（`G:553`）。

head-direct 的执行链：e_yaw=R−Ĥ，w_cmd=clip(14·DB(e_yaw,0.002)+Ṙ,±6)（`H:81`、`M:94`）。
`qdot_req=d(w_cmd−omega_c)` **是限位预算的中间量**；未限幅时 w_safe=w_cmd，实际 yaw_input 请求=d·w_safe、反馈=d·head_rate（`H:100`、`H:111`、`H:115`）。
`G:657` 写 yaw_direct，`F/lib/robotics/gimbal_executor.cpp:105` 优先执行它，外置 gyro 速度 PI 消费该请求（`F/lib/control/motor_control.cpp:508`）；不是执行 allocator 的关节速率后再叠加世界外环。
PI=1.2/1.5、I 限±0.6 A、输出±3 A（`F/include/robotics/vehicle/gimbal_profile.hpp:110`）。正常区间 head-direct 不按编码器角纠偏，但编码器仍参与 center、限位、有效性检查。

## 3. 定量闭环：为何加性速度成立，而单调增长不自动成立

令 x=低通后的 δm，DB 为连续软死区，D=0.0087，T=0.26。非视觉中心项为：
`f(x)=clip[2·DB(x,D)+5·DB(x,T), ±2.5]`；ẋ=(δm−x)/0.08（`A:295`、`A:309`、`A:313`、`M:198`、`M:208`）。
未限幅时 slow 是 u 的 0.08 s 低通，ṙ=sloẇ+6(slow+f−r)，故 `r=LP0.08(u)+6/(s+6)·f`（`A:308`、`A:330`、`A:332`）。
低频即 **r≈u+f(δm)**。右杆依然改变 u，中心项作为附加速度存在；这解释可控叠加，不要求方向翻反。只在未饱和、未触限、未切模式时成立；raw u 持续上限 3，r 上限 4.5（`K:167`、`M:189`）。

大 Yaw follower：令 E=捕获目标−Ĉ，vworld=r+Kh·E，Kh=2，a=0.15，ki=0；
关节命令 `vjoint=vworld−(Ḃ+z)+a(vworld−(V+c))`（`W:85`、`W:103`、`W:107`、`W:118`、`K:213`）。
理想原生速度跟踪使 V=Ḃ+vjoint，整理得 `V=r+Kh·E−(a·c+z)/(1+a)`，非零请求连续跟踪时 `Ė=r−V−c`。
稳态 `V=r−c`，`E*=(z−c)/[(1+a)Kh]`；所以 chassis 常值 bias 主要留下有限航向误差，carrier 角速率残差能变成世界速度误差。
**零请求例外**：|r|≤1e−4 且 |E|≤0.008 时，每周期重锚目标并置 E=0（`W:72`、`W:90`、`P:109`）。此时 `V≈−(0.15c+z)/1.15`，并非 V=−c。
只有相邻采样变化/突变使误差越出该带，才重入航向 P；该死区不会自动把 `−body_rate` 和速度 P 清零。

小 Yaw 正常直控足够快时 `Ĥ̇≈Ṙ`，故 `Hẇ≈Ṙ−b`、`δṗ≈Ṙ−b−V`。
**非锁存、主动 Rate 稳态** Ṙ≈u，于是 `δṁ=e−b+c−f(δm)`，`δṗ=−b+c−f(δm)`；中心闭环符号是负反馈。
忽略动态整形，局部闭环极点 −k（k=2/7）。保留 allocator 两级动态，特征式 `s(1+0.08s)(s+6)+6k=0`，Routh 条件 k<18.5，2/7 均满足；这是理想驱动和快速 head 环的近似，不能据此排除真实延迟/饱和振荡（`A:309`、`A:332`）。

| 单一来源，c=z=0，非锁存且未触限 | MANUAL/CRUISE 的准稳态 | NAV 无目标，head-direct |
|---|---|---|
| head yaw b<0，e=0 | f(δp*)=−b，V=u−b，δṗ→0；初期 δp 左增，大 Yaw 后跟 | V≈0，δṗ=−b>0，直到限位/路径变化 |
| 编码器 e>0，b=0 | f(δm*)=e，V=u+e；δṁ→0，**δṗ=−e<0** | V≈0，δp≈常量，δṁ=e>0 |

正侧未饱和时 f 的反函数：a0∈(0,0.5026]，`f⁻¹(a0)=0.0087+a0/2`；a0>0.5026，`f⁻¹(a0)=(a0+1.3174)/7`，直至 2.5 的平台。负侧反号。
例如 −b 或 e 取 0.01 时对应 δ*=0.0137；0.03→0.0237；0.1→0.0587；0.3→0.1587 rad。
δ=0.10/0.26/0.50/0.93 的瞬时中心请求约 0.183/0.503/2.183/2.5 rad/s；这是 **速度与偏角的控制律**，本身不证明是编码器漂移。
若真实 δ 已接近正侧大余量且仍慢漂，常值小 b 无法在该强回中下支持它：需速率增长、执行受阻/路径变化，或观测的 δ 并非物理角；不能把任一项当已证实。

**静止锁存必须单列**：still 同时检查 intent/head/slow/center/big 及加速度，release 包含 |center|>0.01（`A:341`、`A:351`、`M:234`）。
锁存将 head/big/slow 置零（`A:358`）；若 still_hold_joint_relative && big_available，则 joint_rate=0，reference_rate=carrier（`A:372`、`A:398`、`M:240`）。
MANUAL 的 Ṙ实际取该 reference 并积分（`G:585`、`G:598`），所以锁存下 **δṁ=e+c−b**，head-direct 仍可能物理移动，并非编码器硬锁。
非视觉 |δm| 约到 `D+0.01/2=0.0137` 才因中心项释放，滤波会延迟。对 |b|/e<0.01 的小漂移，上表连续稳态可能重新满足 still、产生锁存/释放慢周期；只宜谈有界区间和长期平均速度，不能硬套单一平衡点。
CRUISE 的 u=+0.6 使 still 不成立，适合检验连续公式。NAV allocator 已退出，Hold 的 Ṙ=0，不走上述 carrier 参考回灌。

**增长的解释**：恒定 b 或 e 在 active 中均产生有界测量偏角；e 还导致物理反向漂移。若负向 b 的幅值缓慢增大，δp*≈D+|b(t)|/2、V−u≈|b(t)| 同增，符合用户物理方向与速度趋势。
e(t) 增大也会使 δm*、V−u 同增，但物理 δp 仍偏右。以 b=−0.003−αt 为例，α=1e−4 rad/s² 在 120 s 增至 |b|=0.015，δp*仅约0.0162；大偏角需更大漂移或额外机制。
纯 encoder ramp 在“物理 q 被外部约束不动”时才是开环中心：δm=e·t、V≈u+f(e·t)。该约束与健康世界角直控/自由关节的条件不同，不能暗中用它解释实车。

## 4. 候选机制、模式预测与区分 signature

M/N/C 分别指无目标 MANUAL/NAV/CRUISE；“符合”要求同时符合物理小 Yaw 左漂、手动可控附加速度、NAV 不转、巡航同向叠加。

| 候选（漂移内部量）与符号/闭环 | M/N/C 预测及符合度 | 可直接观测的 signature；证据 |
|---|---|---|
| ① head 世界 yaw β：b<0；Ĥ 偏右→外环向左，δp↑→f>0→V>0→反过来抑制 δp，负反馈；u 仍经 slow 叠加 | M 有限左偏/慢周期、V≈−b；N 左漂/V≈0；C 左偏、V≈0.6−b。方向和模式符合，常值 b 不支持长期 δ、V 同增 | Ĥ−Hw 斜率 b<0，Ĥ贴 R，而 Hw 向左；Ĉ−Cw 不漂；反号 b 应反转现象。`H:81`、`H:116`、`G:587`、`A:330` |
| ② head 温漂：β̇=b(t)<0 且越来越负；①的移动平衡点，闭环仍负反馈 | M/C δp 与附加速度可持续缓慢增加；N δp 加速左漂但无中心转动。当前最符合物理描述；尚无温度证据 | −d(Ĥ−Hw)/dt 与 V−u 同增，δp≈f⁻¹(−b)。传感器模型假说，控制律证据同①；`S/sim/hw_bridge.py:492` 当前只有常值参数 |
| ③ 小 Yaw 编码器零点 ε：e>0，δm↑→f>0→V左；Ĥ世界角保持使 δp向右，δm闭环负反馈；u仍叠加 | M/C 有附加左速，但物理右漂、测量偏角有界；N 仅测量左漂、物理不漂/V≈0。**若物理左漂属实，不全符合** | δm−δp 单调增，Ĥ−Hw≈常数；active 中 δṗ≈−e。`G:520`、`G:558`、`H:115`、`A:295` |
| ④ carrier planar 残差 c：Ĉ−Cw 累积；锁存 δṗ=c，active δṗ=c−f（b=e=0） | c>0使 δp左偏但零请求 V≈−0.13c向右；M可有锁存循环和平均慢左随动，C连续active时 f→c、V→u，无持续左bug。c<0可让 NAV 左转但 δp倾向右；不全符合 | Ĉ−Cw 斜率 c、head残差不漂；NAV r=0仍有小速度，但可能低于肉眼阈值，故“不转”只能约束c，不能严格排除。`F/include/control/planar_yaw.hpp:75`、`W:90`、`W:107` |
| ⑤ chassis raw gyro z：z<0→feedforward偏左→V>0→δp右移→center负向纠偏 | N 即可 V≈−z/1.15，M可短期小慢随动/锁存循环；C非零跟踪中航向P以有限E抵消 z，稳态V≈r。方向/模式均不全符合 | body gyro−Ḃ=z，而 Ĉ−Cw不漂；N r=0、post-slew非零；C E≈z/2.3。`C:205`、`W:103`、`W:107`、`K:214` |
| ⑥ 大 Yaw 编码器零点 η 漂移 | 原生速度 follower 不以该角为世界误差；静止零平移下对 δ/f/V 无直接驱动，M/N/C应无上述规律。车体运动时可改变坐标变换，不能据此推断自转 | 原始大Yaw角−物理(Cw−B)漂，Ĉ/head残差不漂，r不随η直接变。`C:165`、`C:203`、`F/lib/robotics/big_yaw_executor.cpp:139`、`P:23` |
| ⑦ 仅 head gyro 偏置 g<0，quaternion 不漂 | 先物理左转，但 yaw 外环最终建立负误差抵消，角度有限；M/N/C无持续物理左漂、无长期bug。u持续有效 | Ĥ−Hw≈常数，gyro−Hẇ=g；稳态 e_yaw≈sign(g)(0.002+|g|/14)，而非 yaw 残差线性增长。`H:81`、`H:115`、`H:116`、`M:94` |
| ⑧ still/reference/capture 状态偏差：锁存令 Ṙ=Ĉ̇；目标捕获偏正ΔE→+KhΔE | 无传感器差分/持续扰动时，只是有限瞬态或阈值循环；捕获偏差不自动选固定左向。N也运行follower，异常重捕获可能产生动作，不能单独吻合；u可退出still | Ṙ≈carrier而非u、δ在0.0137附近释放，或capture_count/generation/ready先跳变；`A:351`、`A:398`、`G:572`、`W:53`、`W:74` |
| ⑨ 人机输入零位 u0>0（RC/鼠标残量） | M 的 head与big同向V≈u0，δ主要有限分配瞬态；N忽略手动、C固定扫描通常不叠同一u0；不能解释三模式共同相对漂移，但可造成可控加速表象 | raw u/slow 从起点非零，head/carrier/encoder残差均不漂；RC yaw死区约20 counts，普通±5不越界。`F/lib/robotics/command.cpp:71`、`F/include/robotics/command/manual_command_mapper.hpp:33`、`A:308` |

编码器假说的支持：q 是中心项唯一角度输入，直控不按 q 纠正世界角，NAV 门控确实切断中心项；它值得作为**可证伪的仿真对照**，不是已经确诊的根因（`G:520`、`G:539`、`H:117`）。
反对：q0=0.35、encoder_zero_ticks=5670 都是常量，读取链中未发现此处运行时零位积分；噪声/回差不是单向零漂。真要出现 ε ramp，需来自反馈计数、传感器/磁体或机械参考相对滑移等实物证据（`K:65`、`K:242`、`G:520`）。
最强反证是物理运动方向：若 Hw 保持、Cw向左，则 δp=Hw−Cw必向右。因此不能把“物理小Yaw不动”作为整个 active 闭环的持续假设。
“陀螺零漂只是表象、真正是编码器漂移”只有在所谓左漂来自 I14 等编码器读数、独立物理角未左漂时才成立；当前用户明确物理左漂时应优先 head 估计。
同理，单看 Ĉ 或 Ĥ 稳定不能说明无漂移：闭环可能已经用真实旋转抵消传感器估计漂移，必须比较真值/外部视觉。

## 5. 当前仿真为何只能得到有限漂移；真正需要补什么

| 现模型及源码证据 | 诊断与最小补项（只建议，未修改） |
|---|---|
| head RW/OU/常值 bias 加到 gyro，四元数来自 MuJoCo真值加安装/白噪声；`S/sim/hw_bridge.py:467`、`:490`、`:507` | 这些 gyro-only bias 不自动积分进 AHRS yaw，主要产生有限外环误差；不能把 RW 参数当成 yaw估计漂移率。做 gyro-only 对照，并用独立β状态模拟AHRS残差 |
| coherent head drift 已实现：β累计、左乘世界竖直四元数，同角速率投影进局部gyro；`S/sim/hw_bridge.py:492`、`:497`、`:499`、`:502`；配置 `S/sim/realism.py:83` | **不能再说“当前缺少一致头部漂移”**。它已有常值b，但没有 b(t)热过程/斜坡；常值小b被负反馈收敛，正b还会产生右漂，符合已测负角方向。具体运行是否启用/符号/scale，本任务未读取运行日志，不能断言 |
| 小Yaw反馈仅backlash+零均值noise→ticks，RPM独立来自真速度；`S/sim/hw_bridge.py:694`、`:702`、`:704`，`S/sim/realism.py:46` | 缺独立ε(t)/缓慢零点漂移。只在测量编码器角加ε，不改MuJoCo真q、不改q0；明确“位置零点偏移”时RPM可不含e，另做位置/速度一致性对照 |
| carrier/chassis raw gyro有启动bias及独立RW/OU；`S/sim/hw_bridge.py:133`、`:256`、`:807`、`:812` | **carrier并非不积分**：固件PlanarYaw已经积分减bias后raw z（`F/include/control/planar_yaw.hpp:78`）。启动常bias会被均值标定掉；缺的是独立、可控、标定完成后加入的有符号c/z/热变参数，当前body_imu共用配置但随机状态独立 |
| PlanarYaw启动≥1 s settling，静止norm gyro<0.05、acc近g，再≥1 s且≥800样本、方差≤0.01²；无在线bias适应；`F/include/control/planar_yaw.hpp:17`、`:44`、`:58`、`:64`、`:90` | c应定义成**校准后残差**；等待Ready再注入，勿在启动就加常数然后误以为无效。>20ms gap/时间回退/>35rad/s重启标定换generation；`F/include/control/planar_yaw.hpp:26`、`:29`、`:108`；应用另20ms鲜度/>35拒绝（`F/lib/robotics/imu_heading.cpp:39`） |
| 大Yaw有一次性zero_error、噪声/量化、摩擦与自写PI；`S/sim/hw_bridge.py:230`、`:354`、`:440` | 这些不提供单向小Yaw漂移源；η ramp只作反证。真实native动态未知可影响稳定性，但先隔离偏置，别用摩擦参数掩盖测量方向问题；实车下发native速度（`P:23`） |
| allocator/still/head-direct均在实际固件中；`G:553`、`G:657`、`A:372` | **无需在仿真另加“手动中心正反馈”**。额外直接给大Yaw加bug速度会绕过待诊断机制；优先在传感器测量层注入并同时输出真值/测量差 |

因此已有“60–120 s漂−0.013~−0.03后稳定、V<0.07”与常值小b/混合锁存完全相容；不能以没持续发散认定仿真错误。
小幅常偏、OU随机性、摩擦与量化不会必然选择同一左向。应先关随机项测有符号因果，再恢复随机性；不用反接方向制造另一种闭环。

仿真最小改动清单（后续执行者实施，≤5项）：
1. 沿现有 coherent head drift 扩展 b(t)=b0+α(t−t0) 或一阶热过程，积分β并同步投影gyro；保留现有常值档。
2. 小Yaw CAN位置编码前加独立ε(t)，保留物理q和RPM真值，参数支持±e、启动时刻、上限。
3. carrier/chassis分别加入标定后有符号残差c/z；保留固件原生PlanarYaw积分，不再在bridge重复积分carrier。
4. 用仿真侧记录物理/注入测量、模式/有效位及现有诊断的对齐数据；可读到才记录allocator内部量，缺失者明确标为不可观测，不改固件。
5. 新漂移参数加入配置的有符号白名单，状态按物理dt推进（现head按0.002 s），避免scale重复相乘；`S/sim/realism.py:113`、`S/sim/hw_bridge.py:497`。

## 6. 推荐单因素实验矩阵（未执行；留给不占端口时运行）

每行独立运行 M/N/C，各180 s；初始q=q0、底盘零平移/零自转、无视觉目标，head/pitch均有效。等PlanarYaw Ready且通道armed稳定≥5 s，t0才注入。
每次重启清bias/锁存历史；先无随机扰动、realism scale=1，只开本行因素，再对有效候选恢复相同seed的现实噪声。所有“放大档”是辨识档。
M先零杆；注入40 s后施加映射后u=+0.2/-0.2各3 s再回零，比较同状态下Δr/ΔV与u；用短脉冲避免长期改变δ。C保持固件+0.6扫描，不改巡航常数。
NAV明确无vision_active；另独立加一次有效视觉接管只用于验证门控，不能混入上述N判据。达到测量/物理软限位时记录停止归因，该段不再用线性公式拟合。

| 单因素 | 合理档 | 放大档 | 判据/主要量 |
|---|---|---|---|
| coherent head b | −0.001/−0.003/−0.01 rad/s；再做+号镜像 | −0.03/−0.1 | β̇=b；M/C左偏后有界、V−u≈−b；N δp斜率−b、V≈0。C最适合排除still干扰 |
| head热漂 α，初始b=−0.003 | α=−1e−5/−1e−4 rad/s²，|b|封顶0.03 | α=−1e−3，封顶0.1 | δp与V−u能否随−b同增；残差β二阶斜率对应α，改回常值应停止持续增速 |
| 小Yaw ε̇=e | +1e−4/+1e−3 rad/s（约0.13/1.30 tick/s） | +0.01/+0.03 | N测量漂而物理不漂；M/C正附加V但δp向右；δm−δp=e(t−t0)。负号镜像 |
| carrier校准后c | ±0.001/±0.003 rad/s | ±0.03 | Ĉ−Cw斜率c；N速度约−0.13c，可能低于检测阈值；M/C有限δp但不应形成永久左bug |
| chassis校准后z | ±0.001/±0.003 rad/s | ±0.02 | N速度约−z/1.15；C航向误差吸收z、V≈r；body raw z对物理Ḃ残差恒定 |
| 大Yaw编码器η̇（只改角） | ±1e−4 rad/s | ±0.01 | 零平移下r/V不应直接跟η增长；若出现，追查意外把encoder接入世界环或车体运动 |
| 仅head gyro g，姿态固定真值 | ±0.003 rad/s | ±0.03 | 先瞬态后有限e_yaw，β不增长；与coherent b结果应不同 |
| still/capture事件对照 | 中心初值δm=0/±0.010/±0.014；保持b=−0.003作单独基准对比 | 初始±0.03；另一次独立试验只造单次25ms carrier采样缺口 | 前者验证锁存阈值非持续偏置；后者必须伴generation/ready/capture变化。不要同时改bias和丢包 |
| 人机u0偏置 | RC原始+25/-25 counts，鼠标置零 | +60/-60 counts | 先从实际raw u确认越死区；slow/H目标先动，N/C无同样残差，δ主要瞬态 |

先扫 b=−0.001/−0.003/−0.01/−0.03 与 e=+0.0001/+0.001/+0.01；每档补反号。
若常值头漂已符合三模式但仅缺增速，再扫α，不先扩大所有噪声。若实车bug>0.1 rad/s，纯head drift模型要求相近量级|b|，需实车独立测量支持。
记录：物理q/δp、注入q/δm/ε、物理Hw/Cw/B与速度、注入quaternion yaw/gyro、β/γ/c/z、raw u、r和post-slew、gate/armed/age/generation、模式/source/vision_active。
诊断映射：云台I9/I10=R/Ĥ、I14=q测量、I16/I17=外置速度请求/参考、I18=编码器RPM速度、I19=电流、I27=carrier rate、I29=r（`G:944`、`G:949`、`G:963`）。
底盘I23/I24=carrier yaw/rate、I25=body gyro z、I26=r、I27/I28=捕获目标/E、I29=post-slew关节速度、I30/I31=大Yaw编码器、I38/I39=capture、I40=rate I（`C:310`、`C:316`、`C:322`、`C:333`）。
这些不是全部已在日志公开的allocator内部量；f可由δm按低通重建作估计，仍须注明非原生遥测。角度先unwrap、时间对齐，再用5–10 s窗口拟合低频斜率，避免相位延迟/量化误判。
通过条件应同时检查：左/CCW符号、δp/δm区别、三模式门控、V−u对f的关系、正负右杆响应；不以“能自转”作为复现成功。

## 7. 实车补测（≤5条，不改固件）

1. 同步俯视视频/机体标记与现有I14：独立测δp，比较δm−δp是否单调增；同时测Hw与Cw。物理左漂支持head，只有读数左漂支持encoder，不能仅用编码器自证。
2. 做无目标M→N→C低速分段，记录I9/I10/I14、两板r和gate/source。NAV必须确认Hold且vision_active=false，并给“不转”明确分辨率；否则微小carrier/chassis残差不能被排除（`G:539`、`W:107`）。
3. 用外部视觉世界角比较Ĥ−Hw、Ĉ−Cw的斜率，分冷机/热机复测；head估计负漂与bug同增最关键。稳住物理头部作短时静态记录时，也须用视频确认确实未转，不能把控制后的Ĥ稳定当无bias。
4. 物理底盘静止时对照I25与carrier I24、r=0及post-slew速度，检验V≈−(0.15c+z)/1.15；这可区分三IMU来源，避免把chassis feedforward误认为中心项。
5. 相近δ下做正负小右杆短脉冲，确认ΔV随u、回零后bug与f是否一致；同时查看I38/I39、generation/age和电流，排除捕获/失鲜度事件。若日志缺模式/真值，不为本任务加固件遥测，先补可见物理角和现有日志对齐。

本笔记深化 `S/analysis/firmware_notes.md:8`、`:52`、`:57`：明确encoder假说的物理方向反证，给出三模式、锁存、零请求重锚三种不同的闭环方程；没有把旧文的假设升级为实车结论。
