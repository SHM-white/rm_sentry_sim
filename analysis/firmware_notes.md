**C0：双 Yaw 固件闭环只读分析（2026-12-11）**

分析对象为 `/home/shm-white/skywalker_ws/skywalker_code` 当前源码；未核实实车烧录版本。仅新建本笔记，未改源码、未编译、未运行仿真或测试。现象排序是可证伪的机制假设，不能把源码注释中的历史实测描述当成此次实车证据。
下文 `*.cpp` 控制器文件均位于 `lib/robotics/`，`*_profile.hpp`、`calibration.hpp` 位于 `include/robotics/vehicle/`；应用入口写完整相对路径，其余特殊路径单独注明。所有行号对应本次读取的源码。

**判断先行**

- 现象 1 最值得先查：静止锁存时载体速率重新进入手动世界角目标积分，叠加两个 IMU 的差分漂移，先产生小 Yaw 偏角；随后回中环在真实驱动滞后、摩擦或执行路径切换下放大。纯常值 bias 加理想驱动通常只产生小漂移、有限稳态或慢周期，不能独自解释长时间越转越快。证据：`dual_yaw_motion_allocator.cpp:368`、`:372`、`:398`，`applications/sentry_gimbal/src/main.cpp:585`、`:598`。
- 现象 2 最值得先查：J4310 负载下原生速度环与回中环的动态耦合，再查静摩擦/间隙及状态切换。当前仿真自写 PI 不是实车驱动的已知等效模型；源码只下发速度，不提供该驱动内部增益。证据：`big_yaw_executor.cpp:139`、`:143`，`big_yaw_profile.hpp:23`。
- 两处题述须修正：RC yaw 有负号；PlanarYaw 标定不是 20 样本。另一个重要区别是 head 直控不把未限幅的 `qdot_req` 直接作为关节速度执行。证据：`command.cpp:71`，`include/control/planar_yaw.hpp:58`，`head_imu_vision_controller.cpp:100`、`:111`、`:115`。

**1．数据流、坐标与实际生效的两条闭环**

1. 设车体世界角为 B，大 Yaw 载体世界角为 C，头部世界角为 H，小 Yaw 编码器角为 q，中心 q0=0.35；δ=d(q−q0)，d=+1，因此 H=C+δ+固定安装角，大 Yaw 物理关节角为 C−B。大 Yaw 原生电机方向为 −1、ratio=1，执行器只转换一次。证据：`calibration.hpp:65`、`:153`、`:242`，`big_yaw_executor.cpp:139`；载体/头部 IMU 的不同安装对象见 `applications/sentry_gimbal/src/main.cpp:124`。
2. 手动 `Rate` 在零杆时仍存在，`u=−normalizeChannel(right_x,660,0.03)×3`；软重映射死区内精确为 0，非零区斜率为 3/(660×0.97)=0.004686 (rad/s)/count。±5 counts 不能穿过约 ±19.8 counts 死区，不能用普通中位抖动解释自转；键鼠合并时还要排除非零鼠标。证据：`command.cpp:21`、`:25`、`:71`、`:78`、`:91`，`include/robotics/command/manual_command_mapper.hpp:12`、`:18`、`:33`，`calibration.hpp:167`，`applications/sentry_gimbal/src/main.cpp:103`。
3. 云台入口先取载体 PlanarYaw 与 head IMU，再用 q、`ωH−ωC`、u 进入 allocator；大 Yaw 已 armed 且反馈/航向/关节有效才可参与分配。手动 head 直控还要求 head、yaw、pitch 同时有效。证据：`applications/sentry_gimbal/src/main.cpp:353`、`:380`、`:518`、`:545`、`:558`。
4. allocator 对主动头部意图和 δ 各用同一一阶低通 F(s)=1/(1+0.08s)，连续软死区后 `center_rate=k·DB(Fδ)`；小偏角 k=2，超过 |Fδ|=0.26 后局部斜率 7，回中限速 2.5。大 Yaw 的 goal=slow+center，计划满足 `ṙ=sloẇ+6(goal−r)`，另有限速/加速度；故未限幅时 **r=F·u+[6/(s+6)]·center**，不能把整个 slow 通道再串一个 1/6 s 低通。证据：`dual_yaw_motion_allocator.cpp:295`、`:305`、`:313`、`:330`，`manual_profile.hpp:195`、`:198`、`:208`、`:212`、`:215`、`:217`。
5. 小 Yaw 的世界角外环：手动世界角目标 Rh 积分可行世界参考速率，误差 eh=Rh−Hm；`w_cmd=clip(14·DB(eh,0.002)+Rḣ,±6)`，无误差积分、无外环 D。随后世界陀螺速度 PI 输出 GM6020 电流。它追头部世界目标，大 Yaw 转动引起的头部扰动由它补偿。证据：`applications/sentry_gimbal/src/main.cpp:585`、`:598`、`:610`、`:645`、`:657`，`head_imu_vision_controller.cpp:81`、`:84`，`manual_profile.hpp:94`。
6. 必须区分安全预算计算和实际速度内环：`qdot_req=d(w_cmd−ωC)` 只用于判断外向行程限幅；未限幅时 `w_safe=w_cmd`，输出请求 `d·w_safe`、测量 `d·ωH`。因此正常直控没有一个额外的 `−ωC` 速度指令积分器。触限时才由 `ωC+d·qdot_safe` 改写世界速度。证据：`head_imu_vision_controller.cpp:100`、`:102`、`:110`、`:115`、`:116`。
7. 直控确实绕过编码器位置 PID：`yaw_direct → updateExternalVelocity → control_motor_velocity_step`。外置速度 PI=1.2/1.5，积分限 ±0.6 A，电流限 ±3 A，测量滤波 4 ms，速度误差软死区 0.005 rad/s，参考斜坡 100 rad/s²；位置环 35/0.5/3.6、死区 0.004 rad 仅在编码器路径生效。证据：`gimbal_executor.cpp:105`，`gimbal_axis.cpp:394`，`lib/control/motor_control.cpp:508`、`:514`，`gimbal_profile.hpp:74`、`:82`、`:110`、`:114`、`:129`。
8. 大 Yaw 世界环的测量虽然变量叫 `head`/`gimbal_imu`，实际是云台板 BMI088 的载体 C，并非 CAN3 头部 H！发送端用 `heading.yaw/rate`；底盘 follower 积分 r 得目标 Rc，`vworld=r+2·ec`，`vjoint=vworld−ωB+0.15(vworld−ωC)+I`。这条环追载体世界计划，同时抵消车体转动。证据：`applications/sentry_gimbal/src/main.cpp:769`、`:771`，`applications/sentry_chassis/src/main.cpp:203`、`:205`、`:210`，`big_yaw_heading_follower.cpp:85`、`:102`、`:105`、`:107`、`:118`。
9. 两个世界环同时存在是为了把头部瞄准与载体低频转动分开，小 Yaw 吃残差，大 Yaw 腾行程；它们的世界参考并非同一传感器基准。大 Yaw `rate_ki=0`，其 I 从复位 0 出发不增长；航向目标积分、载体陀螺积分、手动目标积分都仍存在，但都不是“航向误差 I”。`center_rate` 自身是 P+低通，不是第二个世界保持积分器。证据：`big_yaw_heading_follower.cpp:29`、`:85`、`:108`，`calibration.hpp:214`，`include/control/planar_yaw.hpp:78`，`dual_yaw_motion_allocator.cpp:309`、`:314`。
10. 实际 native backend 已选中；底盘先作上述世界→关节转换，executor 再乘 ratio×direction、按电机轴 30 rad/s² 斜坡发浮点速度。`bigYawMotorConfig()` 的软件速度 PID/5 ms 滤波/0.02 死区不参与此路径，仿真不能拿它们冒充 DM 内环。证据：`motion_profile.hpp:10`、`:14`，`applications/sentry_chassis/src/main.cpp:191`、`:224`，`big_yaw_executor.cpp:117`、`:139`，`big_yaw_profile.hpp:23`，`calibration.hpp:218`。

**2．符号推导：回中是负反馈，静止所有权却存在耦合**

- 在未锁存、未限幅、头部世界保持理想的区间，取 δ>0：`center>0 → r>0 → C↑ → H↑ → eh↓ → w_cmd<0 → q↓ → δ↓`。瞬时补偿后 H 近似固定，直接有 δ̇=−Ċ，故回中为负反馈；d 同时作用于偏角和关节运动，正常时 d²=1。证据：`dual_yaw_motion_allocator.cpp:295`、`:314`、`:330`、`:368`，`head_imu_vision_controller.cpp:81`、`:82`、`:101`。
- 线性化定义 A=6/(s+6)，Bv 为“r→真实载体速度”的闭环传递，则回中开环 L=k·F·A·Bv/s。理想 Bv=1 时特征式为 `0.08s³+1.48s²+6s+6k=0`，Routh 条件 k<18.5；k=2、7 均稳定，绝非由代码符号必然形成正反馈。此式只是由上述代码推导的局部模型，不含死区/限幅/锁存。
- 理想模型 k=2 交越约 1.9 rad/s（0.30 Hz）、相位裕度约 64°；k=7 约 5 rad/s（0.80 Hz）、约 28°。高增益支路再加约 0.10 s 纯延迟即可耗完此理想裕度，低增益支路约需 0.6 s；真实驱动极点/共振会提前耗掉裕度，不能把这些数当实车临界延迟。增益来源：`manual_profile.hpp:195`、`:198`、`:212`、`:215`。
- “|L|>1”本身不是失稳判据，负反馈低频常常如此；需要在相位接近 −180°处幅值仍≥1，或符号/安装使负反馈变正。若大 Yaw 实际方向与标定相反，则 δ̇≈+kδ，或 head IMU 对载体转动符号错误使补偿扩大偏角，才是真正的正反馈；正常符号代码不能证明实车安装一定正确。证据：`calibration.hpp:65`、`:153`，`big_yaw_executor.cpp:139`，`head_imu_vision_controller.cpp:115`。
- **静止特殊路径**：latch 判定包含 intent/head/slow/center/big 的速率≤0.01、加速度≤0.05；锁存清零三套速率计划。`still_hold_joint_relative=true && big_available` 又令 joint_rate=0，但接着 `reference_rate=carrier+d·joint_rate=carrier`，手动直控把这个参考再次积分到 Rh。这只是规划关节速率为零，并没有在直控中切回编码器锁角。证据：`dual_yaw_motion_allocator.cpp:341`、`:351`、`:358`、`:372`、`:398`、`:424`，`manual_profile.hpp:240`，`applications/sentry_gimbal/src/main.cpp:585`、`:598`。
- 设载体测量 `ωCm=Ċ+bc`，头部姿态 `Hm=H+φh`；头部环能跟上且姿态/陀螺一致时，静止锁存给 `Ḣ≈Rḣ−φ̇h=Ċ+bc−φ̇h`，故 **δ̇≈bc−φ̇h**。真实 C 的转动在此会成为 Rh 的前馈；理想运动同向复制的增益约 1，差分 bias 被积分，死区/PI 使其成为混合系统。该耦合与未锁存时 δ̇≈−Ċ−φ̇h 有本质差异；依据同上，φ̇h 是待测量，不是固件提供的已知常数。
- 未锁存、远离限位时 `joint_rate=d(0−carrier)`，因此 `reference_rate=carrier+d·joint_rate=0`，正常直控 Rh 不再积载体偏置；若 head 失效回退编码器，此关节速率才真的积分成关节目标，出现 δ̇≈−(Ċ+bc)。`still_hold_joint_relative=false` 也不能保证直控按这一关节目标执行。证据：`dual_yaw_motion_allocator.cpp:368`、`:398`，`applications/sentry_gimbal/src/main.cpp:660`，`gimbal_axis.cpp:222`、`:268`。

**3．现象 1 的机制排序与独特特征**

**① 首查：静止参考速率泄入 + 两 IMU 差分漂移，触发“漂移—解锁回中—再锁存”。**
- 因果/符号：bc−φ̇h>0 时 δ 缓增，Fδ 穿过 0.0087 后 center 为正；但必须 center>0.01 才独立释放 latch，低增益区等效 |Fδ|≈0.0087+0.01/2=0.0137 rad。解锁后 Rḣ回到 0、C 正转令 δ 减小；随后重新锁存。反向 bias 全部反号。证据：`dual_yaw_motion_allocator.cpp:313`、`:346`、`:353`、`:372`、`:398`，`applications/sentry_gimbal/src/main.cpp:598`。
- 残差 0.001/0.003/0.01 rad/s 从中心到释放点约需 14/4.6/1.4 s（忽略滤波、内环死区），能解释“先慢漂、定住后暂缓、隔一段又发生”。PlanarYaw 无在线 bias 跟踪；温漂/随机游走会改变触发间隔，常值 bias 下往往只形成有限慢周期。证据：`include/control/planar_yaw.hpp:17`、`:64`、`:75`；阈值见上。
- 增长条件：锁存态的运动前馈近单位增益，若时序/估计比例误差与驱动超调令同向复制有效增益>1，会放大；更常见是它提供触发，再由②的闭环相位损失放大。仅有此 bias 泄漏，不能宣称会一直高速加速。小速度 PI 的积分也可能先克服静摩擦再突然走动，积分有界且有抗饱和。证据：`gimbal_profile.hpp:110`、`:114`，`lib/control/pid.c:137`、`:154`。
- signature：u 精确 0，静止期 Rḣ≈ωCm、δ̇≈bc−φ̇h；|Fδ|接近 0.0137 后 r 才离开精确零，Rḣ突然改为近零、δ 随 C 回中。q 与积分角的漂移先于大 Yaw 速度；改变 bias 符号应反转最初漂移方向。观察对应表达式见 `dual_yaw_motion_allocator.cpp:398`、`:415`、`:417`、`:424`。

**② 次查：回中与载体世界环在真实驱动下欠阻尼，或 head 稳定失效后成为持续追随。**
- 因果/增益：正常分支 δ→kFδ→A→Bv→Ċ→−δ；延迟、驱动带宽不足和头部世界保持滞后降低裕度，|δ|过 0.26 时局部 k 从 2 变 7，把原有误差更快转成大 Yaw 指令。摩擦/间隙造成 q 暂时不变，则 center 不能消除，Rc 继续积分；不是 center 内有 I。证据：`dual_yaw_motion_allocator.cpp:315`、`:330`，`big_yaw_heading_follower.cpp:85`、`:103`，`manual_profile.hpp:214`。
- 若 head 物理上随 C 走（静摩擦卡住、扭矩不足、直控失效/符号异常），δ 不回中，r 可保持非零；载体航向落后使 ec 积累，`r+2ec` 可继续上升，直到 ec 上限 π/2、输出上限/驱动能力。反向符号时 δ 与 C 同向增大是真正正反馈；仅卡住 δ 时趋向恒速，持续加速还需要航向跟随误差或 δ 继续增加。证据：`big_yaw_heading_follower.cpp:95`、`:99`、`:103`、`:118`，`head_imu_vision_controller.cpp:85`，`gimbal_profile.hpp:116`。
- 何时过临界：高增益支路约 0.8 Hz 的理想余量只有约 28°，真实速度响应极点、结构柔性、采样保持和几十毫秒有效滞后可以共同耗尽；2 ms 单独不是证据。外置速度 PI 的积分、摩擦滞回、饱和及包络切换提供非线性能量积累/释放；须记录实际驱动响应才能定量定性。证据：`big_yaw_executor.cpp:140`，`gimbal_profile.hpp:110`、`:130`，`dual_yaw_motion_allocator.cpp:245`。
- signature：center 与大 Yaw 指令先增长；Ċ相对 r 有明显滞后/超调；δ 应回落却仍增长，或 head 误差/电流饱和。越过 0.26 附近 r 对偏角斜率变陡；若 r 几乎恒定而 follower 输出继续增大，查 ec；若 δ 不增只速度残差震荡，优先查驱动。证据：`dual_yaw_motion_allocator.cpp:415`、`:417`，`applications/sentry_gimbal/src/main.cpp:944`、`:954`、`:967`，`applications/sentry_chassis/src/main.cpp:316`、`:319`、`:320`。

**③ 第三查：零请求捕获/死区重锚与鲜度门控的混合切换，尤其解释“最后自己停下”。**
- `|r|≤1e−4` 连续 100 ms 才 stop capture；初始 stop_captured=true，持续零请求不会每 100 ms 重捕获。非零请求令其 false；捕获 Rc=当前测量并清 I。在零请求且 |ec|≤0.008 时，每周期 Rc 重锚当前测量、ec=0，不必等 dwell。证据：`big_yaw_heading_follower.cpp:31`、`:72`、`:74`、`:82`、`:90`，`big_yaw_profile.hpp:101`、`:105`、`:109`。
- 连续速率过零通常不触发捕获：幅值 0.45 rad/s、0.5 Hz 时，落在 ±1e−4 的理想过零窗口约 0.14 ms，远小于 100 ms；allocator latch 或量化/丢帧造成零平台才可能改变时序。hold_deadband 只在零请求有效；它是带重锚的非线性，不是始终存在的线性死区。依据同上及 `dual_yaw_motion_allocator.cpp:358`。
- 零请求并不意味着零电机速度：hold 内仍有 `−ωB−0.15ωCm`；车体固定、理想原生速度环时 `Ċ≈−(bb+0.15bc)/1.15`。因此底盘 raw gyro bias bb 也可驱动低速转动，且其影响比 carrier 的 0.15 倍项大。不会自动导致加速度发散；hold 重锚可吸收慢漂，步进噪声跨 0.008 后才引出 P 修正。证据：`big_yaw_heading_follower.cpp:90`、`:105`、`:107`、`:118`，`applications/sentry_chassis/src/main.cpp:205`，`include/drivers/imu/bmi088_imu.hpp:17`。
- 鲜度/参考失效时，云台发零速 FollowCenter；底盘 follower 失败也把关节目标置零并复位 follower；局部遥测仅保持授权 100 ms，超时可能 Disabled。大 Yaw available 消失会清 big 计划并令 center_rate=0。由此先减速后停，恢复后捕获新目标。证据：`applications/sentry_gimbal/src/main.cpp:698`、`:705`、`:766`，`applications/sentry_chassis/src/main.cpp:212`、`:219`、`:228`，`dual_yaw_motion_allocator.cpp:319`、`:324`。
- 增益/触发条件：此机制本身不是持续正反馈；量化/样本保持让状态跨阈值，重播种跳变激励②的低阻尼模态，摩擦/内环积分可形成极限环。有效样本年龄超过 20/50 ms 会出现离散的门控变化，不能等同成普通延迟。signature：capture_count/reason、zero_generation、age、ready/armed 或事件位在减速前改变；若这些都平稳而 r 衰减，才支持正常回中收敛。证据：`imu_heading.cpp:39`，`big_yaw_heading_follower.cpp:43`、`:53`、`:78`，`applications/sentry_chassis/src/main.cpp:333`。

**补充候选：头部航向自身漂移、启动残差、RC 越死区。**
- head 姿态漂移 φ̇h 会让外环主动转 H 以保持 Hm：未锁存时 δ̇≈−φ̇h−Ċ，回中让 C 随 H 漂，最终速度通常约 −φ̇h；若随机游走/温漂使 |φ̇h|增长，速度才随之增长。head gyro bias 若姿态不漂，外环会以有限角度误差抵消，不宜把二者独立乱加。signature：实测 Hm 近静止而仿真真值 H 漂移，改变 head 漂移符号使整链反转。证据：`head_imu_vision_controller.cpp:81`、`:116`，`applications/sentry_gimbal/src/main.cpp:623`、`:625`。
- 当前 PlanarYaw 在上电 settling≥1 s 后，要求加速度模长近 g、gyro norm<0.05，至少 1 s 且≥800 样本、方差≤0.01²，再固定减均值并梯形积分；微动可能被当 bias，之后没有在线适应。>20 ms 采样缺口/时间回退/异常速率会重新标定并换 generation；不是 20 样本，那是另一个 ImuHeadingReference 的姿态置零。证据：`include/control/planar_yaw.hpp:44`、`:58`、`:60`、`:64`、`:78`、`:90`、`:108`，`imu_heading.cpp:136`。
- RC 必须超过约 20 counts 或有鼠标残量才产生 u；这更像有输入的持续转向。signature：raw u、Rḣ和 slow 从起点就非零，且锁定小 Yaw 也不能消除慢分量给大 Yaw 的请求；因此与“定住就暂缓”的符合度低。证据：`command.cpp:71`、`:91`，`dual_yaw_motion_allocator.cpp:308`、`:330`。

**手定小 Yaw、不可纠回和自行停止分别意味着什么**

- 必须说明“定住”的坐标：若固定 q 且把 |δ|保持在约 0.0137 内，就切断无输入时 δ→center→r 的触发环；释放后 bias 又慢慢积到门槛。若固定世界头部 H，δ̇=−Ċ反而帮助回中。**把 q 固定在已有较大偏角不会自动阻止大 Yaw**，会留下非零 center；因此手定试验支持小 Yaw 偏角是此类回中自转的必要中间量，不证明所有自转都必须由它引起。证据：`dual_yaw_motion_allocator.cpp:295`、`:319`、`:351`。
- 外置小 Yaw 速度 PI 在手阻期间仍可积累到 ±0.6 A；松手可能突破摩擦重新运动。估计充入时间约 0.6/(1.5·有效速度误差)，误差0.05 rad/s 时约8 s；它解释“能坚持一段时间/松手再动”，不代表 I 无上限。证据：`gimbal_profile.hpp:111`、`:114`，`lib/control/pid.c:137`、`:143`、`:154`。
- 手动 u 的持续上限 3，而 center 可到 2.5 且 follower 另加航向修正，小杆先被 center 抵消，且 slow 有滞后；因此小杆难纠回并非 RC 不被读取。但若大幅反向 u 也不能改变 Rḣ/r，须查模式、执行有效性与饱和，不能仅归因噪声。证据：`calibration.hpp:167`，`dual_yaw_motion_allocator.cpp:218`、`:330`，`big_yaw_heading_follower.cpp:103`。
- 行程制动通过外向安全速率预算限制小 Yaw，并在进入包络时重播种、清过期超前角；**不会无条件把 center_rate 清零**。big 最大4.5、center最大2.5、heading误差最大π/2等只保证有界，不保证最终停机。停机应在“δ回中+latch”“reference/鲜度门控”“驱动失能/故障”中用日志判别。证据：`dual_yaw_motion_allocator.cpp:19`、`:145`、`:374`、`:389`，`applications/sentry_gimbal/src/main.cpp:582`、`:647`，`big_yaw_executor.cpp:125`。

**4．现象 2 的前三机制**

**① 回中闭环与 J4310 原生速度响应叠加欠阻尼。**
- 小正弦 u 先形成头部世界意图；F 在0.5/1/2 Hz 的幅值约0.970/0.893/0.705，相位约−14°/−27°/−45°，因此0.5 Hz大部分意图交给大 Yaw，绝非只由小 Yaw 动。未限幅时 `r=F u+A k Fδ`，δ≈∫(u−Ċ)，所以大小轴残差积成偏角，再叠加 center；转向反转后 Fδ 尚未换号，会额外推动旧方向。证据：`dual_yaw_motion_allocator.cpp:308`、`:309`、`:330`、`:332`，`manual_profile.hpp:198`。
- 若基线 ±0.15 是映射后归一化，u峰值0.45；若是 right_x/660 的死区前值，峰值约0.371且过零有零平台，二者不可混用。理想仅F分配的相对角幅值约 u峰值·0.08/√(1+(ω·0.08)²)，0.5 Hz约0.035 rad，已足以越过回中/释放阈值，仍远小于高增益拐点。证据：`include/robotics/command/manual_command_mapper.hpp:33`，`command.cpp:25`，`manual_profile.hpp:208`、`:214`；数值为局部解析估算。
- 对 follower 单独作固定车体线性化，若原生速度响应为 Gv，反馈开环 `Lh=Gv·[0.15+2.3/s]`，Bv=`1.15Gv(s+2)/[s+Gv(0.15s+2.3)]`。理想 Gv=1 时请求跟随 Bv=1、内部误差衰减极点−2；不能从 heading_kp=2 推断必有0.5–2 Hz振荡。rate_kp=0.15 是速度负反馈，不是电机扭矩 D；测量延迟时也不能无限增加它。证据：`big_yaw_heading_follower.cpp:103`、`:105`、`:107`、`:118`，`calibration.hpp:214`。
- 在 Gv=1 的孤立 follower 模型，Lh 交越约2.33 rad/s、裕度约99°；它单独并不脆弱。加入 Gv 的低阻尼峰值、载体反馈延迟以及回中积分环才可能让0.5–2 Hz相位到−180°且|L|≥1；0.5/2 Hz 的10 ms纯延迟只贡献1.8°/7.2°。应辨识负载响应，不能断言1 ms驱动处理就足以起振。证据与模型同上、`big_yaw_executor.cpp:143`。
- signature：r 已很平滑，但 post-slew 关节请求→实测速度存在滞后和超调；center 与主意图同号时波峰增大，反向时拖尾。驱动本征振铃频率在不同输入频率下接近不变；纯线性受迫正弦只有相移，不应叫自激震荡。证据：`applications/sentry_chassis/src/main.cpp:316`、`:320`，`dual_yaw_motion_allocator.cpp:416`、`:417`。

**② 静摩擦/回差 + 真实速度内环积分与量化，造成小幅粘滑极限环。**
- 低速时力矩先积累、轴不动，越过静摩擦后跳动并过冲；反转先吃回差。内环积分和机械储能提供幅度依赖，死区/量化形成继电式往复；小幅反而更明显。GM6020 外置 PI 积分是源码已知项，J4310 内部是否/怎样积分则未知；不能引用 native 不生效的软件 ki=0.15 作实车证据。证据：`gimbal_profile.hpp:110`，`lib/control/pid.c:137`，`big_yaw_profile.hpp:23`。
- 12-bit速度反馈量化间隔约0.01465 rad/s，但 follower 用的是载体 IMU 速度；J4310反馈此处主要用于ready/armed及诊断，不是直接进入0.15项。只有驱动内部确有相同量化或下游用编码器速度闭环时，才能把该LSB注入内环，不能把传回数据的位宽等同内部控制分辨率。证据：`drivers/motor/dm/dm_protocol.cpp:262`、`:270`，`applications/sentry_chassis/src/main.cpp:203`，`big_yaw_executor.cpp:121`，`applications/sentry_gimbal/src/main.cpp:439`。
- signature：速度零平台、扭矩/电流爬升、突然脱粘，正反向速度—力矩回线或角度回差；幅值接近一个/几个LSB时反馈呈阶梯。停杆后外置PI残余、驱动储能缓慢释放，摩擦耗能后衰减；若长期不衰减则是极限环，不能只叫“滤波器没稳定”。依据：`gimbal_profile.hpp:114`、`:130`，`lib/control/motor_control.cpp:537`；机械/驱动积分须实测。

**③ 过零锁存、捕获与反馈新鲜度跳变反复激励低阻尼模态。**
- 正弦会经过中心，center可与slow抵消；只要r被锁成精确零或低速停顿≥100 ms，就可能重捕获Rc，改变后续航向修正。head/pitch一帧不满足资格还可能切换直控/编码器路径；重新有效又播种Rh、迁移PI状态，冲击可以小幅反复出现。证据：`dual_yaw_motion_allocator.cpp:351`、`:358`，`big_yaw_heading_follower.cpp:74`，`applications/sentry_gimbal/src/main.cpp:558`、`:572`、`:673`，`lib/control/motor_control.cpp:482`、`:498`。
- CAN 抖动、采样保持和丢帧使零平台/年龄过门槛，驱动斜坡形成额外滞后；这种切换不等于线性环增益>1，但周期重播种可持续泵入②/①的振荡。signature：每次波峰/零平台附近capture_count、路径有效位、generation或age出现跳变；单纯连续正弦短暂过零不应增加capture_count。证据：`big_yaw_heading_follower.cpp:72`、`:78`，`applications/sentry_chassis/src/main.cpp:333`，`big_yaw_executor.cpp:140`。
- “过一段时间才稳”：F 的4τ仅0.32 s，回中计划A的4τ约0.67 s，孤立航向误差1/2 s时间常数约2 s衰减；若拖尾数秒至几十秒，应优先查低阻尼、PI/粘滑或反复切换。rate_ki=0排除了固件大Yaw速率I慢消退解释，不能排除原生驱动及小Yaw PI。证据：`manual_profile.hpp:195`、`:198`，`calibration.hpp:213`、`:214`，`gimbal_profile.hpp:111`。

**5．敏感度与建议仿真量级（探索区间，不是实车实测值）**

| 因素/敏感度 | 当前代码/量化依据 | 建议的初始区间及影响 |
|---|---|---|
| 静止参考所有权：极高，现象1 | `manual_profile.hpp:240`；`dual_yaw_motion_allocator.cpp:372`、`:398` | 先精确复现true分支和direct路径；记录Rḣ而非仅joint_rate；不能用“锁角”文字替代实际代码 |
| 回中增益/门槛：极高，两现象 | `manual_profile.hpp:208`、`:212`、`:214`、`:215`、`:217` | 基准2/7，死区0.0087，拐点0.26，上限2.5；仿真单因素扫低增益1–2、高增益3–7、死区0.006–0.02，观察裕度和触发间隔 |
| slow/big track：高 | `manual_profile.hpp:195`、`:198` | 基准0.08 s、6 s⁻¹；仿真扫τ=0.04–0.16、track=3–8；提高τ减小快变交接但增加center相位滞后，不保证单调改善 |
| 航向P/速率P/I：高 | `calibration.hpp:213`、`:214` | 2/0.15/0；仿真对照heading=1–2、rateP=0.05–0.25，I维持0；对延迟测量提高rateP可能损失裕度 |
| hold/release/dwell：高，混合阈值 | `big_yaw_profile.hpp:105`、`:109`；`calibration.hpp:216` | 0.008 rad/1e−4 rad/s/0.1 s；仿真扫hold=0.004–0.016、dwell=0.05–0.2 s、release=1e−4–1e−3，只用于辨识切换 |
| 载体/头部/底盘差分bias：极高，现象1 | `include/control/planar_yaw.hpp:17`、`:64`、`:75`；`applications/sentry_chassis/src/main.cpp:205` | 各轴独立且一致地作用到姿态/速率；残差±0.001–0.01 rad/s，头部与载体交叉反号；raw底盘另扫至±0.02 |
| bias随机游走/温漂：高，起停时间 | 同上；这是代码不建模的传感器输入 | 每√s增量标准差1e−4–1e−3 rad/s，外加10–60 s有色漂移；设置物理界限如±0.02；强弱分档，勿当数据手册实测 |
| head外环/小Yaw内环：高 | `manual_profile.hpp:94`；`gimbal_profile.hpp:74`、`:82`、`:110`、`:129`、`:130` | head=14、死区0.002、max6；外PI=1.2/1.5，I±0.6 A，滤波4 ms/软死区0.005；回退位置35/0.5/3.6/0.004须分路径复现 |
| 原生速度动态：极高，现象2 | `big_yaw_executor.cpp:143`；`big_yaw_profile.hpp:23` | 优先辨识；探索一阶τv=0.02–0.15 s，或二阶fn=0.5–3 Hz、ζ=0.2–0.8，DC增益0.8–1.2；替代模型二选一，避免重复叠滞后 |
| native斜坡/饱和：中到高 | `calibration.hpp:218`；`manual_profile.hpp:189`、`:191`；`big_yaw_executor.cpp:140` | 电机轴30 rad/s²、关节±10；allocator±4.5/20；0.45 rad/s、2 Hz正弦加速度峰约5.65，正常未必触斜坡，饱和需用日志证明 |
| J4310回报量化：中；内部未知 | `big_yaw_profile.hpp:12`、`:13`；`drivers/motor/dm/dm_protocol.cpp:269`、`:270` | 速度60/4095=0.01465 rad/s/LSB，位置25/65535=0.0003815 rad；native速度命令为float32（同文件:197、:212），别把命令也强制12-bit |
| BMI088量化：中，累积漂移敏感 | `drivers/imu/bmi088_imu.cpp:103`；`imu_heading.cpp:43` | 若配置±2000°/s则16-bit≈1.065e−3 rad/s/LSB；校准均值后仍可有亚LSB平均残差；实际量程需核对硬件配置，非本分析已证实 |
| GM6020位置/速度量化：中 | `calibration.hpp:238`；`drivers/motor/dji/dji_protocol.cpp:30`、`:31` | 2π/8192=0.000767 rad/tick，1 rpm=0.10472 rad/s；直控速度用head gyro，不能把rpm台阶注入head测量；编码器仍影响center/限位 |
| CAN/任务/板间年龄：高，近临界时 | `gimbal_profile.hpp:21`；`calibration.hpp:163`；`applications/sentry_gimbal/src/main.cpp:750` | 实现1 ms/2 ms任务和2 ms板间发送保持；1 Mbps帧时0.1–0.2 ms、处理约1 ms作为题给起点；扫额外1–10 ms与1–5 ms抖动，再独立做20–60 ms突发缺口 |
| 鲜度门控/预测：高，离散切换 | `imu_heading.cpp:39`；`big_yaw_heading_follower.cpp:43`、`:50`；`big_yaw_profile.hpp:16` | 云台航向20 ms，转发航向50 ms；按真实source_age预测，不得丢帧仍刷新旧stamp；缺口>20 ms可触发Planar重新标定 |
| RC中位与保持：低（未越死区） | `include/communication/remote/dr16_decoder.hpp:9`；`command.cpp:71` | 题给11-bit、1024±5 counts、14 ms帧作为模型起点；另扫±15–30 counts辨识阈值；中位±5不能独自触发u |
| 静摩擦/回差/柔性：高，现象2 | 力矩/电流限见`big_yaw_profile.hpp:14`、`gimbal_profile.hpp:116`；机械参数源码无辨识值 | 大Yaw输出侧静摩擦0.1–1 N·m、动摩擦静摩擦的0.5–0.9、粘滞0.01–0.2 N·m·s/rad，间隙0.001–0.02 rad；须结合实际J、传动标定 |
| 滑移/倾斜/底盘反作用：次优先 | `applications/sentry_chassis/src/main.cpp:205`；`include/control/planar_yaw.hpp:75` | 先注入真实Ḃ扰动0.01–0.1 rad/s、地面倾斜1–5°；载体Planar只取z而head做Euler投影，倾斜/横滚耦合可造成速率不一致；不是凭空给bias |
| 中心/行程：高，坐标错误会压倒全部 | `calibration.hpp:237`、`:242`；`manual_profile.hpp:172`、`:175`、`:220`、`:250` | 编码器范围约0.0767–1.2809，q0=0.35，几何预算边界约0.1187–1.2389；margin0.03/tol0.012、刹车延迟0.012 s、释放比例0.8；若仿真小Yaw=0表示正前，须映射为q=0.35 |

BMI088 ±2000°/s 灵敏度由 [Bosch 官方数据手册](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) 的16.384 LSB/(°/s)换算；其余探索动态、摩擦、bias区间均为辨识起点，不是厂商保证值。CAN/RC时序量级沿用题给假设；真实调度/总线占用须采样确认。

**6．复现非理想因素的优先级（按模型增量，先单因素再组合）**

1. **三套IMU的独立漂移与一致性**：载体标定残差+温漂/随机游走、head姿态/陀螺一致漂移、底盘raw gyro bias；保留真实静止reference_rate分支。这是现象1最小触发候选。依据：`include/control/planar_yaw.hpp:17`，`dual_yaw_motion_allocator.cpp:398`，`applications/sentry_chassis/src/main.cpp:205`。
2. **J4310实际负载速度动态**：有限带宽/阻尼/内部积分（仅在辨识支持时）、斜坡和饱和；现有kp4/ki15、±10 N·m只能算仿真假设。依据：`big_yaw_profile.hpp:23`，`big_yaw_executor.cpp:139`。
3. **两Yaw机械静/动摩擦、回差与柔性**：尤其大Yaw反转粘滑，小Yaw被动跟随/松手脱粘；pitch齿隙不能替代yaw非理想。电流/力矩通道依据：`gimbal_profile.hpp:116`，`big_yaw_profile.hpp:14`。
4. **真实异步采样/总线保持、延迟抖动与突发丢帧**：分别作用于carrier、head、big反馈和world request；携带原stamp/age，落实20/50/100 ms门控及generation。依据：`imu_heading.cpp:39`，`big_yaw_heading_follower.cpp:43`，`applications/sentry_gimbal/src/main.cpp:698`。
5. **反馈量化与小幅输入离散化**：DM速度/位置、GM编码器、BMI088量程、RC14 ms保持；驱动内部量化与传输量化分开。RC±5 counts低于死区，轮胎滑移/地面倾斜在上述五项之后再加。依据：`drivers/motor/dm/dm_protocol.cpp:269`、`:270`，`calibration.hpp:238`，`include/robotics/command/manual_command_mapper.hpp:35`。

**7．不改固件的观测与判别方案（仅建议，未执行）**

- 仿真真值层同步记录 B/C/H、q、各自速度与力矩；测量层记录carrier原始z、减bias后速率/积分yaw/bias/generation，head quaternion yaw/gyro及stamp，底盘raw z。比较 `Hm−(Cm+d(q−q0))` 的低频斜率，诊断两个航向基准的差分漂移；倾斜时另比较Euler yaw rate与raw z。依据：`applications/sentry_gimbal/src/main.cpp:380`、`:522`，`include/control/planar_yaw.hpp:75`、`:82`。
- 控制层同时记录 raw right_x、u、模式/来源、manual_head_eligible、Rh/Rḣ/eh/w_cmd、外置PI误差/I/电流；allocator intent/head/slow/Fδ/center/r、still_latched、big_available、tracking/travel flags、joint_rate、reference_rate；follower Rc/ec/world_rate/I/zero timer/stop_captured/capture_count。不是这些量都已由实车公开输出；不能为了本只读任务往固件加遥测。依据：`dual_yaw_motion_allocator.cpp:407`至`:424`，`include/robotics/execution/big_yaw_heading_follower.hpp:95`，`lib/control/motor_control.cpp:539`。
- 比较三段大Yaw请求：云台发送r、底盘follower换算后关节请求、executor斜坡后电机/关节请求，再与真实速度、DM回报速度比较；加上age、armed/ready、reason、CAN错误及capture事件。若上游r平滑下游速度振铃，优先驱动；若r本身已往复，先查center及状态切换。依据：`applications/sentry_gimbal/src/main.cpp:767`，`applications/sentry_chassis/src/main.cpp:224`、`:316`、`:320`，`big_yaw_executor.cpp:139`。
- 现有诊断可用时：云台I9/I10=头部目标/实测世界yaw，I14=q，I16/I17=小Yaw速度请求/斜坡参考，I18=编码器速度，I19=电流，I27=carrier，I28=`ωH−d·q̇enc`，I29=发送r；底盘I23/I24=carrier yaw/rate、I25=body raw z、I26=r、I27/I28=Rc/ec、I29=post-slew、I38/I39=捕获计数/原因、I40=速率I。证据：`applications/sentry_gimbal/src/main.cpp:944`至`:967`，`applications/sentry_chassis/src/main.cpp:310`至`:335`。
- 不按旧注释把I23/I47当成两条yaw：当前云台I23是pitch速度请求，底盘I47保留为0。`yaw_mpc` 若是仿真信号名，要先映射到上述u/Rh/w_cmd/r等真实含义，不能凭名称认定有MPC；本链路是P/PI加分配器。证据：`applications/sentry_gimbal/src/main.cpp:959`，`applications/sentry_chassis/src/main.cpp:343`，`head_imu_vision_controller.cpp:82`。

| 只改变一个因素的建议 | 必须看到的signature；看不到如何排除 |
|---|---|
| 现象1：carrier残差0→±0.001/0.003/0.01，head漂移独立反号 | 锁存期Rḣ≈carrier、δ以差分bias斜率走、约0.0137附近释放；漂移时间随bias倒数变化。若Rḣ始终0，先查仿真是否实现了本源码路径 |
| head姿态漂移与仅gyro bias分开注入 | 一致姿态漂移使真实H/C跟随而Hm近定；仅gyro偏置、稳定姿态应出现有限角误差/PI平衡。若两者结果完全相同，检查传感器模型 |
| 只延迟载体或只降低native带宽，u为小幅正弦 | 速度相位滞后/共振峰随动态参数变化；center反馈在误差后补推。若换理想驱动仍有同样振荡，回到锁存/坐标映射 |
| 只加yaw静摩擦/回差，先保留无量化 | 力矩积累—脱粘—反转空程；无粘滑但仍固定频率振铃则偏向线性欠阻尼；停杆尾部与PI残余相关 |
| 只加输出回报量化，再单独加内部量化 | 仅回报量化应主要造成阶梯诊断，不应直接改变follower的IMU速度P；若大变，检查仿真错误地把DM速度接进0.15项 |
| 普通延迟与>20/50 ms突发缺口分开 | 普通延迟连续改变相位；缺口应伴age/valid/generation/capture突变，停机前出现gate/reason，恢复后目标重捕获 |
| 仿真里把q约束在中心/非中心两种位置，模拟手定 | 中心约束应抑制center触发；固定非中心应留下回中请求；解除后是否出现电流I释放可区分慢漂触发与积累脱粘 |
| 仿真单因素扫k、hold/dwell，不改固件 | k变小使模态频率/增长率变化支持回中环；只改hold/dwell改变capture时序支持混合切换；不能把两者一次修改后归因 |

以上signature的代码依据分别见第3节①/②/③、第4节及本节三层日志映射；所有试验是后续建议，本任务未执行。

**最建议先做的参数组**：保持全部固件常数，先精确复现静止锁存的 `reference_rate=carrier`，独立扫载体/头部差分漂移±0.001–0.01 rad/s；对现象2先辨识或扫native速度时间常数0.03–0.10 s、额外延迟2–10 ms、静摩擦0.1–0.5 N·m。先看Rḣ、δ、center、r、post-slew和真实速度的先后关系，再考虑只在仿真对照center低增益1–2/高增益3–7、heading1–2，rate_ki保持0；不把建议区间当成已验证的实车改参方案。
