# Ylamp V1.2 五轴机械臂（J1–J5）｜DM-MC-Board02

先读 [当前进度](process.md)，再按需查本页源码入口和某一天的历史。历史中的“当前”“进行中”和旧参数只适用于原记录，不能覆盖当前进度。

## 当前版本

- **最新实板 `2924B869`：J3 原生主动 Kp 8，Kd 0.5。** 上位机主动速度低速在准入层拒绝，零速、持姿、轨迹起止瞬时过零和本地 KEY 不触发新门禁。实机 J3 `+0.03 rad/s` 拒绝，无位置码变化；`±0.06 rad/s` 各匀速 4 s 完成并健康交回 `IDLE` 纯 G。全量离线验证、写入回读和单次按需 J3 恢复均已完成。[当前进度](process.md)、[实测复核](build/v12-j3-kp8-minspeed006-arm-20261210/test_j3_006_01/verification.json)。

- **历史基线 `48186496`（共享摩擦）**：其部署当时 UID／旧894F／1MiB备份／完整写后与不停核运行回读一致；15份证据独立复核通过。部署即时快照为 DEGRADED／fault1／fresh27／enabled27／submitted0／G无效、J3 count0，其它四台 state1；不是当前板端状态。[部署复核](build/v12-shared-friction-arm-20261207/deployment01/verification.json)、[记录](history/2026-12-08/process.md)。

- **五轴共享摩擦更新候选48186496，离线验证完成，未烧录**：.08参考幅值约[.712,.494,.135,.149,.132]Nm，J2锚定本次采样姿态并保留原受载关系，所有轴保留原速度形状。删除旧ACTIVE低速覆盖项，主动和原有拖动F消费者统一共享幅值；原助力启用轴／比例、J1主动/拖动平滑差异、纯G/KEY、Kp/Kd／G/M/C／预算不变。45/45主机、142/142 Python、30400条C/NumPy及旧新缩放对照、ARM／完整门禁／24组不变参数通过。全局使用局部估计不是全域标定通过；实际板端仍下方894FCDD6，本轮无硬件操作。[记录](history/2026-12-08/process.md)。

- **最新实板Kd版894FCDD6已完成J2/J4实测及复核，当前健康纯G，Kp没有增加**：仍J2 Kp30/Kd4.5、J4 Kp6/Kd.5，其余参数不变。两轴各22.5秒、±.02／±.08rad/s，最长同码ms J2 [488,696,22,26]／J4 [320,434,82,132]。较旧6D401CE5速度误差RMS均减小，但J2低档回程和J4高档回程平台更长、位置滞后未全面改善。J2起姿J3差+.612°，J4起姿较接近但仍单轮，不称严格因果AB。23185行源数据／同native／指标／SHA独立复核通过，末291301ms为IDLE／31/31/31／fault0／limited0／Gage0，J3 count142728，COM／Node退出；本任务没有恢复／ACK／使能／烧录／调参。刷后4510ms缺J3状态现为历史，不再等待一般修复或测试许可。[本轮核验](build/v12-j2-j4-kd-arm-20261207/test_j2_j4_01/verification.json)、[部署](build/v12-j2-j4-kd-arm-20261207/deployment01/result.json)、[记录](history/2026-12-07/process.md)。

- **当前实板6D401CE5，用户修复后J2/J4低速实测及复核完成，健康纯G**：仍J2 Kd＝3.5、主动原生MIT Kp/Kd、J1/J3/J5局部低速F候选，J2/J4摩擦及G／拖动／KEY不变。J2／J4各22.5秒，+.02／−.02／+.08／−.08rad/s最长同码分别[530,546,30,32]／[480,474,134,100]ms；J2高档本轮较好、低档仍约半秒平台，J4无明确整体改善。旧新J4/J5起姿差约10.5°/17°，非严格同姿态AB。23179条源回包／同native／统计／SHA复核通过，末2612505ms为IDLE／31/31/31／fault0／limited0／Gage0、五台state1，COM／Node退出；本轮没有恢复／ACK／刷写／调参或自动追加扫描。刷后4502ms未恢复状态为历史，不再等待J3修复。45/45主机、142/142 Python、C对照及ARM／门禁为新版部署前验证，预测预算仍不是驱动内部硬限矩。[本轮核验](build/v12-active-native-pd-arm-20261207/test_j2_j4_01/verification.json)、[部署回执](build/v12-active-native-pd-arm-20261207/deployment01/result.json)、[记录](history/2026-12-07/process.md)。

- **12-07最新：J2～J5低速首轮及J2重测全部完成，参数不变、健康交G。** 各次22.5秒、±.02／±.08rad/s、匀速6／6／2／2秒；共57941条选中轴源记录／465健康运动状态，原始／同核／独立统计及SHA核验通过。J2重测低档平台728／882ms（首轮776／710），长平台再次出现；J3起姿差1.2458°，不称严格全姿态重复。仍5E1C／J1主动.01及其它轴原.02，无新恢复／改参／刷写，测试工具17/17定向和141/141回归通过；无活动运动。[四轴结果](build/v12-other-joints-low-speed-20261206/results.json)、[J2重测](build/v12-other-joints-low-speed-20261206/j2_retest01/results.json)、[核验](build/v12-other-joints-low-speed-20261206/verification.json)、[记录](history/2026-12-07/process.md)。

- **12-06最新：5E1C新.01平滑的70.5秒复测完成，当前健康纯G。** 恢复入口实读已健康，未发送恢复或ACK；test01起姿范围拒绝无运动，用户明确重试后的test02完整执行并健康交G。±.02平台496／444ms、±.08为88／66ms，位置滞后减小但未见停顿改善；构型与旧轮不同，非严格AB。35524条原始／同核参考、独立统计和13份SHA通过。保留新参数，不自动回滚或继续加力；下方刷后缺J3与旧版测试均为历史。[结果](build/v12-j1-friction-smooth-arm-20261206/test02/results.json)、[复核](build/v12-j1-friction-smooth-arm-20261206/test02/audit.json)、[记录](history/2026-12-06/process.md)。

- **12-06：J1主动摩擦平滑试验版5E1C已烧录，复测因刷后缺J3暂停。** 仅J1主动参考用.01rad/s，手拖仍.02、其它轴／G／PD／预算不变；F(.02)约.677335N·m。45/45 C、139/139 Python、ARM／门禁、原25组参数／ABI及完整备份／镜像回读通过。当前最后状态DEGRADED／27/27/0／fault1／J3 count0／G无效，未恢复／ACK／启控或运动；下方Kd4测试是旧5CC5结果，不能冒称新平滑效果。[部署](build/v12-j1-friction-smooth-arm-20261206/deployment01/result.json)、[复核](build/v12-j1-friction-smooth-arm-20261206/deployment01/verification.json)、[记录](history/2026-12-06/process.md)。

- **12-06：J1 Kd＝4的70.5秒实测已完成，健康交纯G。** 保留5CC5／原参数，35521条原始反馈与同核参考／统计及SHA已复核，138/138 Python通过。±.02rad/s最长同码414／402ms，±.08为72／48ms；低速间歇跟随尚未解决。起姿与Kd3轮不同，不作严格因果AB，不自动再调参或运动。[测试结果](build/v12-j1-kd4-test-20261206/results.json)、[复核](build/v12-j1-kd4-test-20261206/audit.json)、[记录](history/2026-12-06/process.md)。

- **12-06：J3恢复代码离线收尾完成，未新烧录。** MCU沿用5CC5单请求／一次原ACK流程；电脑端已健康直返、恢复完成及部署最终确认统一要求真实J3反馈计数和五轴新鲜state1反馈，不只依据控制状态位。C/C++45/45、Python138/138通过，覆盖失败／取消后迟到反馈不延迟清错或重使能。本轮无硬件操作，不能替代今日实机验收，详见[记录](history/2026-12-06/process.md)。

- **12-02主机／纽约12-01：板端单请求J3恢复版5CC5已烧录，本次刷后完整恢复已实测通过。** [固件](build/v12-j3-recovery-arm-20261202/ylamp_v12_five_axis.bin)297956B，J1软件Kd仍4，25组原物理／控制参数逐项一致；45/45 C、136/136 Python及完整镜像门禁通过。显式op16能力245=`0x594C4A02`，scope3/field43/value`0x4A335253`请求一次；[FiveControl](Task/five_control.c)复用原中性MIT／必要时至多一次FC，确认本tick五轴真实G成功提交后至多调用一次原ACK。原500ms／静止／每boot一次条件不变；其它故障、超时、取消、断会话不重试或延迟清错。旧253／11仍只取数，普通上电／connect／status不自动使能或恢复。

  [部署入口](tools/deploy_j1_kd3.py)的`--recovery-firmware`保留UID／旧镜像／1MiB备份／完整写后与运行回读门禁，并核对公有ARM ABI与全部25组原参数；独占`post_flash_recovery.jsonl`防失败后重放。主机只发一次完整恢复请求、不另补ACK，接收窗口保留遥测，完成后另作200ms纯接收确认。**本次终态DRAG／31/31/31／fault0／limited0／Gage0，J3 count114／五台state1及新鲜反馈，未断电重启、未启动轨迹。** [部署回执](build/v12-j3-recovery-arm-20261202/deployment01/result.json)、[恢复结果](build/v12-j3-recovery-arm-20261202/deployment01/post_flash_recovery_result.json)。只证明本次已授权烧录后的单次恢复通过，普通断电上电和重复热重启未额外验收；之前电脑端补救失败保留在[日档](history/2026-12-02/process.md)，不再作为当前结果。退役旧环顾入口／预设不因这次授权重新部署或播放。

- **12-01 旧14秒环顾已从本地素材中撤回，不再作为默认动作。** 按用户要求将旧CSV及`lookaround_optimized.json`／`lookaround_imported_14s.json`移入回收站，可恢复；导出器不再生成该旧CSV，通用`save`必须显式指定`--preset`，不自动换成另一动作。两个冻结历史部署入口在该素材缺失时明确退出，历史证据／备份与通用轨迹功能保留。**未连接设备，板上先前误存的sequence5旧预设未删除或改写；“先不部署”继续有效。** 策略与CSV不是一一对应，见下方[对应关系](#交互策略与csv素材对应)及[当日日档](history/2026-12-01/process.md)。

- **12-01 最新纠正：随机待机版本未部署，停止后续写板。** 用户选择不改速度后，我误将14秒单动作（其本地预设现已撤回）保存为sequence5／141节点／FNV `31AA41C4`／slot0，而用户明确所指是今天的随机待机策略。整区／缓存回读一致只证明数据写入，不能称请求完成；无播放，16秒旧slot1与写前备份保留，未擅自回滚。最近实读健康IDLE／31/31/31／fault0，固件仍219D。网页才有随机环顾／张望、球／音乐／手势调度；当前板端没有。截图与本地HTML动作时长也有差异，先盘点和对齐版本，不再按同名CSV猜选。[当前进度](process.md)、[实际写入回执](build/v12-lookaround-import-20261201/result.json)、[策略核对](history/2026-12-01/process.md)。

- **12-01 已部署16秒单次小幅待机动作，未试播。** 分享包 `learned-idle-zero-reference.csv` 全481帧拟合为 [161节点预设](config/idle_learned_16s.json)，首尾平滑到静止，保持16秒与首尾位置，不新增零点；最大参考变化.590°，不是无损重放。外置Flash序号4／FNV `F0F20080`／slot1，128KiB备份及整区回读、MCU缓存逐字节核对通过；原14秒所在slot0保持不变。94项Python通过，固件仍219D、前后健康DRAG／31/31/31／fault0。当前姿态首帧CAD报告`part0/part1`相交，因此没有START、换姿态、恢复或使能，不能据保存成功直接在该姿态播放。[部署回执](build/v12-idle-motion-20261201/result.json)、[日档](history/2026-12-01/process.md)。

- **12-01 第一阶段重构完成，固件字节保持219D。** 优化器删除15个手写限额，改读原生C表；关节／模型角转换集中复用；默认USB隐藏旧双轴设置，旧CAN／USART1兼容保留。新38/38 C、90项Python、离线GUI、ARM／完整门禁通过，旧核113616个参考采样／1500份噪声回放完全一致。新BIN／ELF与原219D同SHA；追加烧录授权后普通SWD核UID／两次整应用回读亦逐字节相同，因此未重复擦写／复位或启动运动。[进度](process.md)、[日档](history/2026-12-01/process.md)及[只读核验回执](build/v12-angle-refactor-arm-20261201/live_verify_01/probe.log)。

- **11-30 01:15（UTC+08）停稳滤波版219D已部署。** BIN297388 B／SHA `219D6ACE3D965EDEAFEA43FEAC1FDB3E0CECC03A93DCFAB0B176F0791F6A5062`，仅完成判定对|v|做200ms低通，并检查候选一秒持位期间位置跨度≤.1°；原始控制反馈、原2°／.02rad/s／1000ms、轨迹及全局限额不改。38/38主机、86项相关Python、ARM／门禁，UID／旧F7／1MiB备份／完整写后及两次运行回读通过；141节点预设和旧槽逐字节保留。[部署回执](build/v12-csv-settle-arm-20261130/deployment_04/result.json)。随后用户反馈只有J1明显，约01:19只读实测已健康IDLE／31/31/31／fault0，保留的CSV记录DONE／confirmed，说明主时钟已完成；不是五轴实际跟随通过。原动作总摆幅65／1／1／10／3°，需播放期间目标／实际对照才能判断其余轴是否漏跟。本任务没有恢复／使能／播放，不认领外部操作；[当前进度](process.md)及[日档](history/2026-11-30/process.md)。

- **修正前F7紫灯不播放的历史原因：** F7已进入本地MOTION且五轴31/31/31、fault0；主动作未进PLAY，卡在复位后的SETTLE/HOLD。当时要求所有轴位置误差≤2°且瞬时速度≤.02rad/s连续1s，J3/J4/J5速度反馈跳动反复重置计时。80次／9.639s采样中位置基本稳定、速度数值落在协议量化格上；数据支持速度估计／量化抖动，但不是全时域零运动证明。该次仅诊断，已由顶部219D局部完成滤波修正；紫灯仍表示整个本地动作流程，不等同PLAY。[诊断记录](history/2026-11-30/process.md)。

- **2026-11-30 00:32（UTC+08）优化新版已烧录，配套新预设已保存并核验（历史）。** F7C83694…／296836 B，UID／旧5A68／1MiB备份／完整写后及两次不停核应用回读一致；[部署结果](build/v12-csv-reset-arm-20261129/deployment_03/result.json)。当时`lookaround_optimized.json`为141节点／完整14 s，sequence3／FNV `3503AA07`，128KiB整区及MCU缓存核对通过，旧8KiB字节未变；该本地素材现已按用户要求撤回，历史备份保留。流程：单终点有界复位→反馈合格固定目标持位1 s→完整动作；PC全段C3拟合／前视，执行只回放五次多项式，最多512节点，旧Ruckig仍32。38/38 C、80项Python、ARM／镜像门禁、有限CAD／名义预算通过；24组原参数不变。J1最大参考改动1.267°、其它≤.195°，不是无损重放或实际误差。**本次末次DEGRADED/fault1、fresh27/enabled27/submitted0，旧J3尚无新反馈，未自动取J3／ACK／启控／播放；不能称已健康可运动。** 真实跟随／手感尚未验收，见[当前进度](process.md)及[11-30日档](history/2026-11-30/process.md)。

- **Git：代码已本地提交，推送尚未成功。** 共同进度实现及验证记录主提交为`a1cb8f38460e7eaa8e3208135462324a70e20121`；本次GitHub连接超时/重置，未确认远端更新。网络恢复后须核远端再正常推送，不能将本地提交当成已上传；[当前进度](process.md)。build原始记录、固件和备份仍只在本地。

- **前版5A68共同进度版及W25Q64 v2预设（11-27历史，已由顶部F7替换）。** 2026-11-27主机20:49／纽约07:49完成烧录，290620 B，SHA `5A68FBC4CE969E2E6395FE0778BFF4F4825AE1DE161DBC92CDD3D1BCED114495`；UID、旧3830核验、1 MiB备份、完整写后与两次不停核运行回读通过。预设32点/3周期/14212ms、sequence2/FNV `C3B5FD64`，8 KiB整区读回和MCU缓存一致。首轮3周期之后，按用户新任务额外完成3种姿态、每种3周期及3次转姿；22:00／纽约09:00末协议4244455 ms健康DRAG/31/31/31/fault0/limited0，全部工具退出、无活动轨迹。三组正式周期最大角误差为.82°/1.44°/1.84°；统一`.02 rad/s`口径最长同编码平台162/94/128 ms，慢速转姿J2另有至540 ms平台，不能称所有姿态/全部运动完全不卡顿。前后整读仍5A68，原v2缓存及G/F/PD/PI/行程/预算不改，无刷写、恢复或启控。详见[当前进度](process.md)、[多姿态结果](build/v12-common-progress-arm-20261127/multi_pose_01/results.json)及[日档](history/2026-11-27/process.md)；[首轮记录](build/v12-common-progress-arm-20261127/effect_01/results.json)保留，旧3830不同构型/78s不作严格AB。

- **共同进度新版已部署并完成首轮3周期实测，用户实感“比昨天那组优化了非常多”。** 原始CSV统一`.02 rad/s`运动判据后，最长同编码平台从316/492/134/214/206降到56/54/52/66/64 ms，按轴累计≥100 ms平台323→0，四轴位置RMS下降47%～81%；J3 RMS略升而峰值下降，J5速度RMSE仍升高。以整体显著改善为主要工程结论，残余局部项不触发自动调参或重测；完整定义/差异见[日档](history/2026-11-27/process.md)。修改前基线为`1665de0da62ab5809450220dcf0395e679325034`；当前实现及部署、实测和对比记录纳入本次用户要求的Git上传，状态见[当前进度](process.md)。[解析核](Algorithm/common_progress.hpp)使用共同进度S过渡＋160ms解析连续平均，q/v/a同源且jerk连续；[新W25Q64模板](config/lookaround.json)为32个校验点＋显式规划参数、3周期/14212ms，五轴巡航绝对值约[.5222,.2089,.4178,.5222,.1880]rad/s，半幅[.5,.2,.4,.5,.18]rad。KEY与主动上传共用[Mode](Mode/five_trajectory.cpp)，以实际起点q/v衔接，不在途经点重新规划；本次为USB PROGRAM同核执行，不冒称实体KEY触发验收。保留旧Ruckig接口及原G/F/PD/行程/力矩/故障处理；不是任意弯路径全局优化或实机完全不卡顿证明。本次已显式保存并完整回读v2，旧v1槽保留，不依赖自动升级。下面旧版条目为阶段历史，不覆盖本条或process.md。

- **新增普通Move／Ruckig摩擦前馈候选7CCF，尚未烧录**：用户明确“那你加上摩擦前馈”后，公共主动反馈复用现有总F一次，参考速度定方向、零速/持姿F0，Speed不重复叠加；G/M/C、各模式增益、预算、KEY/手拖和退出不改。[候选](build/v12-active-friction-20261125/ylamp_v12_five_axis.bin)276588B/SHA `7CCFA50B329320ED7A5344DF7CBE4B6AB03E1A04136256A7C266B338712800DB`，35/35C、58项Python及ARM/主动F镜像门禁通过。[MuJoCo复现](build/v12-stutter-20261125/candidate01/report.json)9情景+2例1ms步长检查，以滑动F作干摩擦代理、同real01参考/生产软件PD，隔离G误差时J2/J3同编码平台268/236→10/8ms；代理不是实测静摩擦，不能宣称真机已解决。现板最后证实仍下面8A7D、接口断开后运行/供电未知，本轮无COM/SWD/刷写/恢复/运动；[对照图](build/v12-stutter-20261125/candidate01/comparison.png)及[日档](history/2026-11-25/process.md)。
- **当前8A7D已烧录、原J3/ACK各一次恢复并完成首轮Ruckig实测**：[结果](build/v12-ruckig-waypoints-20261125/real01/results.json)14状态/16.4s，含末保持至交G17.957s后回健康DRAG；非准备含保持RMS[1.296,.796,1.459,.931,.614]°、采样峰值[1.963,1.674,2.693,1.644,1.199]°、末误差[+1.345,+.411,−.697,+1.452,−.480]°，不作全程≤2°或手感验收。15828反馈/152状态无fault/limited，最后596548ms健康DRAG/31/31/31/J3count149314；之后COM36及ST-Link均无法打开/未枚举，硬件当前状态未知，不把断开当固件崩溃，也未取得测试后栈/独立SWD复读。不自动重刷/再次唤醒/播放/调参，见[进度](process.md)与[日档](history/2026-11-25/process.md)。
- **五轴Ruckig已接入并部署，拖拽/阻抗/主动仍独立**：[新规划模式](Mode/five_trajectory.cpp)使用本地Ruckig0.19.6、五轴同步、16组q/v/a通过状态、有限v/a/jerk，整段上传/预计算后500Hz直接采样；中间点不强制停下，启动捕获实测q/v（a未知置0）、末v/a0，实际段时长按2ms量化并回读。[固件](build/v12-ruckig-waypoints-20261125/ylamp_v12_five_axis.bin)276588B/SHA `8A7D6FE2E4D2E905AFC4245BFB7D1100BB786D52D38D77F143A44C3BEA90A63E`，35/35C、41项Python/ARM门禁及21组物理/增益/预算表核对通过；写前备份、写后及运行/运动前全镜像回读通过。主机append RTT1.861～2.038ms、commit1.811ms不是MCU WCET；同编码观测仍有停滞迹象，不因换库宣称卡顿消除/全局路径最优。G/F/M/C/软件力控/主动增益/KEY/拖拽/预算/原退出不改，普通Move/Ruckig仍未新增Speed专用F。
- **前版7243连续实测已归档，非本次8A7D结果**：[旧固件](build/v12-continuous-interpolation-20261125/ylamp_v12_five_axis.bin)179452B/SHA `7243F6993167462E0814CBB3D03676A2B17DC1C839E8FEA762BC71FD7FEC2412`，UID/旧7B32/1MiB备份/三次完整应用回读过。27节点一次装载/板端500Hz C2参考16.4s，含保持至交G17.938s后回DRAG；[实测](build/v12-continuous-interpolation-20261125/continuous_real01/results.json)末目标−实际[+1.607,+.083,−.652,+1.189,−.633]°、J3采样峰值2.734°，用户仍否定卡顿/灵活性；36/36C、38项相关Python、ARM80步/门禁及8201点插值核对不作手感验收。该历史boot最后546856ms健康DRAG及J3/ACK已用不覆盖当前新boot，原数据/源快照保留。
- **real03真机9段及独立统计复核归档，非顶部7B32效果**：[实测结果](build/v12-happy-motion-20261124/real03/results.json)非准备窗口最大|误差|J1～J5[2.569,2.002,2.512,3.923,1.204]°，末保持目标−实际均值[+2.569,+.083,−.702,+.257,−.832]°。23999反馈/163状态、9份真实MCU计划、56请求全ACK、无故障/限幅/坏帧/不完整；有27快照缺口，动作内最大源观测间隔32ms，不作连续峰值/无超调证明。独立参考/CSV重建差≤5.69e−14°，23:06那个D4DC boot运行后为健康DRAG、当次参数未改；不覆盖顶部7B32本boot的新恢复状态或证明新Kp效果。J4此前停点仍偏2.7～3.9°，不能用末态+.26°当全程合格。此次为含段间CAD等待的慢速分段实测，非连续5.2s预览精确复刻；原real03不可重放，旧[未启动失败](build/v12-happy-motion-20261124/real02/results.json)保留，见[日档](history/2026-11-24/process.md)。
- **D4DC冻结；MuJoCo第二版已按要求放大回应摆幅2倍**：[最新视频](build/v12-happy-preview-20261124/v2_amplitude2x_01/ylamp_happy_v2.mp4)只放大J2/J3/J5两次回应，首波参考增量4/6.4/5.4°；转向/抬头/停顿、5.2s时长、80/120ms身体跟随、起终姿不变，不重加首版被否定的左右往返。新窗口标注x2.0，R重播；2601物理采样无警告/越界/SDF接触/仿真夹限，156帧全解码，J5实测仿真首波增量比约2.000006。[工具](tools/preview_mujoco_happy.py)新增`--amplitude 2`（仅回应倍率，1为原v2），新目录输出、不覆盖旧版；[XML](build/v12-happy-preview-20261124/v2_amplitude2x_01/ylamp_happy_v2.xml)/状态须配套播放器，渲染是500Hz物理审计状态回放。仅参数化原生MIT PD+接受G+名义M*a+C预览，非MCU主动/KEY让步完整复刻，未验证真实非线性摩擦/时延/电流环/线束，未训练/未驱动真机；用户增加摆幅请求不当情绪表达验收。[D4DC](build/v12-history-zero-cross-20261124/ylamp_v12_five_axis.bin)及G/F/名义M/C/手感/范围/退出不改，新δJ留档未部署；该仿真轮未读/驱动硬件，后续实板状态以首条为准。详见[进度](process.md)与[日档](history/2026-11-24/process.md)。
- **烧录后旧boot历史归档，非顶部当前状态**：当时J4 raw−187.171895°按原启动合法分支回选为连续/存档+172.828115°（历史N0、raw→reference偏移+1圈），不是主机强改存档或机械圈数验收；READY|LOADED/seq57/writes1/errors0/saved31/restored27、1282ms提交，J3当时缺反馈。之后新boot五轴已正常，当前J4 raw/连续+170.975945°、offset0，本轮测试后history seq63/writes6/errors0。旧约350.71°分支变化也满足原150°条件，不能当新过零独立实测通过；旧seq55/56来源及掉电物理验证仍保留，见[日档](history/2026-11-24/process.md)。
- **F447阻抗阶段已工程接受并上传origin/main**：主体提交`5cfe0aed1dd466f9496c936c745388f8ac666621`归档30个代码/参数/测试/MuJoCo模型工具/记录文件，回执`60b50aabe2d145cee59b147d8ce8e59a0e548e56`亦推送；普通快进并ls-remote核验一致。35/35C、47/47Python和F447镜像门禁再过，不重复回正测试或虚构全域精度通过。build/原始数据/固件备份保留本地；新加速度任务的预检不自动提交推送，不改已接受手感，见[进度](process.md)与[日档](history/2026-11-24/process.md)。
- **前版F447让步版部署归档，参数由D4DC原样继承**：[旧固件](build/v12-impedance-yield-20261124/ylamp_v12_five_axis.bin)172228B/SHA `F4471B4FDE0ABD91151BF8B11FDDFACC278D0AB9DCF6E354873AC9A8B72A0C44`，当时UID/旧859D verify/1MiB备份/两份全回读均过，77048～77080ms三份健康IMPEDANCE/31/31/31/fault0/limited2，J2预计PD正常让步。该旧boot状态不覆盖顶部D4DC新测健康DRAG；用户已手测工程接受其手感，PD[1,1,.4,.3,.25]Nm及分轴Kd由新固件逐字节保留。原40例仿真/备份/诊断不改，不重复验收或自动恢复，见[日档](history/2026-11-24/process.md)。
- **前版859D部署/核验已归档，非当前镜像；明确烧录不再问托稳的约定保留**：[旧固件](build/v12-impedance-soft-20261124/ylamp_v12_five_axis.bin)172100B/SHA `859D78208BE90CEF2E8318E8851D535D8BEF1AA6A0974601F4057EE4D28F8B04`，当时35/35C、47/47Python及79步ARM/门禁、UID/旧6307 verify/1MiB备份及全回读通过，三份39868～39900ms为那个boot健康IMPEDANCE/31/31/31/fault0/limited0。该版只降Kp30%、Kd/总预算不改，后续用户仍硬反馈已由上条F447独立PD/分轴阻尼承接；旧记录不作当前状态/恢复许可/精度验收。
- **前版6307远程原生阻抗/静态核验已归档，非当前镜像**：[旧固件](build/v12-impedance-test-20261124/ylamp_v12_five_axis.bin)172108B/SHA `6307C01FCA08C3EDB7509CEBDECC404AB20A787292B7CB77F03A687C258AD70E`。当时UID/旧D366 verify/1MiB备份及全回读通过，那个boot原取J3/ACK各一次已用；35/35C、46/46Python、79步ARM/门禁、19原表保护通过。原v1为1s坡/2s停×4=12s、自动入口2°非KEY手动角度门槛；当前859D已继承v2且软化。30s/60s手托静态及TX非零增益、有限CAD预检、末584074ms健康DRAG均是旧记录，不作新镜像精度验收或当前模式，也不自动续跑旧±1°计划。详见[进度](process.md)和[11-24日档](history/2026-11-24/process.md)。
- **前版D366与其旧只读检测已归档，并非当前镜像**：[旧固件](build/v12-support-budget150-20261123/ylamp_v12_five_axis.bin)170476B/SHA `D36642ED087B191832D354C16C375F7420185A898A7473CB3C74E15FAD5BBAE7`。当时UID/旧ADFC verify/1MiB备份及回读通过、旧J3/ACK各一次后健康DRAG；859478ms六份只读DRAG/TX全零增益只表示旧boot未触发KEY。该版无远程入口的问题现由上条6307新增入口承接，不再要求现场KEY才能采集；原数据/SHA/恢复记录保留。其G[.6,4.5,2.7,1.2,.6]/KEY[1.5,4.5,2.7,1.2,.6]/拖拽[1,4.5,2.7,1.2,.6]Nm和Kp/Kd全由6307继承；旧“无远程接口/待重新烧录/必须KEY”不覆盖当前状态，见[11-23日档](history/2026-11-23/process.md)。
- **旧ADFC的fault32诊断已归档，不是当前6307状态**：[旧固件](build/v12-impedance-robust-20261123/ylamp_v12_five_axis.bin)170476B/SHA ADFC3BBF…889D，03普通SWD回读及三份fault32/31/31/31/limited0、impedance=false、TX增益0/仅G证据保留。KEY本无机械角度门槛，FIVE_RANGE为8、32为FIVE_LIMIT；当时G回落后故障仍锁存。随后只按用户要求放宽预算50%，不删除协议/故障退出；当前部署与原一次恢复见顶部，不能用旧fault32反映新boot，也不能宣称新预算已全姿态实测通过。详见[日档](history/2026-11-23/process.md)。
- **高阻尼仿真证据归档，本条为部署前离线阶段**：[稳健候选XML](simulation/ylamp_v12_impedance_robust_candidate.xml)45154B/SHA F01ED5…22B4、[508例压力报告](build/v12-mujoco-impedance-20261123/impedance_stress_01.json)1245231B/SHA9309E8…4E097。保持第一轮Kp，提高Kd，J1～J5设置为121.2/4.464、91.2/5、22.5/1.396、23.8/.606、23.8/.601；原仿真阶段未改G/F/PI/拖拽/几何/预算，后续固件部署见上条，原XML/report的simulation_only/deployed=false元数据不改。0/2/5/10ms力矩响应与0/4/8ms反馈均为显式假设；新姿态最差假设留出中，第一轮→本候选最大超调1.574→.109°，回稳.481→.605s、最坏末态误差.0601→.0876°略变差。508例包括480筛选/16留出/8全程SDF/4例1ms；全程SDF最多1接触，不是零碰撞。J5实际峰值2ms约.4054/1ms约.4174Nm，不把原.4预计预算冒充硬限矩或称峰值收敛。GUI43908已正确打开并暂停；[压力工具](tools/stress_mujoco_impedance.py)默认零滞后回归、--run有限计算且拒绝覆盖，数值源绑定旧b5d5配置供归档复核，不自动改写历史证据。裸XML只有候选PD/固定G，实时G/预测预算/假设响应需测试程序；不是实机稳定性结论、未证明解决腕部5°，来源/摘要重算和原参数保护通过，详见[日档](history/2026-11-23/process.md)。
- **第一轮仿真候选归档，现由上条高阻尼候选承接**：[候选XML](simulation/ylamp_v12_impedance_candidate.xml)45180B/SHA5560DC…85AA19、[518例计算](build/v12-mujoco-impedance-20261123/tuning_01.json)。只改候选KEY Kp/Kd，J1～J5为121.2/2.523、91.2/3.822、22.5/.789、23.8/.342、23.8/.340，原KEY预算/G/F/PI/拖拽/实机配置不变；基于10个有限候选的显式评分，不是全局最优或实机处方。两独立姿态/三情景，最坏末态误差2.626→.260°、超调1.366→.485°；12个全程SDF对照最多1接触且数值稳定，1ms复验通过。静摩擦阈值只是滑动F幅值的敏感性代理，软摩擦有爬行，未复现/解决实物腕部5°差值；候选实际峰值可略超预计预算，如J5 .4096Nm，不能当硬限矩。[工具](tools/tune_mujoco_impedance.py)默认自检、--run显式执行，--report/--candidate可另选输出且不覆盖；裸XML只含候选PD与固定G，实时G/降增益/量化及代理由测试程序提供。GUI31144已打开/暂停，最终参数保护/重算与来源审计通过，证据见[日档](history/2026-11-23/process.md)。
- **各刚体碰撞体已加入并完成验证**：[碰撞版XML](simulation/ylamp_v12_identified_collision.xml)44424B/SHA713ED1…4265A，本机4.0.1加载、6刚体/24原生SDF体、保存姿态接触0，范围内随机第9例J4/J5互撞产生非零接触反力。129姿态动力学一致性（最大差1.0214e−14Nm）和3秒烟测通过，GUI46648正确模型/蓝色碰撞体/PAUSE已核验。77主CAD跨体对含相邻连杆均检测，共159组件对与地面启用；70固定紧固件相邻装配接触过滤，不整对排除主刚体。16组配置/质量/质心/惯量与原基线相同，不覆盖旧XML；[工具](tools/export_mujoco_identified.py)用--collisions导出、--collisions --check --full复验。GUI按3看碰撞几何、选key0/Load key载保存姿态。SDF有限精度/搜索与软接触有已知薄壁漏检，不是连续CAD/实机防撞保证，详见[日档](history/2026-11-23/process.md)。
- **MuJoCo离线参数导出已完成**：[最终XML](simulation/ylamp_v12_identified.xml)37019B/SHA8A90F382…4096，本机4.0.1加载（5DOF/15输入/16组当前配置）、129姿态动力学一致性（最大差1.0214e−14Nm）和3秒数值烟测通过，simulate窗口PID42088/正确模型标题与机器人显示已核验并暂停。[导出/检查工具](tools/export_mujoco_identified.py)可用--check --full复验，复用原安装、不新增依赖、不覆盖旧XML。名义CAD/空载N² J-B/当前范围/KEY编码PD实际生效；完整G/F/PI/拖拽/预计预算仅custom数据、不自动执行，Simulation选key0/Load key可载保存姿态及固定当点G。惯量候选不采用，静摩擦/回差不伪造；XML依赖本机网格，非独立mesh包，详见[日档](history/2026-11-23/process.md)。本轮无实机操作、腕部调参或Git推送。
- **最新问题是J4/J5双向回正差近5°，不是摩擦RMSE验收的替代项**：b5d5只调J1，腕部仍Kp3/Kd.3，原生编码Kp约2.9304；保持仅G+PD，没有我方位置积分或专门静摩擦回正机制。以本轮约.13N·m滑动方向阻力量级估算，双侧死区跨度2×.13/2.9304≈5.08°，与用户现象量级一致，但不是静摩擦已测或双侧实验已复现，不能排除机械/目标中心等其它因素。新普通SWD完整回读仍b5d5，当前三快照为测试结束后的健康DRAG，不否定用户此前阻抗观察；未改参/输出，详见[诊断日档](history/2026-11-23/process.md)。
- **J4/J5摩擦重测已完成，不在采样**：.08/.16/.48rad/s正反两轮24辨识段及8入场/回位，32份原捕获全部正常end/健康交G/不停核精确计时，61095反馈/1051sample，结束1978094ms健康DRAG/31/31/31/fault0/limited0/全state1/年龄2ms。新[分析](build/v12-j1-native-impedance-tune-20261123/wrist_friction_retest_analysis_01.json)171/95滑动配对格，按速度/轮次等权RMSE J4 .01636/J5 .02222N·m，局部低于.05；J4最大.057超线，J5 .48每轮仅1格，不能称全点/全域充分验证。实扫raw约J4[165.315,194.385]°/J5[−69.297,−49.386]°，参数不变；采样/Node/探针退出，无追加运动，free_space=false/非原子标签保留。
- **J1原生阻抗调参b5d5已部署**：[当前固件](build/v12-j1-native-impedance-tune-20261123/ylamp_v12_five_axis.bin)170476字节/SHA `B5D59FF12904D8494A8525D1FBDB1ABD4FE92C76128C7ACCA64DB6C1DB9D0EBE`。用户新“托稳了请部署”后，UID/旧5221 verify/1MiB备份/写后及运行完整回读通过；J1 Kp20/Kd1/独立KEY预计预算1N·m、纯G仍.4，其余轴/G/F/速度PI/拖拽不变。前置34/34原生、42/42Python、79步ARM/门禁和18表保护通过，本轮增量/门禁再过。新boot原旧J3取数/ACK各一次成功，72115ms健康DRAG/31/31/31/fault0/limited0、五台state1/年龄1ms；尚未新版KEY捕获/实际持位精度验收，详见[日档](history/2026-11-23/process.md)。
- **双侧回正验证与腕部整定仍待后续任务**：用户当前先要求MuJoCo/XML，不因旧5°问题自动改参或补测；不再用摩擦重扫代替持位精度测试。后续需同一中心核保存目标/模式、左右稳定角与估矩/限幅，必要时区分驱动反馈角和外部输出角。当前未采到这组双侧实验，未给J4/J5加力或换保持策略；KEY仍新捕获raw位置、下一次回拖拽，USB退出契约不变，inactive旧anchor不当目标。b5d5实际持位精度未验收。
- **旧5221诊断已证实有阻抗但很软**：两次普通SWD核旧ELF/完整SHA，六次快照IMPEDANCE/fault0；首组limited0/31/31/31、五轴TX缓存增益非零。J1旧增益约4.884/.499，首读偏+2.907°、反馈−.267N·m，第二读偏−.831°、预测+.064/反馈+.0615N·m；两次间姿态有变，不作无外力自主回位/精度验收。该旧boot证据不能冒充b5d5新参数效果；原[5221镜像](build/v12-native-mit-impedance-20261123/ylamp_v12_five_axis.bin)、回读/诊断全部保留。
- **部署通过不等于实机持位精度通过**：b5d5的18组原参数/模型/CAN表逐字节同5221，原支持增益仅J1两值变，新KEY预算其余轴等于旧值。J1 KEY预计预算1N·m、Kp20/Kd1，不使用主动辨识4N·m；超预计余量时等比降增益、目标不动并置limited，量化/余量耗尽可能使增益为0，这不是驱动内部硬力矩限制。J4/J5手拖F比例仍0，保持仅G前馈，G/F/速度PI/范围/驱动永久参数/退出规则不改。
- **前一G/F阶段已结项并上传；仅J4/J5的F由新任务重开**：其余G/F工程接受与名义惯量不变，现有误差/覆盖限制及惯量候选未部署的事实保留，“阶段结束”不等于全域物理标定通过。结项功能提交b5080ba及回执400c9dc已推送origin/main并远端核验；本轮只读诊断/后续说明未自动新提交，build/原始数据/固件备份仍只在本地，详见[过程日志](history/2026-11-23/process.md)。
- 最新计算完成：inertia02的J1/J2三坡正反12腿原记录/603有效滑动样本不变，新增[位置—加速度分离计算](build/v12-friction-global-20261123/inertia_position_acceleration_01.json)。扣除线性位置偶项后，600ms整档留出追加惯量前→后RMSE J1 .053376→.054502、J2 .040237→.041186N·m；同姿态近速度差分仅10/11对，容差收紧后惯量估计明显变化，不支持部署。原[首轮分析](build/v12-friction-global-20261123/inertia_identification_02.json)及失败捕获保留，名义惯量/G/F/全部板端参数不改；本轮纯离线、无COM/SWD/新运动或健康查询，Python42/42及独立核解通过，详见[日档](history/2026-11-23/process.md)。12腿先前全部正常结束，20116反馈/347sample/12次健康G及DRAG交接，末1105797ms健康DRAG仅为上轮快照。
- 历史全局F候选02的[9EC6固件](build/v12-friction-global-20261123/ylamp_v12_five_axis.bin)曾实际部署，现由5221继承其全部G/F参数：169716字节/SHA `9EC65D69B5260BADF7FA526F367B3CA63E31646A17B8B87138BF5F27A0689514`，原UID/旧5D788 verify/1MiB备份/写后与不停核运行全回读通过，普通950kHz SWD/一次必要复位，无失败重刷。部署当时boot旧J3取数/ACK各一次后133484ms健康DRAG；后来已进入首批动态实试、失联退出和用户修复新启动，不能挪用旧boot恢复次数。原base/fast/high由新总F替换、不叠加，G/PI/手拖比例/预算不改；前置34/34主机、36/36Python/85000次C对照、ARM/门禁及15组保护有效，非新惯量或全域物理验收。
- **全局摩擦模型原始离线证据**：[friction_global_model_02.json](build/v12-default-drag-20261123/friction_global_model_02.json)，审计136原始文件/488单程、5655正反配对格，5149格进入滑动模型。逐轴全量回拟RMSE为`.03503/.02083/.00955/.01054/.01241`N·m，冻结第一轮模型的留出RMSE为`.03383/.02200/.00952/.00870/.01293`；不能混同全行程实机验收。J1部分工况仍>.05，J3新宽扫无合格配对、J4无第二轮新宽扫、J5本轮未扫；完整公式/源SHA/分工况残差及限制见模型和[当日日档](history/2026-11-23/process.md)。该离线阶段未操作硬件，现由上条9EC6部署承接；原JSON的deploy=false留作当时产物元数据，不伪改成物理全域通过。
- 本轮全角度扫描已结束而非仍在后台：J1/J2各两轮12主腿，J3/J4各首轮6主腿，共36主腿/274573反馈/4582sample；另10准备/回姿单腿。J5入场前原几何检查出现腕部part0/part1见证，原批次自动退出，未发J5辨识指令，不是电机故障。最后捕获3452152ms健康G/31/31/31/fault0/limited0，未新读板状态；后续本轮任务只有离线盘点/建模，不自动续扫、换圈或清错。见[当前进度](process.md)。
- 历史[正常默认G＋F拖拽5D788](build/v12-default-drag-20261123/ylamp_v12_five_axis.bin)曾完成部署：170556字节/SHA `5D788F4436092380F4B068C375C91C9CF37D4BC3772273E96017EF1C0DBD1B47`，UID/旧4F0E verify/1MiB备份/写后与运行全回读通过。首次擦除失败后保留现场、原停核状态降SWD至950kHz完成原应用范围写入，未整片擦除/额外复位，原失败日志保留。该boot旧J3/ACK各一次后87886ms健康DRAG，USB两次重连仍DRAG、cap0x594C4402；34/34原生、15/15Python、ARM/门禁和21组配置保护为当时结果。9EC6及当前5221延续该生命周期、替换总F，不能拿旧状态或旧摩擦误差冒充新模型验收，见[日档](history/2026-11-23/process.md)。
- 历史[J1/J2高速摩擦4F0E](build/v12-friction-high-tail-20261122/ylamp_v12_five_axis.bin)170236字节/SHA `4F0E4CA8E54A452475188E4917D80EFAA16A3B410F4D481D3ED8785BB1699F54`，曾完成J2 G四段/J1J2 F四段健康交G验证。其G/F/PI和J4 N0/行程−180°～350°原样沿用5D788，仅新默认模式/会话交接改变；旧1587548ms健康G为旧boot记录，不覆盖当前DRAG验收。原镜像、备份及27225反馈保留，见[日档](history/2026-11-23/process.md)。
- 此前独立运动复测沿用4F0E：J1/J2 .8rad/s F的7/6格RMSE **.018328/.014299N·m，均达标**；J2 G宽扫50格RMSE **.071219N·m**，数值超.05但用户已工程接受/冻结。5D788沿用相同G/F/PI，已按用户新许可开始上条全角度摩擦矩阵；不将旧局部误差或本轮尚未拟合的采样冒充全局验证，详见[日档](history/2026-11-23/process.md)。
- 用户验收目标为误差<.05N·m，沿用此前RMSE口径但不等于用户已指定峰值口径；不新增电机门控。本轮只重测J2 G与J1/J2高速F，其余轴按用户工程接受暂不重扫，不篡改原统计。此前G的J3/J5及旧高速F超标记录保留在日档，不拿“工程接受”冒充全局物理标定通过；当前实测结论以前两条为准。
- 最新用户收敛为“小误差保持在较小范围即可”：J3先保留2771作为阶段性调试基线，不因局部略差反复调参或要求每侧都优于旧版。已测全幅/局部配对RMSE约.062/.067N·m、绝对残差P95约.092/.090、最大约.099/.111；不是全局/瞬时上限，也不是新增限幅/停机阈值。原坏结果和后续验证缺口保留，当前不追加运动/刷写，详见[当前进度](process.md)。
- 最新2771版[J3双向验证](build/v12-j3-gravity-ls-20261122/j3_validation_sweep_01.jsonl)四段已完成/全部健康交G，54860反馈/910状态，实测raw[−66.303037,128.813871]°；后查1508414ms仍健康G/31/31/31/fault0/limited0，COM36释放，无活动扫描。[单姿态冻结公式分析](build/v12-j3-gravity-ls-20261122/j3_validation_analysis_01.json)204合格正反格：旧→新RMSE .083956→.061947N·m（改善26.2%），但软件负角侧.048464→.060112及同记录局部复扫.054613→.067135均变差，不能宣称两侧/全局验收。不改当前参数或继续加力；下面“正在采样/J5仍越界/未扫”为此前阶段，完整证据/限制见[进度](process.md)。
- J3完整旧G×1.082553[试验版2771](build/v12-j3-gravity-ls-20261122/ylamp_v12_five_axis.bin)已部署/全回读，159812字节/SHA `2771F2359DBEAB662FB27E19FE36083FDAC9515BEA3B8EE19DCEA422DF3CBA4F`；32/32主机+25/25Python+ARM/门禁通过，只有两个系数字段6字节与旧46E不同。原cold已一次成功且不重复；用户新“松手了”后[3秒静态记录](build/v12-j3-gravity-ls-20261122/gravity_released_baseline_01.jsonl)末656262ms健康GRAVITY/31/31/31/fault0/limited0/Gage1，J3计数149295、五台state1/年龄2ms，1316反馈/23状态/end正常/解析错误0。J5实读仍−79.898°，低于记录下限−79.657593°，未回原起点范围；尚未主动扫动/没有运动RPC拒绝。需手动向行程内挪约2°再松手读起点，之后J3双向验证，不改端点/盲发运动，不把单姿态静态记录当完整辨识。完整状态与备份SHA见[当前进度](process.md)。
- 新离线[摩擦辅助重力重算](build/v12-friction-budget2x-20261122/gravity_from_friction_02.json)已完成：91完整记录、440摩擦段+24历史重力段、2517组正反配对；MATLAB/Python数值及空间块区间交叉核验通过，但不等于绝对重力已标定。J3简单候选约`1.082553*当前G3`可优先受检；J2/J5跨记录不足，J4当前行程宽验证缺口保留，全部未部署。重力校验后的[全局摩擦第一版方案](history/2026-11-22/process.md#重力前馈校验后的全局摩擦补偿方案第一版未执行)覆盖J1～J5，主矩阵240单程、已有数据优先复用，尚未执行；本轮无刷写/运动。
- 历史五轴主动总预算×2版[46E固件](build/v12-friction-budget2x-20261122/ylamp_v12_five_axis.bin)159812字节/SHA `46E8625BFB41EEEF9E4C97AC318371AB77B80A251F2B374FFAE0A804BB2165EB`，该轮烧录/测试结束：原32段与精确计时`.8`补样10段均完成，J5`.6/.8`各两轮无故障退出；与A688完整18段共60段。旧boot末1162016ms健康G/31/31/31/fault0/limited0，五台state1/年龄2ms，COM36/探针退出，无活动采样。主动上限[4,10,3.6,1.6,.8]，纯G/PI/摩擦不变；仅五个预算字段内8字节与A688不同。最终[数值整合](build/v12-friction-budget2x-20261122/friction_integrated_080_02.json)链接380段，其中130拟合/10独立计时验证/240冻结基底；摩擦新候选仍未部署，当前2771状态见[进度](process.md)，以下均为历史记录。
- 历史[快档摩擦固件](build/v12-friction-fast-20261122/ylamp_v12_five_axis.bin)159812字节/SHA `A688A949BAACB9965B2D02AFF3316BF69002D09D06083FC900EDE6B524B5A405`曾在J5`.6`回程fault32暂停；18段完整双向记录用于最终整合，另有一成功首段/一中断回段的无end文件单独保留，不补造完成。按真实板端start回放约−.413N·m需求超过旧.4预算，不是已发送超限命令；用户随后明确预算×2，新46E已完成上面的部署/全部测试。旧[80段分析](build/v12-friction-map-20261122/friction_fast_validation_01.json)、镜像和备份保留，不将旧DEGRADED/等待恢复状态当当前，详见[日档](history/2026-11-22/process.md)。
- 整机控制对象为V1.2五轴，不是旧双轴或单电机台架。机械依据为 `../Ylamp-V1.2/装配体2.step`。
- 历史源码基线a01b475的CAN3移除和统一五轴/双Pitch已由592541f承接，本轮新增补偿、手拖、历史角度、工具/测试与日档按Git现有main保存；origin/main已配置，不再沿用“没有远端”。有限速度PI/真恒速平台沿用500Hz及既有退出，当前5221沿用9EC6的运动/模型配置，仅KEY保持改原生MIT。首轮J1–J5双向10段已全部实动完成；J1/J4速度仍明显波动，同tick命令分项流尚缺，不把目标速度或回报估矩当完整辨识标签。
- 历史固定摩擦版`build/v12-speed-friction-20261121/ylamp_v12_five_axis.bin`157236字节/SHA-256 `3133AC5CC93F354ED3DA658896238B78D319DD77765DDACB31EB553E580ED9D7`，当时UID/完整写后及运行回读通过。用户接受首组效果后，第二负载构型五轴三档正反30段也已完成；3133两组累计60段/178,350反馈/3,020sample，末2981295ms健康GRAVITY/31/31/31/fault0/limited0为旧boot事实；当前已升级2A75，不能把旧状态当当前。[部署及两构型记录](history/2026-11-22/process.md)。
- 用户顺序“先叠加→先验证→新姿态”已推进第二组：速度试验运动轴仍为`[.64,.54,.12,.12,.13]*tanh(v_ref/.02)`N·m，32/32+18/18+ARM/门禁和原11组配置不变。首组性能混合的限制保留，但用户明确接受并要求下一阶段，不以J1/J4复核冻结采样。第二组高速方向阻力矩约`.654/.514/.117/.131/.129`N·m，尚属单次/局部估计，不自动改系数或宣称全部240组合完成。
- 两组六工况的[局部摩擦映射](build/v12-speed-friction-20261121/friction_map_2pose_01.json)已由[离线工具](tools/five_friction_map.py)算出：10个物理文件/60段/407个正反匹配格，按整档速度留出，J1～J5 RMSE约`.0494/.0418/.0134/.0087/.0143`N·m。仅J2保留受载代理项，J3常量、其余速度项；500次/轴条件块重采样全部成功，不是新姿态或实机部署验证。局部计算无需先补采；推广仍需独立复测及更多受载构型，原板端前馈不变、不能将总映射重复追加。
- 历史用户“测完”：当时[编排工具](tools/five_friction_campaign.py)新增180段，补齐4构型×2轮×三档×正反×五轴240段；714208反馈/12080sample，末7407188ms为旧3133健康G。原[四构型拟合](build/v12-speed-friction-20261121/friction_map_4pose_2round_01.json)1586配对格，独立第二轮RMSE J1～J5约`.0409/.0455/.0122/.0109/.0154`N·m；J2姿态4中速缺合格配对，不等同全部标签通过。该式后来随2A75部署；新快档候选仍仅离线，旧原始文件/镜像均保留，详情见[日档](history/2026-11-22/process.md)。
- 原3DE3和三档正反两轮60段基准保留：179,229反馈/3,032sample、六个正常end；初步方向阻力矩J1～J5约.64/.54/.12/.12/.13N·m，J2仅一轮姿态匹配，尚非通用Fc/B；低速爬行/观测间隔及全部限制详见 [当前进度](process.md) 和11-21日档。
- 分轴版仅速度P/I表相对9704变化11字节，其它控制/G/预算不变；32/32、18/18、ARM/门禁通过。对首轮速度RMSE本次J1/J3/J4约降26%/42%/38%，J5基本不变；J2回程仍不稳定且实际姿态未严格一致，不称全轴已平滑。三轮原数据/旧镜像保留，见 [当前进度](process.md)。
- 本版控制200Hz→500Hz，保留五次目标曲线，新增100ms五次PD平滑入场，主动J3降为5/0.5、J4降为3/0.3；G/零点/行程/预算/手动阻抗不变。32/32主机、16/16五轴Python、ARM/门禁通过，WAIT节拍及纯G五路反馈均实测500Hz；不代表主动路径稳定性验收。旧44AF05C0…J4范围版保留原位，原始J4范围仍−180°～350°。
- 通信实现此前通过观测/USB/Pitch零点自测、C/Python统一帧对照及隐藏GUI验证；当时平滑控制另通过32项主机、16项五轴Python、ARM/门禁，并完成部署和J4/J5实测。纯G/参考/手动支撑配置与旧44AF版逐字节一致，主动增益/周期/入场参数已变，不能再称全部控制配置不变；软件与镜像回读不替代精度/消振验收。当前阶段收尾另实跑34/34原生、42/42五轴Python、ARM增量无待编译及9EC6结构门禁，Git远端与同步以上方最新状态为准。
- 上轮J2四段及J4振动退出为旧44AF版记录；新073F版J4/J5八段174679份反馈均健康，J4实际raw约−172.20°～343.34°、J5约−77.14°～−36.32°。无ACK/失败重试；J4端点仍差5.6～6.7°，共同区间高频角波动未下降，不能宣称柔滑/精准验收。那轮未调J1；手扶800帧仅为静态通信基线，Yummy暂缺测，历史数据不删除。
- 最新纯离线分析参考 [正反扫辨识文档](../arm_learning/projects/reBotArm_control_py/docs/gravity_calibration_rs_2026-07-17.md)，联合5记录、44227个有效点分离共享重力/方向速度项/记录偏置/名义动态与残差，完成块重采样和跨记录检验。J4方向项约0.15～0.19N·m而本次条件G仅毫牛·米量级；新G在最新J45整份留出未改善，J5明显变坏，不部署新系数。完整公式/区间/限制见 [当日日档](history/2026-11-21/process.md)；实板参数未改。

详细逻辑见 [完整源码说明HTML](../output/ylamp-code-logic-20261120.html)：21节，含启动、控制周期、坐标/公式、旧J3、通信、故障与采样辨识的源码定位。

## 文件职责

| 位置 | 内容及维护边界 |
|---|---|
| [App/](App/) | 应用入口、RTOS、串口DMA及异常处理 |
| [BSP/](BSP/) | CAN、USB、UART、KEY、电源及OSPI2等板级接口 |
| [Device/](Device/) | 电机协议、BMI088、YummyIMU及遥测设备层 |
| [Model/](Model/) | 五轴几何、工作区及名义动力学 |
| [Mode/](Mode/) | 五轴轨迹、重力/阻抗支撑及独立手动拖动模式 |
| [Task/](Task/) | 单轮运行编排、五轴控制、发送、位置存档、标定与 USB |
| [Algorithm/](Algorithm/) | 项目既有算法；不能将旧双轴公式直接当五轴结果 |
| [config/](config/) | 电机映射、软件零点、CAD偏置、行程及补偿配置 |
| [tests/](tests/) | HAL替身行为测试及离线数值回归 |
| [tools/](tools/) | 上位机、离线辨识、图形/几何复核和镜像门禁 |
| [cmake/](cmake/) / [CMakeLists.txt](CMakeLists.txt) | 原生主机及GNU ARM构建 |
| [simulation/](simulation/) | 可复用的 MuJoCo 模型；仿真运行产物仍在 `build/` |
| [history/](history/) | 原文按日归档，及保留的 `mit_20261107/` 早期材料 |
| `build/` | 构建、实测、拟合、烧前备份混合存储；不能整体当缓存清理 |
| [../output/](../output/) | 独立交付、离线截图和导出文件，不作为固件构建目录 |

整机机械基准为 [Ylamp-V1.2/](../Ylamp-V1.2/)，[V1.1/](../Ylamp-V1.1/) 仅作旧版参考；[URDF 包](<../Ylamp-URDF-package(1)/>)与 [PCB/](../PCB/) 各自保留。孤立的[切片元数据](../output/slicer-result.json)不参与固件构建或实测；旧 [F405 CMake 配置产物](build/f405-board-test-20261115/)仅留存，不作为可续用的构建目录。

### 运行任务

[App/rtos.c](App/rtos.c) 只创建一个应用线程 `YlampControl`，每 1 ms 调用
[control_step.c](Task/control_step.c) 中的 `Ylamp_ControlStep()`；五轴控制按自己的 2 ms 门控运行。
另有 FreeRTOS 内核自动创建的空闲线程，没有独立的 IMU、存档或 USB 线程。

| `Task/` 模块 | 职责 |
| --- | --- |
| [control_step.c](Task/control_step.c) | 一轮内依次处理五轴、按键、两路 IMU、标定、USB 和必要的指示灯更新。 |
| [five_control.c](Task/five_control.c) / [five_mit_send.c](Task/five_mit_send.c) | 管理反馈、模式、故障和五轴输出；发送模块负责提交主动运动命令。 |
| [five_history.c](Task/five_history.c) | 维护连续角和圈号，在五轴输出后推进位置存档。 |
| [joint_calibration.c](Task/joint_calibration.c) | 标定观测、IMU 采集开关和标记。 |
| [motor_usb.c](Task/motor_usb.c) / [motor_telemetry.c](Task/motor_telemetry.c) | USB 命令、回复及观测；后者仅保留当前协议使用的 CRC。 |

### 五轴控制模式

| 可选模式 | 状态 | 实现职责 |
| --- | --- | --- |
| 纯重力支撑 | `IDLE` | [five_support.c](Mode/five_support.c) 只输出重力补偿力矩；不保持位置，不叠加拖动助力或阻尼。 |
| 手动拖动 | `DRAG` | [five_drag.c](Mode/five_drag.c) 在重力支撑上加入 J1/J2 拖动助力和阻尼。 |
| 阻抗保持 | `IMPEDANCE` | [five_support.c](Mode/five_support.c) 保持进入时的姿态；阻抗测试是其子流程。 |
| 主动运动 | `MOTION` → `POSITION` | [five_mit.c](Mode/five_mit.c) 算控制输出，[five_trajectory.cpp](Mode/five_trajectory.cpp) 处理 Ruckig 多点轨迹。普通 Move、单轴 Speed 和多点轨迹共用主动运动生命周期；`POSITION` 表示轨迹时间结束后继续保持终点，不是独立模式或到位证明。 |

[FiveControl](Task/five_control.c) 统一处理模式切换、反馈检查和输出提交。`WAIT` 是等待状态；故障时维持 `DEGRADED`，撤销主动输出，只按原故障策略保留可提交的重力支撑。显式 `ACK` 通过原检查后才回 `DRAG`。

板载 RGB 每 500 ms 显示当前状态：蓝＝等待，绿＝纯重力，青＝手动拖动，黄＝阻抗，白＝普通主动运动，橙＝轨迹结束后保持端点，红＝故障（优先显示）。KEY本地流程进入MOTION即紫色，包括复位、停稳等待、一秒持位及主动作PLAY，不能仅凭紫色判断主动作已开始；只准备轨迹或检查拒绝时不亮紫色。正常结束或健康期间取消后回到纯重力绿灯。

### W25Q64 动作预设

最近核实的板端预设仍为误存的旧14秒动作，sequence5／141节点；删除本地文件不会删除板端数据。其本地源CSV和两个生成预设已移入回收站，通用工具不再有默认动作，`save`必须显式传`--preset`。`deploy_optimized_lookaround.py`／`deploy_csv_settle.py`仅保留冻结历史配方与离线辅助函数，缺少已撤回的旧输入时在任何硬件访问前退出，不能把其它动作改名套用。[idle_learned_16s.json](config/idle_learned_16s.json) 的sequence4／161节点／16 s数据仍保留在另一槽，但也不代表随机策略已接入。[优化工具](tools/optimize_lookaround.py)与CSV执行核继续保留；旧[lookaround.json](config/lookaround.json)是不同的32点共同进度兼容预设，不是此次删除的65／1／1／10／3°动作。

KEY与USB共用`FiveTrajectory`和唯一`FiveControl`输出。新kind2先用整条连续包络求最近可行首姿态，每轴固定平移包含首点／所有中间点／末点；不改行程或零点、不裁剪。复位只有一个终点，Ruckig各轴独立有界制动／先到保持，不编排多点复位。219D起只在完成判定中对速度幅值做200ms一阶低通，初值取实际|v|而非0；反馈位置误差≤2°且低通幅值≤.02rad/s时固定目标连续持位1000ms，候选持位内逐轴位置min/max跨度还须≤.1°，期间不满足则重新计时。正负速度不相消，控制环仍使用原始反馈；无新故障／超时或重规划。之后所选动作时钟才开始（最近保存的是14 s，另一保留动作16 s）。原G/F/M/C、增益／预算／KEY取消／USB本地所有权／失效出口不变。主动作固定时间，不沿用旧Ruckig“段时长下限”的伸时语义；原kind0/1仍保留原行为。参考停稳不是独立机械零速度证明。

CSV导入识别完整五轴`J*_position_deg`或`J*_position_offset_deg`列，单位仍为度；两组同时完整或缺失时拒绝，不新增全局动作零参考。默认要求源首尾速度为0；截取的移动端点只有显式`generate-csv --fit-rest-endpoints`才拟合到静止，并在JSON中保留源端点导数／拟合策略／误差。16 s待机使用此选项，最大参考变化.590°；这是对源轨迹的平滑修改，不是把源速度标签改成0。保存并不证明当前姿态能播放：12-01实读姿态CAD首帧已有相交见证，本轮没有实机试播。

[LookaroundStore](Task/lookaround_store.c)使用`0x7c0000～0x7dffff`两个64KiB新槽，最多512节点；旧`0x7fa000～0x7fbfff`双4KiB槽仅加载／回退、不擦写，位置历史`0x7fc000～0x7fdfff`不动。旧v1/v2继续只允许32点；新v3为128B头＋44B kind2计划＋64B/节点。CRC／坐标签名／序号／FNV及60处提交标记保留：完整正文回读后才提交，再整读确认，重启选最新有效槽，陌生非空槽不格式化。AXI执行区静态有界；扩大节点不扩大旧Ruckig32条缓存，无heap／新增线程或另一条CAN输出。

工具 [lookaround_preset.py](tools/lookaround_preset.py) 的 `save` 仅上传与保存，绝不启动运动；必须提供全分区烧前备份及完整读回的新路径：

```text
python tools/lookaround_preset.py status --port COM36
python tools/lookaround_preset.py generate-csv --csv "../Ylamp-分享包/learned-idle-zero-reference.csv" --output build/.../idle_candidate.json --fit-rest-endpoints
python tools/lookaround_preset.py save --port COM36 --preset config/idle_learned_16s.json --backup build/.../preset_before_128KiB.bin --readback build/.../preset_after_128KiB.bin
```

原USB会话／CRC／序号／500ms时效保留；当前存储能力field246=`0x594c5003`，运动field247=`0x594c4204`。新`0x25/0x26`为u16点数／索引的PROGRAM/POINT，SAVE仍`0x1e`；独立preset_id，绝不调用START。`0x1f`只读状态，`0x20`读128KiB新分区，offset bit31仅选择旧8KiB只读备份，不开放任意Flash地址。保存ACK丢失仅查询、不重放。40B状态flags bits8–9/10–11/12–13分别补充staged/expected/loaded_count高2位；低8位原标志不变。J3旧MIT取数／启控／ACK不因保存命令而发生。

`five_control.py --port COM36 idle` 选择 `IDLE`，对应原 op16 field7，状态编码 `1` 不变；旧记录的 `GRAVITY` 是同一输出。该命令可以取消当前动作或保持，不会使能、失能或清错。旧双轴模式与临时 J3 反向试验已移除；单次旧 J3 反馈获取未改。

### 交互策略与CSV素材对应

策略描述“何时选择／如何响应”，CSV只提供固定动作；当前文件不能按行一一配对，也没有完整随机策略已接板。

| 交互策略 | 现有CSV关联 | 尚缺或不能推断的部分 |
| --- | --- | --- |
| 无球随机待机 | `idle-lookaround-trial-zero-reference.csv`、`learned-idle-zero-reference.csv`均属待机类候选 | 两份不是已标注的58%环顾／42%小动作成对分支；不能擅自各配一个概率。旧14秒环顾已淘汰，不能补位。 |
| 有球自主反应 | 无独立对应CSV | 球状态输入、四分支选择、避免重复与调度；网页虚拟球不等于实体检测。 |
| 球互动 | 无独立对应CSV | 看球／接近／推球／庆祝／收回动作及球位置／接触反馈。 |
| 音乐舞动 | `learned-music-zero-reference.csv`与`learned-music-upright-calibrated.csv` | 同一音乐记录的相对／直立坐标及J4幅度版本，不是两种舞风，也不足以对应三档或实时节拍。 |
| 表情动作 | 没有独立标注的好奇／开心／点头CSV | 待机里有小幅动作不等于已拆出三个可选手势；切片需明确边界。 |
| 人工控制 | 不绑定某份固定CSV | 由关节／保存姿态／时间轴及暂停恢复接口产生目标。 |

## 五轴公式与坐标

权威参数为 [joint_references.def](config/joint_references.def)、[five_coordinates.h](config/five_coordinates.h)、[five_mit.c](config/five_mit.c)。原始反馈不归零；沿用 [five_history.c](Task/five_history.c)连续参考：`q_reference = phase_[0,2π) + 2π*N`，raw保留用于诊断，零点/CAD不变，原生MIT目标直接用驱动raw而非连续参考。历史5221阶段J4按用户“不减1圈”取N0，raw/连续及存档均+181.860699°，不是永久锁圈；当时J2 raw约−219.389°到连续+140.611°须加360°，这个raw映射整数+1不能混作历史N2（仍0）。后续F447的seq56负存档与候选部署状态以前述顶部/当前进度为准，不沿用该旧快照。启动历史恢复后按合法范围重选的通用优先级问题本轮未改，不能宣称任何存档分支都会无条件保留；运行中不把真实越界折回窗口。

```text
theta_i = raw_reference_rad[i] - zero_rad[i]
qCAD_i  = theta_i + CAD_offset_deg[i] * pi / 180
G2      = G_CAD2(qCAD) + [Yg(qCAD) * delta]_J2
G3      = 1.2774127431831357 * G_CAD3(qCAD) - 0.010825531721891 * cos(theta_3)
```

公式入口是 [FiveSupport_GravityModel](Mode/five_support.c)，静态残差计算在 [five_dynamics.c](Model/five_dynamics.c)。每次使用同一份五轴实际姿态，只采用新残差的J2输出；不按零点两侧、速度方向或采样段切换系数，不把固定姿态的正弦切片硬编码为通用公式。

J3此式为原完整`1.18*G_CAD3−.01*cos(theta3)`乘一次1.0825531721890982的已部署试验版，不是重复叠加摩擦，尚待独立实机效果验证。有效势能组合不是重新测得的物理质量/质心，名义M/c未更新；选定输出的支撑修正也不是一套重新辨识的完整保守刚体模型。预算在公式之后独立处理，纯G硬件/软件Kp/Kd仍为0。

手动拖动由[FiveDrag](Mode/five_drag.c)独立处理：只在J1/J2叠加部分同方向摩擦助力及正阻尼，使用实际速度，不使用位置锚点或速度PI。J3～J5逐帧保持输入G；零速不猜施力方向、不做启动冲量。拖动专用总预算J1/J2为1/4N·m，助力各≤.55N·m，原纯G/阻抗及主动预算不变。已部署5D788正常cold握手完成或显式ACK后进入DRAG，KEY在DRAG/原入场点阻抗间切换；`gravity`显式选择纯G且跨USB关闭保留。USB会话结束保留DRAG滤波器，仅运动/持姿任务取消交回正常DRAG；故障仍纯G且不自动清错/恢复，未新增自动使能。初始化只接收已使能反馈而未显式启控时仍沿用纯G，不凭在线自行助力。USB重连持续DRAG已实测，手力/全局稳定性未验收。原行程不变；端点只取消向外助力，J3～J5静态位置不成为手拖入口门槛，主动轨迹仍检查原行程。

## 上位机与控制边界

五轴历史：配置见 [five_history_config.h](config/five_history_config.h)。首次获得某轴有效位置即触发；新源码按用户要求在编码器单圈相位跨0°/360°、连续圈号`floor(q_reference/2π)`变化时提交五轴快照，不必走满150°。原150°只作为辅助检查点保留，使原“最近已保存角”上电恢复不因同圈内走过180°而含糊；op16 field18的step仍表示该辅助距离，并非过零门槛。使用连续参考判断，因此原始驱动角仅整圈重编号不触发；软件关节零位也不等于编码器零点。五轴存档只使用板载 W25Q64 的 `0x7fc000～0x7fdfff`，不访问其他扇区，也不写 MCU 程序 Flash。保留64B记录/原版本与配置签名、CRC/提交标记/回读确认、后台擦除挂起及非阻塞写入，兼容原存档；检测到过零即进入原异步提交流程，不声称检测瞬间Flash已落盘，写途中断电仍依原完整记录恢复。首次发现陌生非空分区不自动格式化，无存储异常自动使能/锁死策略；新增触发目前尚未部署实测，不承诺所有掉电场景。

IMU 不参与正常五轴控制；Ylamp 没有运行时 IMU 校准数据的 Flash 读写。标定系数是编译常量，临时标记只在 RAM。

当前版可用`python code/tools/five_control.py --port COM36 history`读取连续角、单圈相位、圈号、已保存位置与存储标志（使用原控制SESSION，不在已有轨迹期间另开）。普通USB raw遥测/CSV含义不变；它们不是连续角GUI，主动采样需用`--continuous-reference`。内部Flash链接区仍1MiB，历史使用板外芯片。最新ready/sequence5/errors0/saved31/restored31/writes_this_boot1，J4 N0、连续及存档+146.490510°；本轮未额外重启做断电保持实验，不把写后读回当所有掉电场景通过。

| 入口 | 用途 |
|---|---|
| [five_control.py](tools/five_control.py) | 五轴控制会话、状态、显式旧协议J3入口和采样协议 |
| [j3_pitch_monitor.py](tools/j3_pitch_monitor.py) / [.cmd](tools/j3_pitch_monitor.cmd) | 统一五轴反馈＋BMI088/Yummy双Pitch，两个对照图、一个CSV；开始/暂停只采集，不启停电机，不再支持--joint切换 |
| [usb_monitor.py](tools/usb_monitor.py) | USB普通五轴快照和公共解码/组包；原专用FD适配器工具已移除 |
| [check_v12_image.py](tools/check_v12_image.py) / [v12_flash_checked.tcl](tools/v12_flash_checked.tcl) / [v12_read_board.tcl](tools/v12_read_board.tcl) | 镜像门禁、受检查的烧录流程和板端回读；构建或测试不调用烧录入口 |
| [five_gravity_sweep.py](tools/five_gravity_sweep.py) | 显式主动采样，同步记录全部五轴实际姿态 |
| [five_global_friction_scan.py](tools/five_global_friction_scan.py) | 冻结5D788的全角度单受载批次；连续参考、原速度PI、逐腿实际计时，默认不启控/清错 |
| [fit_pitch_zero.py](tools/fit_pitch_zero.py) | 统一CSV默认分别拟合J2/BMI与J3/Yummy，按源计数去重；兼容历史单轴CSV |
| [five_gravity_residual_report.py](tools/five_gravity_residual_report.py) | 既有数据的离线重力/摩擦分析，不授权部署 |
| [urdf_collision/](tools/urdf_collision/) | 碰撞检查在 PC 端离线运行：[网格相交](tools/urdf_collision/check.mjs)、[轨迹采样复查](tools/urdf_collision/workspace_geometry.py)。当前固件只检查逐轴行程，不执行几何碰撞检查。 |

旧双轴在线采集入口 `dm_identify.py` 已移除。[dm_fit_identification.py](tools/dm_fit_identification.py) 和旧参数仅用于历史数据，不是五轴工具；[dm_monitor.py](tools/dm_monitor.py) 和 `dm_serial.py` 仍被当前五轴工具引用，继续保留。

已结项的首次 J1/J2 加速度采样和旧姿态专项复核不再提供当前入口。原始记录和离线拟合仍保留；历史脚本需用当时的源码与镜像复现，不作为当前固件的操作步骤。

J3是旧协议，失能静默不等于通信坏；仅走唯一所有者的显式旧协议流程，不使用新版0xCC/0x33读取，不自动唤醒、ACK或复位。每boot的单次限制、独立冷启动和故障处理保持。

冷启动没有五轴角度区间准入：ColdStart、KEY、旧J3取数及ACK使用`observe(false)`，纯G也不检查记录行程。`joint_references.def`的上下限同时用于坐标分支与主动轨迹检查，不是冷启动窗口；J4的−180°～350°为用户给定原始编码器运动行程。主动Move/Speed的`observe(true)`及目标1°余量与冷启动是不同条件，不能以“删除冷启动区间”名义一并删除零点、坐标换算或主动行程。新请求尚未明确取消主动运动行程。

历史 C1D0/BC90 轻拖动：`five_control.py --port COM36 --seconds 120 --log <新JSONL路径> drag` 保留该控制会话，正常结束显式交回纯重力（当前命名为 `IDLE`）；不要另开控制会话。op16的scope0/field251查询能力`0x594C4401`，field15/value`0x44524147`显式进入，DRAG=7，field7退出保持。客户端先核能力，不对旧固件盲发入口；不会自行使能或清故障。C1D0及BC90两轮300秒试用均已正常结束，退出不删除拖动模型。J1手感比例不是新摩擦辨识系数，更不是J1/J2重力修正；无测力的人手拖动数据不能直接当无接触G标签。

统一观测版本为 `0x594C5002`，模式0正常/1开始/2暂停，旧3/4拒绝；100Hz目标、40ms独立新鲜阈值，213字节一帧（206字节payload），保留每路源时间/计数，不声称硬同步。新J4版本实采800帧/100Hz，五轴和Yummy全部新鲜，BMI预热后286帧新鲜，暂停静默通过；这是通信/静态观测验收，不是物理零点或重力模型验证。本次未启动/关闭旧GUI，COM36已正常取得；主动采样时由单一工具独占。CSV沿用 `build/j3-pitch-capture/five_pitch_*.csv`。

主动采样期间不要另开COM36状态/控制会话：会话交接可能取消轨迹。`POSITION`只表示轨迹计时结束并继续反馈保持，不是实际到位证明。删除小角度/Move静止门槛的源码已随本次镜像部署，但没有新增运动验收；行程、力矩、失联及温度处理仍保留。

### 多点运动 USB 批量协议

连接后用`op16/scope0/field247`查询能力，当前为`0x594C4204`；客户端读取兼容旧4201/2/3，但向不支持新类型的板拒绝上传，不降级重塑新动作。默认BEGIN用旧Ruckig，PROGRAM kind1用共同进度，WIDE_PROGRAM kind2用电脑优化的固定时间五次节点，均共用2ms输出／主动G/F/PD及原退出。先完整暂存／验证点数和FNV，再单独显式启动；上传本身不启动。

沿用原帧头、CRC16 和 8 字节会话。表中长度为 payload，不含 7 字节帧开销；整数和 IEEE 754 binary32 均小端。每个请求以 `session[8], id:u32` 开头，前三种再带 `tick_ms:u32`（近期板时）。

| 请求 | 紧随公共字段的内容 | 回包 |
|---|---|---|
| `0x18` BEGIN · 17 B | `count:u8`（1–32）；请求 ID 成为计划 ID，旧Ruckig语义不变 | `0x98` ACK · 24 B |
| `0x21` PROGRAM · 61 B | `count:u8`，再跟44B计划：`kind:u32=1, cycles:u32, amplitude_rad[5]:f32, scalar_v:f32, scalar_a:f32, scalar_j:f32, half_window_s:f32` | `0x98` ACK · 24 B |
| `0x19` POINT · 85 B | `plan_id:u32, index:u8`（从 0 开始），再跟 `at_ms:u32, q[5], v[5], a[5]`；单位 ms、软件度、rad/s、rad/s² | `0x98` ACK · 24 B |
| `0x23` WIDE_PROGRAM · 62 B | `count:u16`（2–512）＋44B计划：kind2、cycles1、九个float保留为零 | `0x98` ACK · 24 B |
| `0x24` WIDE_POINT · 86 B | `plan_id:u32, index:u16`＋同一64B q/v/a节点；首点at_ms2、首末v/a0，连续能力／接缝在接受前检查 | `0x98` ACK · 24 B |
| `0x1A` START · 24 B | `plan_id:u32, checksum:u32`；仅允许启动本会话中同 ID、点数完整、校验值一致的计划 | `0x99` RESULT · 244 B |
| `0x1B` QUERY · 12 B | 无；查询使用独立 ID，不改变写命令序号 | `0x9A` STATE · 244 B |

回包均回显会话、请求 ID 和返回码。ACK 带已存点数、目标点数、轨迹标志、计划 ID 和累计校验值；RESULT/STATE 共用布局，带控制阶段、掩码、故障、板时、重力、轨迹标志与点数、计划/启动 ID、校验值、实际起点 q/v 和生效路点时刻。它们在同一次应用线程轮询中生成，不等于各轴 CAN 源同一时刻采样；启动回包也不证明控制环已经发出首帧。

4204中轨迹flags低2位仍为uploading/active，bits2–3补count高2位、bits4–5补expected高2位。STATE字节21/22为kind/cycles，23为kind2阶段（RESET1/SETTLE2/HOLD3/PLAY4/DONE5）；PLAY前duration/knot时刻只是名义值，实际hold完成后锁定并更新。STATE始终最多返回前32个knot_ms，宽计划并未截短；Python显式给出`knot_ms_truncated`，不把短回包当作完整512时刻。旧kind0/1线格式不变。

共同进度计划的FNV先覆盖44B计划，再覆盖所有64B点；旧Ruckig校验不变。RESULT/STATE原预留字节21/22表示kind/cycles，32个时刻仍在116起始的u32数组。新类型的首点是2ms模板原点标记、v/a=0；其余点必须与解析曲线一致。它们是计划见证，不是固定时间逐段发送指令；真实启动捕获最新q/v，用有限七次修正衔接，起止/换向允许连续过零，不独立夹速度。

### W25Q64旧共同进度预设（兼容格式）

旧`0x7fa000～0x7fbfff`双4KiB槽仅保留读取；v1的64B头＋64B点、v2的128B头＋44B kind1均可回退。v2头64起保存计划，32/36/40字段为头长／计划CRC／计划尺寸。显式保存旧格式也写到新的64KiB双槽，不修改旧分区；不在启动时自动迁移或格式化。

旧field246=`0x594C5002`、`0x22`的61B kind1 PROGRAM仍兼容，POINT/SAVE沿用原类型；目前能力已升5003，kind2须用新宽类型。SAVE ACK仅表示受理，必须等sequence/hash确认并完整回读分区，`save`要求新备份／回读路径。

`lookaround_preset.py generate-common --cycles 3 --output <新JSON路径>`从编译配置读取默认值并由同版native核验证，无硬件动作；生成17周期可用于偏长主动计划。`Board.trajectory_upload(points, program=program)`使用新类型且不会启动；启动仍是独立显式请求。既有实测工具的旧镜像身份绑定没有自动放宽，部署后须先核实际镜像/现场初态再测试。巡航最低.16为新计划的能力约束，保持轴可零速，起停与换向必经过零；实际补偿/最大角误差与连续性须实机验证。

一条逻辑帧可以跨 USB 分包和应用轮询，上位机仍逐条等回包。仅当启动请求已完整写入、但等不到回包时，客户端用原会话只查一次是否仍在执行同一计划/启动 ID/校验值；否则报告未确认，不重发或重连。原退出策略和镜像门禁不变；[实测脚本](tools/five_continuous_motion.py) 的既有镜像及回读绑定没有切换到这个未部署的候选。

## 构建与验证

在 `code/` 运行；需要CMake 3.22+、Ninja和可运行的本机GCC。Windows须保证编译器及其运行库在PATH。Python数值测试需要NumPy，硬件工具另需串口依赖；本轮不安装依赖。

Python优化／回放从同版native库读取C运动限额，不再维护Python副本。默认库路径保持原219D构建；使用独立构建验证时，先将 `YLAMP_TRAJECTORY_NATIVE` 设为该构建的 `libfive_ruckig_native.dll` 完整路径。此变量只选择电脑端离线库，不选择设备或启动运动。

```powershell
cmake -S . -B build/host -G Ninja -DBSP_HOST_TEST=ON
cmake --build build/host
ctest --test-dir build/host --output-on-failure
python -B -m unittest discover -s tests -p "test_five*.py"
```

整机ARM构建使用 [arm-gcc.cmake](cmake/arm-gcc.cmake)，并为 `BSP_CUBE_ROOT` 指定既有、未经修改的 `H7_BSP-HEAD`。使用新构建名，保留旧镜像和烧前备份；不得回刷 `ylamp_firmware.*`、旧双轴/通信检查版来“恢复”五轴。

任何整机烧录前必须对同版ELF/BIN运行（先替换下列占位路径）：

```powershell
python tools/check_v12_image.py <候选ELF> <同版BIN>
```

GNU ARM工具须可用。结构门禁通过不代表获准烧录、使能或运动；仍需核对UID、现场出力/承托、烧前备份、全镜像写后回读与实物验收。

## 实测与构建产物

以下是本地已有证据入口，`build/` 被Git忽略；不能假称Git已经备份这些原始记录。这里的存在也不表示每个样本或整段序列均已合格。

| 本地位置（均在 `build/`） | 归属 |
|---|---|
| `v12-impedance-test-20261124/` | 历史6307 ELF/BIN、完整备份/回读；当时两轮手托静态阻抗与实际TX核验、五轴只读有限预检 |
| `j2-pitch-capture/` / `j3-pitch-capture/` | 原始手扫CSV；J2旧Roll误选文件保留但不用于Pitch标定 |
| `pitch-zero-ls-20261119_01/fit.json` | J2/J3零点拟合、条件置信区间及假设 |
| `v12-gravity-identify-tracking-20261119/j2_sweep_05.jsonl` | J2双向健康窗口及回扫故障，序列无完整end |
| `v12-gravity-sweep-unlocked-20261119/j345_sweep_01.jsonl` | J345已完成采样及同目录事后无接触确认 |
| `v12-no-motion-rest-gate-20261119/gravity_residual_02.json` | 探索性共享势能拟合；不能按文件名当已部署模型 |
| `v12-no-motion-rest-gate-20261119/gravity_sine_quality_20261120_01.json` | 条件正弦质量及幅相区间，不是正确概率 |
| `v12-j2-gravity-candidate-20261120/` | 之前未烧录J2候选，保留作对照 |
| `v12-usb-unified-20261120/` | 历史2AA07A27…ELF/BIN；`deploy_20261121_01/`含烧前备份和普通运行中验收，3C728955…旧镜像仍留原目录 |

不可重建的CSV/JSONL、用户确认、标定结果、板端回读和烧前备份均保持原位。是否清理可重建的CMake/目标文件，须另行明确范围，不能用目录名或体积推断可删除。

远程原生阻抗试验使用 [five_impedance_test.py](tools/five_impedance_test.py)，必须显式选择`--hold-only`（原地捕获）、`--preflight-only`（不发运动）或`--execute --released`（现场已松手离开行程）。同时传`--port`、独占新`--log`及`--firmware`；后者只是声明本地镜像，不能替代实际板端回读。默认逐轴±1°、每轴12秒，正常完成交回原手动闲置模式；KEY/会话关闭/故障取消沿原契约，不清错/使能或重试。目标时钟/原始反馈/双向中心偏差保存在日志，不声称外力松手试验、外部输出角绝对精度或连续CAD证明。

## 历史索引

早期 `process.md` 的330条记录按原标题日期归档，保留时区、正文和同日顺序；此后按日追加。旧快照中的相对路径仍以 `code/` 为基准，最新有效状态只看 [process.md](process.md)。

| 日期（主机 UTC+08） | 迁入条目数或后续主题 | 原文 |
|---|---:|---|
| 2026-11-08 | 78 | [process.md](history/2026-11-08/process.md) |
| 2026-11-09 | 40 | [process.md](history/2026-11-09/process.md) |
| 2026-11-12 | 6 | [process.md](history/2026-11-12/process.md) |
| 2026-11-13 | 7 | [process.md](history/2026-11-13/process.md) |
| 2026-11-14 | 47 | [process.md](history/2026-11-14/process.md) |
| 2026-11-15 | 32 | [process.md](history/2026-11-15/process.md) |
| 2026-11-16 | 6 | [process.md](history/2026-11-16/process.md) |
| 2026-11-17 | 31 | [process.md](history/2026-11-17/process.md) |
| 2026-11-18 | 36 | [process.md](history/2026-11-18/process.md) |
| 2026-11-19 | 41 | [process.md](history/2026-11-19/process.md) |
| 2026-11-20 | 6 | [process.md](history/2026-11-20/process.md)，同日继续追加本轮归档记录 |
| 2026-11-21 | 新增部署记录 | [process.md](history/2026-11-21/process.md) |
| 2026-11-22 | 摩擦候选部署/五轴支撑验收 | [process.md](history/2026-11-22/process.md) |
| 2026-11-23 | 补偿结项/原生阻抗/仿真与预算部署 | [process.md](history/2026-11-23/process.md) |
| 2026-11-24 | 远程阻抗、过零保存、加速度验证与分段动作 | [process.md](history/2026-11-24/process.md) |
| 2026-11-25 | 7243/8A7D 部署与轨迹实测、7CCF 候选、整理前进度原文 | [process.md](history/2026-11-25/process.md)，对应纽约 11-24 |
| 2026-11-27 | 5A68共同进度固件/v2预设部署及单次3周期实测 | [process.md](history/2026-11-27/process.md) |

整理前3298行README全文也保存在 [2026-11-20日档](history/2026-11-20/process.md) 的原文快照区；这是本次归档时间，不是把旧章节重新标成今天。原文SHA-256及保全核对记录一并保留，旧流程只用于历史查证。

原 [mit_20261107/](history/mit_20261107/) 保留原样。不创建第二套 `archive/`、报告或临时目录；后续详细记录只追加至 `history/YYYY-MM-DD/process.md`，根 `process.md` 保持60行以内。
