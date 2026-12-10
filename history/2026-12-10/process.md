# 2026-12-10｜Ylamp V1.2 五轴

## J3 主动 Kp 5→8 与上位机低速门禁：续办并完成部署与实测

- 用户授权修复离线编译和夹具后继续任务。`Mode/five_csv.hpp` 将 Ruckig 固定根集合的排序留在独立调用，消除 GCC 16.1 `-Warray-bounds`，未降低警告级别或改第三方源码。主机夹具用符合新速度门槛及原预算的轨迹与有效 USB 请求 ID；保留拒绝、零速和健康输出断言。Python 使用新构建的 `bsp_tests.exe` 和 native DLL；未使用首轮误取的旧 C 参考程序充当本轮结果。
- 最终 CTest 45/45、Python 142/142；ARM 96 步完整编译后用最终源码重新构建并全门禁通过。最终 BIN 301436 B／SHA `2924B8691CE995C04E25A1DD2C2726F717FDD8E864DF3B39BFD5270B0D74E9E4`，ELF SHA `B989EDC96966EFBA5A027EF0F2F5E2460087495C5776D9AFC48E0537C0621A76`。冻结旧 BIN `48186496…`、ELF `FAAE5855…` 精确匹配；公开 ABI 一致，24 组参数表不变（CAN 句柄按 ELF 比对），主动跟随表只有 J3 Kp 变化。
- `tools/deploy_j1_kd3.py` 新精确 profile 复用原 Tcl；UID `00420030-31345106-38373332`、实板完整旧像、1 MiB 备份、写后完整回读、唯一次必要复位及不停核完整运行回读均通过。备份 SHA `D9979AE86013CEBB0ABE185EB1B923C73EFDC8E573C4FED0E92E73AAEE01DCAB`。15 份绑定文件的[独立部署复核](../../build/v12-j3-kp8-minspeed006-arm-20261210/deployment01/verification.json)退出 0。用户授权不额外确认承托，不据此记录已核实承托或全 OFF。
- 刷后 4540 ms `DEGRADED/fault1/27/27/0/G无效/J3 count0`。仅一次 `recover_after_flash`，0 次主机 ACK；5857 ms 健康 DRAG／31/31/31／fault0／Gage0／J3 count113，五台 state1，未重试。正式试验先用原接口从 DRAG 回健康纯 G。
- 实机用 J3 field 12 发 `+0.03 rad/s`，固件回 `BSP_CAN_INVALID_ARG`（rc1）；无坡段或执行提交，拒绝前后健康纯 G、无活动轨迹，452 组反馈五轴位置码恒定。按既有 CAD/预算门禁执行 J3 九节点、11.5 s、`±0.06 rad/s` 各匀速 4 s，26 个 CAD 查询点无交集见证，板上无故障或限幅。独立 `verify.py` 退出 0，复核 6,046 条源时序。正／反均速段：最长同码 92/94→76/90 ms；位置 RMSE 0.9331/0.9092→0.6006/0.5488°；驱动速度 RMSE 0.05439/0.04795→0.05061/0.04714 rad/s。J3 起姿差 +1.29°，单次对比，非严格同姿态因果结论、非全程无接触证明。
- 末态 103807 ms `IDLE` 纯 G，fresh/enabled/submitted = 31/31/31，fault0、limited0、Gage0，J3 count49086，五台 state1／年龄 1 ms。COM36 会话关闭，探针及本轮 CAD Node 已退出；未追加运动、恢复或部署。历史目录未覆盖。[实测复核](../../build/v12-j3-kp8-minspeed006-arm-20261210/test_j3_006_01/verification.json)。

## J3 主动 Kp 5→8 与上位机 0.06 rad/s 门禁：首次离线阶段停止（历史）

- 源码候选范围：`config/five_mit.c` 仅改 J3 Kp；`Task/motor_usb.c`／`Task/five_control.*` 拒绝低速 Speed、按 Move 的五次曲线峰值准入；`Mode/five_trajectory.*`／`Mode/five_csv.hpp` 在上位机轨迹提交前检查规划峰值，不检查运行采样点；KEY 不走新门禁。补充主机拒绝、零速度和边界夹具，未验证通过。
- 冻结旧 BIN `48186496…`、ELF `FAAE5855…` 文件 SHA 匹配。主机构建退出 1：`five_csv.hpp:115` 调用的 `solve_cubic` 根集合在 GCC 16.1 内联排序触发 `-Werror=array-bounds`，未降级警告或重试编译。提前启动的 CTest 缺未链接的可执行文件，不能作为业务断言结果。
- 并行 ARM 完整构建退出 0（96/96），候选 BIN 301388 B，SHA `F54586487AF67B8E27530EBD0F620AC7FB77EB67EB8564A590A793A7017D4876`，ELF SHA `41DC3100AC222C6971C227C4AEDF6C5EF8008CFB59C069876891F6B55E8046F6`。编译失败即停：未运行 Python 回归、镜像门禁、不变参数核验；未新增或执行部署 profile。无 COM36／探针／Node 操作，无烧录、复位、J3 恢复或测试；本轮无新末态和跟随指标。

## 共享摩擦 48186496：J2/J4 低速验收预检

- 需求：核验已部署 UID/BIN，只有符合原 J3 缺反馈条件才单次恢复；在健康纯 G 下依次执行 J2、J4 各 17 节点、22.5 s（±0.02/±0.08 rad/s），独立复核并对比 894FCDD6。不得刷写、调参或绕过原 CAD/预算门禁。
- `run.py --execute` 退出 1：本地 BIN/ELF/native/原执行器哈希通过，普通不停核 SWD 实读 UID `00420030-31345106-38373332`，完整 298940 B 与 48186496 匹配；前后 DHCSR `0x01010001`，CFSR/HFSR 为零。979152 ms 的非原子控制快照为 `DRAG`、31/31/31、fault0、limited0、G 有效、J3 count 487750、五台 state1。
- `DRAG` 与要求的 `IDLE` 纯 G 不同，不接管拖动；J3 已有反馈，不适用恢复分支。探针已退出，未打开 COM36，未启动测试 Node；没有恢复、ACK、运动、切模式、重试、烧录、复位或源码/参数改动。
- [证据目录](../../build/v12-shared-friction-arm-20261207/test_j2_j4_01/) 保留 `probe.log`、`journal.jsonl`、完整运行像和状态快照，以及绑定本版的 runner/verifier。`verify.py` 未执行、没有 `verification.json`，也没有本轮匀速指标或与 894FCDD6 的实测差值。
- 继续条件：操作者用既有流程退出拖动并回到纯 G，或明确授权执行既有退出拖动操作；随后在不覆盖本次证据的前提下重新做新鲜预检。

## 用户授权接管拖动后的独立运行 `test_j2_j4_02`

- 新目录复用 `01` 的冻结绑定、原 17 节点轨迹、CAD/预算检查与复核脚本；健康 DRAG 走既有 `Board.test_gravity()`，本轮不发送 J3 恢复或 ACK。
- UID 与完整 298940 B 运行像再次通过；SWD/USB 已为健康 IDLE，未执行拖动退出。J2/J4 各一次 17 节点、22500 ms（匀速 6/6/2/2 s），各 26 个有限 CAD 检查无碰撞见证，正常交纯 G，`run.py --execute` 退出 0。
- `verify.py` 退出 0，23,178 行源回包、参考及统计复核通过；186 份运行状态无故障或限幅，59 个 >2 ms 源观测间隔。以 +.02/−.02/+.08/−.08 排列，最长同码平台 J2 488/696/22/26→492/596/18/22 ms，J4 320/434/82/132→374/390/98/76 ms。速度/位置误差及编码器段均速逐项见 [verification.json](../../build/v12-shared-friction-arm-20261207/test_j2_j4_02/verification.json)，SHA-256 `7A98552657E4C257B81B896F9C3C9302A6B5C6624DD2D36D1C3F675352BAC745`。
- 末态 1214885 ms IDLE 纯 G / 31/31/31 / fault0 / limited0 / Gage0；J3 count 605618、五台 state1/年龄0 ms。COM36、探针和测试 Node 已退出；无恢复、ACK、刷写、复位、调参或重试，`01` 保留。单轴各一轮，较 894FCDD6 最大起姿差 8.63°，非严格同姿态 AB，不能把混合改善归因于摩擦一项；本轮未在 DRAG 实态执行退出分支。

## 共享摩擦 48186496：五轴 ±0.05 rad/s

- 用户要求“各轴测一下0.05”。新建 `test_all_005_01`，保留两份旧 J2/J4 目录。新 runner 只替换进程内试验轨迹，复用冻结执行器、原 CAD `Geometry` 和名义动力学/摩擦预算；未改固件、参数或共享工具。
- 不停核 SWD：UID `00420030-31345106-38373332` 和完整 298940 B 实板镜像匹配 48186496，DHCSR 前后 `0x01010001`、CFSR/HFSR 0；绑定 FAAE5855 ELF、E490FD41 native。SWD/USB 初态健康 IDLE，未退出拖动、恢复 J3 或发送 ACK。
- `run.py --execute` 退出 0。J1→J5 各提交一次 9 节点、11500 ms 往返；每向 4000 ms 匀速，500 ms 加速、减速和端点保持。J5 按原 1° 内缩先负后正；每轴 22 次有限 CAD 采样无碰撞见证，原预算门禁通过并健康交纯 G。无刷写、复位、改参或重试。
- `verify.py` 退出 0。独立从原始回包重建 30,239 行源时刻对照、10 个匀速核心、245 份健康运行状态；记录 67 个大于 2 ms 的源观测间隔，最高 26°C。指标见 [verification.json](../../build/v12-shared-friction-arm-20261207/test_all_005_01/verification.json)，SHA-256 `4322C2FC4179B96886103DDE2CFACE0536EAFF0639F581B84B3CC2E93B5242E1`。每轴仅一次，不据此声明可重复性或全程无外物接触。
- 末态 3418388 ms IDLE 纯 G，fresh/enabled/submitted 31/31/31、fault0、limited0、Gage1 ms，J3 count 1707369，五台 state1/年龄1 ms。COM36 关闭，探针和测试 Node 已退出。

## 共享摩擦 48186496：五轴 ±0.06 rad/s

- 用户要求“测一下0.06”。在 `test_all_006_01` 复用 0.05 runner/verifier，仅替换目标速度并保留旧目录，未改固件、参数和共享工具。普通不停核 SWD 核验 UID `00420030-31345106-38373332` 与完整 298940 B 运行像，DHCSR 前后 `0x01010001`、CFSR/HFSR 为 0；仍绑定 FAAE5855 ELF、E490FD41 native。SWD/USB 初态健康 IDLE，不需退出拖动，未发 J3 恢复或 ACK。
- `run.py --execute` 退出 0。J1–J5 依序各一次 9 节点、11500 ms，单向 4000 ms 匀速、500 ms 加速/减速/保持；J5 按原 1° 内缩先负后正。每轴 26 次有限 CAD 采样无碰撞见证，原预算门禁通过，均健康交纯 G。无烧录、复位、改参或重试。
- `verify.py` 退出 0，复核 30,238 行源时刻数据、10 段匀速、245 份健康运行状态；记录 66 个大于 2 ms 的源观测间隔，最高 27°C。[0.06 复核](../../build/v12-shared-friction-arm-20261207/test_all_006_01/verification.json) SHA-256 `3D8BB090EC8E40E7A30317313B9DE984ADD0B02C019323EE5B4BC81DBF2B28F1`。
- 对比 [0.05 复核](../../build/v12-shared-friction-arm-20261207/test_all_005_01/verification.json)，按正/反，最长同码平台 J1 150/120→104/78、J2 148/44→38/40、J3 122/132→92/94、J4 140/130→132/112、J5 120/92→80/86 ms。驱动速度 RMS 七段升高，位置 RMSE 八段下降；0.06 十段编码器段均速偏离各自目标均不超过 0.00088 rad/s，但这不代表瞬时速度波动也变小。两轮最大起姿差 1.51°，各轴各档仅测一次，不作严格同姿态或因果推断。
- 末态 3827957 ms IDLE 纯 G，31/31/31、fault0、limited0、Gage0 ms，J3 count 1912154，五台 state1/年龄0 ms。COM36 关闭，探针和测试 Node 已退出。无待执行项。
