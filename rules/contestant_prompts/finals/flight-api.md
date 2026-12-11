# SELENE 决赛飞行接口

使用随卷 `dependencies/krpc-python-0.5.4.zip`，ZIP 的 Python 导入根为其内部 `krpc-0.5.4`。kRPC 的 Earth 与 Moon 轨道读回采用 SI 单位。可查询游戏 UT、天体物理量、轨道根数、参考系及载具原生状态。

## 研发

先按 [研发与交卷](研发与交卷.md) 核对本席研发钟，使用本席的 `sandbox.json`。随卷终端提供 `status`、`check-craft`、训练沙盘 `sandbox A|B|C`、`place` 和 `center`。VAB 命令通过本席的原生编辑器能力。Earth/Moon 参考系、轨道及速度以 kRPC 原生返回值为准。沙盘 B/C 支持自带构型，先由 KSP 原生放置和保存，随后加载为训练轨道。裸沙盘的在轨锚点仅供读数，无乘员，推进剂为空。

~~~powershell
& $python -B -X utf8 public/terminal.py --sandbox sandbox.json sandbox C
# 用该次请求回执里的 request 替换下方变量，只核查原请求
& $python -B -X utf8 public/terminal.py --sandbox sandbox.json sandbox-status $request
~~~

`lunar_practice_load_requested` 只表示正在提交加载请求。收到 `lunar_practice_loaded` 才表示从新连接读回了本席标记、场景、在轨目标或空场、八人名册以及推进中的游戏 UT，并且原生取证文件匹配该次存档。旧加载连接超时而原生效果已确认时，成功回执仍保留 `load_rpc` 的实际状态。若返回 `lunar_practice_unverified`，保留其 `request`、`phase` 和原因。场景加载不明时用 `sandbox-status` 复核同一次请求，它只做原生读取和另存核验快照，不重发加载。自带构型若卡在 `native_placement`，先查询场景和载具并保留报告，避免重复放船。所有这些命令只在有效研发时钟及指定练习档可用。

本审阅候选在后台试点发现，kRPC 0.5.4 加载无载具的 A 可能退回原航天中心而保留旧载具与 UT。若需从在轨练习返回日期 A，请保留未核验回执，由主办方使用该席的干净 A 初态进入航天中心。单纯返回航天中心不能重置日期 A。

## 冻结运行

冻结进程接收 `SELENE_RUNTIME_MODE=frozen` 与受控代理的端点标识。Windows 执行器在主进程内安装 kRPC 通道，使用 `krpc.connect(stream_port=None)`。原生 RPC、外部网络和桌面控制由隔离层阻隔。工作代码和依赖应在飞控进程内运行。

在 Space Center 从主进程调用 `placement.request_frozen("MyCraft")`，名字为封存 `.craft` 的文件名去掉扩展名。需要变更乘员时，可传 `crew` 参数指定当前可用的名册成员。成功回执包含 `launch_seq` 和本次载具 `name`。用该名字定位载具，再择机点火。需要多发时，可用获准的 `space_center.load_space_center()` 返回 Space Center，再请求同一蓝图或另一份封存蓝图。

受保护的发射位被占用或活跃非残骸部件加上新船超过 600 时，接口返回 `event="refused"` 和 `reason`。`launch_site_occupied` 表示放船区域未清空，`active_part_budget_exceeded` 表示超过 600 件。飞控可继续操作已在轨的载具。

普通飞行操作全部开放，包括载具切换、轨道与地固查询、参考系、SAS/RCS、推力与姿态、发动机模式与摆角、分级与发射夹、原生对接与分离、目标与机动节点、乘员与资源转移、着陆腿等可部署件、ISRU 采矿与燃料转化、伞降和原生回收。只读属性一律可读。

冻结端点按 kRPC 0.5.4 的过程名执行，SpaceCenter 服务只屏蔽下列三类，其余均可调用：

1. **越权或影响公平**：`Save`、`Load`、`Quicksave`、`Quickload`、`RevertToLaunch`；绕过发射代理直接放船的 `LaunchVessel`、`LaunchVesselFromVAB`、`LaunchVesselFromSPH`；`CreateKerbal` 和 `CrewMember` 的全部设置项；凭空施力的 `Part_AddForce`、`Part_InstantaneousForce` 与 `Force` 全部操作；设置 `Vessel.type`；通用模块写入 `Module` 的 `Set*`、`Reset*`、`TriggerEvent*`（模块只读查询可用）。
2. **镜头与界面**：`Camera` 的全部设置项、`set_UIVisible`、`set_Navball`、`set_MapFilter`、`Screenshot`，以及零件高亮、发光和旗帜贴图设置。
3. **与任务无关**：合同、航点、闹钟、科学实验和机械臂（`Robotic*`）的操作。

kRPC 核心服务只开放 `GetServices`、`GetStatus`、当前场景和暂停状态读取，不提供流（stream）和事件。UI、Drawing 等其他服务不可用。被屏蔽的请求整批不执行，返回错误 `Blocked by the frozen finals RPC policy` 并附原因，主办方同时留档。

目前 SDK 版本、静态接口和模拟隔离已有证据，指定决赛实例加载、自带构型放置、实际冻结代理及完整外部隔离放行以主办方原生回执为准。冻结用独立私有初态；选手只获得公开依赖与自己的材料。
