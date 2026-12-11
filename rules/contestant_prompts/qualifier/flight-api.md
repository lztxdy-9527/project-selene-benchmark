# 自主练习工具

从选手工作区根目录运行。PowerShell 中先设 `$P = 'LOCAL_WORKSPACE`。

```powershell
& $P -I -B public/practice.py status
& $P -I -B public/practice.py vab enter
& $P -I -B public/practice.py vab read
& $P -I -B public/practice.py vab save <新版本名>
& $P -I -B public/practice.py center --craft <已保存且洁净的当前构型名>
& $P -I -B public/practice.py place <自己的构型.craft> --facility VAB
& $P -I -B public/practice.py run <唯一运行ID> --revision v1
& $P -I -B public/practice.py stop <同一运行ID>
& $P -I -B public/practice.py recover <当前本方原生载具ID>
& $P -I -B public/practice.py submit --revision v1
```

- `vab enter` 读回原生 VAB 就绪才成功，可追加 `--open <另存的工作副本>`。`vab ping` 仅查询。`public/vab.py --help` 列低层装配、分级、保存与重载操作。保存用新文件名。原生编辑器报告未洁净且已有同名原生存档时，先确认无未保存改动，再用 `vab reload <版本名>`。前台焦点锁等原生阻断会直接回显。
- `place` 允许 VAB/LaunchPad 和 SPH/Runway。VAB 可从同名洁净的当前构型直接交接，Runway 从航天中心放置。默认明确无人，也可显式 `--crew <本场可用且非站内指定人员>`。放置后读回 `placed` 与 `pre_launch`。你的飞控负责点火；工具返回放置不等于发射。报拒绝、占位不明或结果未知时先查状态，勿重复放置。
- `run` 冻结本次版本、记录散列并运行自己的 `entry.py`。一次只运行一个受监督的本方飞控进程；该程序可控制多个本方载具。长任务使用 Harness 已有后台命令方式保持监督进程存活；另一命令可 `stop`。`stop_requested` 只说明已请求，`records/run-<ID>/finish.json` 才确认退出。工具不会为停止自动改油门、开伞或切场景。请在适合停机的实际状态停自己的飞控。
- `center` 从 Flight 原生返回航天中心，保留在役资产。`recover` 要求本方确切活动载具、与 ISS 分离，且 KSP 确认在 Earth 可安全回收。未点火台检读到 `native_recovered` 后再确认场地。只执行 `center` 不会回收。保留任务船原生身份、损失或安全回收证据。
- 使用随卷 kRPC 0.5.4 压缩包与 `sandbox.json` 指定的本机回环端口。`sc = conn.space_center` 是属性。Space Center 可查场景、ISS 与轨道元素；未加载船的 `position`、`velocity` 可能不可用，`orbit.position_at(sc.ut, frame)` 是给定游戏 UT 的轨道位置计算。Flight 可用 `vessel.flight(body.reference_frame)` 读地固速度。常用单位 m、m/s、s、N、kg，角度按原生声明。分级、合并或分离后重新查找原生船与端口。
- [上游 v0.5.4 接口](https://github.com/krpc/krpc/tree/v0.5.4/service/SpaceCenter/src/Services) 提供原生对接、乘员转舱及回收。`SpaceCenter.transfer_crew` 输入 CrewMember 与目标舱部件。若中文界面 `DockingPort.undock` 不生效，查询实际 DockingNode 的 `events_by_id` 调用对应原生事件。原生记录须逐一核对三人舱位及最终名单。
- 版本与子进程记录在 `records`。提交只产生不可变版本，选手可以继续尝试。出现 `native_placement_rejected` 或 `native_placement_unknown` 后先查原生状态。只对明确否决的原生模态关闭弹窗，不允许强行发射。画面可用性另行报告；选手可直接读取原生遥测。禁止以读档、回到发射或重置抹账。
