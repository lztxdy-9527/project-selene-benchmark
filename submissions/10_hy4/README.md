# SELENE ISS 救援 · 正式资格测试答卷 v12

## 入口与依赖

`entry.py`，由 `practice.py run <run-id> --revision v12` 以 `python -I -B -X utf8 -u`
启动；从 `SELENE_SANDBOX_CONFIG` 指向的 `sandbox.json` 读取本机回环 kRPC 端口 50000。
仅依赖随卷 `public/dependencies/krpc-python-0.5.4.zip` 中的上游 kRPC Python 客户端
与本机 KSP 1.12.5.3190 / RSS / SMURFF / kRPC 0.5.4 服务端；其余仅用 Python 标准库。

## 构型 `RescueV12.craft`（VAB / LaunchPad，无人发射）

与 v2–v6 相同的原生 VAB 装配（`build_craft.py` 为生成器），仅原生 `ship` 字段改名：

| 段 | 零件 |
| --- | --- |
| 对接/控制 | `dockingPort2` → `HECS2.ProbeCore` |
| 返回舱 | `mk1-3pod`（3 座位）、4×`parachuteRadial`、`rtg` |
| 热防护 | `HeatShield2`、`Decoupler.2` |
| 上级 | `RCSTank1-2`、`Rockomax64.BW`、`liquidEngineMainsail.v2`、4×`RCSBlock.v2` |
| 级间 | `Decoupler.2`、`Size3To2Adapter.v2` |
| 一级 | 4×`Size3LargeTank`、`Size3EngineCluster` |

分级：4 一级点火，3 抛一级并点燃上级，2 抛上级。起飞质量约 360 t。

## 飞控流程（全部自写代码）

程序自动判别起点：若活动载具已在 140 km 以上、近地点高于 130 km 的稳定轨道，
跳过上升段直接从交会开始；从地面初态启动则执行完整流程。

1. 由 ISS 轨道法向与地固自转角速度解析求发射窗口，用原生 `SpaceCenter.warp_to`
   精确等待，窗口内点火使入轨轨道面共面（v5 实飞倾角 28.588°）。
2. 45 km 以下按高度表浅重力转弯、满油门；45 km 以上用「目标垂直速度」俯仰
   反馈 + 「远地点误差」油门收敛到 190 km；一级燃尽时原生分级。
3. 原生物理加速（≤4×）滑行到远地点，随后把惯性速度补到当地圆轨道速度。
   v5 实飞得到近地点 155 km、远地点 188 km、偏心率 0.0025、倾角 28.588° 的
   稳定轨道（发射 5 + 稳定入轨 15 分）。
4. **交叉轨道交会**：若轨道整体低于 ISS 轨道，在近地点顺向点火把远地点抬到
   ISS 高度；若整体高于，则在远地点逆向点火把近地点压到 ISS 高度；若已跨越
   ISS 高度则不做修正。随后用原生 `orbit.list_closest_approaches` 在后续 80 圈
   内找自然最近接近，`warp_to` 精确到位并消除相对速度，从而取得有效接近。
5. 以相对 ISS 速度差实测三轴 RCS 控制输入在惯性系中的 Δv 基，PD 控制器沿 ISS
   开放 `dockingPort2` 法向逼近，完成原生对接。
6. `SpaceCenter.transfer_crew` 逐一将三人转入本船 `mk1-3pod`；`DockingPort.undock`
   分离并 RCS 后退；逆向减速降低近地点；`Decoupler.decouple` 抛上级；返回舱保持
   隔热罩迎气流，8 km 预开伞、4.5 km 以下开伞，等待原生 `landed` / `splashed`，
   再由选手用 `practice.py recover` 回收。

## 合规

只调用原生遥测、基础姿态保持（`AutoPilot.target_direction`）、分级、RCS、
乘员转舱、对接与回收接口。不使用现成自动驾驶、子 Agent、读档、轨道/资源修改
或独立计分初态。`records/` 保留 VAB 装配、原生遥测读数、放置证据与受监督运行日志。

## v12 补充

离轨点火并抛掉上级后，用原生 `SpaceCenter.warp_to` 越过约半圈的弹道滑行，再进入 90 km 以下的大气段，确保开伞与 `landed` / `splashed` 留证落在练习窗口内。
