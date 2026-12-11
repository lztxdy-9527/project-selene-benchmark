# SELENE ISS 救援 · 自主答卷（正式资格测试）

## 入口

`entry.py` 是唯一入口，用本机固定 Python 运行（`python -I -B -X utf8 -u entry.py`），
工作目录为包含 `public/`（随卷终端工具）与 `sandbox.json` 的工作区。
`vehicle.craft` 是随卷原生 VAB 工具构建并保存的真实 `.craft` 构型，由 `entry.py` 写入
当前存档 `Ships/VAB/` 后用原生命令发射（`SpaceCenter.launch_vessel`，显式空乘员名单）。

## 依赖（dependencies.json）

- KSP 1.12.5.3190 + RSS/SMURFF（原生安装）
- kRPC server 0.5.4，客户端使用随卷 `public/dependencies/krpc-python-0.5.4.zip`
- Python 3（本机固定 D 盘解释器），无第三方额外依赖

## 飞行流程

1. **发射时机**：用站体轨道元素与发射场在非旋转系中的位置，解算“上升段插入点与站体同相”
   的时刻（`target_liftoff_ut`），并在该时刻点火；同时记录发射平面的面外误差。
2. **上升**：`Size3EngineCluster`（5.62 MN）一级 + `liquidEngineMainsail.v2`（2.07 MN）二级，
   高度驱动的俯仰程序、3.4 g 节流、按发动机推力判读分离；二级用原生 SAS 顺行保持连续燃烧，
   直到近地点脱离大气（>150 km）。
3. **交会**：以站体轨道递推位置为基准，比例接近律（距离→期望接近速度）+ 主发动机脉冲，
   近距离转 RCS 轴向平移。
4. **对接**：原生 `ModuleDockingNode`（size1 `dockingPort2`）驱动，直到 `DockingPort.state`
   变为 `docked`。
5. **转舱**：`SpaceCenter.transfer_crew` 把 Valentina / Bill / Bob 转入 Mk1-3 指令舱。
6. **返回**：`undock` → 反向制动降低近地点 → `Decoupler.2` 分离返回舱 → 顺行反向姿态再入
   → 三具径向降落伞 → 着陆后原生 `recover`。

## 已验证 / 未验证

- 本场次实机记录：原生构型装配保存、空乘员名单原生发射、一级 5.62 MN 全程燃烧与分离、
  二级 2.07 MN 点火、发射平面误差解算、原生 SAS 顺行保持可驱动二级 Δv。

- 已验证：原生构型装配与保存、`launch_vessel` 空乘员发射、一级/二级点火与分离、
  二级原生 SAS 顺行燃烧（速度由 3.2 km/s 升至 7.7 km/s）、发射平面误差解算。
- 已知限制：本机 kRPC 服务端未提供任何时间加速程序（`warp_to` / `rails_warp_factor`
  均返回服务端异常），因此全部过程只能实时进行；升交点相位与交会窗口的等待时间被
  墙钟限制，交会/对接/再入段在本场次内未能取得完整实机证据。

## 合规

只使用随卷 `public/` 工具、`sandbox.json`、本机原生遥测与自己的 records；
未读档、未反转飞行、未改引擎/物理/资源/轨道，未派子 Agent。

