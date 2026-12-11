# SELENE ISS rescue v13

入口：`entry.py`（使用本场指定的本机 Python 运行，无参数）。

原生依赖：随卷 kRPC 0.5.4，已原样放在本目录 `krpc/` 中；仅连接 `sandbox.json` 指定的本机回环端口。飞控使用原生遥测、基础姿态控制、机动节点、对接、逐舱乘员转移、分离和降落伞接口。

构型：Mk1-3 三人回收舱、size1 `dockingPort2`、HECS2 无人控制、2.5 m 热防护罩、四具径向主伞、两具减速伞、静态太阳能板、Poodle 轨道级、Mammoth 发射级。`build_v1.py` 是完整构型生成器；本轮原生构型名 `rescue-v6`，SHA-256 为 `6c4451ea0cc38558d8ec6b4abab9e4b831d28c2190f3b4bc8227629c02be896f`。

任务流程：计算并等待与 ISS 共面的发射窗口，自主重力转弯入轨，降低至停车轨道进行相位调整，Hohmann 转移接近 ISS，原生对接，转移指定三人，分离、离轨、再入并开伞。原始运行输出由 `practice.py run` 记录。
