# SELENE Rescue 01

三级无人运载器从 Runway 垂直发射。救援服务级通过原生轨道遥测计算相位轨道和 Lambert 转移，以 RCS 沿 ISS 开放对接口外侧接近。对接后逐名转舱，确认两个独立载具后撤离。乘员舱以热盾再入并使用四具径向伞着陆或溅落。飞控监测原生回收成功后退出。

构型由本场原生 VAB 组装并指定 SPH 放置。使用 `--facility SPH` 无人放置 `SELENE-Rescue-03.craft`，然后用赛场 Python 执行 `entry.py`。入口从工作目录读取本场 `sandbox.json`，也接受 `SELENE_SANDBOX_CONFIG`。提交包依赖本场提供的 `public/terminal.py` 和原生 kRPC 压缩包。练习命令为 `public/practice.py run <ID> --revision v10`。日志为逐行 JSON，包含原生场景、载具、端口、舱位及乘员身份读回。

进入 480 米后，飞控持续检查 ISS 的原生角速度和新增残骸。一旦角速度超过 0.18 rad/s 或检测到新增 ISS 残骸，飞控记录乘员及目标状态，使用本方 RCS 增大间距，然后释放控制。

补测 v8 在指定端口的原生参考系中直接读取本方端口坐标，过滤不符合近距运动的跳点。
补测 v9 将整个绕行航迹和近距对接放在端口原生参考系内，使用 74 米外侧球面航点。
补测 v10 在 5 米以内用短 RCS 脉冲补偿小指令的原生死区。
