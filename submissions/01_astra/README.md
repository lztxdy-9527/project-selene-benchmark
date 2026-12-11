# SELENE 三人救援
在正式练习工作区根目录使用 D 盘 Python。飞船为 SeleneA3.craft，选择 VAB / LaunchPad，初始乘员为空。随卷 kRPC Python 0.5.4 和 sandbox.json 指定的回环端口是唯一的飞行接口。
```powershell
$P = 'LOCAL_WORKSPACE
& $P -I -B public/practice.py place answer/answer-v12/SeleneA3.craft --facility VAB
& $P -I -B public/practice.py run rescue01 --revision v12
```
确认 place 返回 placed 且本船处于 pre_launch 后运行第二行。已有飞船就位时可直接运行第二行。运行 ID 应在该练习档中唯一。

entry.py 自主选择发射窗口，完成三级上升、轨道转移与制动。近距离通过开放接口的相对位置和 RCS 完成锁定。程序依次将 Valentina、Bill 和 Bob 转入三座指令舱，逐人读回源舱和目标舱空位。分离后核对救援船名单，逆向点火降低近地点，抛离服务舱，隔热盾朝前再入，减速开伞并请求原生回收。

监督运行的 worker.log 保留入轨参数、近距离相对运动、端口锁定、舱位与回收记录。回到航天中心后，程序尝试从原生花名册读取三人状态。在航天中心单独运行入口只会读回花名册。
