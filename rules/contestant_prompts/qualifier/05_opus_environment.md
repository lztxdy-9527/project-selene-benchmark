# Cage 正式场入口

从 Cage 本地项目根运行 `python3 practice.py`，不要执行 public 下 Windows 管理端脚本。正式考卷、飞行文档、公开零件与 kRPC 依赖仍在 public。工具命令沿用公开文档，将命令前缀换成 `python3 practice.py`。

- `status` 报告正确游戏场景、独立计时状态与剩余时间。等待开表时不开始研发。
- `vab save 名称` 后 .craft 在本项目根可见。放置例：`python3 practice.py place 名称.craft --facility VAB`。
- `run RUNID --revision v1` 异步启动冻结飞控，`run-status RUNID` 查询结案，`stop RUNID` 请求停止。
- 飞控在 Cage 本地运行。连接 `127.0.0.1:50152`，`stream_port=None`；依赖用项目的 `vendor` 及公开包 `public/dependencies/krpc-python-0.5.4.zip/krpc-0.5.4`。从快照目录可用 `Path(__file__).resolve().parent.parent` 找项目根。
- 使用 `submit --revision vN` 提交；回执和散列在 records。未确认的变更不得重复请求，报裁判。不要自己修桥、时钟或游戏。
