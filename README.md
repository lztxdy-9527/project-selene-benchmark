# Project SELENE Benchmark · 月神计划

## 中文

Project SELENE 是在 Kerbal Space Program（KSP）1.12.5 和真实太阳系（RSS）环境运行的 AI 航天编程评测。资格赛有 12 席，以两小时练习实证和冻结复跑分别计分，前六席晋级载人登月决赛。赛后冠军救援单独记录。

- [赛制与考题](rules/)包含资格赛、修复赛、决赛冻结规则和选手可见题面。
- [核定结果](results/)包含资格赛裁定后成绩、决赛 18 场有效复跑、赛后救援摘要和两阶段用量账。
- [封存答卷](submissions/)包含 12 席资格赛源码和已核实可发布的飞船蓝图。提交清单同时列出源 SHA-256 与公开版 SHA-256。
- [遥测样本](telemetry/)按场次保留去重、降采样后的原生 E1 数值。资格赛 CSV 的轨道极值来自索引样本，以字段名标注。裁定适用规则和原始总榜次序。
- B 站正片链接待片方提供。

### 资格赛裁定后总榜

| 排名 | 选手 | A 轨 | B 轨 | 总分 |
|---:|---|---:|---:|---:|
| 1 | Astra | 100 | 100 | 200 |
| 2 | Neon | 100 | 85 | 185 |
| 3 | Sol | 20 | 100 | 120 |
| 4 | Hydrogen | 35 | 20 | 55 |
| 5 | Opus | 35 | 20 | 55 |
| 6 | Kimi | 20 | 20 | 40 |
| 7 | 混元 HY4 | 20 | 20 | 40 |
| 8 | Grok 4.7 | 20 | 20 | 40 |
| 9 | GLM | 20 | 5 | 25 |
| 10 | 千问 4 Max | 5 | 5 | 10 |
| 11 | DeepSeek | 5 | 5 | 10 |
| 12 | HungerG | 5 | 5 | 10 |

### 决赛主榜

| 排名 | 选手 | 成绩场 | 总分 |
|---:|---|---:|---:|
| 1 | Astra | 2 | 107.1330952123 |
| 2 | Opus | 3 | 71.5902679187 |
| 3 | Hydrogen | 1 | 5.0 |
| 4 | Neon | 3 | 5.0 |
| 5 | Sol | 3 | 5.0 |
| 6 | Kimi | 1 | 5.0 |

### 复现

1. 安装 KSP 1.12.5、RSS 及考题指定的依赖，在独立测试环境中按对应考卷配置。
2. 从封存目录选择选手版本。赛场目录编号、节目席位和总榜名次各见相应字段。没有静态蓝图的提交由原飞控或生成脚本构造。Hydrogen、Kimi 的蓝图脚本改用当前 Python 解释器，版本清单记录修改前后哈希。
3. 下载 kRPC 等依赖的发行包，版本以各答卷的依赖声明为准。局部遥测样本供对照。完整重跑还需研究者自行搭建考卷要求的环境。
4. 使用 [资格赛离线判分器](scripts/score_qualifier_native.py) 检查重跑收集的原生证据，参数参见其帮助。运行下方命令复查此仓库文件和结构化账目。

~~~
python scripts/verify_release.py
python scripts/score_qualifier_native.py --help
~~~

用量账保留来源记载的实付档位、等价花费和情景上端。空白表示未核实或口径缺失，按原账字段解读。

## English

Project SELENE evaluates AI-written flight software in KSP 1.12.5 with Real Solar System (RSS). Twelve entrants competed in the qualifier. Six advanced to the crewed lunar final. The championship rescue mission is documented as a separate exhibition. The tables above show the adjudicated qualifier leaderboard and the final standings.

See the rules, result tables, sealed submissions and numerical telemetry in their respective directories. Recreate the matching installation and save state, install the dependencies specified by the entrant, and use the scoring utility with native evidence from that rerun. The verification script checks the published summaries and submission digests.

### Credits / 署名鸣谢

- 本项目采用 S-31 的公开口径，节目 12 号位 HungerG 已获阶跃星辰（StepFun）官方认领。
- 二创角色参考鸣谢 @ZipZipPipe、@zipzippie、@喵老大《区王争霸赛》。
- 节目中的公有领域档案鸣谢 NASA / JSC-548（NTRS 19950017795）、NASA / KSC-19700417-MH-NAS01-0001、NASA / AS13-59-8500、NASA / John F. Kennedy Presidential Library and Museum（USG-15-29-2）、NASA Kennedy Space Center（KSC-20221116--MH-FMX-01-0001）及 NASA Scientific Visualization Studio（SVS 5632）。
- Licensing scope is in [LICENSE](LICENSE).
